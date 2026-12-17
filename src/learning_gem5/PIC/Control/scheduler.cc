#include "learning_gem5/PIC/Control/scheduler.hh"
#include "learning_gem5/PIC/Switch/pic_payloads.hh"
#include "mem/request.hh"
#include <algorithm>
#include <cassert>
#include "debug/Scheduler.hh"
#include "mem/packet_access.hh"

namespace gem5
{
Scheduler::Scheduler(const SchedulerParams &params) :
    ClockedObject(params),
    instPort(params.name + ".inst_port", this),
    cacheControllerPort(params.name + ".cc_port", this, PICPortID::CC),
    loadPort(params.name + "ld_port", this, PICPortID::LD),
    storePort(params.name + "st_port", this, PICPortID::ST),
    p2sLPort(params.name + ".p2sl_port", this, PICPortID::P2SL),
    p2sRPort(params.name + ".p2sr_port", this, PICPortID::P2SR),
    p2sRTPort(params.name + ".p2srt_port", this, PICPortID::P2SRT),
    cacheBankPort(params.name + ".cb_port", this, PICPortID::CB),
    accPort(params.name + ".acc_port", this, PICPortID::ACC),
    switchControllerPort(params.name + ".sc_port", this, PICPortID::SC),
    cmdStateHelperPort(params.name + ".csh_port", this, PICPortID::CSH),
    requestorId(params.system->getRequestorId(this, "Scheduler")),
    totalMatNum(params.total_mat_num),
    enqCmd(false),
    isCmdFinish(false),
    switch_op_success(false),
    switch_op_matID_begin(0),
    switch_op_matID_end(0),
    paramPkt(nullptr),
    switchPkt(nullptr),
    queryValid(false),
    loadBusy(false), storeBusy(false), p2sLBusy(false), p2sRBusy(false), accBusy(false), switchBusy(false),
    calMatBusy(totalMatNum, false),
    decodeEvent([this]{this->processDecodeEvent();}, "decodeEvent"),
    prepareTaskEvent([this]{this->processPrepareTaskEvent();}, "prepareTaskEvent"),
    setCmdEvent([this]{this->processSetCmdEvent();}, "setCmdEvent"),
    triggerEvent([this]{this->processTriggerEvent();}, "triggerEvent"),
    loadEvent([this]{this->processLoadEvent();}, "LoadEvent"),
    storeEvent([this]{this->processStoreEvent();}, "StoreEvent"),
    p2sLEvent([this]{this->processP2SLEvent();}, "p2sLEvent"),
    p2sREvent([this]{this->processP2SREvent();}, "p2sREvent"),
    p2sRTEvent([this]{this->processP2SRTEvent();}, "p2sRTEvent"),
    calEvent([this]{this->processCalEvent();}, "calEvent"),
    accEvent([this]{this->processAccEvent();}, "accEvent"),
    switchEvent([this]{this->processSwitchEvent();}, "switchEvent")
{}

Port&
Scheduler::getPort(const std::string &if_name, PortID idx)
{
    if (if_name == "inst_port") {
        return instPort;
    }
    else if (if_name == "ld_port") {
        return loadPort;
    }
    else if (if_name == "st_port") {
        return storePort;
    }
    else if (if_name == "cc_port") {
        return cacheControllerPort;
    }
    else if (if_name == "p2sl_port") {
        return p2sLPort;
    }
    else if (if_name == "p2sr_port") {
        return p2sRPort;
    }
    else if (if_name == "p2srt_port") {
        return p2sRTPort;
    }
    else if (if_name == "cb_port") {
        return cacheBankPort;
    }
    else if (if_name == "acc_port") {
        return accPort;
    }
    else if (if_name == "sc_port") {
        return switchControllerPort;
    }
    else if (if_name == "csh_port") {
        return cmdStateHelperPort;
    }
    return ClockedObject::getPort(if_name, idx);
}
Scheduler::CPUSidePort::CPUSidePort(
    const std::string& name,
    Scheduler *owner) :
    ResponsePort(name),
    owner(owner),
    blockedPacket(nullptr)
{}
bool
Scheduler::CPUSidePort::recvTimingReq(PacketPtr pkt)
{
    return owner->handleRequest(pkt);
}
void
Scheduler::CPUSidePort::sendPacket(PacketPtr pkt)
{
    // send p2s done to scheduler
    assert(blockedPacket == nullptr);

    if (sendTimingResp(pkt)) {
        blockedPacket = nullptr;
        DPRINTF(Scheduler, "Scheduler function complete: send back to CPU\n");
    }
    else blockedPacket = pkt;
}
void
Scheduler::CPUSidePort::recvRespRetry()
{
    // retry to send resp to scheduler
    assert(blockedPacket != nullptr);

    PacketPtr pkt = blockedPacket;
    blockedPacket = nullptr;

    sendPacket(pkt);
}
Scheduler::MemSidePort::MemSidePort(
    const std::string& name,
    Scheduler *owner,
    PICPortID picPortID) :
    RequestPort(name),
    owner(owner),
    picPortID(picPortID),
    blockedPacket(nullptr)
{}
bool
Scheduler::MemSidePort::recvTimingResp(PacketPtr pkt)
{
    return owner->handleResponse(this->picPortID, pkt);
}

void
Scheduler::MemSidePort::sendPacket(PacketPtr pkt)
{
    panic_if(blockedPacket != nullptr, "Should never try to send if blocked!");
    if (!sendTimingReq(pkt)) {
        blockedPacket = pkt;
    }
}

void
Scheduler::MemSidePort::recvReqRetry()
{
    // TODO retry to send req to downstream modules
    switch(this->picPortID) {
        case PICPortID::LD: {
            if (!owner->loadEvent.scheduled()) {
                owner->schedule(owner->loadEvent, owner->clockEdge(Cycles(1)));
            }
            break;
        }
        case PICPortID::ST: {
            if (!owner->storeEvent.scheduled()) {
                owner->schedule(owner->storeEvent, owner->clockEdge(Cycles(1)));
            }
            break;
        }
        case PICPortID::P2SL: {
            if (!owner->p2sLEvent.scheduled()) {
                owner->schedule(owner->p2sLEvent, owner->clockEdge(Cycles(1)));
            }
            break;
        }
        case PICPortID::P2SR: {
            if (!owner->p2sREvent.scheduled()) {
                owner->schedule(owner->p2sREvent, owner->clockEdge(Cycles(1)));
            }
            break;
        }
        case PICPortID::P2SRT: {
            if (!owner->p2sRTEvent.scheduled()) {
                owner->schedule(owner->p2sRTEvent, owner->clockEdge(Cycles(1)));
            }
            break;
        }
        case PICPortID::CB: {
            if (!owner->calEvent.scheduled()) {
                owner->schedule(owner->calEvent, owner->clockEdge(Cycles(1)));
            }
            break;
        }
        case PICPortID::ACC: {
            if (!owner->accEvent.scheduled()) {
                owner->schedule(owner->accEvent, owner->clockEdge(Cycles(1)));
            }
            break;
        }
        default: {
            assert(blockedPacket != nullptr);

            PacketPtr pkt = blockedPacket;
            blockedPacket = nullptr;
            sendPacket(pkt);
        }
    }
}

bool
Scheduler::handleRequest(PacketPtr pkt)
{
    if (instQueue.size() >= maxInstQueueSize) {
        // instPort.markRequestRetry();
        return false;
    }

    // DPRINTF(Scheduler, "Got request for addr %#llx\n",
    //         static_cast<unsigned long long>(pkt->getAddr()));

    instQueue.push_back(pkt);

    // TODO prevent from decoding every cycle
    // if (!instQueue.empty() && taskScheduler.idle() &&
    //     !instPort.responseBlocked() && !decodeEvent.scheduled()) {
    //     schedule(decodeEvent, clockEdge(Cycles(1)));
    // }
    if (!instQueue.empty() && !decodeEvent.scheduled() && !prepareTaskEvent.scheduled()) {
        schedule(decodeEvent, clockEdge(Cycles(1)));
    }
    return true;
}

bool
Scheduler::handleResponse(PICPortID picPortID, PacketPtr pkt)
{
    // DPRINTF(Scheduler, "Got downstream response for addr %#llx\n",
    //         static_cast<unsigned long long>(pkt->getAddr()));
    QryTabClient qryTabClient;
    
    switch (picPortID) {
        case PICPortID::LD: {
            loadBusy = false;
            // Load_ctl answers when the whole LOAD is in the banks (RTL busy_load falling).
            // isEnqCmd = true;
            panic_if(!pkt->isResponse(),"Scheduler expected LD completion response");
            DPRINTF(Scheduler, "LD COMPLETION RESPONSE port=%u\n",static_cast<unsigned>(picPortID));
            qryTabClient = QryTabClient::LOAD;
            break;
        }
        case PICPortID::ST: {
            storeBusy = false;
            panic_if(!pkt->isResponse(),"Scheduler expected LD completion response");
            DPRINTF(Scheduler, "ST COMPLETION RESPONSE port=%u\n",static_cast<unsigned>(picPortID));
            qryTabClient = QryTabClient::STORE;
            break;
        }
        case PICPortID::P2SL: {
            p2sLBusy = false;
            // isEnqCmd = true;
            panic_if(!pkt->isResponse(),"Scheduler expected P2SL completion response");
            DPRINTF(Scheduler, "P2SL COMPLETION RESPONSE port=%u\n",static_cast<unsigned>(picPortID));
            qryTabClient = QryTabClient::P2S_L;
            break;
        }
        case PICPortID::P2SR: {
            p2sRBusy = false;
            // isEnqCmd = true;
            panic_if(!pkt->isResponse(),"Scheduler expected P2SR completion response");
            DPRINTF(Scheduler, "P2SR COMPLETION RESPONSE port=%u\n",static_cast<unsigned>(picPortID));
            qryTabClient = QryTabClient::P2S_R;
            break;
        }
        case PICPortID::P2SRT: {
            p2sRBusy = false;
            // isEnqCmd = true;
            panic_if(!pkt->isResponse(),"Scheduler expected P2SRT completion response");
            DPRINTF(Scheduler, "P2SRT COMPLETION RESPONSE port=%u\n",static_cast<unsigned>(picPortID));
            qryTabClient = QryTabClient::P2S_R;
            break;
        }
        case PICPortID::CB: {
            TaskSenderState* tss = pkt->findNextSenderState<TaskSenderState>();
            if (tss->matID.has_value()) calMatBusy[tss->matID.value()] = false;
            // MatSetUpRouter answers once the target Mat has its set-up.
            // RTL CMD_resolver_new fire_EXE (L571) goes back to idle the
            // next cycle too; the Mat's finish is tracked separately.
            // isEnqCmd = true;
            panic_if(!pkt->isResponse(),"Scheduler expected CB completion response");
            DPRINTF(Scheduler, "CAL COMPLETION RESPONSE port=%u\n",static_cast<unsigned>(picPortID));
            qryTabClient = QryTabClient::EXE;
            break;
        }
        case PICPortID::ACC: {
            // isEnqCmd = true;
            accBusy = false;
            panic_if(!pkt->isResponse(),"Scheduler expected AC completion response");
            DPRINTF(Scheduler, "ACC COMPLETION RESPONSE port=%u\n",static_cast<unsigned>(picPortID));
            qryTabClient = QryTabClient::ACC;
            break;
        }
        case PICPortID::SC: {
            switchBusy = false;
            // TODO: fill the resp from switchController to the registers
            const SwitchRespPayload* resp = pkt->getConstPtr<SwitchRespPayload>();
            switch_op_success = resp->opSuccess;
            switch_op_matID_begin = resp->availMatIdBegin;
            switch_op_matID_end = totalMatNum - 1;  // totalMatNum = 64, biggest index = 63
            panic_if(!pkt->isResponse(),"Scheduler expected SC completion response");
            DPRINTF(Scheduler, "SC COMPLETION RESPONSE port=%u\n",static_cast<unsigned>(picPortID));
            break;
        }
        case PICPortID::CSH: {
            // isQueryCmd = true;
            // packup for normal query
            panic_if(!pkt->isResponse(),"Scheduler expected CSH completion response");
            const QueryPayload* resp = pkt->getConstPtr<QueryPayload>();
            if (resp->clientID == QryTabClient::READER) {
                isCmdFinish = resp->is_finish;
                queryValid = true;
                QueryResponsePayload queryResponsePayload {
                    isCmdFinish,
                    !totalFree(),
                    switch_op_success,
                    switch_op_matID_begin,
                    switch_op_matID_end
                };
                queryPkt->makeResponse();
                queryPkt->setLE<uint64_t>(packQueryResponse(queryResponsePayload));
                instPort.sendPacket(queryPkt);
                queryPkt = nullptr;
                DPRINTF(Scheduler, "CSH COMPLETION RESPONSE port=%u\n",static_cast<unsigned>(picPortID));
            }
            
            break;
        }
        default: {
            DPRINTF(Scheduler, "receive response but not from any known port.\n");
        }
    }
    if ((picPortID != PICPortID::SC) && (picPortID != PICPortID::CSH)) {
        TaskSenderState* tss = pkt->findNextSenderState<TaskSenderState>();
        DPRINTF(Scheduler, "cmdID %d done, set cmd state finish\n", tss->cmdID);
        RequestPtr request = std::make_shared<Request>(
            0,    // TBD
            sizeof(QueryPayload),
            0,    // TBD
            requestorId
        );
        PacketPtr pkt = new Packet(request, MemCmd::WriteReq);
        pkt->allocate();

        QueryPayload queryPayload{qryTabClient, tss->cmdID, true};    // to init the cmd_state
        pkt->setData(reinterpret_cast<uint8_t*>(&queryPayload));
        cmdStateHelperPort.sendPacket(pkt);
    }

    delete pkt;
    // Decoding and dispatch stop while a task runs; pick them back up.
    if (!instQueue.empty() && !decodeEvent.scheduled() &&
        !prepareTaskEvent.scheduled())
        schedule(decodeEvent, clockEdge(Cycles(1)));
    if (!triggerEvent.scheduled())
        schedule(triggerEvent, clockEdge(Cycles(1)));

    return true;
}

void
Scheduler::processDecodeEvent()
{
    // check at the entrance
    if (instQueue.empty()) return;

    PacketPtr pkt = instQueue.front();
    instQueue.pop_front();

    const Addr pktAddr = pkt->getAddr();
    const uint64_t MMIOOffset = pktAddr - pic::MmioBase;

    // The current public protocol is one 64-bit write per SET register.
    if (!pkt->isWrite() || pkt->getSize() != pic::MmioAccessSize ||
        pktAddr < pic::MmioBase ||
        pktAddr >= pic::MmioBase + pic::MmioWindowSize) {
        warn("%s received malformed PIC MMIO request addr=%#llx size=%u\n",
             name(), static_cast<unsigned long long>(pktAddr),
             pkt->getSize());

        pkt->makeResponse();
        pkt->setLE<uint64_t>(pic::RetryResponse);
        instPort.sendPacket(pkt);

        // instPort.trySendRequestRetry();
        // scheduleDecodeIfNeeded();
        return;
    }

    const uint64_t dataPayload = pkt->getLE<uint64_t>();

    // DPRINTF(Scheduler, "Decoding request addr=%#llx value=%#llx\n",
    //         static_cast<unsigned long long>(pktAddr),
    //         static_cast<unsigned long long>(dataPayload));

    switch (MMIOOffset) {
        // SET_SRC
        case static_cast<uint64_t>(pic::SetRegister::Src): {
            src = dataPayload;
            DPRINTF(Scheduler, "SET_SRC to %#x\n", src);
            delete pkt;
            break;
        }
        // SET_DST
        case static_cast<uint64_t>(pic::SetRegister::Dst): {
            dst = dataPayload;
            DPRINTF(Scheduler, "SET_DST to %#x\n", dst);
            delete pkt;
            break;
        }
        // SET_SIZE
        case static_cast<uint64_t>(pic::SetRegister::Size): {
            row = static_cast<uint16_t>(dataPayload & 0x7FF);                      // 11 bit LSB
            byte_per_row = static_cast<uint16_t>((dataPayload >> 11) & 0x7FF);     // 11 bit
            offset = static_cast<uint16_t>((dataPayload >> 22)& 0x7FFF);            // 15 bit
            DPRINTF(Scheduler, "SET_SIZE to (%u, %u, %u)\n", row, byte_per_row, offset);
            delete pkt;
            break;
        }

        // SET_PARAM
        case static_cast<uint64_t>(pic::SetRegister::Param): {
            paramPkt = pkt;
            schedule(prepareTaskEvent, clockEdge(Cycles(1)));
            break;
        }
        default:
            DPRINTF(Scheduler, "Not identified instuction");

    }

    // waiting for instructions, self looping at each cycle. After a
    // SET_PARAM, wait for processPrepareTaskEvent: the next SETs belong to
    // the next command and must not overwrite src/dst/size before this
    // task has taken them (RTL CMD_resolver latches them at SET_PARAM).
    if (!instQueue.empty() &&
        !prepareTaskEvent.scheduled()) {
        schedule(decodeEvent, clockEdge(Cycles(1)));    // temporarily set to 1
    }

}

// prepare task and enqueue the task
// :=set_d_resp
void
Scheduler::processPrepareTaskEvent()
{
    uint64_t dataPayload = paramPkt->getLE<uint64_t>();                                               // maybe like this?
    enqCmd = false;

    // This task takes src/dst/size below, in this event; the next
    // command's SETs can be decoded from the next cycle on.
    if (!instQueue.empty() && !decodeEvent.scheduled()) {
        schedule(decodeEvent, clockEdge(Cycles(1)));
    }

    pic::ModuleID moduleID = static_cast<pic::ModuleID>((dataPayload >> 60)& 0xF);                      // moduleID is bit 60 ~ bit 63
    uint8_t cmdID = static_cast<uint8_t>(dataPayload & 0xFF);                            // cmdID is bit 0 ~ bit 7
    // DPRINTF(Scheduler, "raw datapayload: %#llx\n", dataPayload);

    if ((switchBusy && moduleID != pic::ModuleID::QUERY) || (moduleID == pic::ModuleID::SWITCH && !totalFree()) || targetQueueFull(moduleID)) {
        paramPkt->makeResponse();
        paramPkt->setLE<uint64_t>(pic::RetryResponse);
        instPort.sendPacket(paramPkt);
        paramPkt = nullptr;
        return;
    }
    switch(moduleID) {
        case pic::ModuleID::LOAD: {
            enqCmd = true;
            RequestPtr request = std::make_shared<Request>(
                0,    // the target MMIO address of dpm
                sizeof(LSPayload),
                0,                  // TODO
                requestorId
            );

            PacketPtr pkt = new Packet(request, MemCmd::WriteReq);
            pkt->allocate();

            LSPayload loadPayload{src, dst, row, byte_per_row, offset};
            pkt->setData(reinterpret_cast<uint8_t*>(&loadPayload));
            pkt->pushSenderState(new TaskSenderState(cmdID));

            enqueTask.moduleID = pic::ModuleID::LOAD;
            enqueTask.pkt = pkt;
            enqueTask.cmdID = cmdID;

            loadQueue.push_back(enqueTask);
            DPRINTF(Scheduler, "SET_PARAM LOAD\n");
            DPRINTF(Scheduler, "Enqueue the Task to queue\n");
            break;
        }
        case pic::ModuleID::STORE: {
            enqCmd = true;
            RequestPtr request = std::make_shared<Request>(
                0,    // the target MMIO address of dpm
                sizeof(LSPayload),
                0,                  // TODO
                requestorId
            );

            PacketPtr pkt = new Packet(request, MemCmd::WriteReq);
            pkt->allocate();

            LSPayload storePayload{src, dst, row, byte_per_row, offset};
            pkt->setData(reinterpret_cast<uint8_t*>(&storePayload));
            pkt->pushSenderState(new TaskSenderState(cmdID));

            enqueTask.moduleID = pic::ModuleID::STORE;
            enqueTask.pkt = pkt;
            enqueTask.cmdID = cmdID;
            // CmdStateHelper.scala: ST_P = 7.
            
            storeQueue.push_back(enqueTask);
            DPRINTF(Scheduler, "SET_PARAM STORE\n");
            DPRINTF(Scheduler, "Enqueue the Task to queue\n");
            break;
        }
        case pic::ModuleID::P2S_L: {
            enqCmd = true;
            // decode the params from SET_PARAM

            uint8_t precision = static_cast<uint8_t>((dataPayload >> 8)& 0x7);    // precision is 3 bit

            RequestPtr request = std::make_shared<Request>(
                0,    // the target MMIO address of p2sL
                sizeof(P2S_L_Payload),
                0,                   // TODO
                requestorId
            );

            PacketPtr pkt = new Packet(request, MemCmd::WriteReq);
            pkt->allocate();

            // Scala: CMD_resolver_new.enq_P2SL -- next_row_offset_elem is
            // SET_SIZE offset (rowOffset), _L_block_row is row.
            P2S_L_Payload p2s_L_Payload{src, dst, offset, row, precision};
            pkt->setData(reinterpret_cast<uint8_t*>(&p2s_L_Payload));
            pkt->pushSenderState(new TaskSenderState(cmdID));

            enqueTask.moduleID = pic::ModuleID::P2S_L;
            enqueTask.pkt = pkt;
            enqueTask.cmdID = cmdID;

            p2sLQueue.push_back(enqueTask);
            DPRINTF(Scheduler, "SET_PARAM P2S_L\n");
            DPRINTF(Scheduler, "Enqueue the Task to queue\n");
            break;
        }
        case pic::ModuleID::P2S_R: {
            enqCmd = true;
            uint8_t bufNum = static_cast<uint8_t>((dataPayload >> 8) & 0x3);
            uint8_t precision = static_cast<uint8_t>((dataPayload >> 10) &0x7);

            RequestPtr request = std::make_shared<Request>(
                0,    // the target MMIO address of dpm
                sizeof(P2S_R_Payload),
                0,          // TODO
                requestorId
            );

            PacketPtr pkt = new Packet(request, MemCmd::WriteReq);
            pkt->allocate();

            // Scala: CMD_resolver_new.enq_P2SR -- next_row_offset_bytes is
            // SET_SIZE offset (rowOffset), nRows is row, nCols is
            // bytePerRow (matR_Col). Fields in P2S_R_Payload order.
            P2S_R_Payload p2s_R_Payload{src, dst, offset, row, byte_per_row,
                                        precision, bufNum};
            pkt->setData(reinterpret_cast<uint8_t*>(&p2s_R_Payload));
            pkt->pushSenderState(new TaskSenderState(cmdID));

            enqueTask.moduleID = pic::ModuleID::P2S_R;
            enqueTask.pkt = pkt;
            enqueTask.cmdID = cmdID;

            p2sRQueue.push_back(enqueTask);
            DPRINTF(Scheduler, "SET_PARAM P2S_R\n");
            DPRINTF(Scheduler, "Enqueue the Task to queue\n");
            break;
        }
        case pic::ModuleID::P2S_R_T: {
            enqCmd = true;
            uint8_t bufNum = static_cast<uint8_t>((dataPayload >> 8) & 0x3);
            uint8_t precision = static_cast<uint8_t>((dataPayload >> 10) &0x7);

            RequestPtr request = std::make_shared<Request>(
                0,    // the target MMIO address of dpm
                sizeof(P2S_R_Payload),
                0,
                requestorId
            );

            PacketPtr pkt = new Packet(request, MemCmd::WriteReq);
            pkt->allocate();

            // Scala: CMD_resolver_new.enq_P2SR (if_T routes it to
            // P2S_R_T) -- same fields as P2S_R above.
            P2S_R_Payload p2s_R_T_Payload{src, dst, offset, row, byte_per_row,
                                          precision, bufNum};
            pkt->setData(reinterpret_cast<uint8_t*>(&p2s_R_T_Payload));
            pkt->pushSenderState(new TaskSenderState(cmdID));

            enqueTask.moduleID = pic::ModuleID::P2S_R_T;
            enqueTask.pkt = pkt;
            enqueTask.cmdID = cmdID;

            p2sRQueue.push_back(enqueTask);
            DPRINTF(Scheduler, "SET_PARAM P2S\n");
            DPRINTF(Scheduler, "Enqueue the Task to queue\n");
            break;
        }
        case pic::ModuleID::CAL: {
            enqCmd = true;
            // Scala: CMD_resolver_new.enq_EXE (L1014) -- EXE's "others",
            // first field in the lowest bits (ISA.c EXE()). gem5's
            // SET_PARAM puts "others" at bit 8 (packParam). needL is not
            // used by the RTL either.
            const pic::ExeParams exe = pic::unpackExeParams(dataPayload >> 8);
            uint32_t R_Valid_nRols = exe.validRRows;
            uint8_t nBufPerMat = exe.buffersPerMat;
            uint8_t nCalPerMat = exe.calculationsPerMat;
            uint8_t Base_R_Bit = exe.firstRBit;
            uint8_t L_Precision = exe.leftPrecisionMinusOne;
            uint8_t L_Block_Row = exe.leftBlockRows;
            bool SignL = exe.signedLeft;
            bool SignR_bitLast = exe.signedRightLastBit;
            bool accWidth = exe.accumulator32Bit;

            RequestPtr request = std::make_shared<Request>(
                0,    // the target MMIO address of dpm
                sizeof(CalPayload),
                0,                  // TODO
                requestorId
            );

            PacketPtr pkt = new Packet(request, MemCmd::WriteReq);
            pkt->allocate();

            CalPayload calPayload{src, dst, R_Valid_nRols, nBufPerMat, nCalPerMat,
                Base_R_Bit, L_Precision, L_Block_Row, SignL, SignR_bitLast, accWidth};
            pkt->setData(reinterpret_cast<uint8_t*>(&calPayload));
            pkt->pushSenderState(new TaskSenderState(cmdID, dst));

            enqueTask.moduleID = pic::ModuleID::CAL;
            enqueTask.pkt = pkt;
            enqueTask.cmdID = cmdID;

            exeQueue.push_back(enqueTask);
            DPRINTF(Scheduler, "SET_PARAM CAL\n");
            DPRINTF(Scheduler, "Enqueue the Task to queue\n");
            break;
        }
        case pic::ModuleID::ACC: {
            enqCmd = true;
            uint8_t bitWidth = static_cast<uint8_t>((dataPayload >> 8) &0x7);  // 3 bit
            uint32_t accRowNum = static_cast<uint32_t>((dataPayload >> 11) &0x7FF);      // 11 bit
            uint8_t srcNum = static_cast<uint8_t>((dataPayload >> 22) &0x7);          // 3 bit
            RequestPtr request = std::make_shared<Request>(
                0,    // the target MMIO address of dpm
                sizeof(AccPayload),
                0,                  // TODO
                requestorId
            );

            PacketPtr pkt = new Packet(request, MemCmd::WriteReq);
            pkt->allocate();

            AccPayload accPayload{src, dst, accRowNum, srcNum, bitWidth};
            pkt->setData(reinterpret_cast<uint8_t*>(&accPayload));
            pkt->pushSenderState(new TaskSenderState(cmdID));

            enqueTask.moduleID = pic::ModuleID::ACC;
            enqueTask.pkt = pkt;
            enqueTask.cmdID = cmdID;

            // find the dependent cal address
            accQueue.push_back(enqueTask);
            DPRINTF(Scheduler, "SET_PARAM ACC\n");
            DPRINTF(Scheduler, "Enqueue the Task to queue\n");
            break;
        }
        case pic::ModuleID::SWITCH: {
            bool op = static_cast<uint8_t>((dataPayload >> 8) & 0x1);   // switch type, 0 = FREE, 1 = ALLOC
            uint8_t nLevels = static_cast<uint8_t>((dataPayload >> 9) & 0xF);

            RequestPtr request = std::make_shared<Request>(
                0,    // the target MMIO address of dpm
                sizeof(SwitchPayload),
                0,                  // TODO
                requestorId
            );

            PacketPtr pkt = new Packet(request, MemCmd::WriteReq);
            pkt->allocate();

            SwitchPayload switchPayload{op, nLevels};
            pkt->setData(reinterpret_cast<uint8_t*>(&switchPayload));
            switchPkt = pkt;
            // don't need them anymore
            delete paramPkt;
            paramPkt = nullptr;

            switchBusy = true;
            schedule(switchEvent, clockEdge(Cycles(2)));
            DPRINTF(Scheduler, "SET_PARAM SWITCH, op = %d, nLevels = %d\n", op, nLevels);
            break;
        }
        case pic::ModuleID::QUERY: {
            bool immQuery = static_cast<bool>((dataPayload >> 8) &0x1);
            if (immQuery) {
                // TODO go gather the response result from the switch
                QueryResponsePayload queryResponsePayload {
                    isCmdFinish,
                    !totalFree(),
                    switch_op_success,
                    switch_op_matID_begin,
                    switch_op_matID_end
                };
                paramPkt->makeResponse();
                paramPkt->setLE<uint64_t>(packQueryResponse(queryResponsePayload));
                instPort.sendPacket(paramPkt);
                paramPkt = nullptr;

            }
            else if (!queryValid) {
                queryPkt = paramPkt;
                // request whether cmdID is done by sending the packet immediately
                RequestPtr request = std::make_shared<Request>(
                    0,    // TODO
                    sizeof(QueryPayload),
                    0,                  // TODO
                    requestorId
                );

                PacketPtr pkt = new Packet(request, MemCmd::WriteReq);
                pkt->allocate();
                // check if_finish, actually don't care
                QueryPayload queryPayload{QryTabClient::READER, cmdID, false};
                pkt->setData(reinterpret_cast<uint8_t*>(&queryPayload));
                cmdStateHelperPort.sendPacket(pkt);
                return;         // maybe like this? TBD
            }
            // queryValid = true, value reliable
            else {
                QueryResponsePayload queryResponsePayload {
                    isCmdFinish,
                    !totalFree(),
                    switch_op_success,
                    switch_op_matID_begin,
                    switch_op_matID_end
                };
                paramPkt->makeResponse();
                paramPkt->setLE<uint64_t>(packQueryResponse(queryResponsePayload));
                instPort.sendPacket(paramPkt);
                queryValid = false;
                paramPkt = nullptr;
            }
            break;
        }
    }
    // for most case, proceed to enqueue state
    // TODO find a way to checkt whether t is valid
    // if (isImmCmd && !triggerEvent.scheduled()) {
    //     schedule(triggerEvent, clockEdge(Cycles(1)));
    // }
    if (enqCmd) {
        delete paramPkt;
        if (!setCmdEvent.scheduled()) {
            schedule(setCmdEvent, clockEdge(Cycles(1)));
        }
    }
}
void
Scheduler::processSetCmdEvent(){
    // request whether cmdID is done by sending the packet immediately
    RequestPtr request = std::make_shared<Request>(
        0,    // TODO
        sizeof(QueryPayload),
        0,                  // TODO
        requestorId
    );

    PacketPtr pkt = new Packet(request, MemCmd::WriteReq);
    pkt->allocate();

    QueryPayload queryPayload{QryTabClient::MAIN_SETTER, enqueTask.cmdID, false};    // to init the cmd_state
    pkt->setData(reinterpret_cast<uint8_t*>(&queryPayload));
    cmdStateHelperPort.sendPacket(pkt);

    DPRINTF(Scheduler, "Send cmd state request\n");

    if (!triggerEvent.scheduled()) {
        schedule(triggerEvent, clockEdge(Cycles(1)));
    }
}

// dequeue from the queue and execute
void
Scheduler::processTriggerEvent()
{
    if (!loadQueue.empty()) {

        Task &t = loadQueue.front();
        // traverse through window to choose task t
        if (unitBusy(t)) {
            DPRINTF(Scheduler, "%d unitBusy!\n", t.cmdID);
        }
        else {
            DPRINTF(Scheduler, "choose %d\n", t.cmdID);
            loadBusy = true;
            schedule(loadEvent, clockEdge(Cycles(1)));
        }
    }
    if (!storeQueue.empty()) {

        Task &t = storeQueue.front();
        // traverse through window to choose task t
        if (unitBusy(t)) {
            DPRINTF(Scheduler, "%d unitBusy!\n", t.cmdID);
        }
        else {
            DPRINTF(Scheduler, "choose %d\n", t.cmdID);
            storeBusy = true;
            schedule(storeEvent, clockEdge(Cycles(1)));
        }
    }
    if  (!p2sLQueue.empty()) {
        Task &t = p2sLQueue.front();
        if (unitBusy(t)) {
            DPRINTF(Scheduler, "%d unitBusy!\n", t.cmdID);
        }
        else {
            DPRINTF(Scheduler, "choose %d\n", t.cmdID);
            p2sLBusy = true;
            schedule(p2sLEvent, clockEdge(Cycles(1)));
        }
    }
    if (!p2sRQueue.empty()) {
        Task &t = p2sRQueue.front();
        if (unitBusy(t)) {
            DPRINTF(Scheduler, "%d unitBusy!\n", t.cmdID);
        }
        else {
            DPRINTF(Scheduler, "choose %d\n", t.cmdID);
            if (t.moduleID == pic::ModuleID::P2S_R) {
                p2sRBusy = true;
                schedule(p2sREvent, clockEdge(Cycles(1)));
            }
            else if (t.moduleID == pic::ModuleID::P2S_R_T) {
                p2sRBusy = true;
                schedule(p2sRTEvent, clockEdge(Cycles(1)));
            }
            else {
                panic("cannot identify P2SR moduleID\n");
            }
        }
    }
                
    if (!exeQueue.empty()) {
        Task &t = exeQueue.front();
        if (unitBusy(t)) {
            DPRINTF(Scheduler, "%d unitBusy!\n", t.cmdID);
        }
        else {
            DPRINTF(Scheduler, "choose %d\n", t.cmdID);
            schedule(calEvent, clockEdge(Cycles(1)));
            TaskSenderState* tss = t.pkt->findNextSenderState<TaskSenderState>();
            if (tss->matID.has_value()) calMatBusy[tss->matID.value()] = true;
        }
    }
    if (!accQueue.empty()) {
        Task &t = accQueue.front();
        if (unitBusy(t)) {
            DPRINTF(Scheduler, "%d unitBusy!\n", t.cmdID);
        }
        else {
            DPRINTF(Scheduler, "choose %d\n", t.cmdID);
            accBusy = true;
            schedule(accEvent, clockEdge(Cycles(1)));
        }
    }
}
void
Scheduler::processLoadEvent() {
    bool success = loadPort.sendTimingReq(loadQueue.front().pkt);
    if (success) {
        DPRINTF(Scheduler, "Send load request %d to load ctrl\n", loadQueue.front().cmdID);
        loadQueue.pop_front();
        if (!triggerEvent.scheduled()) {
            schedule(triggerEvent, clockEdge(Cycles(1)));
        }
    }
    else {
        // need to store and retry
        DPRINTF(Scheduler, "Load Ctrl busy, stalling load request.\n");
    }
}
void
Scheduler::processStoreEvent() {
    // send the window packet to DPM
    bool success = storePort.sendTimingReq(storeQueue.front().pkt);
    if (success) {
        DPRINTF(Scheduler, "Send store request %d to store ctrl\n", storeQueue.front().cmdID);
        storeQueue.pop_front();
        if (!triggerEvent.scheduled()) {
            schedule(triggerEvent, clockEdge(Cycles(1)));
        }
    }
    else {
        // need to store and retry
        DPRINTF(Scheduler, "Store Ctrl busy, stalling store request.\n");
    }
}
void
Scheduler::processP2SLEvent() {
    bool success = p2sLPort.sendTimingReq(p2sLQueue.front().pkt);
    if (success) {
        DPRINTF(Scheduler, "Send p2sL request %d to p2sL\n", p2sLQueue.front().cmdID);
        p2sLQueue.pop_front();
        if (!triggerEvent.scheduled()) {
            schedule(triggerEvent, clockEdge(Cycles(1)));
        }
    }
    else {
        // need to store and retry
        DPRINTF(Scheduler, "P2SL busy, stalling p2s request.\n");
    }
}
void
Scheduler::processP2SREvent() {
    bool success = p2sRPort.sendTimingReq(p2sRQueue.front().pkt);
    if (success) {
        DPRINTF(Scheduler, "Send p2sR request %d to p2sR\n", p2sRQueue.front().cmdID);
        p2sRQueue.pop_front();
        if (!triggerEvent.scheduled()) {
            schedule(triggerEvent, clockEdge(Cycles(1)));
        }
    }
    else {
        // need to store and retry
        DPRINTF(Scheduler, "P2SR busy, stalling p2s request.\n");
    }
}
void
Scheduler::processP2SRTEvent() {
    
    bool success = p2sRTPort.sendTimingReq(p2sRQueue.front().pkt);
    if (success) {
        DPRINTF(Scheduler, "Send p2sRT %d request to p2sRT\n", p2sRQueue.front().cmdID);
        p2sRQueue.pop_front();
        if (!triggerEvent.scheduled()) {
            schedule(triggerEvent, clockEdge(Cycles(1)));
        }
    }
    else {
        // need to store and retry
        DPRINTF(Scheduler, "P2SRT busy, stalling p2s request.\n");
    }
}
void
Scheduler::processCalEvent() {
    // send the window packet to DPM
    bool success = cacheBankPort.sendTimingReq(exeQueue.front().pkt);
    if (success) {
        DPRINTF(Scheduler, "Send cal request %d to cache bank\n", exeQueue.front().cmdID);
        exeQueue.pop_front();
        if (!triggerEvent.scheduled()) {
            schedule(triggerEvent, clockEdge(Cycles(1)));
        }
    }
    else {
        // need to store and retry
        DPRINTF(Scheduler, "CacheBank busy, stalling cal request.\n");
    }
}
void
Scheduler::processAccEvent() {
    bool success = accPort.sendTimingReq(accQueue.front().pkt);
    if (success) {
        DPRINTF(Scheduler, "Send Acc request %d to accumulator\n", accQueue.front().cmdID);
        accQueue.pop_front();
        if (!triggerEvent.scheduled()) {
            schedule(triggerEvent, clockEdge(Cycles(1)));
        }
    }
    else {
        // need to store and retry
        DPRINTF(Scheduler, "Accumulator busy, stalling acc request.\n");
    }
}
void
Scheduler::processSwitchEvent() {
    panic_if(!switchPkt, "Missing SWITCH packet");

    switchControllerPort.sendPacket(switchPkt);
    DPRINTF(Scheduler, "Send Switch request to switchCtrl\n");
    switchPkt = nullptr;
}

} // namespace gem5
