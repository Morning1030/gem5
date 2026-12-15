#include "learning_gem5/PIC/P2S/p2s.hh"
#include "learning_gem5/PIC/Control/scheduler.hh"
#include "sim/sim_exit.hh"
#include "sim/system.hh"

#include <cstring>

#include "debug/P2S_R_T.hh"

#define WORDLINENUMS 512
namespace gem5
{
P2S_R_T::P2S_R_T(const P2S_R_TParams &params) :
    ClockedObject(params),
    instPort(params.name + ".inst_port", this),
    DMAPort(params.name + ".dma_port", this, PICPortID::DMA),
    cacheBankPort(params.name + ".cb_port", this, PICPortID::CB),
    requestorId(params.system->getRequestorId(this, "P2S_R_T")),
    pendingReqPkt(nullptr),
    p2sDone(true),
    exitOnDone(params.exit_on_done),
    exitDelay(params.exit_delay),
    relative_offset_buf(7),
    arrayID_offset(8),
    bufArray(64),
    dmaReadEvent([this]{this->processDMAReadEvent();}, "dmaReadEvent"),
    bitSliceEvent([this]{this->processBitSliceEvent();}, "bitSliceEvent"),
    writeEvent([this]{this->processWriteEvent();}, "writeBankEvent")
{}
Port &
P2S_R_T::getPort(const std::string &if_name, PortID idx)
{
    if (if_name == "inst_port")
        return instPort;

    if (if_name == "dma_port")
        return DMAPort;

    if (if_name == "cb_port")
        return cacheBankPort;

    return ClockedObject::getPort(if_name, idx);
}
P2S_R_T::CPUSidePort::CPUSidePort(
    const std::string &name,
    P2S_R_T *owner) :
    ResponsePort(name),
    owner(owner),
    blockedPacket(nullptr)
{}
bool
P2S_R_T::CPUSidePort::recvTimingReq(PacketPtr pkt) {
    // Just forward to the memobj.
    return owner->handleRequest(pkt);
}
void
P2S_R_T::CPUSidePort::sendPacket(PacketPtr pkt)
{
    // send p2s done to scheduler
    panic_if(blockedPacket != nullptr, "Should never try to send if blocked!");

    if (sendTimingResp(pkt)) {
        owner->pendingReqPkt = nullptr;
        blockedPacket = nullptr;
        DPRINTF(P2S_R_T, "P2S COMPLETE: send back to scheduler\n");
        if (owner->exitOnDone) {
            exitSimLoop(owner->name() + " done", 0,
                        curTick() + owner->cyclesToTicks(owner->exitDelay));
        }
    }
    else blockedPacket = pkt;
}
void
P2S_R_T::CPUSidePort::recvRespRetry() {
    // retry to send resp to scheduler
    assert(blockedPacket != nullptr);

    PacketPtr pkt = blockedPacket;
    blockedPacket = nullptr;

    sendPacket(pkt);
}
P2S_R_T::MemSidePort::MemSidePort(
    const std::string &name,
    P2S_R_T *owner,
    PICPortID picPortID) :
    RequestPort(name),
    owner(owner),
    picPortID(picPortID),
    blockedPacket(nullptr)
{}
bool
P2S_R_T::MemSidePort::recvTimingResp(PacketPtr pkt) {
    return owner->handleResponse(this->picPortID, pkt);
}
void
P2S_R_T::MemSidePort::sendPacket(PacketPtr pkt)
{
    panic_if(blockedPacket != nullptr, "Should never try to send if blocked!");
    if (sendTimingReq(pkt)) {
        if (pkt->isRead()) {
            // DPRINTF(P2S_R_T, "Successfully send request to DMA\n");
        }
        else if(pkt->isWrite()) {
            // DPRINTF(P2S_R_T, "Successfully send request to cache bank\n");
        }
    }
    else {
        blockedPacket = pkt;
    }
}
void
P2S_R_T::MemSidePort::recvReqRetry()
{
    if (this->picPortID == PICPortID::DMA) {
        panic_if(blockedPacket == nullptr, "There's no blockedPacket to send");

        PacketPtr pkt = blockedPacket;
        blockedPacket = nullptr;
        sendPacket(pkt);
        // might fail again, wait for another req retry
    }
    // gem5 only: AccessBankArb's retry is this engine's round-robin grant
    // (Scala: RRArbiter in(P2S_R_T).ready). Resend the queue head right
    // now, so it fires in this cycle as in the RTL; waiting a cycle would
    // leave the reserved grant unused.
    else if (this->picPortID == PICPortID::CB){
        owner->cbWaitingRetry = false;
        owner->processWriteEvent();
    }
    else {
        DPRINTF(P2S_R_T, "Unknown port id!\n");
    }
}
bool
P2S_R_T::handleRequest(PacketPtr pkt) {

    if (pendingReqPkt != nullptr || p2sDone == false) return false;
    
    pendingReqPkt = pkt;
    p2sDone = false;

    const P2S_R_Payload *p2s_R_Payload = pkt->getConstPtr<P2S_R_Payload>();
    // fill the packet field into data members of p2s
    dramAddr = p2s_R_Payload->dramAddr;
    base_arrayID_to_store = p2s_R_Payload->base_arrayID_to_store; // Which subarray to put the first selected bit map
    next_row_offset_bytes = p2s_R_Payload->next_row_offset_bytes;                                 // 15bits
    nRows = p2s_R_Payload->nRows;                                                 // Read how many rows
    nCols = p2s_R_Payload->nCols;                                                 // Number of columns to read, max 1024
    precision = p2s_R_Payload->precision;
    bufNum = p2s_R_Payload->bufNum;
    
    // array offset
    get_array_relative_offset(relative_offset_buf, bufNum);
    for (int i = 0; i < 7; i++) {
        inform("relative_offset_buf[%d]=%u", i, relative_offset_buf[i]);
    }
    arrayID_offset[0] = 0;
    for (int i = 1; i < 8; i++) {
        arrayID_offset[i] = arrayID_offset[i - 1] + relative_offset_buf[i - 1];
        inform("arrayID_offset[%d] = %u", i, arrayID_offset[i]);
    }
    // initialize data memebers
    bit_ptr = 0;
    row_store_ptr = 0;
    schedule(dmaReadEvent, clockEdge(Cycles(1)));

    return true;
}
bool
P2S_R_T::handleResponse(PICPortID picPortID, PacketPtr pkt) {
    if (picPortID == PICPortID::DMA) {
        const uint8_t *dmaData = pkt->getConstPtr<uint8_t>();
        const size_t pktSize = pkt->getSize();

        if (pktSize <= bufArray.size()) {
            DPRINTF(P2S_R_T, "Got DMA response packet size = %u\n", pktSize);
            std::memcpy(bufArray.data(), dmaData, pktSize);
        } else {
            panic("P2S_R_T: bufArray buffer overflow!\n");
        }
        delete pkt;

        bit_ptr = 0;
        schedule(bitSliceEvent, clockEdge(Cycles(1)));
        return true;
    }
    else if (picPortID == PICPortID::CB) {
        delete pkt;
        panic_if(writesInFlight == 0, "%s: cache-bank ACK with no write "
                 "outstanding", name());
        --writesInFlight;
        // done only after every write is acked: AccessBankArb queues
        // writes, so an ACK can belong to an earlier write
        if (p2sDone && bitSliceQueue.empty() && writesInFlight == 0) {
            pendingReqPkt->makeResponse();
            instPort.sendPacket(pendingReqPkt);
        }
        return true;
    }
    else {
        DPRINTF(P2S_R_T, "Cannot recognize port\n");
        return false;
    }
}

// Scala: P2S_R_T_ctl, state req_dma -- one Load_req per row
// (byte_per_row = nCols, row = 1, offset DontCare); after it is sent,
// dramAddr += next_row_offset_bytes. Load_ctl only reads the packet's
// address and size, so nothing else rides on the packet.
void
P2S_R_T::processDMAReadEvent() {
    // read one row in R Tile
    if (DMAPort.blockedPacket != nullptr) {
        DPRINTF(P2S_R_T, "There is still DMA blocked Packet, DMA read is stalled\n");
        return;
    }
    RequestPtr request = std::make_shared<Request>(
        dramAddr,                   
        nCols,                      // bufArray is 64 bytes
        0,                          // flags
        requestorId
    );

    PacketPtr pkt = new Packet(request, MemCmd::ReadReq);
    pkt->allocate();
    // DMARTPayload* dmaRTPayload = new DMARTPayload{nCols, dramAddr};
    // pkt->dataDynamic(reinterpret_cast<uint8_t*>(dmaRTPayload));
    // DMARTPayload dmaRTPayload{nCols, dramAddr};
    // pkt->setData(reinterpret_cast<uint8_t*>(&dmaRTPayload));
    DMAPort.sendPacket(pkt);
    DPRINTF(P2S_R_T, "Send DMA read request to %llx\n", dramAddr);
    dramAddr += next_row_offset_bytes;
}
void
P2S_R_T::processBitSliceEvent() {

    // extract bits from raw data
    uint64_t bitSlice = extractBits(bufArray, bit_ptr);

    // determine the address
    uint64_t curArrayID = base_arrayID_to_store + arrayID_offset[bit_ptr];
    // inform("curArrayID = %llu", curArrayID);
    uint64_t arrayAddrEnq = curArrayID * WORDLINENUMS + row_store_ptr;
 
    RequestPtr request = std::make_shared<Request>(
        arrayAddrEnq,
        sizeof(P2SWritePayload),     // store address + bitSlice
        0,                           // TBD
        requestorId
    );
    
    PacketPtr bitSlicePkt = new Packet(request, MemCmd::WriteReq);
    bitSlicePkt->allocate();
    // P2SWritePayload *p2sWritePayload = new P2SWritePayload{arrayAddrEnq, bitSlice};
    // bitSlicePkt.dataDynamic(reinterpret_cast<uint8_t*>(p2sWritePayload));
    P2SWritePayload p2sWritePayload{arrayAddrEnq, bitSlice};
    bitSlicePkt->setData(reinterpret_cast<uint8_t*>(&p2sWritePayload));

    // enqueue into write queue
    bitSliceQueue.push_back(bitSlicePkt);
    DPRINTF(P2S_R_T, "Send Request writing bit %d to %llx\n", bit_ptr, arrayAddrEnq);
    // write to cache bank
    if (!writeEvent.scheduled()) {
        schedule(writeEvent, clockEdge(Cycles(1)));
    }

    bit_ptr++;
    if (bit_ptr <= precision) {
        schedule(bitSliceEvent, clockEdge(Cycles(1)));
    }
    else {
        bit_ptr = 0;
        row_store_ptr++;
        if (row_store_ptr < nRows) {
            schedule(dmaReadEvent, clockEdge(Cycles(1)));
        }
        else {
            // send p2s_done to scheduler
            p2sDone = true;
        }
    }

}
// Scala: P2S_R_T_ctl, io.accessArray.valid := (SPLIT_STATE===write_bank);
// the next bit-plane is taken on io.accessArray.fire (L150, L184).
// Present the write-queue head to AccessBankArb. Refused = valid held:
// wait for the arbiter's retry (cbWaitingRetry) instead of resending.
void
P2S_R_T::processWriteEvent() {
    if (cbWaitingRetry || bitSliceQueue.empty())
        return;

    PacketPtr pkt = bitSliceQueue.front();
    if (cacheBankPort.sendTimingReq(pkt)) {
        bitSliceQueue.pop_front();
        ++writesInFlight;
        // Called from the retry callback, the next cycle's event may
        // already be scheduled by processBitSliceEvent().
        if (!writeEvent.scheduled())
            schedule(writeEvent, clockEdge(Cycles(1)));
    } else {
        cbWaitingRetry = true;
        DPRINTF(P2S_R_T, "Cache bank arbiter refused, waiting for retry.\n");
    }
}

uint64_t
P2S_R_T::extractBits(const std::vector<uint8_t> &buf, uint8_t bit) {
    uint64_t extractedBit = 0;
    uint64_t bitSlice = 0;

    for (int i = 0; i < 64; i++) {
        // extract the bit for element i
        extractedBit = (buf[i] >> bit) & 0x1;

        // shift it to bit and OR to bitSlice
        bitSlice |= (extractedBit << i);
    }
    // element 63, 62, 61, 60 .... 0
    return bitSlice;
}
}
