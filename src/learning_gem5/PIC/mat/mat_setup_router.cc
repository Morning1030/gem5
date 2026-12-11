#include "learning_gem5/PIC/mat/mat_setup_router.hh"

#include "base/intmath.hh"
#include "base/logging.hh"
#include "base/trace.hh"
#include "debug/MatBank.hh"
#include "learning_gem5/PIC/Control/scheduler.hh"

namespace gem5
{

// Scala: BanksShell.scala L84-89 / Bank.scala L63-65 -- the matID each Mat
// answers to on set_up_addr. gem5 only: built once here instead of the
// RTL's per-bank / per-Mat comparators. Each Mat also reports its finish
// here (RTL: CMD_resolver_new EXE Finish tracker polls every Mat's busy).
MatSetUpRouter::MatSetUpRouter(const MatSetUpRouterParams &params) :
    ClockedObject(params),
    cmdPort(params.name + ".cmd_side", this),
    numBanks(params.num_banks),
    respEvent([this] { sendResp(); }, name() + ".respEvent")
{
    fatal_if(numBanks == 0 || !isPowerOf2(numBanks),
             "%s: num_banks must be a power of 2, got %u", name(), numBanks);
    for (Mat *mat : params.mats) {
        const unsigned id = mat->wayIndex() * numBanks + mat->bank();
        fatal_if(!matById.emplace(id, mat).second,
                 "%s: two Mats have matID %u (bank %u way %u)", name(), id,
                 mat->bank(), mat->wayIndex());
        mat->setDoneListener([this, id] { matDone(id); });
    }
}

Port &
MatSetUpRouter::getPort(const std::string &if_name, PortID idx)
{
    if (if_name == "cmd_side")
        return cmdPort;
    return ClockedObject::getPort(if_name, idx);
}

// Scala: BanksShell.scala L84-99 + Bank.scala L63-76 -- decode set_up_addr
// into (bank, Mat), hand that Mat the set-up and pulse its exec. The
// CalPayload -> SetUpIO field mapping is CMD_resolver_new.enq_EXE's.
// The EXE is kept until that Mat finishes (matDone answers it).
bool
MatSetUpRouter::handleCmd(PacketPtr pkt)
{
    panic_if(!pkt->isWrite() || pkt->getSize() != sizeof(CalPayload),
             "%s: expected a %zu-byte CalPayload write, got %s", name(),
             sizeof(CalPayload), pkt->print());

    const CalPayload *exe = pkt->getConstPtr<CalPayload>();

    // SysConfig.get_bankID / get_in_bank_matID: matID = {way, bank}.
    const unsigned matId = static_cast<unsigned>(exe->set_up_addr);
    auto it = matById.find(matId);
    fatal_if(it == matById.end(), "%s: EXE to matID %u (bank %u way %u), "
             "no such Mat", name(), matId, matId % numBanks,
             matId / numBanks);
    // The Scheduler holds a Mat's next EXE until this one's response
    // (calMatBusy), so a second one here is a Scheduler bug.
    panic_if(inFlight.count(matId), "%s: EXE to matID %u (bank %u way %u) "
             "while its last EXE is still running", name(), matId,
             matId % numBanks, matId / numBanks);

    mat_fsm::SetUpIO setUp;
    setUp.exec = true;
    setUp.nBuf = exe->nBuf;
    setUp.nCal = exe->nCal;
    // PolymorPIC_Config.scala L32-33: ACC_32BIT = true, ACC_16BIT = false.
    setUp.accWidth = exe->accWidth ? mat_fsm::AccWidth32Bit
                                   : mat_fsm::AccWidth16Bit;
    setUp.R_base_bit = exe->_R_base_bit;
    // Controller.scala L31: SetUpIO._R_block_row is log2(512) = 9 bits, so
    // the RTL keeps only the low 9 bits of R_Valid_nRols.
    setUp.R_block_row = exe->_R_block_row &
                        (mat_fsm::CArrayWordlineNums - 1);
    setUp.L_block_row = exe->_L_block_row;
    setUp.L_precision = exe->L_precision;
    setUp.L_vec_fetch_addr = exe->_L_vec_fetch_addr;
    setUp.signed_L = exe->signed_L;
    setUp.signed_R_last_exist = exe->signed_R_last_exist;

    DPRINTF(MatBank, "%s: EXE -> matID %u (bank %u way %u)\n", name(),
            matId, it->second->bank(), it->second->wayIndex());
    it->second->startCal(setUp);

    inFlight.emplace(matId, pkt);
    return true;
}

// Scala: CMD_resolver_new EXE Finish tracker (L720-791), state
// set_finish_exe -- the Mat's busy fell, so its EXE is finished. gem5:
// answer the EXE with the same packet, so the Scheduler gets back its
// TaskSenderState (cmdID, matID).
void
MatSetUpRouter::matDone(unsigned matId)
{
    auto it = inFlight.find(matId);
    panic_if(it == inFlight.end(), "%s: matID %u finished, but no EXE from "
             "this router was running on it", name(), matId);
    PacketPtr pkt = it->second;
    inFlight.erase(it);

    DPRINTF(MatBank, "%s: matID %u finished, answering its EXE\n", name(),
            matId);
    pkt->makeResponse();
    respQueue.push_back(pkt);
    if (!respBlocked && !respEvent.scheduled())
        schedule(respEvent, nextCycle());
}

// gem5 only: send the oldest finished EXE's response to the Scheduler, one
// per cycle, or hold it until the Scheduler retries.
void
MatSetUpRouter::sendResp()
{
    if (!cmdPort.sendTimingResp(respQueue.front())) {
        respBlocked = true;
        return;
    }
    respQueue.pop_front();
    if (!respQueue.empty())
        schedule(respEvent, nextCycle());
}

// gem5 only: the Scheduler can take the held response now.
void
MatSetUpRouter::handleRespRetry()
{
    panic_if(!respBlocked, "%s: unexpected response retry", name());
    respBlocked = false;
    sendResp();
}

} // namespace gem5
