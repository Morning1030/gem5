/**
 * AccessBankArb: the one shared path from the seven PIC clients into the
 * cache-bank Mats (RTL AccessBank_Arb, bankAccessScheduler.scala).
 * Clients: 0 LoadPostProcess, 1 BankFetch, 2 ACC,
 * 3 AutoLoadVec, 4 P2S_L, 5 P2S_R, 6 P2S_R_T.
 *
 * Arbitration, as in the RTL (RRArbiter + state access/block):
 *
 *  - A client presents a request with sendTimingReq. Unless round-robin has
 *    reserved this cycle's grant for that client, the request is refused and
 *    only the client's valid bit is remembered; the packet stays with the
 *    client (RTL: valid held while ready is low).
 *  - Once per cycle, after every client has had its chance to request
 *    (tickEvent runs at Progress_Event_Pri, last in the tick), round-robin
 *    picks the next valid client after lastGranted, reserves the grant for
 *    it and sends it -- and only it -- a retry. Its resend from inside the
 *    retry callback is accepted (RTL fire) in the same tick, so it fires in
 *    the same cycle as in the RTL, and a retry is never refused.
 *  - A reserved client that has not resent by the next cycle's arbitration
 *    loses the reservation, and round-robin picks the next valid client.
 *  - The fired request goes to its Mat in that same cycle if its bank is
 *    ready (setBankReady). Otherwise, or if the Mat refuses it, the arbiter
 *    is in Block: nobody else fires until that request lands, and the cycle
 *    it lands grants nobody (RTL: state block -> access).
 *
 * Responses (gem5 only; the RTL has no write ACK, fire means done): a WRITE
 * is ACKed when its Mat accepts it, so an ACK means the data is in the array
 * (P2S counts ACKs to know when it is done). A READ is answered with the
 * Mat's data. Both are sent only after the client's sendTimingReq has
 * returned true.
 *
 * Request fields are {addr:17, optype:1, writeData:64} in RTL. Addr layout:
 * [mat_in_bank:4 | bank:2 | array_in_mat:2 | wordline:9]. Mat ports are
 * indexed (mat_in_bank - first_pic_mat) * num_banks + bank and receive
 * only the 11-bit within-Mat word index. Without Mat ports (stub mode),
 * writes are ACKed and reads return zero when they fire.
 */

#ifndef __MEM_CACHE_PIC_ACCESS_BANK_ARB_HH__
#define __MEM_CACHE_PIC_ACCESS_BANK_ARB_HH__

#include <cstdint>
#include <deque>
#include <functional>
#include <optional>
#include <vector>

#include "base/statistics.hh"
#include "mem/cache/pic/pic_dpm_types.hh"
#include "mem/packet.hh"
#include "mem/port.hh"
#include "params/AccessBankArb.hh"
#include "sim/clocked_object.hh"

namespace gem5
{

/** Request-side operation code for AccessBankArb (RTL: AccessArrayType). */
enum class AccessArrayType : uint8_t
{
    READ,
    WRITE
};

/**
 * gem5-side mirror of Chisel's ReqPackage bundle (bankAccessScheduler.scala
 * :24-28) -- the payload carried by io.accessArray : Decoupled(ReqPackage).
 */
struct ReqPackage
{
    /** 17-bit array address (bank/Mat/wordline location). */
    uint32_t addr = 0;
    /** READ/WRITE; P2S clients always use WRITE. */
    AccessArrayType optype = AccessArrayType::WRITE;
    /** 64-bit bit-plane payload for a WRITE. */
    uint64_t dataWrittenToBank = 0;
};

/** Fixed client IDs sharing the one AccessBankArb (SysConfig.scala:170-177). */
enum BankArbClient : unsigned
{
    kClientLoadPostProcess = 0, // load: DRAM data written into the cache banks
    kClientBankFetch       = 1, // store: cache-bank data read out to DRAM
    kClientAccumulator     = 2,
    kClientAutoLoadVec     = 3, // cal: L vectors read into a Mat's vector register
    kClientP2S_L           = 4,
    kClientP2S_R           = 5,
    kClientP2S_R_T         = 6,
};

/** Total clients sharing the single AccessBank_Arb in the paper design. */
static constexpr unsigned kNumBankArbClients = 7;

class AccessBankArb : public ClockedObject
{
  public:
    // Must come before anything else that names Params -- see the
    // identical note in dma_read_page_split.hh's DMA_read_page_split class.
    typedef AccessBankArbParams Params;

    explicit AccessBankArb(const Params &p);

    Port &getPort(const std::string &if_name,
                  PortID idx = InvalidPortID) override;

    /** Scala: AccessBank_Arb io.mem_ready(bankID). CacheController sets a
     *  bank not ready while the cache path uses it. Defaults to ready. */
    void setBankReady(unsigned bankId, bool ready);
    bool bankReady(unsigned bankId) const;

    /**
     * Install the array-address -> bank-index decode function. Defaults to
     * get_bankID() (SysConfig.scala:282-305) for the paper's default
     * config: addr[12:11]. Override if num_banks/matPerBank/core_addrLen
     * differ from that default.
     */
    void setArrayAddrToBank(std::function<unsigned(uint32_t)> fn);

  private:
    /**
     * One client's port (Scala: io.request(clientId), Decoupled(ReqPackage),
     * plus the read-data return). All seven clients use this class; the
     * payload format depends on the client (see toReqPackage()).
     */
    class ClientPort : public ResponsePort
    {
      private:
        AccessBankArb *owner;
        const unsigned clientId;
        /** Responses the client refused, oldest first. */
        std::deque<PacketPtr> respQueue;

      public:
        ClientPort(const std::string &name, unsigned clientId,
                   AccessBankArb *owner) :
            ResponsePort(name), owner(owner), clientId(clientId)
        { }

        /** Send an ACK or read response, in order behind refused ones. */
        void sendPacket(PacketPtr pkt);

        /** Not address-decoded -- a private point-to-point link. */
        AddrRangeList getAddrRanges() const override;

      protected:
        Tick recvAtomic(PacketPtr pkt) override
        { panic("recvAtomic unimpl."); }
        void recvFunctional(PacketPtr pkt) override { }
        bool recvTimingReq(PacketPtr pkt) override;
        void recvRespRetry() override;
    };

    /** Port to one Mat. */
    class MatSidePort : public RequestPort
    {
      private:
        int id;
        AccessBankArb *owner;

      public:
        MatSidePort(const std::string &name, int id, AccessBankArb *owner) :
            RequestPort(name), id(id), owner(owner)
        { }

      protected:
        bool recvTimingResp(PacketPtr pkt) override;
        void recvReqRetry() override;
        void recvRangeChange() override { }
    };

    /** Scala: AccessBank_Arb state -- access: RRArbiter out.ready is high;
     *  block: the fired request waits for its bank, nobody fires. */
    enum class ArbState
    {
        Access,
        Block
    };

    /** A fired request (Scala: req_reg + chosenID): the client's own packet,
     *  answered when the access lands, and the decoded RTL fields. */
    struct FiredReq
    {
        unsigned clientId = 0;
        PacketPtr pkt = nullptr;
        ReqPackage req;
    };

    /** gem5 only: decode a client packet into the RTL request fields. */
    ReqPackage toReqPackage(unsigned clientId, PacketPtr pkt) const;

    /** Scala: io.request(clientId).valid/ready. True only for the client
     *  round-robin reserved this cycle's grant for (RTL fire). */
    bool handleRequest(PacketPtr pkt, unsigned clientId);

    /** Run processTickEvent this cycle if it has not run yet, else next. */
    void scheduleTick();

    /** One arbiter clock edge: Block, or release / grant / issue. */
    void processTickEvent();

    /** Scala: RRArbiter -- pick the next valid client after lastGranted,
     *  reserve the grant for it and send it a retry. */
    void grantNext();

    /** Scala: state access, when(arbiter.io.out.fire) -- send the fired
     *  request to its Mat, or go to Block. */
    void issueFired();

    /** Scala: state access -> block (req_reg holds the request). */
    void enterBlock(const FiredReq &f, unsigned bankId);

    /** Scala: state block -- land the held request once its bank is ready
     *  and its Mat takes it; then back to access. */
    void tryFinishBlock();

    /** Send @p f to its Mat. False: the Mat refused, the packet is held in
     *  heldMatPkt until the Mat's retry. */
    bool sendToMat(const FiredReq &f, unsigned bankId);

    /** The access reached its Mat: ACK a write now; a read is answered
     *  when the Mat's data comes back (zeros in stub mode). */
    void landed(const FiredReq &f);

    /** Answer the client: ACK a write, or fill in a read's data. */
    void respond(unsigned clientId, PacketPtr pkt, const uint8_t *readData);

    /** Mat array index for @p addr, which targets bank @p bankId. */
    unsigned matIndex(uint32_t addr, unsigned bankId) const;

    /** Mat answered an access. */
    bool handleMatResponse(PacketPtr pkt);

    /** The Mat holding the refused access can take it now. */
    void matRetry(int idx);

    /** Indexed by BankArbClient. */
    std::vector<ClientPort> clientPorts;
    std::vector<MatSidePort> matPorts;

    /** Scala: io.request(i).valid -- client i was refused and has not been
     *  sent its retry yet. */
    std::vector<bool> reqValid;
    /** Scala: RRArbiter lastGrant, updated on fire. The RTL register has
     *  no reset value; 0 here, so clients 1..6 come before 0 at first. */
    unsigned lastGranted = 0;
    /** The client this cycle's grant is reserved for (its retry was sent),
     *  and the tick it was reserved in. */
    std::optional<unsigned> reservedClient;
    Tick reservedAt = 0;
    /** Clients already warned about a released grant (bit per client). */
    unsigned warnedRelease = 0;
    /** Accepted by handleRequest, not yet issued by the tick. */
    std::optional<FiredReq> fired;

    ArbState state = ArbState::Access;
    /** Scala: req_reg while in Block, and its bank. */
    FiredReq blocked;
    unsigned blockedBankId = 0;

    /** The Block request's Mat packet after its Mat refused it. */
    PacketPtr heldMatPkt = nullptr;
    unsigned heldMatIdx = 0;
    bool heldRetryReady = false;

    std::vector<bool> bankReadyVec;
    std::function<unsigned(uint32_t)> arrayAddrToBankFn;

    RequestorID requestorId;
    const unsigned matsPerBank;
    const unsigned firstPicMat;
    const unsigned bankBits;

    EventFunctionWrapper tickEvent;
    std::optional<Tick> lastTick;
    /** True while processTickEvent runs (clients may call back in). */
    bool inTick = false;

    struct ArbStats : public statistics::Group
    {
        ArbStats(AccessBankArb *arb);

        statistics::Vector grants;
        statistics::Vector refusals;
        statistics::Scalar releasedReservations;
        statistics::Scalar blocks;
    } stats;
};

} // namespace gem5

#endif // __MEM_CACHE_PIC_ACCESS_BANK_ARB_HH__
