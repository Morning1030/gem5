# se_cpu_pic.py -- one RISC-V O3 CPU in SE mode on a system whose L2 is the
# PIC cache, with every PIC module connected but idle.
#
#   Task 1  the CPU runs a user binary (Process + SEWorkload)
#   Task 2  L2 = PICCache's CacheController; Scheduler under membus; all
#           other PIC modules wired as in the e2e configs
#   Task 3  DRAM moved out of the PIC MMIO window
#
# PIC only works when a program writes commands to the Scheduler. The
# pure-CPU testprog.elf sends none, so the PIC hardware is present but
# idle and must not change the CPU's results or cycle counts.
#
# Usage (from the gem5 root, no PYTHONPATH needed):
#   build/RISCV/gem5.opt -d m5out/step_c \
#       configs/learning_gem5/PIC/se_cpu_pic.py <binary> [--stage c]
#       [--max-ticks N]
#
#   --stage a       plain Cache as L2, DRAM at 0        (checklist: step a)
#   --stage b       PIC cache as L2, DRAM at 0          (checklist: step b)
#   --stage b_dram  b with DRAM moved to DRAM_BASE      (checklist: task 3)
#   --stage c       b_dram + Scheduler + all PIC modules (default, step c)
#   --max-ticks N   stop after N ticks (1 cycle = 1000 ticks at 1 GHz).
#                   The full testprog.elf takes days on O3; 20000000000
#                   (20 ms) takes about 100 s and already prints per-stage
#                   cycle counts to compare.
#
# What to expect (checked with tests/test-progs/hello and with the first
# 20 ms of testprog.elf):
#   a == test_riscv.py exactly (same simTicks and printed cycles)
#   b != a: PICCache hard-codes the CacheController's latencies, MSHRs,
#           replacement policy and has no prefetcher (pic_cache.py TODO)
#   b_dram == b, c == b exactly: moving DRAM and adding idle PIC modules
#           must not change anything
#
# Three things differ from the original task write-up:
#   1. Root is created right after System(). PICCache builds
#      Mat(system=system); if system has no parent yet, gem5 adopts it as
#      the Mat's child, which makes a cycle (RecursionError).
#   2. The Scheduler sits behind a Bridge. Scheduler::instPort never calls
#      sendRangeChange(), so membus never learns its range and asserts
#      (xbar.cc gotAllAddrRanges). The Bridge reports the window instead.
#   3. The L1/L2 parameters are the ones test_riscv.py gets from the gem5
#      standard library, not only the sizes it shows.
#
# Steps 1-3 only: no program drives PIC yet. Step 4 (the CPU sending PIC
# commands) still needs the window mapped into the process, a way to read
# SET_PARAM's answer, and DMA address translation for the process.

import argparse
import os
import sys

import m5
from m5.objects import *

sys.path.insert(
    0,
    os.path.join(os.path.dirname(os.path.abspath(__file__)),
                 '..', '..', '..', 'src', 'learning_gem5', 'PIC'),
)
from pic_cache import PICCache

parser = argparse.ArgumentParser(
    description="RISC-V O3 CPU (SE mode) on a PIC-cache system")
parser.add_argument("binary", help="RISC-V Linux ELF to run")
parser.add_argument("--stage", choices=["a", "b", "b_dram", "c"],
                    default="c", help="how much of the system to build")
parser.add_argument("--max-ticks", type=int, default=0,
                    help="stop after this many ticks (0 = run to the end)")
args = parser.parse_args()

NUM_BANKS = 4

# Must match pic::MmioBase / MmioWindowSize in
# src/learning_gem5/PIC/pic_protocol.hh. C++ constants, not Python params.
PIC_MMIO_BASE = 0x10028000
PIC_MMIO_SIZE = 0x100

# Task 3: test_riscv.py's DRAM is [0, 2 GiB), which covers the PIC window,
# so membus would have two ports for one range (fatal). Start DRAM at the
# usual RISC-V DRAM base instead; the DMA e2e tests use it too. SE mode
# builds its physical page pool from the DRAM range, so a non-zero base is
# fine.
DRAM_BASE = 0x80000000 if args.stage in ("b_dram", "c") else 0
DRAM_SIZE = "2GiB"     # test_riscv.py: SingleChannelDDR3_1600(size="2048MB")

use_pic_cache = args.stage != "a"
use_pic_modules = args.stage == "c"

# ---------------------------------------------------------------------------
# System. Root first, see note 1 above.
# ---------------------------------------------------------------------------
system = System()
root = Root(full_system=False, system=system)
system.clk_domain = SrcClockDomain(clock="1GHz",
                                   voltage_domain=VoltageDomain())
system.mem_mode = "timing"
system.mem_ranges = [AddrRange(start=DRAM_BASE, size=DRAM_SIZE)]

# ---------------------------------------------------------------------------
# Task 1: CPU + private L1s, the same as test_riscv.py's
# PrivateL1SharedL2CacheHierarchy (src/python/gem5/components/
# cachehierarchies/classic/private_l1_shared_l2_cache_hierarchy.py and
# caches/l1dcache.py, l1icache.py)
# ---------------------------------------------------------------------------
system.cpu = RiscvO3CPU()        # riscv_type defaults to RV64

L1_PARAMS = dict(assoc=8, tag_latency=1, data_latency=1, response_latency=1,
                 mshrs=16, tgts_per_mshr=20, writeback_clean=False)
system.cpu.icache = Cache(size="16KiB", prefetcher=StridePrefetcher(),
                          **L1_PARAMS)
system.cpu.dcache = Cache(size="64KiB", prefetcher=StridePrefetcher(),
                          **L1_PARAMS)
system.cpu.icache_port = system.cpu.icache.cpu_side
system.cpu.dcache_port = system.cpu.dcache.cpu_side
system.cpu.createInterruptController()

system.l2bus = L2XBar()
system.cpu.icache.mem_side = system.l2bus.cpu_side_ports
system.cpu.dcache.mem_side = system.l2bus.cpu_side_ports
# The stdlib hierarchy connects the page-table walkers to the L2 bus too
system.cpu.mmu.connectWalkerPorts(system.l2bus.cpu_side_ports,
                                  system.l2bus.cpu_side_ports)

# membus as in the stdlib: 64-byte wide, bad addresses go to BadAddr
system.membus = SystemXBar(width=64)
system.membus.badaddr_responder = BadAddr()
system.membus.default = system.membus.badaddr_responder.pio

# ---------------------------------------------------------------------------
# L2
# ---------------------------------------------------------------------------
if not use_pic_cache:
    # Step a: a plain Cache, the stdlib's L2Cache (caches/l2cache.py)
    system.l2cache = Cache(size="1024KiB", assoc=16, tag_latency=10,
                           data_latency=10, response_latency=1, mshrs=20,
                           tgts_per_mshr=12, writeback_clean=False,
                           clusivity="mostly_incl",
                           prefetcher=StridePrefetcher())
    system.l2bus.mem_side_ports = system.l2cache.cpu_side
    system.l2cache.mem_side = system.membus.cpu_side_ports
else:
    # Step b: the PIC cache (RTL InclusiveCache + BankedStore/Mats).
    # pic_way_mask=0: all 16 ways are cache. A SwitchController also
    # requires this; PIC ways only come from a SWITCH ALLOC.
    pic_cache = PICCache(system=system, pic_way_mask=0, with_ctrl=True)
    system.l2bus.mem_side_ports = system.pic_ctrl.cpu_side
    system.pic_ctrl.mem_side = system.membus.cpu_side_ports

# ---------------------------------------------------------------------------
# Task 2, step c: Scheduler and the PIC main module
# (RTL PolymorPIC_main_in_cache). Wiring follows acc_store_e2e.py (load,
# store, CAL, ACC, AutoLoadL), p2s_e2e.py (P2S) and switch_e2e.py
# (SwitchController); the PicMmioTransport / PyTrafficGen / ArbTestClient
# stand-ins are replaced by the CPU (via membus) and the real modules.
# ---------------------------------------------------------------------------
if use_pic_modules:
    # -- Scheduler: CPU commands arrive through membus (note 2 above) ----
    system.scheduler = Scheduler(system=system)
    system.pic_bridge = Bridge(
        ranges=[AddrRange(PIC_MMIO_BASE, size=PIC_MMIO_SIZE)],
        req_size=16, resp_size=16, delay="0ns")
    system.pic_bridge.cpu_side_port = system.membus.mem_side_ports
    system.pic_bridge.mem_side_port = system.scheduler.inst_port

    system.cmd_state_helper = CmdStateHelper(system=system)
    system.scheduler.csh_port = system.cmd_state_helper.inst_port
    # scheduler.cc_port stays unconnected: nothing implements its peer yet

    # -- SWITCH: cache <-> PIC way switching (switch_e2e.py) -------------
    system.switch_ctrl = SwitchController(system=system,
                                          cache=pic_cache.ctrl)
    system.scheduler.sc_port = system.switch_ctrl.inst_port
    # cache_side[0] = dir query, cache_side[1] = flush; both must be
    # connected (SwitchController::init)
    system.switch_ctrl.cache_side = system.pic_ctrl.pic_ctrl_port
    system.switch_ctrl.cache_side = system.pic_ctrl.pic_flush_port

    # -- Bank arbiter, Mats, AutoLoadL, CAL set-up router ----------------
    system.bank_arb = AccessBankArb(num_banks=NUM_BANKS)
    # the cache path tells the arbiter which banks it is using
    system.pic_ctrl.bank_arb = system.bank_arb
    system.autoloadl = AutoLoadL(system=system)
    # .mats order = (way - 1) * NUM_BANKS + bank, what both vector ports
    # expect. The 4 normal-cache Mats (way 0) are never on the arbiter.
    for mat in pic_cache.mats:
        system.bank_arb.mat_side = mat.array_side
        system.autoloadl.inst_port = mat.load_l_port
    system.autoloadl.cb_port = system.bank_arb.autoload_side

    system.setup_router = MatSetUpRouter(mats=pic_cache.mats,
                                         num_banks=NUM_BANKS)
    system.scheduler.cb_port = system.setup_router.cmd_side

    # -- LOAD: DRAM -> banks (also the DMA path of the three P2S) --------
    system.tlb_sched = TLBReqScheduler()
    system.load_ctl = Load_ctl(system=system)
    system.read_dma = DMA_read_page_split(chunk_bytes=64, block_bytes=64,
                                          max_outstanding=4)
    system.read_post = ReadPostProcess()
    system.scheduler.ld_port = system.load_ctl.cmd_side
    system.load_ctl.dma_side = system.read_dma.req_side
    system.load_ctl.post_side = system.read_post.req_side
    system.load_ctl.buf_side = system.read_post.buf_side
    system.read_dma.data_side = system.read_post.data_side
    system.read_dma.tlb_side = system.tlb_sched.cpu_side      # [0] = read
    system.read_dma.mem_side = system.membus.cpu_side_ports
    system.read_post.bank_side = system.bank_arb.load_post_side

    # -- STORE: banks -> DRAM ---------------------------------------------
    system.store_ctl = StoreCtrl(system=system)
    system.bank_fetch = BankFetch(system=system)
    system.write_dma = DMAWritePageSplit(system=system)
    system.scheduler.st_port = system.store_ctl.inst_port
    system.store_ctl.bank_fetch_port = system.bank_fetch.inst_port
    system.bank_fetch.dma_port = system.write_dma.req_side
    system.bank_fetch.cb_port = system.bank_arb.bank_fetch_side
    system.write_dma.tlb_side = system.tlb_sched.cpu_side     # [1] = write
    system.write_dma.mem_side = system.membus.cpu_side_ports

    # -- P2S_L / P2S_R / P2S_R_T ------------------------------------------
    # p2s_side must get exactly these 3, in this order (AccessBankArb)
    system.p2s_l = P2S_L(system=system)
    system.p2s_r = P2S_R(system=system)
    system.p2s_r_t = P2S_R_T(system=system)
    system.scheduler.p2sl_port = system.p2s_l.inst_port
    system.scheduler.p2sr_port = system.p2s_r.inst_port
    system.scheduler.p2srt_port = system.p2s_r_t.inst_port
    for p2s in (system.p2s_l, system.p2s_r, system.p2s_r_t):
        p2s.dma_port = system.load_ctl.p2s_side
        p2s.cb_port = system.bank_arb.p2s_side

    # -- ACC ----------------------------------------------------------------
    system.acc = Accumulator(system=system, wordline_nums=512,
                             arrays_per_mat=4)
    system.scheduler.acc_port = system.acc.inst_port
    system.acc.bank_port = system.bank_arb.acc_side

# ---------------------------------------------------------------------------
# DRAM (test_riscv.py: single-channel DDR3-1600)
# ---------------------------------------------------------------------------
system.mem_ctrl = MemCtrl()
system.mem_ctrl.dram = DDR3_1600_8x8(range=system.mem_ranges[0])
system.mem_ctrl.port = system.membus.mem_side_ports
system.system_port = system.membus.cpu_side_ports

# ---------------------------------------------------------------------------
# Task 1: SE workload
# ---------------------------------------------------------------------------
system.workload = SEWorkload.init_compatible(args.binary)
process = Process(cmd=[args.binary])
system.cpu.workload = process
system.cpu.createThreads()


def unconnected_ports(top):
    """gem5 only (config check, no RTL counterpart): every port of a PIC
    object or the L2 that nothing is connected to, for the step-c check."""
    pic_types = ("Scheduler", "CmdStateHelper", "SwitchController",
                 "AccessBankArb", "AutoLoadL", "MatSetUpRouter", "Mat",
                 "TLBReqScheduler", "Load_ctl", "DMA_read_page_split",
                 "ReadPostProcess", "StoreCtrl", "BankFetch",
                 "DMAWritePageSplit", "P2S_L", "P2S_R", "P2S_R_T",
                 "Accumulator", "CacheController")
    missing = []
    for obj in top.descendants():
        if getattr(obj, "type", None) not in pic_types:
            continue
        for name in sorted(obj._ports.keys()):
            ref = obj._port_refs.get(name)
            if ref is None:
                connected = False
            elif hasattr(ref, "elements"):          # vector port
                connected = len(ref.elements) > 0
            else:
                connected = ref.peer is not None
            if not connected:
                missing.append(f"{obj.path()}.{name}")
    return missing


print(f"stage {args.stage}: DRAM [{DRAM_BASE:#x}, +{DRAM_SIZE}), "
      f"L2 = {'PIC CacheController' if use_pic_cache else 'Cache'}, "
      f"PIC modules {'connected' if use_pic_modules else 'not built'}")
if use_pic_cache:
    # Expected: scheduler.cc_port, and load_l_port/array_side of the four
    # way-0 normal Mats (storage only, never on the arbiter or AutoLoadL)
    for p in unconnected_ports(system):
        print(f"  unconnected: {p}")

m5.instantiate()

# A Mat that finishes a CAL calls exitSimLoop("Mat finished"); that must
# not end the CPU's run.
while True:
    if args.max_ticks:
        exit_event = m5.simulate(args.max_ticks - m5.curTick())
    else:
        exit_event = m5.simulate()
    cause = exit_event.getCause()
    if cause != "Mat finished":
        break

print(f"Exiting @ tick {m5.curTick()} because {cause} "
      f"(exit code {exit_event.getCode()})")
