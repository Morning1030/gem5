import os
import sys

from pic_cache import PICCache

import m5
from m5.objects import *

NUM_BANKS = 4
FIRST_PIC_MAT = 1
READ_START = 300000  # cycles; readers start after every LOAD is done


def array_addr(mat, bank, array, row):
    # [ matID_in_bank(4) | bankID(2) | arrayID_in_mat(2) | wordline(9) ]
    return (mat << 13) | (bank << 11) | (array << 9) | row


def split_addr(a):
    return (a >> 13) & 0xF, (a >> 11) & 0x3, (a >> 9) & 0x3, a & 0x1FF


def dram_byte(a):
    """DRAM test pattern: one byte per address, every byte different from
    its neighbours, so a shifted or dropped byte shows up."""
    return ((a * 0x9E) ^ (a >> 7) ^ 0x5A) & 0xFF


# (name, src vaddr, dst array address, row, bytePerRow, offset)
# CASES = [
#     ("Inside one page (one_shot)",
#       array_addr(1, 0, 0, 0), 0x80005000, 16, 64, 64),
#     ("end at one page(one shot)",
#      array_addr(2, 1, 1, 10), 0x80001F00, 16, 16, 16),
#     ("one shot but cross DRAM page",
#       array_addr(2, 1, 1, 10), 0x80001F00, 64, 16, 16)
#     ("one row cross page",
#       array_addr(3, 0, 3, 508), 0x80001FFC, 4, 16, 64),
#     ("rows on different page",
#      array_addr(2, 1, 1, 50), 0x80001F00, 64, 8, 64),
#     ("one row cross page and array",
#      array_addr(2, 1, 1, 511), 0x80001F00, 64, 16, 64)
# ]
# CASES = [
#     ("one shot but cross DRAM page",
#        array_addr(2, 1, 1, 10), 0x80001F00, 64, 16, 16)
# ]


# def expected_words(src, dst, row, bpr, off):
#     """What ReadPostProcess should write: the rows' bytes back to back
#     (the Aligner only flushes at the end of the whole LOAD), packed into
#     little-endian 64-bit words at dst, dst + 1, ...; a short last word is
#     zero-padded."""
#     data = bytearray()
#     for r in range(row):
#         base = src + r * off
#         data += bytes(dram_byte(base + i) for i in range(bpr))
#     data += bytes(-len(data) % 8)
#     return [(dst + k, int.from_bytes(data[8 * k:8 * k + 8], 'little'))
#             for k in range(len(data) // 8)]


# expected = []   # (case index, array address, value)
# for ci, (_, src, dst, row, bpr, off) in enumerate(CASES):
#     expected += [(ci, a, v) for a, v in expected_words(src, dst, row, bpr,
#                                                        off)]
# written = {a: v for _, a, v in expected}
# assert len(written) == len(expected), "two cases write the same word"

# # Neighbours of each case's range that nothing writes must stay 0.
# guards = []
# for ci, (_, src, dst, row, bpr, off) in enumerate(CASES):
#     n = sum(1 for c, _, _ in expected if c == ci)
#     for a in (dst - 1, dst + n):
#         if a not in written and split_addr(a)[0] >= FIRST_PIC_MAT:
#             guards.append(a)

# --------------------------------------------------------------------------
# System
# --------------------------------------------------------------------------

system = System()
root = Root(full_system=False, system=system)
system.clk_domain = SrcClockDomain()
system.clk_domain.clock = "1GHz"
system.clk_domain.voltage_domain = VoltageDomain()
system.mem_mode = "timing"
system.mem_ranges = [AddrRange(start=0x80000000, size="1GiB")]

# memory system (DRAM, bus, system port for DMA patterns)
system.membus = SystemXBar()
system.memory = SimpleMemory(range=system.mem_ranges[0], latency="10ns")
system.memory.port = system.membus.mem_side_ports
system.system_port = system.membus.cpu_side_ports

# test case front-end
system.pic_transport = PicMmioTransport(
    system=system,
    request_gap=1,
    protocol_retry_delay=50,
)
system.test_frontend = PicTestFrontend(
    transport=system.pic_transport,
    start_delay=1,
    inter_command_gap=1,
    exit_on_finish=False,
    trace="store",
    acc_bit_width_code=1,
)

# scheduler
system.scheduler = Scheduler(system=system)

# load
system.load_ctl = Load_ctl(system=system)
system.read_dma = DMA_read_page_split(
    chunk_bytes=64,
    block_bytes=64,
    max_outstanding=4
)
system.tlb_sched = TLBReqScheduler()
system.read_post = ReadPostProcess()

# store
system.store_ctl = StoreCtrl(system=system)
system.bank_fetch = BankFetch(system=system)
system.write_dma = DMAWritePageSplit(system=system)

# cal
cache = PICCache(system, pic_way_mask=0xFFFE)
system.setup_router = MatSetUpRouter(
    mats=cache.mats,
    num_banks=NUM_BANKS)
system.autoloadl = AutoLoadL(system=system)
system.bank_arb = AccessBankArb(num_banks=NUM_BANKS)

# acc
system.acc = Accumulator(
    system=system,
    wordline_nums=512,
    arrays_per_mat=4,
    exit_on_done=False,
)
# cmd
system.cmd_state_helper = CmdStateHelper(system=system)

system.pic_transport.mmio_port = system.scheduler.inst_port
system.scheduler.ld_port = system.load_ctl.cmd_side
system.scheduler.st_port = system.store_ctl.inst_port
system.scheduler.cb_port = system.setup_router.cmd_side
system.scheduler.acc_port = system.acc.inst_port
system.scheduler.csh_port = system.cmd_state_helper.inst_port

# load
system.load_ctl.dma_side = system.read_dma.req_side
system.load_ctl.post_side = system.read_post.req_side
system.load_ctl.buf_side = system.read_post.buf_side
system.read_dma.data_side = system.read_post.data_side
system.read_dma.tlb_side = system.tlb_sched.cpu_side    # 0 = read side
system.read_dma.mem_side = system.membus.cpu_side_ports
system.read_post.bank_side = system.bank_arb.load_post_side

# store
system.store_ctl.bank_fetch_port = system.bank_fetch.inst_port
system.bank_fetch.dma_port = system.write_dma.req_side
system.bank_fetch.cb_port = system.bank_arb.bank_fetch_side
system.write_dma.tlb_side = system.tlb_sched.cpu_side   # 1 = read side
system.write_dma.mem_side = system.membus.cpu_side_ports

# cal
for mat in cache.mats:
    system.bank_arb.mat_side = mat.array_side
    system.autoloadl.inst_port = mat.load_l_port

system.autoloadl.cb_port = system.bank_arb.autoload_side

# acc
system.acc.bank_port = system.bank_arb.acc_side

# The arbiter needs its three P2S ports connected; nothing writes on them.
system.idle_p2s = [PyTrafficGen() for _ in range(3)]
for i, c in enumerate(system.idle_p2s):
    c.port = system.bank_arb.p2s_side[i]


m5.instantiate()
exit_event = m5.simulate()

print(
    f"Exiting @ tick {m5.curTick()} because {exit_event.getCause()}"
)

# export PATH=$(echo $PATH | tr ':' '\n' | grep -v miniconda | grep -v condabin | paste -sd: -)
# which python3-config   # 确认指向 /usr/bin/python3-config
# rm -rf build/ALL/gem5.build
# scons build/ALL/gem5.opt -j$(nproc)
# PYTHONPATH=src/learning_gem5/PIC build/ALL/gem5.opt \
#   --debug-flags=Scheduler \
#   configs/learning_gem5/PIC/acc_store_e2e.py
