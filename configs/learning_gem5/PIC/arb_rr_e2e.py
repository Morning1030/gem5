# AccessBankArb round-robin under full contention: all seven client ports
# request in the same cycle, again and again.
#
#   writers  load_post_side, p2s_side[0..2]          (P2SWritePayload)
#   readers  bank_fetch_side, acc_side, autoload_side (8-byte reads of 0)
#
# Each writer writes its own rows; each reader reads rows nobody writes and
# must get 0 (ArbTestClient panics otherwise). check_arb_rr.py then checks,
# from the PICBankArb and MatBank trace:
#   - every grant goes to the next waiting client after the last one fired
#     (RTL RRArbiter), and to nobody else;
#   - the granted client fires in the same cycle (no unused grant), at most
#     one fire per cycle, and a fire every cycle while anyone is waiting;
#   - every write landed in the right Mat, array, row, with its value.
#
# Run from the gem5 root:
#   build/RISCV/gem5.opt --debug-flags=PICBankArb,MatBank \
#       --outdir=m5out/arb_rr configs/learning_gem5/PIC/arb_rr_e2e.py \
#       > arb_rr.log 2>&1
#   python3 configs/learning_gem5/PIC/check_arb_rr.py arb_rr.log \
#       m5out/arb_rr/arb_rr_expected.txt
#
# Optional arguments: ops per client (default 12), and a resend delay in
# cycles for the ACC client only (default 0 = resend inside the retry, like
# every real client). A late client tests the arbiter's fallback: a grant
# whose client has not resent by the next cycle's arbitration is released
# and round-robin moves on.
#   delay 1: the resend still beats the next arbitration, so ACC fires one
#            cycle after its grant; check_arb_rr.py flags those late fires
#            and the idle cycles they cost, nothing else.
#   delay 2+: every grant to ACC is released before ACC resends, so ACC
#            never gets through (it starves) while the other six finish.
#            The run stops at a cycle limit; check_arb_rr.py flags the
#            released grants.

import os
import sys

import m5
from m5.objects import *

OPS = int(sys.argv[1]) if len(sys.argv) > 1 else 12
LATE = int(sys.argv[2]) if len(sys.argv) > 2 else 0
START = 100             # cycles; every client starts here, same cycle

NUM_BANKS = 4
NUM_WAYS = 16
FIRST_PIC_WAY = 1


def addr(mat, bank, array, row):
    # [ matID_in_bank(4) | bankID(2) | arrayID_in_mat(2) | wordline(9) ]
    return (mat << 13) | (bank << 11) | (array << 9) | row


system = System()
root = Root(full_system=False, system=system)
system.clk_domain = SrcClockDomain()
system.clk_domain.clock = '1GHz'
system.clk_domain.voltage_domain = VoltageDomain()
system.mem_mode = 'timing'
system.mem_ranges = [AddrRange(start=0x80000000, size='64MiB')]

system.bank_arb = AccessBankArb(num_banks=NUM_BANKS)
system.mats = [Mat(bank_index=b, way=w)
               for w in range(FIRST_PIC_WAY, NUM_WAYS)
               for b in range(NUM_BANKS)]
for mat in system.mats:
    system.bank_arb.mat_side = mat.array_side

# Writers: client name, arbiter port, the Mat (way 1, bank b) they write.
writers = [('load_post', 0), ('p2s_l', 1), ('p2s_r', 2), ('p2s_r_t', 3)]
# Readers: the Mat (way 2, bank b) they read; nobody writes there.
readers = [('bank_fetch', 0), ('acc', 1), ('autoload', 2)]

expected = {}
clients = {}
for i, (name, bank) in enumerate(writers):
    ops = []
    for r in range(OPS):
        a = addr(1, bank, 0, r)
        d = 0xA000000000000000 | (i << 32) | (r << 8) | 0x5A
        expected[a] = d
        ops.append(f"W {a:#x} {d:#x}")
    clients[name] = ArbTestClient(kind='p2s', ops=ops, start_delay=START,
                                  exit_when_done=True)
for name, bank in readers:
    ops = [f"R {addr(2, bank, 1, r):#x} 0x0" for r in range(OPS)]
    clients[name] = ArbTestClient(kind='autoload', ops=ops,
                                  start_delay=START, exit_when_done=True,
                                  resend_delay=LATE if name == 'acc' else 0)

system.c_load_post = clients['load_post']
system.c_bank_fetch = clients['bank_fetch']
system.c_acc = clients['acc']
system.c_autoload = clients['autoload']
system.c_p2s_l = clients['p2s_l']
system.c_p2s_r = clients['p2s_r']
system.c_p2s_r_t = clients['p2s_r_t']

system.c_load_post.port = system.bank_arb.load_post_side
system.c_bank_fetch.port = system.bank_arb.bank_fetch_side
system.c_acc.port = system.bank_arb.acc_side
system.c_autoload.port = system.bank_arb.autoload_side
system.bank_arb.p2s_side = system.c_p2s_l.port
system.bank_arb.p2s_side = system.c_p2s_r.port
system.bank_arb.p2s_side = system.c_p2s_r_t.port

outdir = m5.options.outdir
with open(os.path.join(outdir, 'arb_rr_expected.txt'), 'w') as f:
    for a, d in sorted(expected.items()):
        f.write(f"{a:#x} {d:#x}\n")

TICKS_PER_CYCLE = 1000      # 1GHz
# Far more than the ~7 * OPS cycles a full run needs.
LIMIT = (START + 50 * 7 * OPS + 1000) * TICKS_PER_CYCLE

m5.instantiate()
print(f"arb_rr: 7 clients x {OPS} ops, all starting @ cycle {START}, "
      f"ACC resend delay {LATE}")
done = 0
cause = None
while done < len(clients) and m5.curTick() < LIMIT:
    exit_event = m5.simulate(LIMIT - m5.curTick())
    cause = exit_event.getCause()
    if cause != 'ArbTestClient done':
        break
    done += 1
print(f"Exiting @ tick {m5.curTick()} because {cause}")

if LATE < 2:
    assert done == len(clients), f"only {done} of {len(clients)} clients done"
    print(f"PASS: {done} clients finished, {len(expected)} writes and "
          f"{len(readers) * OPS} reads")
else:
    # ACC starves (see the header); everyone else must still finish.
    assert done == len(clients) - 1, (
        f"{done} clients done; expected all but ACC")
    print(f"PASS (late mode): the other {done} clients finished, ACC "
          f"starved as expected with resend delay {LATE}")
