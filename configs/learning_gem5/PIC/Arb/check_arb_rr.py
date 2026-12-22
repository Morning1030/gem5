#!/usr/bin/env python3
# Check AccessBankArb's round-robin from a --debug-flags=PICBankArb trace
# (and, with an expected file, MatBank for the written data).
#
#   python3 check_arb_rr.py <log> [expected.txt]
#
# Replays the trace: "X waits for a grant" makes X valid, "round-robin
# grants X" must pick the first valid client after the last one that fired
# (RTL RRArbiter), and "X fired" must be that client. Also checks:
#   - the granted client fires in the same cycle it was granted (a later
#     fire means a grant sat unused for a cycle);
#   - at most one fire per cycle;
#   - while some client is waiting and the arbiter is not in Block, the
#     next fire comes one cycle after the previous one;
#   - no grant was released for want of a resend.
# Works on any test's log with PICBankArb, e.g. p2s_arbiter_e2e.py.
#
# With expected.txt ("addr value" per line, from arb_rr_e2e.py), every
# expected write must appear in the Mats' MatBank log at its own Mat.

import re
import sys

CLIENTS = ["LoadPostProcess", "BankFetch", "ACC", "AutoLoadL",
           "P2S_L", "P2S_R", "P2S_R_T"]
IDX = {n: i for i, n in enumerate(CLIENTS)}
CYCLE = 1000  # ticks per cycle at 1GHz

ARB = re.compile(r'^\s*(\d+): system\.bank_arb: AccessBankArb: (.*)$')
WAITS = re.compile(r'^(\w+) waits for a grant')
GRANT = re.compile(r'^round-robin grants (\w+), retry')
FIRED = re.compile(r'^(\w+) fired (read|write)')
RELEASED = re.compile(r'^(\w+) did not resend, grant released')
BLOCK_IN = re.compile(r'^(bank \d+ busy, (\w+) waits in Block|'
                      r'Mat\[\d+\] refused, (\w+) waits in Block)')
BLOCK_OUT = re.compile(r'^(\w+) landed, leaving Block')
MAT_W = re.compile(r'system\.mats\d+: bank (\d+) way (\d+): write array '
                   r'(\d+) row (\d+) = (0x[0-9a-f]+|0)\b')


def rr_pick(valid, last):
    for i in range(1, len(CLIENTS) + 1):
        c = (last + i) % len(CLIENTS)
        if c in valid:
            return c
    return None


def main():
    log = sys.argv[1]
    exp_file = sys.argv[2] if len(sys.argv) > 2 else None
    text = open(log, errors='replace').read().splitlines()

    fails = []

    def check(ok, what):
        print(f"[{'PASS' if ok else 'FAIL'}] {what}")
        if not ok:
            fails.append(what)

    valid = set()
    last = 0                 # RTL lastGrant, 0 at reset (see the .hh)
    reserved = None
    reserved_at = None
    in_block = False
    fires = []               # (tick, client)
    grants = 0
    wrong_pick = []
    wrong_fire = []
    late_fire = []
    released = []
    idle_gaps = []
    prev_fire_tick = None
    waiting_after_prev = False

    for line in text:
        m = ARB.match(line)
        if not m:
            continue
        tick, msg = int(m.group(1)), m.group(2)
        if (w := WAITS.match(msg)):
            valid.add(IDX[w.group(1)])
        elif (g := GRANT.match(msg)):
            c = IDX[g.group(1)]
            grants += 1
            want = rr_pick(valid, last)
            if c != want:
                wrong_pick.append((tick, CLIENTS[c],
                                   CLIENTS[want] if want is not None
                                   else None, sorted(valid)))
            valid.discard(c)
            reserved, reserved_at = c, tick
        elif (f := FIRED.match(msg)):
            c = IDX[f.group(1)]
            if c != reserved:
                wrong_fire.append((tick, CLIENTS[c]))
            elif tick != reserved_at:
                late_fire.append((tick, CLIENTS[c], reserved_at))
            if (prev_fire_tick is not None and waiting_after_prev
                    and not in_block and tick - prev_fire_tick > CYCLE):
                idle_gaps.append((prev_fire_tick, tick))
            fires.append((tick, c))
            last = c
            reserved = None
            prev_fire_tick = tick
            # Anyone still valid now should get the very next cycle.
            waiting_after_prev = bool(valid)
        elif (r := RELEASED.match(msg)):
            released.append((tick, r.group(1)))
            reserved = None
        elif BLOCK_IN.match(msg):
            in_block = True
        elif BLOCK_OUT.match(msg):
            in_block = False
            waiting_after_prev = False   # resumes a cycle after landing

    per_tick = {}
    for t, _ in fires:
        per_tick[t] = per_tick.get(t, 0) + 1
    multi = [t for t, n in per_tick.items() if n > 1]

    check(grants > 0, f"trace has round-robin grants ({grants} grants, "
          f"{len(fires)} fires)")
    check(not wrong_pick, f"every grant is the RR pick after the last fire "
          f"({len(wrong_pick)} wrong)")
    for t, got, want, v in wrong_pick[:5]:
        print(f"    @{t}: granted {got}, RR says {want}, valid "
              f"{[CLIENTS[i] for i in v]}")
    check(not wrong_fire, f"only the granted client fires "
          f"({len(wrong_fire)} wrong)")
    check(not late_fire, f"the granted client fires in its grant's cycle "
          f"({len(late_fire)} late)")
    for t, c, g in late_fire[:5]:
        print(f"    {c} granted @{g}, fired @{t}")
    check(not multi, f"at most one fire per cycle ({len(multi)} cycles "
          f"with more)")
    check(not idle_gaps, f"a fire every cycle while a client waits "
          f"({len(idle_gaps)} idle gaps)")
    for a, b in idle_gaps[:5]:
        print(f"    fire @{a}, next fire @{b} with clients waiting")
    check(not released, f"no grant released for want of a resend "
          f"({len(released)})")

    order = [CLIENTS[c] for _, c in fires[:8]]
    print(f"    first fires: {order}")

    if exp_file:
        expected = {}
        for ln in open(exp_file):
            a, d = ln.split()
            expected[int(a, 16)] = int(d, 16)
        landed = {}
        for line in text:
            if (mw := MAT_W.search(line)):
                b, w, arr, row, v = (int(mw.group(1)), int(mw.group(2)),
                                     int(mw.group(3)), int(mw.group(4)),
                                     int(mw.group(5), 16))
                landed[(w << 13) | (b << 11) | (arr << 9) | row] = v
        bad = [a for a, d in expected.items() if landed.get(a) != d]
        extra = [a for a in landed if a not in expected]
        check(not bad, f"every write landed with its value "
              f"({len(expected)} writes, {len(bad)} wrong or missing)")
        for a in bad[:5]:
            print(f"    {a:#x}: got {landed.get(a)}, expected "
                  f"{expected[a]:#x}")
        check(not extra, f"no other Mat word written ({len(extra)})")

    print('RESULT:', 'PASS' if not fails else f'FAIL ({len(fails)})')
    sys.exit(1 if fails else 0)


if __name__ == '__main__':
    main()
