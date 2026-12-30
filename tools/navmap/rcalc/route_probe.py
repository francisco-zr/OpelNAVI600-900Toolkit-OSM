"""Run one emulated trip on a generated set and show why the route list fails (diagnosis of state 9 -> 6).

python3 route_probe.py GEN lon,lat_lon,lat [--labels]

GEN is a generated output folder (with gen.pkl). The two points are matched to the generated links whose middle
point is nearest; the trip starts and ends on those links, as in gen/gen_route_test.py.

Hooks (code hooks only, none on delay slots, no memory hooks):
- 0x17a1cc, the report function (status object, code): every non-zero code, with its caller;
- 0x2a37f0, the loop of the route-list walk 0x2a36f8: the reference it is at (bits 0-9 link number, bits 10-15
  cluster index, bit 30 direction);
- 0x2a385c, inside that loop (--labels): the label the walk reads for that reference. Word 0 is the cost to the
  destination, the u64 at +0 the next reference (-1 = none), word +8 its flags (bit 18 = next link through the
  glue-tree table at s5+0x24).

State 9 builds the route list by walking from each start entry along these labels. If the start link has no label
(cost -1, next -1), the walk reports 0x22400150 at 0x2a4178 and state 9 ends in state 6, as on the generated
Tortosa data with block halos (see navmap/README.md, "Copies across block borders").
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, struct, pickle, math, collections


def main():
    GEN, ab = sys.argv[1], sys.argv[2]; labels = '--labels' in sys.argv
    P = [tuple(map(float, x.split(','))) for x in ab.split('_')]
    from exp_modify import run
    from rcalc_run import M
    from unicorn import UC_HOOK_CODE
    G = pickle.load(open(os.path.join(GEN, 'gen.pkl'), 'rb')); links = G['links']; num = G['num']
    mid = lambda l: l['pts'][len(l['pts']) // 2]
    near = lambda p: min(num, key=lambda i: math.hypot(*(a - b for a, b in zip(mid(links[i]), p))))
    a, b = near(P[0]), near(P[1])
    key = lambda i: (num[i][0][0], num[i][0][1], num[i][1])
    over = {f: open(os.path.join(GEN, f), 'rb').read() for f in os.listdir(GEN) if f.endswith('.dat')}
    out = []

    def setup(emu, pr, res):
        R = lambda r: emu.reg(r) & 0xffffffff
        rd = lambda addr, n: bytes(emu.uc.mem_read(addr, n))
        ref = lambda v: f'link {v & 0x3ff} cluster {(v >> 10) & 0x3f}{" back" if v & 0x40000000 else ""}'

        def on_report(uc, ad, sz, u):
            code = R(M.UC_MIPS_REG_A1)
            if code: out.append(('report', hex(code), 'from', hex(R(M.UC_MIPS_REG_RA) - 8)))

        def on_walk(uc, ad, sz, u):
            out.append(('walk', ref(emu.reg(M.UC_MIPS_REG_S0))))

        def on_label(uc, ad, sz, u):
            s3 = R(M.UC_MIPS_REG_S3); w = rd(s3, 0x10)
            nxt = struct.unpack_from('<q', w, 0)[0]
            out.append(('  label', 'cost', struct.unpack_from('<i', w, 0)[0], 'next', 'none' if nxt == -1 else ref(nxt),
                        'flags %08x' % struct.unpack_from('<I', w, 8)[0]))
        emu.uc.hook_add(UC_HOOK_CODE, on_report, begin=0x17a1cc, end=0x17a1cc)
        emu.uc.hook_add(UC_HOOK_CODE, on_walk, begin=0x2a37f0, end=0x2a37f0)
        if labels: emu.uc.hook_add(UC_HOOK_CODE, on_label, begin=0x2a385c, end=0x2a385c)

    rr = run(dict(a=mid(links[a]), b=mid(links[b]), k0=key(a), kt=key(b)), overrides=over, graph=G['graph'], setup=setup)
    print('trip: link', a, key(a), '->', b, key(b))
    print('states', [s[:2] for s in rr['states']], 'time', (rr.get('summary') or {}).get('resistance'))
    counts = collections.Counter(o[1:] for o in out if o[0] == 'report')
    for (code, _, frm), n in sorted(counts.items()): print(f'report {code} from {frm}: {n}x')
    for o in out:
        if o[0] != 'report': print(*o)


if __name__ == '__main__':
    main()
