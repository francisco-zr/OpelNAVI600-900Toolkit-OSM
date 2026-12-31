"""Generate the whole IBE region of the card from OSM, chunk by chunk, each chunk on top of the ones before.

python gen_iberia.py plan WORK [blocks_per_chunk]   # WORK/plan.json: chunks of main blocks in Hilbert order
python gen_iberia.py run  WORK CELLDIR [max_chunks] # run the chunks not done yet, in order (resumes)
python gen_iberia.py status WORK

gen_region.py regenerates the detail blocks of a set of main blocks and joins them to the blocks around, which
it takes as they are. Here the blocks around are those of the earlier chunks: every chunk runs against a working
copy of the card's road files (WORK/tree, OPELNAVI_RNW), and its output files are copied into that tree before
the next chunk. A chunk that fails leaves its blocks as on the card, which the next chunks join as usual.

WORK/tree/data/data/rnw/CCP/IBE   the road files (a copy of the card's at the start)
WORK/tree/data/data/map           the display map (its .tci files name road blocks by key)
WORK/chunks/NNN/                  gen_region.py output of chunk NNN (gen.pkl, factors.json, gen.log, files)
WORK/state.json                   chunk -> result
Road data comes from osm_cells.py cells (CELLDIR). Each chunk is checked with the firmware converter (conv_gen.py)
and the instance-group check (check_groups.py), in the background while the next chunk runs.
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, json, struct, shutil, subprocess, time, pickle
HERE = os.path.dirname(os.path.abspath(__file__))
U = 2 ** 32 / 360


def hilbert(x, y, n=1 << 16):
    d = 0; s = n // 2
    while s:
        rx = 1 if x & s else 0; ry = 1 if y & s else 0
        d += s * s * ((3 * rx) ^ ry)
        if ry == 0:
            if rx == 1: x, y = n - 1 - x, n - 1 - y
            x, y = y, x
        s //= 2
    return d


def plan(work, per_chunk=300):
    from rnwdec2 import all_blocks
    from blockmodel import parse
    mains = []
    for f in sorted(os.listdir(navpaths.RNW)):
        if not f.startswith('nav') or f in ('nav_root.dat', 'nav00001.dat'): continue
        d, hs = all_blocks(f); Ps = sorted(h['P'] for h in hs) + [len(d)]
        byP = {h['P']: h for h in hs}
        for h in hs:
            if not (5 in h['secs'] and 2 in h['secs']): continue
            M = parse(bytes(d[h['P']:Ps[Ps.index(h['P']) + 1]]))
            box = None
            for hd, tl, pay in M['s2']:                      # the extent of its detail blocks
                P = struct.unpack_from('<I', hd)[0] >> 12 << 12
                if P not in byP: continue
                K = parse(bytes(d[P:Ps[Ps.index(P) + 1]]))['hdr']; r = 32000 * (1 << K['shift']) / U
                b = (K['lon'] / U - r, K['lat'] / U - r, K['lon'] / U + r, K['lat'] / U + r)
                box = b if box is None else (min(box[0], b[0]), min(box[1], b[1]), max(box[2], b[2]), max(box[3], b[3]))
            if box is None: continue
            hd = M['hdr']
            mains.append(dict(f=f, P=h['P'], lon=hd['lon'] / U, lat=hd['lat'] / U, kids=len(M['s2']), box=box))
    lo = min(m['lon'] for m in mains); la = min(m['lat'] for m in mains)
    span = max(max(m['lon'] for m in mains) - lo, max(m['lat'] for m in mains) - la) + 1e-9
    for m in mains: m['h'] = hilbert(int((m['lon'] - lo) / span * 65535), int((m['lat'] - la) / span * 65535))
    mains.sort(key=lambda m: m['h'])
    chunks = []; cur = []
    for m in mains:     # a new chunk when full, or when the curve jumps (islands): chunks stay compact
        jump = cur and max(abs(m['lon'] - cur[-1]['lon']), abs(m['lat'] - cur[-1]['lat'])) > 3.0
        if cur and (jump or sum(x['kids'] for x in cur) + m['kids'] > per_chunk): chunks.append(cur); cur = []
        cur.append(m)
    if cur: chunks.append(cur)
    out = []
    for q, c in enumerate(chunks):
        box = (min(m['box'][0] for m in c), min(m['box'][1] for m in c), max(m['box'][2] for m in c), max(m['box'][3] for m in c))
        out.append(dict(n=q, mains=['%s:%d' % (m['f'], m['P']) for m in c], kids=sum(m['kids'] for m in c), box=box,
                        boxes=[m['box'] for m in c]))
    os.makedirs(work, exist_ok=True)
    json.dump(out, open(os.path.join(work, 'plan.json'), 'w'), indent=0)
    print(len(mains), 'main blocks,', sum(m['kids'] for m in mains), 'detail blocks,', len(out), 'chunks')
    return out


def tree_rnw(work): return os.path.join(work, 'tree', 'data', 'data', 'rnw', 'CCP', 'IBE')


def init_tree(work):
    rnw = tree_rnw(work); mp = os.path.join(work, 'tree', 'data', 'data', 'map')
    if os.path.isdir(rnw): return
    src_map = os.path.normpath(os.path.join(navpaths.RNW, '..', '..', '..', 'map'))
    print('copying the card files into', os.path.join(work, 'tree'))
    shutil.copytree(navpaths.RNW, rnw + '.part'); shutil.copytree(src_map, mp, dirs_exist_ok=True)
    os.rename(rnw + '.part', rnw)


def limit_memory():
    import resource
    lim = int(os.environ.get('GEN_MEM_GB', '11')) << 30   # a chunk that needs more fails alone instead of the OOM killer
    resource.setrlimit(resource.RLIMIT_AS, (lim, lim))


VALIDATE = r"""
set -e
snap="$1/snap"; rm -rf "$snap"; cp -r "$2" "$snap"
OPELNAVI_RNW="$snap" EMU_PROCS="$4" "$3" "$5" "$1" "$6" 7 > "$1/trips.log" 2>&1 || true
rm -rf "$snap"
"""


def run(work, celldir, max_chunks=None):
    from osm_cells import load_region
    import fcntl
    lock = open(os.path.join(work, 'run.lock'), 'w')
    try: fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)      # one runner at a time: two would mix the tree
    except OSError: sys.exit('another gen_iberia.py run holds ' + os.path.join(work, 'run.lock'))
    py = sys.executable
    chunks = json.load(open(os.path.join(work, 'plan.json')))
    sp = os.path.join(work, 'state.json'); state = json.load(open(sp)) if os.path.exists(sp) else {}
    init_tree(work); rnw = tree_rnw(work); mp = os.path.join(work, 'tree', 'data', 'data', 'map')
    env = dict(os.environ, OPELNAVI_RNW=rnw, PYTHONHASHSEED='0')
    checker = None; validator = None; done_now = 0
    ntrips = int(os.environ.get('VAL_TRIPS', '3')); vprocs = os.environ.get('VAL_PROCS', '3')
    # relink moves blocks that grow (to the end of the file or a free span): the plan names main blocks by their
    # place on the card, so every chunk's moves are logged in order and the names translated before each chunk
    mp_log = os.path.join(work, 'moves.json'); moves = json.load(open(mp_log)) if os.path.exists(mp_log) else []
    def current(name):
        f, P = name.split(':'); P = int(P)
        for step in moves: P = step.get('%s:%d' % (f, P), P)
        return '%s:%d' % (f, P)
    rlog = open(os.path.join(work, 'run.log'), 'a')
    def say(*a):
        line = time.strftime('%H:%M:%S ') + ' '.join(str(x) for x in a); print(line, flush=True); rlog.write(line + '\n'); rlog.flush()
    def main_state():
        st = {}
        for r in state.values():
            for m in r.get('mains', []): st[m] = r['result']
        return st
    for c in chunks:
        ms = main_state(); todo = [m for m in c['mains'] if ms.get(m) != 'ok']   # failed ones again on each start
        if not todo: continue
        if len(todo) < len(c['mains']):           # replanned: run only the main blocks not done
            c = dict(c, mains=todo, boxes=[b for m, b in zip(c['mains'], c['boxes']) if m in todo])
        key = todo[0]
        if max_chunks is not None and done_now >= max_chunks: break
        out = os.path.join(work, 'chunks', '%03d' % c['n']); os.makedirs(out, exist_ok=True)
        t0 = time.time(); m = 0.05
        osm = load_region(celldir, [(b[0] - m, b[1] - m, b[2] + m, b[3] + m) for b in c['boxes']])
        op = os.path.join(out, 'osm.pkl'); pickle.dump(osm, open(op, 'wb'), protocol=4); nways = len(osm['ways']); del osm
        say('chunk', c['n'], 'of', len(chunks), 'mains', len(c['mains']), 'detail blocks', c['kids'], 'OSM ways', nways)
        rc = None
        now = [current(m) for m in c['mains']]
        if now != c['mains']: say('  main blocks moved by earlier chunks:', sum(a != b for a, b in zip(now, c['mains'])))
        for attempt in range(2):
            with open(os.path.join(out, 'gen.log'), 'w') as lg:
                rc = subprocess.call([py, os.path.join(HERE, 'gen_region.py'), op, out] + now, stdout=lg, stderr=subprocess.STDOUT,
                                     env=env, preexec_fn=limit_memory)
            if rc != 3: break
        res = dict(result='ok' if rc == 0 else 'failed', rc=rc, secs=round(time.time() - t0), chunk=c['n'], mains=c['mains'], at=now)
        if rc == 0:
            if checker is not None: checker.wait()        # it reads the tree: copy only after it is done
            G = pickle.load(open(os.path.join(out, 'gen.pkl'), 'rb'))
            moves.append({'%s:%d' % k: v for k, v in G.get('moves', {}).items()}); del G
            json.dump(moves, open(mp_log + '.tmp', 'w')); os.replace(mp_log + '.tmp', mp_log)
            for f in os.listdir(out):
                if f.endswith('.dat'): shutil.copyfile(os.path.join(out, f), os.path.join(rnw, f))
            if os.path.isdir(os.path.join(out, 'map')):
                for f in os.listdir(os.path.join(out, 'map')): shutil.copyfile(os.path.join(out, 'map', f), os.path.join(mp, f))
            os.remove(op)
            # sample trips with the emulator on a snapshot of the tree, while the next chunk runs (skipped while the
            # previous chunk's trips still run)
            if ntrips and (validator is None or validator.poll() is not None):
                validator = subprocess.Popen(['sh', '-c', VALIDATE, 'val', out, rnw, py, vprocs, os.path.join(HERE, 'gen_route_test.py'), str(ntrips)],
                                             env=dict(env), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            checker = subprocess.Popen(['sh', '-c', '"$0" "$1" "$2" > "$2/check.log" 2>&1; "$0" "$3" "$2" >> "$2/check.log" 2>&1',
                                        py, os.path.join(HERE, 'conv_gen.py'), out, os.path.join(HERE, 'check_groups.py')], env=env)
        else:
            tail = open(os.path.join(out, 'gen.log')).read().splitlines()[-5:]
            res['error'] = tail
        state[key] = res; json.dump(state, open(sp, 'w'), indent=0)
        say('chunk', c['n'], res['result'], 'rc', rc, 'in', res['secs'], 's', '' if rc == 0 else res.get('error'))
        done_now += 1
    if checker is not None: checker.wait()
    if validator is not None: validator.wait()


def status(work):
    chunks = json.load(open(os.path.join(work, 'plan.json')))
    sp = os.path.join(work, 'state.json'); state = json.load(open(sp)) if os.path.exists(sp) else {}
    ms = {}
    for r in state.values():
        for m in r.get('mains', []): ms[m] = r['result']
    kids = {m: c['kids'] / len(c['mains']) for c in chunks for m in c['mains']}
    allm = [m for c in chunks for m in c['mains']]
    for res in ('ok', 'failed'):
        sel = [m for m in allm if ms.get(m) == res]
        print(res, len(sel), 'of', len(allm), 'main blocks, about', round(sum(kids[m] for m in sel)), 'detail blocks')
    for k, r in state.items():
        if r['result'] == 'failed': print('  failed', k, r.get('error', [''])[-1:])


if __name__ == '__main__':
    cmd, work = sys.argv[1], sys.argv[2]
    if cmd == 'plan': plan(work, int(sys.argv[3]) if len(sys.argv) > 3 else 300)
    elif cmd == 'run': run(work, sys.argv[3], int(sys.argv[4]) if len(sys.argv) > 4 else None)
    elif cmd == 'status': status(work)
