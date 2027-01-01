"""A small test bench: regenerate a few chunks over a copy of a finished map and run a fixed set of trips.

A full Iberia build takes about 3 hours. Fixes are tried here first, on the chunks where a problem shows, over a
map where every block is generated (no seams with original blocks, which hide or add faults), then confirmed on a
full build.

python bench.py init  <bench> <base work>          copy the base run's tree, plan and block moves (gen_iberia.py run)
python bench.py init  <bench> card <plan.json>      start from the card's files instead, with that plan
python bench.py gen   <bench> <cells> <n> [<n>...]  regenerate those chunks with the current code, in order, and
                                                    put their files into the bench tree (converter check included)
python bench.py trips <bench> <trips file> [procs]  run the trips, one process each, and compare with the card
python bench.py cardvals <trips file> <out> [procs] run the trips on the original card and write them with its values

Trips file: one trip per line, `name:lon,lat>name:lon,lat [card resistance]`; `#` starts a comment.
Chunks regenerated over neighbours built by older code: fine for local faults, so finish with a full build.
Seams between chunks are another matter: a chunk takes the places of the level-1 nodes its neighbours store, so
over an older build it inherits that build's seams (the A-23's level-2 node east of Jaca stayed split in two,
450 m apart, however often chunks 51 and 52 were rebuilt). To test seams, start from the card and build a group of
neighbouring chunks in plan order, as a full build does.
"""
import sys, os, json, time, shutil, subprocess, pickle, re, ast
from concurrent.futures import ThreadPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import gen_iberia


def init(bench, base, plan=None):
    if os.path.exists(os.path.join(bench, 'tree')): sys.exit(bench + ' already has a tree')
    os.makedirs(bench, exist_ok=True)
    if base == 'card':
        shutil.copyfile(plan, os.path.join(bench, 'plan.json')); gen_iberia.init_tree(bench)
        json.dump([], open(os.path.join(bench, 'moves.json'), 'w'))
    else:
        shutil.copytree(os.path.join(base, 'tree'), os.path.join(bench, 'tree'))
        for f in ('plan.json', 'moves.json'): shutil.copyfile(os.path.join(base, f), os.path.join(bench, f))
    json.dump(dict(base=os.path.abspath(base), at=time.strftime('%Y-%m-%d %H:%M')), open(os.path.join(bench, 'bench.json'), 'w'))
    print('bench ready:', bench)


def gen(bench, celldir, ns):
    from osm_cells import load_region
    chunks = {c['n']: c for c in json.load(open(os.path.join(bench, 'plan.json')))}
    mp_log = os.path.join(bench, 'moves.json'); moves = json.load(open(mp_log))
    rnw = gen_iberia.tree_rnw(bench); mapdir = os.path.join(bench, 'tree', 'data', 'data', 'map')
    env = dict(os.environ, OPELNAVI_RNW=rnw, PYTHONHASHSEED='0')
    def current(name):
        f, P = name.split(':'); P = int(P)
        for step in moves: P = step.get('%s:%d' % (f, P), P)
        return '%s:%d' % (f, P)
    for n in ns:
        c = chunks[n]; t0 = time.time()
        op = os.path.join(bench, 'osm', '%03d.pkl' % n)
        if not os.path.exists(op):
            os.makedirs(os.path.dirname(op), exist_ok=True); m = 0.05
            osm = load_region(celldir, [(b[0] - m, b[1] - m, b[2] + m, b[3] + m) for b in c['boxes']])
            pickle.dump(osm, open(op, 'wb'), protocol=4); del osm
        out = os.path.join(bench, 'out', '%03d' % n)
        if os.path.isdir(out): shutil.rmtree(out)
        os.makedirs(out)
        for attempt in range(2):
            with open(os.path.join(out, 'gen.log'), 'w') as lg:
                rc = subprocess.call([sys.executable, os.path.join(HERE, 'gen_region.py'), op, out] + [current(x) for x in c['mains']],
                                     stdout=lg, stderr=subprocess.STDOUT, env=env, preexec_fn=gen_iberia.limit_memory)
            if rc != 3: break
        if rc != 0:
            print('chunk', n, 'failed rc', rc, open(os.path.join(out, 'gen.log')).read().splitlines()[-3:]); continue
        G = pickle.load(open(os.path.join(out, 'gen.pkl'), 'rb'))
        moves.append({'%s:%d' % k: v for k, v in G.get('moves', {}).items()}); del G
        json.dump(moves, open(mp_log + '.tmp', 'w')); os.replace(mp_log + '.tmp', mp_log)
        for f in os.listdir(out):
            if f.endswith('.dat'): shutil.copyfile(os.path.join(out, f), os.path.join(rnw, f))
        if os.path.isdir(os.path.join(out, 'map')):
            for f in os.listdir(os.path.join(out, 'map')): shutil.copyfile(os.path.join(out, 'map', f), os.path.join(mapdir, f))
        conv = subprocess.run([sys.executable, os.path.join(HERE, 'conv_gen.py'), out], env=env, capture_output=True, text=True).stdout
        ok = re.findall(r"\{'ok': \d+[^}]*\}", conv)
        stats = {k: v for k, v in re.findall(r"^\s+(level-1 links in a one-way pocket left out|duplicate instance detached|level-2 shape point bytes dropped to fit): (\d+)",
                                             open(os.path.join(out, 'gen.log')).read(), re.M)}
        print('chunk', n, 'ok in', round(time.time() - t0), 's; converter', ok[-1] if ok else conv.strip().splitlines()[-1:], stats, flush=True)


def read_trips(path):
    rows = []
    for line in open(path):
        line = line.split('#')[0].strip()
        if not line: continue
        parts = line.split(); rows.append((parts[0], float(parts[1]) if len(parts) > 1 else None))
    return rows


def run_trips(rows, env, procs):
    """[(row, result dict or None, error lines)] in the order of rows"""
    def one(row):
        # one process per trip: a failed trip can leave the emulator in a state that breaks the next one
        p = subprocess.run([sys.executable, os.path.join(HERE, 'ibe_trips.py'), row[0]], env=env, capture_output=True, text=True)
        m = [l for l in p.stdout.splitlines() if ' -> ' in l]
        if not m: return row, None, (p.stdout + p.stderr).strip().splitlines()[-1:]
        try: return row, ast.literal_eval(m[-1][m[-1].index('{'):]), None
        except Exception as e: return row, None, [repr(e)]
    with ThreadPoolExecutor(procs) as ex:
        return list(ex.map(one, rows))


def cardvals(path, out, procs=2):
    """the same trips on the original card (OPELNAVI_RNW unset): writes them with the card's resistance"""
    env = {k: v for k, v in os.environ.items() if k != 'OPELNAVI_RNW'}; env['PYTHONHASHSEED'] = '0'
    res = run_trips([(t, None) for t, c in read_trips(path)], env, procs)
    with open(out, 'w') as f:
        for (trip, _), r, err in res:
            rs = ((r or {}).get('summary') or {}).get('resistance')
            f.write(f'{trip} {rs}\n' if rs else f'# no card route ({(r or {}).get("states") or err}): {trip}\n')
    print(sum(1 for _, r, _ in res if ((r or {}).get('summary') or {}).get('resistance')), 'of', len(res), 'trips with a card route; written to', out)


def trips(bench, path, procs=2):
    rnw = gen_iberia.tree_rnw(bench); rows = read_trips(path)
    env = dict(os.environ, OPELNAVI_RNW=rnw, PYTHONHASHSEED='0')
    t0 = time.time(); res = run_trips(rows, env, procs)
    ok = 0
    for (trip, card), r, err in res:
        name = re.sub(r':[-0-9.,]+', '', trip)
        if r is None or r.get('error'): print(f'{name:45s} ERROR {err or r.get("error")}'); continue
        rs = (r.get('summary') or {}).get('resistance')
        if rs is None: print(f'{name:45s} no route   states {r.get("states")}'); continue
        ok += 1
        ratio = f'{rs / card:5.2f}x card ({card:.0f})' if card else ''
        nodp = '' if r.get('guidance_dp', True) else '  NO DECISION POINTS FOR GUIDANCE'
        # summary elem_length is in f2 units (2.389 m each), not metres
        print(f'{name:45s} {rs:6d} s  {((r["summary"].get("elem_length") or 0) * 2.389) / 1000:6.1f} km  {ratio}{nodp}')
    print(f'{ok}/{len(res)} trips with a route, {round(time.time() - t0)} s')


if __name__ == '__main__':
    cmd = sys.argv[1]
    if cmd == 'init': init(sys.argv[2], sys.argv[3], sys.argv[4] if len(sys.argv) > 4 else None)
    elif cmd == 'gen': gen(sys.argv[2], sys.argv[3], [int(x) for x in sys.argv[4:]])
    elif cmd == 'trips': trips(sys.argv[2], sys.argv[3], int(sys.argv[4]) if len(sys.argv) > 4 else 2)
    elif cmd == 'cardvals': cardvals(sys.argv[2], sys.argv[3], int(sys.argv[4]) if len(sys.argv) > 4 else 2)
    else: sys.exit(__doc__)
