"""Where the private data lives, and the import path for the navmap packages.

Map cards, firmware, card IDs and everything derived from them stay OUTSIDE this repository. Point
OPELNAVI_DATA at that folder (default: ~/Documentos/OpelNavi-datos if it exists, else ~/OpelNavi-datos).

Layout expected under it:
  unpacked/<card>/cryptnav/data/data/rnw/CCP/IBE   unpacked road-network files of a map card (nav*.dat, nav_root.dat)
  firmware/elf/ProcNav.elf                         ProcNav v2.08 extracted from your own firmware
  osm/*.osm.pbf                                    OpenStreetMap extracts (Geofabrik)
  work/                                            outputs (graphs, generated blocks, logs)

Every script here starts with `import navpaths` (after putting tools/navmap on sys.path), which also makes the
sibling folders (dec, rcalc, route, gen) and tools/emu importable by bare module name.
"""
import os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
for _d in ('dec', 'rcalc', 'route', 'gen', os.path.join('..', 'emu')):
    _p = os.path.normpath(os.path.join(HERE, _d))
    if _p not in sys.path: sys.path.insert(0, _p)


def _default_data():
    for p in ('~/Documentos/OpelNavi-datos', '~/OpelNavi-datos'):
        if os.path.isdir(os.path.expanduser(p)): return os.path.expanduser(p)
    return os.path.expanduser('~/OpelNavi-datos')


DATA = os.environ.get('OPELNAVI_DATA') or _default_data()
CARD = os.environ.get('OPELNAVI_CARD', 'navi900-2020')
RNW = os.environ.get('OPELNAVI_RNW') or os.path.join(DATA, 'unpacked', CARD, 'cryptnav/data/data/rnw/CCP/IBE')
ELF = os.environ.get('OPELNAVI_ELF') or os.path.join(DATA, 'firmware/elf/ProcNav.elf')
# the radio's registry (route calculation settings, APP_CONFIG/RCCOMP), from the firmware update ISO
REGISTRY = os.environ.get('OPELNAVI_REGISTRY') or os.path.join(DATA, 'firmware/iso/dnl/bin/system/adit/g__eeu10/registries.uli')
OSM = os.path.join(DATA, 'osm')
WORK = os.environ.get('OPELNAVI_WORK') or os.path.join(DATA, 'work')
ROUTE_OUT = os.path.join(WORK, 'route')        # card graph, turn matrices, OSM graph json
os.makedirs(ROUTE_OUT, exist_ok=True) if os.path.isdir(DATA) else None

# a public test origin (Tortosa railway station); override with OPELNAVI_ORIGIN="lon,lat"
ORIGIN = tuple(float(x) for x in os.environ.get('OPELNAVI_ORIGIN', '0.52288,40.80712').split(','))


def emu_procs(per_proc_gb=1.8, reserve_gb=1.5):
    """Processes for emulated route batches: one route needs about 1.5 GB. Override with EMU_PROCS."""
    if os.environ.get('EMU_PROCS'): return max(1, int(os.environ['EMU_PROCS']))
    try:
        avail = next(int(l.split()[1]) for l in open('/proc/meminfo') if l.startswith('MemAvailable:')) / 2 ** 20
    except (OSError, StopIteration):
        return 2
    return max(1, min(os.cpu_count() or 1, int((avail - reserve_gb) / per_proc_gb)))
