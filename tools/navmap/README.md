# navmap — read, emulate and regenerate the Navi 600/900 road network

Work in progress. Goal: replace the map data of the Spain/Iberia region with OpenStreetMap data, and check every
step on a PC before the car.

**Nothing here writes to an SD card.** All tools work on copies, in a data folder outside the repository (see
`navpaths.py`).

## Layout

| folder | what |
|---|---|
| `navpaths.py` | data paths (`OPELNAVI_DATA`, `OPELNAVI_RNW`, `OPELNAVI_ELF`, `OPELNAVI_WORK`, `OPELNAVI_ORIGIN`) and the import path for the folders below |
| `dec/` | road-block decoders: `rnwdec2.py` (blocks, sections), `nodes.py`, `names.py`, `shapes2.py`, `turns.py` |
| `route/` | PC routers that reproduce the radio: `card_graph.py` builds the card graph; `routers.py` holds Card (turn costs, U-turns, conditional bans) and OSM; `hier.py` is the level 0–3 hierarchy router |
| `rcalc/` | the radio's own route calculation run in the emulator (`tools/emu/procnav_emu.py`): `conv.py` (block converter `0x18d6e4`), `rdb_emu.py` (route database cache), `rcalc_run.py` (`radio_route`), `exp_modify.py` (run on modified files), `blockset.py`, `hier_batch.py` and `batch_report.py` (validation batches), `ann.py` (annotated disassembly) |
| `gen/` | OSM → road blocks: `osm_extract.py`, `gen_region.py` (generator), `gen_fit.sh` (repeats until every block fits), `blockmodel.py` (block ↔ model encoder), `blockio.py`, `fringe.py` (joins regenerated and original blocks), `conv_gen.py` (firmware converter on generated blocks), `gen_route_test.py` (emulated radio against a reference router), `check_groups.py` (offline check of list-4 instance groups) |

Format notes: `tools/docs/sd_map_format.md`. Emulator notes: `tools/docs/procnav_emu_README.md`.

## Setup

- Python 3.11+ with `unicorn==2.1.4`, `capstone`, `pyelftools`, `numpy`, `osmium` (`pip install unicorn==2.1.4
  capstone pyelftools numpy osmium`).
- `ProcNav.elf` v2.08, extracted from your own firmware with `tools/xozl_tool.py`.
- An unpacked copy of the map card: `tools/sd_map_inspect.py extract` with `tools/cprnav.py`.
- An OSM extract, e.g. Geofabrik `spain-latest.osm.pbf`, in `$OPELNAVI_DATA/osm/`.

```bash
export OPELNAVI_DATA=~/OpelNavi-datos      # folder with unpacked/, firmware/, osm/, work/
cd tools/navmap/gen
python3 osm_extract.py $OPELNAVI_DATA/osm/spain-latest.osm.pbf out/osm_es_region.pkl 0.05 40.1 1.0 41.2
./gen_fit.sh out/osm_es_region.pkl out/rnw_v7 nav29317.dat:622592 nav29317.dat:1261568 \
    nav29317.dat:1949696 nav29367.dat:1130496 nav29090.dat:1736704      # Tortosa: 5 sub-tiles, 93 detail blocks
python3 conv_gen.py out/rnw_v7             # firmware converter must accept every block
python3 check_groups.py out/rnw_v7         # instance groups closed, flags as on the card
python3 gen_route_test.py out/rnw_v7 21 2  # 21 random trips: emulated radio vs reference router
python3 gen_route_test.py out/rnw_v7 --report   # compare the stored trips again, without the emulator
```

`gen_fit.sh` sets `PYTHONHASHSEED=0`, so the same input gives byte-identical blocks. One emulated route takes 1–3
minutes and about 1.5 GB of memory; `gen_route_test.py` runs as many processes as free memory allows
(`navpaths.emu_procs()`, override with `EMU_PROCS`).

## Status (2026-12-30)

- Format: blocks, nodes, links, turn costs, bans, level-1 members and instance groups are decoded. The
  firmware converter output matches the decoder on 380 blocks.
- Emulator: the radio's route process runs to the finished route. On 39 trips with the original map, the
  hierarchy router gives the radio's route on 38; the last one is an exact cost tie.
- Generator: Tortosa (5 sub-tiles, 98 blocks) is generated from OSM. All blocks pass the firmware
  converter. On 21 random trips (seed 2) the emulated radio finishes 19 without error; 18 are link for link the
  reference router's route, with the same length to the unit (f2 units, destination link half) and the same
  time to the second. The 19th is a tie: the radio's route and ours both cost 740 s, in the radio (emulated
  with each start direction fixed) and in the reference router. The other 2 trips have no route in either.
  The reference router uses the radio's time model (see `procnav_emu_README.md`, "Route time").
  - The reference router follows two rules of the radio: detail links only in the blocks the radio loaded
    (read from the emulator, as `route/hier.py` does for the original map), and no link used twice in a route
    except to turn round on it at once.
- The radio's route list is a linked list (`rcalc/route_list.py`); with both start directions it holds one
  route per direction.
- Open:
  - Some blocks drop real roads to keep the original block size. The fix is to resize blocks, which changes
    their keys in sections 1/2/3, in other tiles and in `map/*.tci`.
  - Level-2 blocks (`nav00001.dat`) still point at old level-1 numbers.
  - 77 copies/externals in blocks around the regenerated set are named by no own link (`check_groups.py`);
    the original card has none. They have not stopped a test route yet, but the radio's check `0x34c744`
    rejects such an item when its block is loaded.
  - Not done yet: names and address search (LID), display map, guidance sections 6/7/9, POIs.
  - Car test only after all of the above, on a copy of the card.
