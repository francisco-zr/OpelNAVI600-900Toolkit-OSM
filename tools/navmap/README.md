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
| `rcalc/` | the radio's own route calculation run in the emulator (`tools/emu/procnav_emu.py`): `conv.py` (block converter `0x18d6e4`), `rdb_emu.py` (route database cache), `rcalc_run.py` (`radio_route`), `exp_modify.py` (run on modified files), `blockset.py`, `hier_batch.py` and `batch_report.py` (validation batches), `route_probe.py` (why a route list fails: report codes, route walk, labels), `ann.py` (annotated disassembly) |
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
python3 check_groups.py out/rnw_v7         # instance groups and level-1 parents as on the card
python3 gen_route_test.py out/rnw_v7 21 2  # 21 random trips: emulated radio vs reference router
python3 gen_route_test.py out/rnw_v7 --report   # compare the stored trips again, without the emulator
CASES=11975:31931 python3 gen_route_test.py out/rnw_v7 1 2   # given trips (generated link ids) instead of random ones
python3 gen_long_test.py out/rnw_v7       # 6 long trips from navpaths.ORIGIN, original map and generated set
NOHALO=1 python3 gen_region.py ...        # without block halos (diagnosis)
python3 ../rcalc/route_probe.py out/rnw_v7 LON,LAT_LON,LAT --labels   # why a route list fails
```

`gen_fit.sh` sets `PYTHONHASHSEED=0`, so the same input gives byte-identical blocks. One emulated route takes 1–3
minutes and about 1.5 GB of memory; `gen_route_test.py` runs as many processes as free memory allows
(`navpaths.emu_procs()`, override with `EMU_PROCS`).

## Status (2026-12-30)

- Format: blocks, nodes, links, turn costs, bans, level-1 members and instance groups are decoded. The
  firmware converter output matches the decoder on 380 blocks.
- Emulator: the radio's route process runs to the finished route. On 39 trips with the original map, the
  hierarchy router gives the radio's route on 38; the last one is an exact cost tie.
- Generator: Tortosa (5 sub-tiles, 98 blocks) is generated from OSM, with block halos (copies across block
  borders, as on the card). All blocks pass the firmware converter. On 21 random trips (seed 2, drawn on the
  current generated graph) the emulated radio finishes all 21; 20 are link for link the reference router's
  route, with the same length to the unit (f2 units, destination link half). Open: on 3 of them the radio's
  time is 3–9 s lower than the reference's on the same path, and on one the radio takes 758 s where the
  reference finds 663 s. The river crossing in Tortosa now goes over the town bridge as on the card (1054 s;
  without halos 3780 s by Xerta).
  The reference router uses the radio's time model (see `procnav_emu_README.md`, "Route time").
  - The reference router follows two rules of the radio: detail links only in the blocks the radio loaded
    (read from the emulator, as `route/hier.py` does for the original map), and no link used twice in a route
    except to turn round on it at once.
- The radio's route list is a linked list (`rcalc/route_list.py`); with both start directions it holds one
  route per direction.
- Open:
  - Some blocks drop real roads to keep the original block size. The fix is to resize blocks, which changes
    their keys in sections 1/2/3, in other tiles and in `map/*.tci`.
  - Long trips out of the regenerated area (`gen/gen_long_test.py`: default origin to 6 town centres around
    it) all finish (states up to (9,9)) and none jumps (no route element far from the previous one).
    - The radio's routes on the generated set: Ulldecona 2700 s, Móra d'Ebre 3332 s, El Perelló 3025 s,
      Sant Carles 2433 s, L'Ametlla de Mar 2721 s, Amposta 1851 s (1656 s without halos: open).
    - On the original map: 2159, 1986 (that route ends about 10 km short of the town hall), 2093, 2089, 3082
      and 1619 s.
    - What made them finish:
      - turn codes (node record `0x01`, `gen/turncodes.py`): without them state 9 ends in 7;
      - level-2 courses over the new level-1 links (`gen/level2.py`);
      - correct level-1 parents (list 2, see `docs/sd_map_format.md`): kept card links carried the card's
        level-1 numbers after the main blocks were renumbered, and the radio jumped 20–35 km.
    - `check_groups.py` now also checks lists 2/3 against the card's rule (no violation on the whole card
      area; about 1,600 on the set before the fix; none now).
  - New roads that run along kept original links are dropped, also when they run along several in a row
    (the card never has two roads in the same place). A duplicate next to Sant Carles took the level-1 role
    from the kept road and made the radio go round by the delta.
  - Level-1 fringe: the old level-1 links of the regenerated main blocks that have instances in blocks
    outside (136, 244 km, with 1,852 detail members) are kept as on the card, so those instance groups stay
    as they were. The same holds for kept level-1 copies/externals (124, with 671 detail members): their
    members stay out of the new level-1 network and keep them as parent. `check_groups.py` on the generated
    set:
    - 10 copies/externals named by no own link (0 on the card);
    - class mismatches 5 (as on the card);
    - copy length and one-way mismatches 0;
    - 6 externals with two local nodes (0 on the card, which stores such a link as a copy).
  - Instances (copies and externals) are planned as on the card: every instance of a link lists all the others
    by neighbour index, so all the blocks that hold one must be neighbours of each other. The generator keeps
    the owner, then the instances at the block's own nodes, then the rest, and leaves out an instance whose
    block is not a neighbour of all the earlier ones. A link with both ends among a block's nodes is stored
    there as a copy.
  - Level-1 externals list members too (card rule, see `docs/sd_map_format.md`): the instances of their detail
    links in the children of their own main block.
  - **Copies across block borders.** On the card, a link near the border between detail blocks is stored as
    owner in one block and as a full copy, with both nodes, in the neighbouring blocks. For example, a link at
    the Tortosa bridge (`nav29317` page 1900544, link 32) has copies in three other blocks. The radio uses
    detail roads only in the blocks it selects, so these copies let it cross a block it did not load. Without
    them a short trip across the Ebro in Tortosa took 3718 s by the bridge at Xerta (original map 916 s through
    Tortosa); with the generator's halos it takes the town bridge (1054 s on the generated roads).
    What is known about the card's copies (3 files around Tortosa):
    - kinds: 6 = copy touching own nodes, 7 = external at an own node, 4 = copy beyond (halo), 5 = external at
      a halo node; in this order after the own links;
    - with its copies a block is one connected network (346 of 351 blocks; 206 of them are several pieces
      without); copies come from sibling blocks and from blocks of other main-road areas alike;
    - all the blocks holding instances of one link are neighbours of each other (the generator now plans
      externals so: "externals with two nodes" 80 → 6, duplicate instances 18 → 10);
    - level-1 links list copies and externals as members too (6,422 of 26,815 members).

    The card's compiler rule is not known (it is not in the firmware). `block_halos` takes, for every block,
    the links of mutual neighbour blocks on shortest routes between two of its border nodes (up to 120 s),
    ranked by the time they save against the same trip inside the block alone (no trip inside = first), plus
    the paths that join the pieces of its own network; at most 25 % of the block's own links. This gives about
    the card's amount. Ranking by the trip's own time instead left the only bridge across the Ebro in Tortosa
    out of a dense block's halo.

    **What made halos work** (found by tracing the radio, `rcalc/route_probe.py`):
    - State 9 builds the route list by walking from the start along the search labels (walk `0x2a36f8`;
      label = cost to the destination and next link). If the start link has no label, the walk reports
      `0x22400150` and state 9 ends in 6.
    - The last detail search (5th call of `0x2f8108` on these trips) starts from seeds: the destination link
      and the detail links that come down from the level-1 route, read from the level-1 links' member lists
      (list 3). Its item list (`sp+0xc80`) shows the seeds; with a missing seed the search ended before the
      start's cluster.
    - The seed was missing because a level-1 **external** listed detail **copies** as members. On the card
      (24,000 members, no exception) owners and copies (kind 0/4) list owners and copies only, externals
      (kind 5) list externals only, and there is no kind 6/7 at level 1. So a main block whose children hold
      a copy of a member holds the level-1 link as a copy (kind 4, both nodes, the owner's record, list 3/4,
      list 2 = level-2 parent, no shape). `gen_region.py` now does this, and writes level-1 externals as
      kind 5.
    - Blocks that share a node must be neighbours (section 3), or neither can hold the other's link at that
      node: the node is a dead end and the search can be shut in (a trip with no route). The generator moves
      such a link to a block that is a neighbour of all the blocks at its ends (57 moved, 15 nodes left on the
      Tortosa set).
    - `NOHALO=1` leaves the halos out; `HALO_ONLY`, `HALO_OWNERS`, `HALO_LINKS` keep part of them (bisecting).
  - The reference router has no level 1: on one of the 21 short trips the radio now crosses an unloaded
    block on a kept level-1 link (802 s) and the reference router, limited to loaded blocks, takes 835 s.
  - Not done yet: names and address search (LID), display map, guidance sections 6/7/9, POIs.
  - Car test only after all of the above, on a copy of the card.
