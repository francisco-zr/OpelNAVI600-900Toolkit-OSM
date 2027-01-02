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
| `route/` | PC routers that reproduce the radio: `card_graph.py` builds the card graph; `routers.py` holds Card (turn costs, U-turns, conditional bans) and OSM; `hier.py` is the level 0–3 hierarchy router; `radio_settings.py` reads the radio's registry (route settings) |
| `rcalc/` | the radio's own route calculation run in the emulator (`tools/emu/procnav_emu.py`): `conv.py` (block converter `0x18d6e4`), `rdb_emu.py` (route database cache), `rcalc_run.py` (`radio_route`), `exp_modify.py` (run on modified files), `blockset.py`, `hier_batch.py` and `batch_report.py` (validation batches), `route_probe.py` (why a route list fails: report codes, route walk, labels), `ann.py` (annotated disassembly); after the route: `ri_emu.py` (route interface and route info threads), `mdb_emu.py` (map database), `pos_emu.py` (positioning), `guide_emu.py` (guidance threads), `guide_chain.py` (the whole chain; `--drive` moves the car along the route under guidance) |
| `gen/` | OSM → road blocks: `osm_extract.py`, `osm_cells.py` (splits country extracts into 0.5° cells), `gen_region.py` (generator), `gen_iberia.py` (the whole region, chunk by chunk), `gen_fit.sh` (repeats until every block fits), `blockmodel.py` (block ↔ model encoder), `blockio.py`, `fringe.py` (joins regenerated and original blocks), `conv_gen.py` (firmware converter on generated blocks), `gen_route_test.py` (emulated radio against a reference router), `check_groups.py` (offline check of list-4 instance groups) |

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

### The whole region

`gen_iberia.py` generates every main block of the IBE region, in chunks of about 300 detail blocks along a
Hilbert curve, each chunk on top of the ones before. It works on a copy of the card's road files and display map
(`WORK/tree`, used through `OPELNAVI_RNW`), so gen_region.py takes the blocks around a chunk as earlier chunks
left them. After each chunk it copies the chunk's files into the tree, logs the blocks relink.py moved (the
plan names main blocks by their place on the card, `WORK/moves.json` translates them), runs conv_gen.py and
check_groups.py, and runs a few emulated trips on a snapshot of the tree while the next chunk runs.

```bash
python3 osm_cells.py $OPELNAVI_DATA/work/cells spain-latest.osm.pbf portugal-latest.osm.pbf \
    andorra-latest.osm.pbf gibraltar-latest.osm.pbf                 # about 4 min, 4 GB
python3 osm_cells.py $OPELNAVI_DATA/work/cells --add canary-islands-latest.osm.pbf   # Geofabrik: africa/
python3 gen_iberia.py plan $OPELNAVI_DATA/work/ibe 300             # 2056 main blocks -> 105 chunks
python3 gen_iberia.py run $OPELNAVI_DATA/work/ibe $OPELNAVI_DATA/work/cells   # resumes; one runner at a time
python3 gen_iberia.py status $OPELNAVI_DATA/work/ibe
```

The state is kept by main block; failed chunks run again each time the runner starts. A chunk takes 1–4 minutes
(gen_region.py retries budgets in-process instead of exiting with rc 3) and up to about 4 GB (`GEN_MEM_GB`
caps it). `VAL_TRIPS` / `VAL_PROCS` set the sample trips per chunk.

Problems that only showed at this scale, and how they are handled:
- blocks without links have no section 5: the model reads them as empty, and `encode` sets a section's mask
  bit when the generator fills it;
- a block holds at most 1023 links (10-bit link numbers): main blocks over 1000 instances get fewer level-1
  links, and a detail block over 1023 gets a lower own-link cap (`caps.json`) and is generated again;
- a cell is given to a block only if the whole cell lies in the block's coordinate range (small blocks in
  dense towns are about 600 m across), so every node is storable;
- list 0 type `0x8071` (time domain with a condition) names an object in the name heap like `0x71`; kept card
  links lose their time-domain records in regenerated blocks (a stale offset stops the firmware converter in
  `time_counter.cpp`).
- level-2 links (`nav00001.dat`): copies (kind 4) are rebuilt as well as owners, since each lists the
  members in its own level-2 block's area (an untouched copy named level-1 links 60 km away). A course is
  retried with wider ends and a wider corridor. A link with no course drops its members in our blocks instead
  of keeping stale numbers. A course runs between the link's two nodes, so the owner and each rebuilt copy get
  the same whole course; each instance lists, and counts, only the level-1 links in its own level-2 block's
  area:
  - length (f2): the card's rule is the sum of the members of all instances (owner and copies), leaving out
    second-carriageway members (`0x4000`) and level-1 copy instances (`0x400`, externals included): 5,538 of
    5,541 level-2 links on the card (4,703 without leaving out copies). Every owner and copy counts: rebuilt ones
    with their new members, the others with the card's. Added: the course's links in areas where the link has
    no instance. With the owner's part alone the A-22 east of Huesca was 4 km instead of 13; counting whole
    courses, the A-3 between Requena and Buñol (owner and copy) was 39 km instead of 15; counting copy
    instances, a C-32 link whose copy lists the copy of the owner's member came out twice its length;
    counting only rebuilt copies, a link east of Lleida whose owner lists level-1 copies (and whose copy,
    not rebuilt, the owners) was 590 m instead of 17 km. A course that crosses a level-1 link twice lists it once;
  - courses use no service roads (`f1` bit 10; 3 of 243,460 level-1 members on the card). A level-2 node on
    one carriageway of the A-23 near Nueno, where the card's dual road ended and OSM's motorway goes on: the
    northbound course left it over a 432 m service road, which went onto level 1, and Jaca → Huesca cost 3 times
    the card's (now 0.91). A course over only part of a kept level-1 link (or kept instance) is planned again
    without it; the card's 84 m link at Elgoibar (level-2 196608:80) had come out 4.6 km long. "Part" is by
    length (under three quarters) and per carriageway: a dual kept link lists both carriageways and a course in
    one direction runs over one; counted over both, every dual kept link was partial and courses were moved
    onto local roads beside the motorway. `L2_DEBUG=page:link` logs the course of one level-2 link; The last try takes
    ends within 400 m (a carriageway can pass a level-2 node 200 m away: the N-I at Andoain had no course);
  - list 2 of a level-1 link (its level-2 parent) is set only by the instance in the link's own level-2
    block. Set from any instance, the A-3 links east of Requena took their copy's number in the neighbouring
    block, which in their own block names a link near Teruel: the radio, coming down to Requena from
    level 2, got onto level 1 only at Utiel (central Requena → Valencia-Nord about 8,000 instead of 3,400);
  - a course over a kept level-1 instance (a copy or external of an outer main block's level-1 link, whose
    members are detail links of our blocks) lists that instance, as the card does (`0x4f8`: copy 248). Those
    courses had found no level-1 link there, and the A-3 link east of Requena was left with no member and
    length 0 (chunk 20: detail links of level-2 courses outside level 1 87 → 11).
  The nodes around the two ends of a short level-2 link are the same ones:
  each belongs to the end it is nearer, or the course came out empty (56 m links near Zarautz had none).
  `L2_DIAG=1` logs how far the walk gets for every link without a course;
- all member chains at a level-2 node end at one level-1 node (`level2.junction_alias`, see
  `docs/sd_map_format.md`), also when the chains lie in different main blocks: the node is then on the border
  of both, as on the card. Without this the radio left motorways one junction late (Girona Sud) or joined
  them one junction early (L'Aldea), and at Huesca's A-23/A-22 junction (chains of two main blocks 800 m apart)
  it could not turn from one level-2 link to the next (Zaragoza → Huesca 1.31 times the card's cost, then 0.91);
- level 1 must be strongly connected: the radio searches it from both ends and does not drop back to detail, so
  a level-1 node that cannot be reached from the rest of level 1 (or cannot reach it) ends the search with no
  route (state 9 → 6, no speed lookups at all). One-way pockets came from one-way streets whose way back is not
  level 1 (Valencia: Colón/Xàtiva; every trip to Valencia-Nord failed on the full v5 map). Level-1 links whose
  nodes do not both reach, and are reached from, the chunk's outer border are left out (`L1_POCKETS=0` keeps
  them); links of level-2 courses and kept card links stay;
- a level-2 block that outgrows `MAXUSED_L2` (our level-1 courses list more members than the card's) loses
  every other shape point (list 5) of its links with the most, until it fits; shape points carry no cost
  (Iberia: `nav00001:524288`, shared by many chunks, went 108 bytes over). With no shape points left it may
  use up to `L2_MAX` = `0xf000` (chunks 50/51: `0xe450`): the loader reads a block up to its used size rounded
  to 4 KiB pages, so that is the 15 pages of the card's largest block;
- a main block may end up to `MAXUSED_L2` (the card's largest block) at writing: it passes each round below
  `MAXUSED` and then grows a little as instance groups are closed, which the size retry (detail budgets) cannot
  undo (chunk 61: `0xe15c`). If it goes over even that, the next attempt keeps it that much further below
  `MAXUSED` in the rounds (`main:` entries in `factors.json`; chunk 52: `0xe63c`). An outer block rewritten for
  its instance groups has nothing to trim and gets the same limit (chunk 21);
- a duplicate instance left without list 4 gets `f1` bits 11–12, so the search never takes it: a copy or external
  with no owner entry stops a route in state 9 (`0x183a14` reports `0x21800402`). `gen/fix_orphans.py` patches
  trees built before this;
- in blocks of several countries (Andorra, the borders) every new link gets a list-0 country record 29,
  as on the card; without it the radio's route stopped in state 9 (`0x21800116`);
- a level-1 link whose end lies beyond its main block's coordinate range (more than 32767 units from the
  centre) goes to another main block of its members, or is left out of level 1 (one in all Iberia);
- kept level-1 links end at the kept detail node nearest the card's level-1 node, and kept level-1 instances
  attach to any level-1 node at that place (fewer copy-node mismatches at chunk seams). The place is where the
  outer blocks hold the link's instances (over a tree built by older code, the main block's own nodes may lie
  elsewhere). At a grade-separated junction the card's level-1 node is no detail node (it sits at the junction
  centre, the member chains end some hundred metres before it): with no kept detail node within 30 m the link
  ends at any detail node within 15 m, else at a level-1 node of its own at that place; the new network's
  level-1 nodes within 60 m of such a node join it (west of Requena the card's node lay 15 m from the new
  roundabout's nodes, the kept link ended alone there and Requena → Valencia-Nord climbed 25 km the wrong way).
  Level-1 links that are loops (a ramp back to its own junction) are left out: the card has 10 in 10,750.
  Level 1 is pruned once, with the kept and forced level-1 links counted at the nodes; an older first prune
  without them dropped every road that met level 1 only on a kept link and every piece under 5 km.
  Tertiary roads without a number are class 5, but the card has a third of them in class 3: the streets that
  carry level 1 through a town (Requena: Calle Constitución and Avenida General Pereyra, class 3 level-1
  members between the N-III and the CV-3951). Level-1 dead ends go on over them, both ways, to the nearest other
  level-1 node within 2.5 km, and those on level 1 become class 3 (chunk 19: 463, +8 % level-1 links). Without
  them the numbered roads ended at the town centre and were pruned back; the search comes down to the start
  from level 2 (`docs/sd_map_format.md`), found no level-1 way into central Requena from the A-3, and came down
  25 km west at Utiel (Requena → Valencia-Nord 2.9 times the card's cost, then 1.01). Taken as candidates
  outright they kept whole street grids (chunk 103: 8,255 level-1 links against 4,431; a main block no longer
  fitted).
  Level-1 joining (`connect_l1`) sees level 1 as the radio will: a kept link or a kept instance is one edge
  between its ends (a road meeting it half-way reaches no level-1 node there), and only nodes shared with the
  blocks outside the chunk lead out, the same test as the one-way pocket check after the links are built.
  Links over both carriageways and the joined level-2 nodes are planned again in every fitting round, on the
  level-1 links of that round, and a junction the cuts of such a link cannot follow (two exits of one
  carriageway nearest to the same node of the other) joins the nearer end of the link. Before, the pocket check
  dropped 38 level-1 links in chunk 19 and 120 in chunk 103 (Marbella: 41 level-1 nodes behind an exit from the
  second carriageway could be left but not reached); now none. Statistics of the fitting loop describe its last
  round (they were summed over the rounds). `POCKET_LOG=1` logs dropped pocket links, `POCKET_DUMP=file` saves
  the level-1 graph at the check. Taking the chain ends
  instead cut level 1 at chunk seams: on v5 the Valencia area had 975 level-1 dead ends against 5 on the card,
  and the A-3 at Requena-east was cut between chunks 19 and 20;
- a node that several blocks store (a kept link and its kept copy in a neighbour) is one graph node when the
  places agree within 1 m. Each block stores coordinates in its own grid, so the same node differs by a few
  1e-6 degrees: matched exactly, the owner and a kept copy of the A-3 east of Requena each had a node, the new
  road joined the copy's and the motorway was cut both ways (Requena → Valencia-Nord 2.9 times the card's time,
  then 1.09);
- seams with card blocks: a card node with a complex junction (node record `0x21`, section 7) that our
  side of the seam lacks can stop a route with `0x2280001d` (search state 8 → 11, `0x186cd0` reads node
  `+6` = 0). This only happens between generated and original blocks, so it goes away once the region is
  fully generated. Generated blocks write no section 7, and the converter drops `0x21` records without it.
  `CX_NODES=1` is an experiment and is off;
- `merge_links` joins two links at a node only when the node has just those two. It read each node's links from a
  copy made before the loop, so once a merge had replaced two links the node still listed the old ones: a node
  with three links seemed to have two and was merged through. South of Ronda the A-397 splits into two one-way
  carriageways; the two-way road became a U-turn from one carriageway into the other and ended 30 m short of the
  split (Ronda → San Pedro 4595 s against the card's 1760 s, then 2310 s). `tests/test_merge_links.py`;
- the level-1 fitting loop removes links from a main block that is too big, and `connect_l1` put back the ones
  that joined islands to level 1. Chunk 103 then kept 4,988 level-1 links from round 5 to 39 with a block 7 %
  too big and failed. Once a round changes nothing, the links removed for size stay out of the joins and their
  islands are dropped (converged in round 10);
- links inside junction areas: roundabouts and slip roads get `f1` bit 13, as on the card, and a level-1 link's
  f2 leaves them out (`mem_f2`; `docs/sd_map_format.md`). The search costs level-1 and level-2 links by f2, so
  counting the ramps made every change of road at level 1 and 2 too dear (San Pedro: level-2 link 276 1022 m →
  76 m, card 45 m). The card counts some slip roads (a motorway ramp to another junction's roundabout), so some
  short level-2 connectors now come out too short (chunk 103: 17 level-2 links under half the card's length,
  against 3; 10 over twice, against 20);
- road classes: OSM's highway class and road-number prefix do not give the card's class road by road (`primary`
  with an A- number: 38 % class 2, 34 % class 1). The A-397 Ronda – San Pedro is class 1 on the card and class 2
  here, and costs 1.7 times the card's time over the same 7.5 km; Ronda → Algeciras stays about 1.7 times the
  card's.

`gen_fit.sh` sets `PYTHONHASHSEED=0`, so the same input gives byte-identical blocks. One emulated route takes 5–20
s and about 1.5 GB of memory; `gen_route_test.py` runs as many processes as free memory allows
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
  - The reference router follows three rules of the radio: detail links only in the blocks the radio loaded
    (read from the emulator, as `route/hier.py` does for the original map), no link used twice in a route
    except to turn round on it at once, and fewer crossings between restricted roads (service, pedestrian) and
    the others before a lower cost (`procnav_emu_README.md`, "Crossings count before cost").
- The radio's route list is a linked list (`rcalc/route_list.py`); with both start directions it holds one
  route per direction.
- Iberia (2027-01-02): the generator runs chunk by chunk over the whole peninsula (`gen/bench.py`,
  `gen/gen_iberia.py`). On the 18-chunk bench built from the card (`cbench21`, commit `3c9da6a`), all 56 mainland
  trips finish (45/45 and 11/11, 55 of them identical to `cbench19` and the 56th 3 s slower at 0.97×) and all 5
  Ibiza check trips finish (Ibiza → San Antonio in 1,662 s vs card's 1,755 s; previously failed `9 → 6`), most
  within 0.8–1.2× the card's time. A level-1 link's `f2` equals the sum of its `list 3` members' `f2` (`s3mem`
  leaves out junction-area `f1` bit-13 links), level-1 owners avoid class 5/6 links as on the card (reclassed to
  class 3), level-1 bridge copies join small disconnected level-1 node islands inside each main block so the
  one-main-block `D1` search reaches `list 2` externals (without them, changing `level2` courses broke 4 trips
  into Valencia-Nord; exact trace and fix in `PLAN.md`), level-2 `f2` outliers shrank against `cbench10` (`<0.5×`
  127 → 66, `>=2×` 96 → 46, `1.25–2×` 144 → 102), the eight `primary A-3xx` refs that are class 1 on the card get
  class 1 (`A3_CLASS1`), level-3 link `f2` is resynced to rebuilt level-2 `f2`, level-1 `list 2` of member links
  follows the card's level-2 `list 3` inverse rule, and sea-separated islands (no non-ferry road to outer blocks)
  keep their own level-1 network instead of being pruned off mainland `'OUT'`. The full map is not built yet.
  Open (details, exact traces and failed experiment pitfalls in `PLAN.md`):
  - some level-2 `f2` remain outliers and `344064:125` failed its course (kept card's `f2`); `chain40`, `bwfix`
    and `onec` (`seq_of` single course) improved format/proxy metrics but worsened real trips in isolated A/B
    and were rejected;
  - Ronda → Algeciras 1.57× (8,743 s, 166.5 km — big detour in km), Buñol → Valencia 1.41× (3,591 s vs 2,554 s;
    takes an `L0 → L1 → L0` route that stays on L0 streets past the A-3 entry and climbs to L1 near `-0.705`
    going north via Llíria on level 1), Tolosa → Donostia 1.26×, Girona → Vic 1.23×.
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
    from the kept road and made the radio go round by the delta. A new node that had such a road keeps its
    other roads and joins the kept node within 20 m: north of Requena the CV-3951 leaves a roundabout, its
    first 15 m were dropped, and the roundabout was left 7 m from the kept road to the A-3 (378–542 such
    joins per chunk; Alzira → Xàtiva 2.31 → 1.32, Albacete → Xàtiva 1.46 → 1.00).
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
  - Chunk seams and kept links (found on the Jaca–Huesca A-23, Monrepós pass; `check_groups.py` checks the first
    two, the card has no exception):
    - node arms carry the link's kind in bits 10–11 (copy `0x800`, external `0xc00`), and a block's own links
      come first. Kept original links whose card record is a copy (kind 4/6) are stored among a block's own
      links; they had arms without `0x800` (about 500 per chunk) and came before the own links;
    - kept original copies/externals (`fr_no`) stand at the graph's node for their place (`fc`, the one node per
      place of the kept links). Named after their own block, they got a second node at the same place, a copy
      was alone on its node, and Monrepós → Nueno went round by Jaca, Pamplona and Zaragoza (19,955 against 375);
    - a link of another block whose two ends are both nodes of a block is stored there as a copy, in detail and
      at level 1 (card rule). As an external it holds one node, and the block's other node lacked the link: a
      level-1 copy at Sabiñánigo lacked the street into the town. A copy whose nodes cannot be completed stays
      an external. `L1_NODE_DEBUG=lon,lat` logs the level-1 instance planning at a node.
    - the nodes of the card's copies of kept level-1 links (kept as they are in a generated main block) get
      externals of the new level-1 links there, as the nodes of new copies do: a copy east of Sabiñánigo stood
      alone on its node, without the three new links of the owner's node;
    - level-1 joining (`connect_l1`) uses service roads only for islands it cannot join otherwise (chunk 52:
      29 service roads on level 1 → 13; the card has 3 in all).
    - the card leaves short detail pieces at a level-1 node out of member lists (at the A-15's Andoain junction the
      members of the two level-1 copies end 65 m and 195 m short of their node). A kept level-1 link or instance
      keeps those pieces too (up to 300 m from the member chain's end to the instance's node), as detail links
      inside its span: no new level-1 link over them. Without them the later chunk's network had a 250 m gap in the
      motorway at the seam with the earlier chunk, and level-2 link 196608:153 ran over local roads (4.1 km, card
      1.4 km; now 1.5 km);
    - level-1 loops are left out also on level-2 courses (both ends are one level-1 node). Kept there, three
      carriageway pieces at the same node added 259 m to that link's copy.
    - Left: copies whose node lacks a link because the group-neighbour rule refused the external (about 27
      per chunk, mostly short urban streets), and detached duplicate instances keep their (closed) arm.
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
