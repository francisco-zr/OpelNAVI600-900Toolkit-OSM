# Plan: Iberia map from OSM

State at 2027-01-01, for whoever picks the work up next. Read `README.md` (Status), `../docs/sd_map_format.md`
and `../docs/procnav_emu_README.md` first.

## Goal

A full Iberia road map (Spain, Portugal, Andorra, Gibraltar) generated from OSM that the radio routes on as well as
on the original card. Build the full map (`gen/gen_iberia.py`) only when the bench below is solid. The full build needs
a lot of RAM: ask the owner first, because the WSL memory can be raised.

## Bench (how every change is judged)

Paths are relative to `$OPELNAVI_DATA/work`; `G` is this folder.

```
python $G/gen/bench.py init <d> card bench/plan.json
mkdir -p <d>/osm && cp -l cbench/osm/*.pkl <d>/osm/
python $G/gen/bench.py gen <d> cells 6 7 10 11 12 16 19 20 21 22 48 49 50 51 52 53 54 103 > <d>_gen.log   # ~45 min
(cd <d> && python $G/gen/bench.py trips . battery.txt 4 && python $G/gen/bench.py trips . all11.txt 4) >> <d>_gen.log
```

- Always build from the card in plan order. A bench built on an older generated tree inherits its seams.
- `cbench/osm/*.pkl` are the OSM inputs of every bench. Keep `cbench`. The latest full bench is `cbench10`.
- One chunk: `init` a new dir, copy only that chunk's pkl, run `gen <d> cells N` (1–3 min).
- One level-2 link's course: `L2_DEBUG=<page>:<link>` on `gen` (printed in `out/NNN/gen.log`).
- One trip: `OPELNAVI_RNW=<tree>/data/data/rnw/CCP/IBE python $G/gen/ibe_trips.py "A:lon,lat>B:lon,lat"`
  (`TRIP_DUMP=file` stores the route).
- The helper scripts used for the comparisons (level-2 f2 against the card, links around a point, bench log
  comparison, route print) are in `$OPELNAVI_DATA/work/scratch_backup/tools_2027-01-01`: `l2cmp.py`, `l1at.py`,
  `l2link.py`, `dlinks.py`, `cmpb.py`, `rprint.py`.

## Before a commit

- `python3 -m unittest discover -s tools/tests`.
- Tortosa: `gen_fit.sh`, `conv_gen.py`, `check_groups.py`, `gen_route_test.py <out> 21 2` (see `README.md`).
  Current result (2027-01-01): converter accepts all 1849 blocks; radio finishes 21/21, 18 same path as the
  reference, 1 other path of the same cost, 2 different (problem 4 below).
- After router or emulator changes: the 39-trip hierarchy validation (38 identical, 1 tie).

## Open problems, most important first

1. **Level-2 links far too long.** 68 level-2 links of 1 km or more are over 1.25× the card's f2.
   - Example: `nav00001` link 125 of the block at page 344064 on the card (the BCN block at Sant Cugat). The card gives 1412, ours 8182. It is rebuilt by chunk 10.
   - The card members are level-1 links 171 and 172 of `nav29792.dat:16384` (kind 4, the motorway).
   - Our course leaves the motorway for tertiary roads and a track, already on the first try.
   - Its ends are held to the nodes that earlier courses used (`hub`, fringe nodes of `nav29792.dat:49152`).
   - Look at `course()` in `gen/level2.py`: the `hub` try and `partial_kept`/`banned` in `course_whole`.
   - Check: rebuild chunk 10 alone and compare link 125 with the card.
2. **Buñol → Valencia 1.39×.**
   - Routes to or from the level-2 node at the A-3 Buñol junction (-0.7349, 39.4519; level-2 node 221) end in state 9 → 6, no route list.
   - The card has one level-1 node there. Ours are split into several nodes of `nav28437.dat:16384`.
3. **Tolosa 1.34×, Ronda 1.77×.**
   - Ronda is mostly road class: the card has the A-397 at class 1, ours is class 2. The card's class is functional and OSM tags cannot give it.
4. **Tortosa validation leftovers.**
   - 2 trips differ: start direction or roundabout.
   - 3 s gaps come from turns at nodes whose other arm is a service or pedestrian road. The radio's node record seems to count fewer arms than the geometry has. This is a limit of the reference router.

## Recent results (cbench9 → cbench10)

This round added the merge_links fix, the fitting stall rule, the junction-area bit (f1 bit 13) and level-1/level-2 f2 without junction members:
- Manises 1.28 → 0.78.
- Alzira 1.30 → 1.11.
- Requena 1.27 → 1.12.
- Valencia trips 3–40 % cheaper.
