# Plan: Iberia map from OSM

State at 2027-01-01, for whoever picks the work up next. Read `README.md` (Status), `../docs/sd_map_format.md`
and `../docs/procnav_emu_README.md` first.

## Goal

A full Iberia road map (Spain, Portugal, Andorra, Gibraltar) generated from OSM that the radio routes on as well as
on the original card. Build the full map (`gen/gen_iberia.py`) only when the bench below is solid. `gen_iberia.py` runs
one chunk at a time: on this machine's 19 GB RAM it fits with `VAL_PROCS=2` (and `VAL_TRIPS=3`); raising WSL memory is
not strictly needed. Chunks run sequentially and read `gen_region.py`/`level2.py` from disk for each chunk, so never
edit generator files while a multi-chunk bench or a full run is in progress.

## Bench (how every change is judged)

Paths are relative to `$OPELNAVI_DATA/work`; `G` is this folder.

```
python $G/gen/bench.py init <d> card bench/plan.json
mkdir -p <d>/osm && cp -l cbench/osm/*.pkl <d>/osm/
python $G/gen/bench.py gen <d> cells 6 7 10 11 12 16 19 20 21 22 48 49 50 51 52 53 54 103 > <d>_gen.log   # ~45 min
(cd <d> && python $G/gen/bench.py trips . battery.txt 4 && python $G/gen/bench.py trips . all11.txt 4) >> <d>_gen.log
```

- Always build from the card in plan order. A bench built on an older generated tree inherits its seams.
- `cbench/osm/*.pkl` are the OSM inputs of every bench. Keep `cbench`. Reference benches (all built from `card` in plan
  order with `cbench10/osm/*.pkl` inputs): `cbench10` (commit 57dd36e baseline, 45/45 + 11/11 trips), **`cbench11` (current
  code, 45/45 + 11/11 trips, better level-2 f2)**. `cbench12`–`cbench14` were later experiments that failed 4 trips into
  Valencia-Nord (kept only for diagnosis, do not use as baselines).
- One chunk (blocks only): `init` a new dir, copy that chunk's pkl, run `gen <d> cells N` (1–3 min). Trip results on a
  partial rebuild over another tree inherit that tree's seams; `bench.py` trips on it are indicative only.
  Note: to reproduce a bench's chunk N byte-for-byte, run its preceding chunks in plan order first (e.g. `6 7 10`, not
  `10` alone on the card: verified byte-identical `.dat` files for `cbench11`).
- `bench.py` prints km correctly now (`elem_length` is in f2 units, multiplied by 2.389 m); in `cbench10`/`cbench11`
  logs printed before this fix the `km` column was f2-units/1000 (multiply by 2.389 for real km).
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

1. **Level-2 f2 still has outliers (better in `cbench11`, not solved).**
   - Owner level-2 links `f2` vs the card (`cbench10` → `cbench11`): `<0.5×` 127 → 66, `>=2×` 96 → 46, `1.25–2×` 144 → 102,
     `0.8–1.25×` 5,144 → 5,269; links of ≥1 km over 1.25× went 93 → 71, but ≥1 km under 0.5× went 5 → 10.
   - Level-1 owner `f2` now equals the sum of its `list 3` members' `f2` (`s3mem`), consistent by construction.
   - `344064:125` (Sant Cugat, card `f2` 1412 m): in `cbench11` it reads 1412 m only because its course **failed** and
     `level2.build` kept the card's `f2` (dropping regenerated-area members; `level-2 owner without own members` rose).
     Root cause: on the card its two level-1 members (172 f2 492 m, 171 f2 920 m) are separated by a ~1.8 km junction area
     that is in no member list (detail links there have `f1=0x6014` and empty `list 2`), and the physical curve lies
     outside chunk 10's `inset` detail blocks (in outer block `nav29779:655360` of chunk 13, whose roads are not in the
     level-2 planner's `links` graph). `guide_of` bridged that gap with a straight chord and `course()` forced one detail
     walk over it.
     Also `split_guide_gaps` at 100 m cuts single straight 117–324 m member links into separate sub-runs.
     Next step to try: split guides only at breaks **between member polylines** (`chains` from `guide_with_chains`, gap
     between one member's end and the next member's start >40 m, never inside a member) and verify courses do not fail.
     **Caution**: `cbench12` (course chain jumps + `s3mem`) failed 4 trips into Valencia-Nord; find why before reusing jumps.
   - Big warning from `cbench13`/`cbench14`: computing `l1f2` over ALL `members` (including `0x2000` slip roads) instead of
     only `s3mem` gave the best `<0.5×` count (18) but made the same **4 trips into Valencia-Nord** (`Xativa`, `Cuenca`,
     `Requena-aj`, `Madrid-Atocha`) fail `9 → 6` with `0x22400150` (start link unlabelled, `cost=-1`, in the final `L*0`
     detail search — seeds from level-1 `list 3` did not reach the start's loaded detail cluster). Also saw this in
     `cbench14` with plain `level2` course() without chain jumps. Keep `s3mem` for `l1f2` until that interaction is understood.
2. **Buñol → Valencia 1.41× (cbench11), 1.39× (cbench10); Ronda 1.68×, Tolosa 1.26× (cbench11), Girona → Vic 1.32×.**
   - Buñol: the level-1 route goes north via Llíria (~50 km longer in level-1 terms) instead of straight along the A-3.
     Tracing level-1 expansions showed link groups expand (via copies), but the search reaches nodes whose copy instance
     in a loaded main block has **fewer arms than the owner's node** (seen node with 4 arms vs 16; level-1 copy nodes are
     planned in `plan1`/`copy1` without the detail loop's "copy nodes hold every link of the node" completeness check).
     `check_groups.py` on the whole `cbench10` tree also found non-owner group links and copy-node arm mismatches.
     Snapping `ibe_trips.py` at the interchange point itself lands on a 905 m `highway=service` dead-end (`f1=0x400`, end node
     1 arm) and fails `9 → 6`; use town centres (`Bunol-ayto`) for bench trips (as `battery.txt` does).
   - Ronda → Algeciras: 167 km against the card's 116 km (route climbs to level 2 later and detours, not only class).
     `A-397` is `primary A-3xx`, class 1 on the card: calibration shows `highway=primary` with `ref` `A-3xx` (`A-364`,
     `A-374`, `A-375`, `A-384`, `A-394`, `A-397`) is ~100 % class 1 on the card (>150 km checked), whereas `A-1xx` and `A-4xx`
     `primary` are class 2. Adding `primary A-3xx` → `0x11` gave Ronda 1.58× in benches that also had the 4 Valencia
     failures; it is a clean isolated candidate for the next bench once courses/level 1 keep all trips finishing.
   - Tolosa 1.26× and Girona → Vic 1.32× (was 1.22× in `cbench10`): check after level-2 course cleanup.
3. **Tortosa validation leftovers (unchanged from `57dd36e`).**
   - Converter 1849/1849; radio finishes 21/21, 18 same path, 1 exact cost tie, 2 different (`28619->29158`, `28994->8366`,
     same seed-2 draw since graph/routes for those links stayed identical); time −3..+55 s on identical paths is 0.0 u.
   - 3 s gaps are a reference-router turn-arm-count limit at nodes with extra service/pedestrian arms (`gen_route_test.py`
     counts `by_node` graph links instead of the block node record's arms, and ignores restricting list-0 attributes in
     its `crossing()` counter).

## Recent results (cbench10 → cbench11, this commit)

Changes (`gen_region.py`, `level2.py`, plus tooling fixes `l1_scc.py` and `bench.py`):
- Level-1 `f2` = sum of the `f2` of its listed `list 3` members (`s3mem`): `s3mem` leaves out `f1` bit-13 (`0x2000`)
  junction-area detail links on chains that have other members (card rule: 0 of 8,526 card list-3 members carry bit 13;
  `f2` = sum of listed members' `f2` on 1,101/1,101 card owners checked). Topology and the pocket check keep full
  `l1links` unchanged; `list 2` stays the inverse of `list 3` (`l1of` over `s3mem` and the existing `list 2 from list 3` pass).
  This removes `cbench10`'s contradiction where listed members were zeroed in `f2` and `f2` collapsed to 2.4 m.
- Level-2 courses: `hub` try uses `ends_at` with `PEN` (soft preference for nearby hubs within 250 m instead of forcing
  hard hubs with near-zero cost); `Detail.path` skips track links (`f0 & 7 >= 6`); `course_whole` splits guides at >100 m
  point gaps joined by `(None, False)` jumps (known drawback: see open problem 1, some single straight links >100 m split).
- Tooling: `l1_scc.py` read list-4 neighbour index `n` 0-based (`nb[n]`); fixed to 1-based `nb[n-1]` (verified 7,704 vs 78
  owner length matches on card). `bench.py` km print now multiplies `elem_length` by 2.389 m (f2 unit length).

## Recent results (cbench9 → cbench10)

This round added the merge_links fix, the fitting stall rule, the junction-area bit (f1 bit 13) and level-1/level-2 f2 without junction members:
- Manises 1.28 → 0.78.
- Alzira 1.30 → 1.11.
- Requena 1.27 → 1.12.
- Valencia trips 3–40 % cheaper.
## Recent results (cbench9 → cbench10)

This round added the merge_links fix, the fitting stall rule, the junction-area bit (f1 bit 13) and level-1/level-2 f2 without junction members:
- Manises 1.28 → 0.78.
- Alzira 1.30 → 1.11.
- Requena 1.27 → 1.12.
- Valencia trips 3–40 % cheaper.
