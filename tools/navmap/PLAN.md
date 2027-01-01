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
- `cbench/osm/*.pkl` are the OSM inputs of every bench. Keep `cbench`. Reference benches (built from `card` in plan
  order with `cbench11`/`cbench10` `osm/*.pkl` inputs — the OSM inputs are identical): `cbench10` (commit 57dd36e baseline,
  45/45 + 11/11 trips) and **`cbench11` (`s3mem` + level2 soft hub/track ban/100 m guide split, 45/45 + 11/11 trips)**.
  Commit `22806db` adds `A3_CLASS1` in `gen_region.py` (only chunk 103 of the bench has `primary A-3xx`, and 103 is the last
  chunk of plan order): verified on `cbench15` (`cbench11` tree with only chunk 103 regenerated on an exact pre-103 base):
  45/45 + 11/11 trips, Ronda→Algeciras 9339 s (1.68×) → 8749 s (1.57×), no other trip changed. `cbench15`–`cbench17` and
  `cbench12`–`cbench14` (earlier failed experiments, 4 trips into Valencia-Nord) had their heavy trees removed to save
  disk after recording results in logs and `PLAN.md` (`_gen.log`/`_trips.log` kept). **Latest verified reference:
  `cbench18`** (`s3mem` + `A3_CLASS1` + level-1 class-5/6 reclass to class 3, 45/45 + 11/11 trips, Ronda 1.57×,
  Girona→Vic 1.23×).
- One chunk (blocks only): `init` a new dir, copy that chunk's pkl, run `gen <d> cells N` (1–3 min). Trip results on a
  partial rebuild over another tree inherit that tree's seams; `bench.py` trips on it are indicative only.
  Note: to reproduce a bench's chunk N byte-for-byte, run its preceding chunks in plan order first (e.g. `6 7 10`, not
  `10` alone on the card: verified byte-identical `.dat` files for `cbench11`).
- **Exact pre-chunk tree from a finished bench's `out/`** (lets you regenerate the LAST chunk N exactly in ~2 min instead of
  40 min, or build exact pre-chunk inputs): `bench.py gen` deletes and recreates `out/NNN` per chunk, so `out/NNN` is the
  exact write set of chunk `NNN`. Copy the bench's `tree`, then for every `.dat` in `out/<chunks >= N>` (plus `map/` files
  under `map/`) put back the file from the last chunk before N that wrote it (`out/<last_writer>`), else the original
  card file, else delete it; set `moves.json` to `moves[:idx_before_N]`. Verify all `current(mains)` of chunk N exist via
  `rnwdec2.is_block` and equal `gen.pkl['mains']` of `out/<N>`. `gen_region.py` reads input tree (`OPELNAVI_RNW`) read-only
  and writes all `.dat` to its `out` argument (it never writes to `OPELNAVI_RNW`), so two variants A and B can be generated
  into separate `out` dirs and copied into two trees on the same pre-chunk base for a clean A/B.
- **Partial trees have card gaps**: a partial rebuild with only chunks `6..22` over card has card's own blocks in chunks
  `48..54` etc., so trips in Andalucía/Basque Country trivially finish with the card's exact time (`ratio 1.00x`) — never
  read those as improvements. Compare only trips inside the regenerated chunks, or compare two trees built on the SAME
  partial base (A control vs B variant), or use full benches from card for trip verdicts.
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

1. **Level-2 f2 outliers and the fragile Valencia-Nord cascade (KEY blocker for level-2 course changes).**
   - Level-2 owner `f2` vs card (`cbench10` → `cbench11`): `<0.5×` 127 → 66, `>=2×` 96 → 46, `1.25–2×` 144 → 102,
     `0.8–1.25×` 5,144 → 5,269; ≥1 km `>1.25×` 93 → 71 (`>=1 km <0.5×` 5 → 10).
   - `344064:125` (Sant Cugat, card `f2` 1412 m): in `cbench11`/`cbench17` its course **failed** and `level2.build` kept
     card `f2` (false 1412 m while dropping regenerated-area members; `no course` lines across 18 chunks = 116).
     In `cbench16` (member-chain split) its course succeeded (`no course` lines 49, real `f2` 1412 m).
   - **Four full benches from card with changed `level2` courses all fail the exact same 4 trips into Valencia-Nord**
     (`Xativa-est`, `Cuenca-est`, `Requena-aj`, `Madrid-Atocha` → `Valencia-Nord`; `43/45` and `9/11` finish, rest
     `9 → 6` with `0x22400150`): `cbench13` (`l1f2` over all members incl. `0x2000`), `cbench14` (`level2` soft hub only),
     `cbench16` (`split_guide_gaps` replaced by member-boundary split at gaps >40 m; real long `f2` best: `>=1km >1.25x`
     = 37, `>=2×` = 29, Buñol 1.29×, but also Tolosa 2.85× and `>=1km <0.5x` = 25), and `cbench17` (no guide splitting at
     all; `f2` `<0.5×` = 27, `>=1km <0.5x` = 3). Only `cbench11` (`split_guide_gaps(100)`, soft hub, track ban) with `s3mem`
     passed 56/56. Keep `cbench11`'s `level2.py` until the cascade below is fixed structurally.
   - **Exact mechanism of that 4-trip failure** (traced on `cb17` vs `cb11`, verified with exact label reader and heap
     item pops; `list 2`/`list 3` binary consistency itself is fine):
     - All 7 `0x2f8108` stages are called and pass prologue checks. Stages 1 (`D0` detail near destination) and 2 (`D1`
       level 1 near destination, one main block `nav29000.dat:2506752`) run in both; stage 1 pops identical 533 items in
       identical 2 detail blocks; stage 2 pops ~3,095 (`cb11`) vs ~2,989 (`cb17`) level-1 links in `2506752`.
     - Stage 2 climbs from level 1 to level 2 through `list 2` (level-2 parent) of level-1 links it pops. In `cb11` it
       popped 6 `list 2` links (`k=439, 440, 441` with `list 2 = 0xbc` = L2 link 188, copies `655–657` with `0xbb` = 187);
       those seed stage 3 (`D*2`, `c80` buckets non-empty) and all later stages run. In `cb17` it popped **0** `list 2`
       links; stages 3–7 then start with **0 items in `c80`** (`u16(c80+8) = 0` at first `0x2f8504` hit → `beqz` exits)
       and the final walk context has **0 labels on links `k ≥ 1`** (vs 5,944 in `cb11`), so start link `k=536` of
       `nav27979:1490944` stays `cost=-1` and state 9 reports `0x22400150`.
     - Why `list 2` differed on `439, 440, 441`: level-1 `list 2` comes from `level2.build`'s `l1par`, assigned only to
       level-1 `j` in a rebuilt level-2 link's course `seq` (`to_level1` of walked detail links via `l1of`, where `m` in
       level-2 block's `kids`). Level-2 link `188` (a ~300 m urban connector) in `cb11` had course `seq` through `j`s of
       main block `2506752` (`list 3` = 3 members `439, 440, 441` of `2506752` + 1 of `nav28896:4882432`, `f2` 306 m).
       In `cb17` `course()` took a 631 m detour through parallel members `k1=4, 5` of `nav28896:4882432` (guide `maxdev`
       600 m + first-try-wins `tries` loop — `'hub'` try accepts any feasible walk without comparing its cost against
       the `(40, 600)` try) → `list 3` had 0 members in `2506752` → `439/440/441` got no `list 2` (`l1par` skipped them).
     - **Structural direction to try (untested)**: decouple `list 2`/`list 3` level-1↔level-2 membership from only the
       exact detail links walked by `course()`. E.g. in `level2.build` include level-1 links along the guide/old `list 3`
       that the new course's level-1 chain crosses or that lie between its listed level-1 members in the same main block
       (preserving 1 level-2 parent per level-1 link and list 2 = inverse of list 3), OR score all `course()` `tries`
       and pick the cheapest/closest-to-guide walk instead of first-feasible `'hub'` try — testing only after checking
       the 4 Valencia trips on a partial A/B of chunks `19 20 21 22` on the same pre-19 base.
   - **Level-1 links of class 5/6 (`f0` `0x75`/`0x76`)**: card level-1 owners have ONLY classes 0–3 (0 of class 5/6 in card
     histograms; only `0x0/0x10/0x11/0x20/0x22/0x33/0xa2` low bytes). Our level 1 has class-5 streets (`0x75` — 152 owner
     links in 5 Valencia-area files) entering `l1set` via `l2mem` (`L2['force']` of courses over class-5 streets) and
     `connect_l1` additions AFTER `prom` (`utert` bridges) reclassed `utert` to `0x33`. Level-1 owner count in those 5
     files is also ~3.3× card's (8,466 vs 2,559), mostly extra `0x33` urban links. Links `439, 440` above are `0x75` class 5!
     **Verified in full bench `cbench18` (from card in plan order, `level2.py` unchanged from `HEAD`):** reclasses
     non-`raw` `l1set` links with `f0 & 7 >= 5` to `0x33` right after `prom`. All 18 chunks accepted by converter,
     **45/45 + 11/11 trips finish**, level-2 owner `f2` bins unchanged from `cbench11`/`cbench15` (`<0.5×` 66,
     `0.8–1.25×` 5,268, `>=2×` 46, `344064:125` 1412 m false positive). Level-1 class-5 owners across whole IBE tree
     fell 2,034 → 193 and class ≥6 103 → 9 (total L1 owners 225,197 → 225,164); remaining few `0x75` come from `l1set`
     additions in later size-fit rounds after the one-time `recls5` block. Five trips changed vs `cb15`/`cb11` and
     all five are faster with no regressions: Girona→Vic 4167 → 3896 s (1.32× → 1.23×), Lleida→Zaragoza 5887 → 5851 s
     (1.01× → 1.00×), Estepona→Marbella 1858 → 1698 s (1.00× → 0.91×), Blanes→Girona 2169 → 2153 s, Algeciras→Gibraltar
     1480 → 1452 s. Ronda stays 8749 s (1.57×) and Buñol 3591 s (1.41×). Tortosa: 1849/1849 converter, 21/21 radio, 18
     same path + 1 exact tie, −3..+55 s; unit tests 48/48.

2. **Buñol → Valencia 1.41× (`cbench18`), Ronda 1.57× (`22806db`/`cbench15`/`cbench18`, was 1.68×), Tolosa 1.26× (`cbench18`), Girona → Vic 1.23× (`cbench18`, was 1.32× in `cbench11` and 1.22× in `cbench10`).**
   - Buñol: the level-1 route goes north via Llíria (~50 km longer in level-1 terms) instead of straight along the A-3.
     Tracing level-1 expansions showed link groups expand (via copies), but the search reaches nodes whose copy instance
     in a loaded main block has **fewer arms than the owner's node** (seen node with 4 arms vs 16; level-1 copy nodes are
     planned in `plan1`/`copy1` without the detail loop's "copy nodes hold every link of the node" completeness check).
     `check_groups.py` on the whole `cbench10` tree also found non-owner group links and copy-node arm mismatches.
     Snapping `ibe_trips.py` at the interchange point itself lands on a 905 m `highway=service` dead-end (`f1=0x400`, end node
     1 arm) and fails `9 → 6`; use town centres (`Bunol-ayto`) for bench trips (as `battery.txt` does).
   - Ronda → Algeciras: `cbench11` 9339 s (1.68×, 166.5 km vs card's 45,160 km? card elem_length 48506 f2 = 115.85 km);
     with `A3_CLASS1` (commit `22806db`) it is 8749 s (1.57×, still a long detour of ~166 km).
     Calibration over ALL 19 `primary A-3xx` refs in Andalucía (~800 km, segment-matched km to card links):
     class 1 on card (`~78–95 %`, ~0 km class 2) = `A-306, A-307, A-364, A-374, A-375, A-384, A-394, A-397` (in `A3_CLASS1`);
     class 2 on card (`~85–97 %` class 2, must NOT be reclassed) = `A-301, A-304, A-308, A-309, A-330, A-334, A-339, A-357,
     A-383, A-392`. (`A-357` and `A-383` are tagged `primary` in OSM yet class 2 on card — do not use a blanket `A-3xx` regex.)
     Level-1 trace on `cb15`: Ronda's level-1 route loops on small city links (`k=15` both directions = U-turn, then
     `k=1, 71, 65, 44, 66...`) before joining A-397 south at `k=64`/`k=7` because `D1`/`L0` enters level 1 via those urban
     links; `k=64` (A-397 south) had competitive label cost and reachable `list 3` members in offline check, yet radio's
     level-1 stage used the urban entry (`list 3` seeds / stage search structure).
   - Tolosa 1.26× and Girona → Vic 1.32× (was 1.22× in `cbench10`): check after level-2 course cleanup.
3. **Tortosa validation leftovers (unchanged from `57dd36e`).**
   - Converter 1849/1849; radio finishes 21/21, 18 same path, 1 exact cost tie, 2 different (`28619->29158`, `28994->8366`,
     same seed-2 draw since graph/routes for those links stayed identical); time −3..+55 s on identical paths is 0.0 u.
   - 3 s gaps are a reference-router turn-arm-count limit at nodes with extra service/pedestrian arms (`gen_route_test.py`
     counts `by_node` graph links instead of the block node record's arms, and ignores restricting list-0 attributes in
     its `crossing()` counter).

## Recent results (cbench10 → cbench11, commit 41a72d7)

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

## Recent results (cbench9 → cbench10, commit 57dd36e)

This round added the merge_links fix, the fitting stall rule, the junction-area bit (f1 bit 13) and level-1/level-2 f2 without junction members:
- Manises 1.28 → 0.78.
- Alzira 1.30 → 1.11.
- Requena 1.27 → 1.12.
- Valencia trips 3–40 % cheaper.

## Emulator label / seed tracing cheat sheet (offsets verified 2027-01-01, ProcNav v2.08 MIPS64)

Rules unchanged: NO `UC_HOOK_MEM_WRITE`/`MEM_READ` hooks; NEVER hook delay slots (`0x2f8500`, `0x2a3828` etc. are delay
slots — read post-call state at the next non-delay instruction, e.g. `0x2a382c`, and remember delay slots run BEFORE the
`jal` target so `move $s4, $v0` there uses the PREVIOUS call's `v0`). Wrap `mem_read` in hooks in `try/except` so an
unmapped guess never raises out of a callback (Unicorn then aborts with confusing PC). Never cache full
`blockmodel.parse` dicts of thousands of blocks (RAM/swap explosion to ~19 GB per process): keep compact tuples in a
small bounded LRU (≤400 entries, ~30 MB) and discard `M` immediately. Run one bench tree per process via `OPELNAVI_RNW`
set in the environment BEFORE Python starts (mixing overrides from one tree with default `RNW` crashes `Tiles.block`).

- `0x2f8108` = ONE full search stage (called 7 times per route on long trips: stages are `D0`/`L0` detail, `L1`/`D1`
  level 1, `L*2`/`D*2` level 2; labels store cost to destination and `next` toward destination). `obj` = `a0` at entry.
  At `0x2f8504` (`lw a0, 0xc80(sp); lhu a1, 8(a0); beqz a1 → exit stage`): `c80 = u32(sp+0xc80)` is current bucket item
  list, `u16(c80+8)` its item count (`count=0` → stage runs 0 buckets and labels nothing). Bucket loop entry per item is
  `0x2f8540` (`s0` = item ptr, `u32(s0)` linkref). Between `0x2f8540` and `0x2f8658` items can branch away; `0x2f8658` is
  reached once per item IFF `u32(s0+4) & 1 == 0`, and then `d34 = u32(sp+0xd34)`, `d38 = u32(sp+0xd38)`, `k = u32(sp+0xd3c)`
  match `u32(s0)` exactly (verified 0/137k mismatch) and `B = u32(sp+0xd4c)` is that item's converted block pointer
  (`d34` ↔ `B` is 1-to-1 per search call). Map `B` → `(file, page)` by wrapping `pr.r.conv.convert` and matching first 64
  bytes of `out` (plus `by_hi[sid>>16]` and `fl>>12<<12` from `key8`). Link record `k` (1-based `s5` index) is at
  `B + 2*u16(B+0) + 40*(k-1)`, `f0` u16 at `+0x14`, `f1` at `+0x16`, `f2` at `+0x24` (f2 units of 2.389 m).
- Label address formula (validated 182/182 exact `s3` pointer matches at `0x2a385c`): hook **`0x2a385c`** (not
  `0x2a36f8` entry, which has alternate entries and is not always hit; at `0x2a385c` `s5` = context `ctx`, `s0` = `d34`
  already shifted, `s1` = link `k` (1-based)). Read `base = u32(ctx+0x20)`, `c18 = u32(ctx+0x18)`; cluster `d34` record
  `crec = c18 + 0x18 + 12*d34`; `c4 = u16(crec+4)` = `s5` link count + 1; `slot = u16(c18 + u32(crec) + 2*(k & 0x3ff))`
  (slot 0 at `k=0` is sentinel/dummy — skip `k=0`!); `s4 = base + 32*slot + 0x10`; label slot `s3 = s4 + 8` (`dr=0`) or
  `s4 + 0x14` (`dr=1`). At `s3`: `i64 cost` at `+0` (`-1` = unlabelled) and `u32 next` at `+8`. `next` unpack:
  `nk = next & 0x3ff`, `nd34 = (next>>10)&0x3f`, `ndr = (next>>16)&1`; valid chain links have strictly decreasing `cost`
  (stop when `cost` increases or `next & 0x1f80000 == 0x1f80000`; bits `0x40000`/`0x20000` are cross-block/level-change
  special forms). Contexts must be read LIVE inside hooks (label memory is freed/unmapped after `run` ends). Map `d34`
  → block in a walk context: non-zero `u4` (`u16(crec+4)`) sequences match `counts5 + 1` of blocks in the master table
  at `u32(ctx)` (`key8` records stride 16 in groups separated by gaps; match `u4` vector to group slice — got exact
  `map_score == map_len` matches on all contexts). Route list element (`0x74` B) `+0` u16 = `k | (rev<<15)`, `+4` u32 = 0
  on level-change markers, `+0x24/+0x28` i32 lon/lat (`2^32/360` per degree), `+0x2c` remaining length (`summary`
  `elem_length` = first element's `+0x2c`, in f2 units ×2.389 m = metres; compare against `sum(l[2])` of resolved links).
