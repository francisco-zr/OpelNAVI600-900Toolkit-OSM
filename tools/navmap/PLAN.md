# Plan: Iberia map from OSM

State at 2027-01-02, for whoever picks the work up next. Read `README.md` (Status), `../docs/sd_map_format.md`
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
  `cbench22`** (2027-01-02, urban bits from all members + level-2 course end pieces rehomed, see "Session 2027-01-02"
  below: 61/61 finish, 18/18 chunks converter-accepted). Previous reference `cbench21` (`3c9da6a` = `cbench19` `753e68b` + level-3 `f2` sync `b15c8c2` + level-1 `list 2` from level-2 `list 3`
  `9f4be8a` + sea-island L1 preservation `3c9da6a`, full 18-chunk build from card in plan order: all 18 chunks
  converter-accepted `{'ok': 275..328}` with 0 errors, **56/56 mainland trips + 5/5 Ibiza trips = 61/61 finish**).
  Vs `cbench19` (the previous reference, `753e68b` bridge copies, 56/56 mainland) 55/56 mainland trips are
  identical and only `Sagunt->Valencia` changed 1,584 -> 1,587 s (same 24.5 km, still 0.97x card); Ibiza's
  `Ibiza-ayto -> SanAntonio-ayto` (previously no route `9 -> 6`) now takes 1,662 s (card 1,755 s). Unit tests 51/51.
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
   - **Exact mechanism of the 4-trip cascade into Valencia-Nord** (traced down to transition arrays and labels on
     `cb11`/`cb18` (pass), `cb17` (fail), and a minimal 1-chunk reproduction — see below):
     - All 7 `0x2f8108` stages are called. Stage 1 (`D0` detail near destination: blocks `nav29000:2981888`,
       `3588096`) pops identical 533 items in all benches. Stage 2 (`D1`, level 1 near destination) loads **exactly
       one main block: `TM = nav29000.dat:2506752`** (L1 links `k`, cluster `d34=0` of its search context).
     - Initial seeds of `D1` come from detail→level-1 transitions (`trans 2`): identical 37 distinct seed `k` in `c80`
       in both passing and failing variants, none with `list 2`.
     - **Within `TM`, `D1` only reaches links in the `s4`-node connected component of those seeds inside `TM`:**
       verified `popped - BFS_from_seeds_over_shared_s4_nodes == 0` (0 exceptions over 743 popped in A21 and 727 in B21).
       Card's `TM` has **1 component of 475/475 L1 links** (mean largest component 98.6 % across chunk-21 main blocks on
       card vs **92.8 % in ours**, with big islands and many 2–5 link islands inside main blocks).
     - **How level 1 seeds level 2 (`D1` → `D*2`):** `0x34ce08` (called at `0x2f5b74`) builds 28-byte transition records
       (`w0` = `ws[0]` starts `-1`; `ws[3]` source linkref, `ws[5]` destination linkref read via `list 2` `0x266e68`) from
       label slots with **`0x40000` in `u32(s4)`** = **slots set up by external `kind 5` links carrying `list 2`**. A later
       pass fills `w0` with the source label cost in `D1` (or leaves `-1` if unlabelled in that direction). `0x2f79dc`
       (right before next `0x2f8108`) seeds the next level's labels only for transitions with `w0 != -1`.
     - **Ground-truth `trans 3` on card**: **8** records from the **8 `kind 5` externals in `TM` with `list 2`**
       (`k = 430, 431, 451, 454, 465, 466, 468, 474`), all 8 with finite `w0 = 0x2e0..0x3ff` (736–1023) → seed L2 links
       `k2 = 154, 157, 142, 155, 179, 177, 178, 185` → `D*2` runs (581+559 popped triples, identical on card and `cb11`).
     - **Why `cb17` / `nosplit` failed**: card's L2 link `188` (`f2` 621 m) lists one L1 member `OM k1=98` of `4882432`
       (`ci=75`); card's L2 block `458752` has **0 `list 3` entries with `ci` of `TM` (`ci=77`)**. `cb11`'s `split_guide_gaps`
       gave `188` a too-short 306 m course listing `TM`-owned links (`439–441`, `list 2 = 188`), and `TM` also had
       connected owners/copies near `(-0.3866, 39.498)` whose externals got `w0` labels (`A21` 5 valid transitions).
       With `nosplit` (1-chunk `B21`), `188` got a better 632 m course along its real road owned in `OM` — and `TM` then
       held an **isolated 5-link `s4` component** `{638, 786, 824, 825, 826}` at nodes `494, 495` (35 m apart, 312 m from
       `TM`'s main L1 component): copies of a 35 m piece plus 1-node externals to owners in `OM` outside `TM`. Since `D1`
       loads only `TM` and expands over `TM` `s4` nodes, that island never gets `D1` labels → its `list 2` externals all
       had `w0 = -1` in `trans 3` (9 candidates, 0 valid) → **0 seeds into level 2 (`call 3` `c80` count 0)** → stages 3–5
       label nothing → walk start link `cost = -1` → `9→6` (`0x22400150`). A **level-1 connectivity island inside a main
       block**, not a `list 2`/`list 3` format inconsistency (`list 2`↔`list 3` cross-inverse holds 100 %).
     - **1-chunk reproduction harness (~2.5 min per variant instead of 40 min)**: exact `pre21` tree from `cbench11`
       `out/` writers before chunk 21 + card for the rest; run `gen_region.py` for chunk 21 only (mains from plan chunk 21
       mapped through `moves[:6]`; preload variant `level2` via `sys.modules['level2']` before `runpy.run_path`); copy
       `out/021` `.dat` into a copy of `pre21` with `moves` appended; `conv_gen.py` + `bench.py trips` on 15 corridor trips.
       Results: `A21` (`HEAD` level2) 15/15 converter 310/310 (`Requena` 1.14×); `B21` (`level2` `nosplit` in chunk 21)
       **fails the exact same 4 trips** (11/15, all 4 `(9,6)`), with identical `D1` 37 initial seeds to `A21`.
     - **Fix — level-1 bridge copies in `gen_region.py` `plan1` (verified on partial benches and Tortosa)**: per main
       block `m`, build `m`'s L1 node graph over owners `js` and `copy1[m]` copies; if multiple components, add kind-4
       copies of level-1 links on shortest L1 paths (Dijkstra ≤ 800 m, ≤ 8 links, `fits1`, owner main block in `s3`
       neighbours, `accept1` mutual neighbour invariant kept) joining small components to the largest component
       (≤ 40 bridge links/block). **Owners (`js`), `l1num`, `l1par`, level-2 courses, `f2` and `list 3` unchanged**
       (`inst1_ext` excludes bridge copies via `bridge_copies` set so `level2.build`'s external `list 3` is unchanged).
       Partial results (15 corridor trips, converter 310/310 each):
       - `HEAD` level2 + bridge: **15/15, every trip second-identical to `A21`** (zero change when not needed).
       - `nosplit` level2 + bridge: **15/15 — the 4 Valencia-Nord trips pass now** (`Xativa` 1.06×, `Cuenca` 1.09×,
         `Requena-aj` 1.23×, `Madrid` 1.06×), converter 310/310.
       - `chain40` level2 (member-boundary cut >40 m like `cb16`) + bridge: **15/15** (`Sagunt` 1.06×→1.00×, `Lliria`
         1.01×→0.96×, Buñol 1.41×→1.37× in chunk 21 alone; the 4 Valencia trips pass).
       - Tortosa `rnw_v22` (bridge only): 1849/1849 converter, `level-1 parents` 121,276 agree / 52 carriageway bits (as
         `rnw_v21`), unknown neighbour index 128 and unnamed copies 106 unchanged, routes **21/21, 18 same + 1 exact tie,
         −3..+55 s (second-identical to `rnw_v21`)**; unit tests 48/48.
       - **Full 18-chunk bench `cbench19` (bridge only, `HEAD` level2) verified from card in plan order**: all 18 chunks
         converter-accepted (`{'ok': 275..328}` each), **45/45 + 11/11 (56/56) trips finish** (114 s / 25 s batches),
         level-2 owner `f2` bins identical to `cbench18` (`<0.5x` 66, `0.8-1.25x` 5,268, `>=2x` 46), only 2 of 56 trips
         changed vs `cbench18` (`Estepona->Marbella` 1698 -> 1676 s 0.90x; `Irun->Donostia` 1338 -> 1343 s 0.98x).
         Committed as **`753e68b`** on top of `96d1395` (committed before `chain40` was put into `level2.py`).

         **Offline `level2.plan` sweep harness (~100 s for 5 variants across all 18 chunks, 6 subprocess workers)**:
         exact pre-chunk hardlink trees per chunk built from a reference bench's `out/` last-writer-before-N rule
         (`make_l2_pre_trees.py` verified `mains == gen.pkl['mains']` and `is_block`), then `level2.targets` +
         `level2.plan` per `(variant, chunk)` in separate Python processes, comparing detail-course `fw` length proxy
         (`sum(links[i]['f2'])*2.389`) vs card L2 `f2`, jumps, fails and `dt_plan`. On `cbench19` pre-chunk bases
         (`kept_groups={}` proxy, ~1,600 rebuilt targets): `head` `<0.5` 51, `0.8-1.25` 1,143, `>=1km >1.25x` 92,
         `>=1km <0.5x` 12, fails 45, jumps 860, plan 6.7 s/chunk; `chain40` (member-boundary cuts >40 m between
         detail-member polylines, >=2 pts each side) `<0.5` **2**, `0.8-1.25` **1,352**, `>=1km >1.25x` **34**,
         `>=1km <0.5x` **1**, `>=2` **16** (vs 33), fails **21**, plan **1.6 s/chunk**, jumps 1,285 (`(None, False)`
         between split pieces). Replacing inter-piece jumps with `net.path` detail paths (`chain40_join`) made long
         courses detour (`>=1km >1.25x` 128) — rejected. `course_whole` concatenates `sub` in forward piece order for
         `bw` too although each piece's `bw` is already in reverse direction; `bwfix` alone changed `fw` proxy negligibly.
         Repo `level2.py` clean `chain40` (`_Guide(list)` carrying `.cuts` from `guide_of`, `split_guide_gaps` reading
         `getattr(g, 'cuts', ())`) verified **100 % identical `level2.plan` `owners`** to tested `chain40` on all 18 chunks,
         **but rejected for commit on real trips**: `chain40` + bridge (`level2` reverted to `HEAD` afterwards; `cbench20`
         partial stopped and heavy tree deleted, logs kept in `cbench20_gen.log` / `iso_kept_logs`) worsened real routes
         despite the proxy gains (`Valencia-Nord->Gandia` 1.02 -> 1.21x, several Valencia approaches slower, La Linea and
         Estepona worse in chunk 103; isolated `f2` outliers such as `k=152` 237 -> 1,462 m). Tortosa `chain40` + bridge
         (`rnw_v23`) gave 1849/1849 converter and 21/21 radio but 16 same + 1 tie and `-9..+106 s` (worse than `rnw_v22`
         parity). `chain40` also left a 5-link isolated `s4` island in `TM` on chunk 21 (causing the 4 Valencia failures
         before bridge copies). Adding `sub[::-1]` for `bw` in `course_whole` (`bwfix` — `bw` pieces are already reversed,
         concatenating `sub` forward zig-zags) cured Tolosa under `chain40` (4,363 -> 1,770 s = 1.08x vs `HEAD` 1,773 s);
         `bwfix` alone on `HEAD` `level2` was tested afterwards and also rejected (neutral on Valencia/Tolosa groups,
         `Estepona->Marbella` 1,676 -> 1,844 s on chunk 103). `seqfill` (inserting `j` links to sew `seq` gaps) and
         `pc50`/`pc75` (partial-`j` overlap filters) were also tested and rejected (worse La Linea / Valencia, or
         ~no effect). **`onec` (`seq_of` single course `fw`/`bwR` with `fl = 0`, dropping the LCS `0x2000`/`0x4000`
         merge to match card's `list 3` flags)** was also tested in isolated A/B and **rejected**: neutral on chunk 103
         (5/5 identical), but `Xativa->Valencia-Nord` worsened 3,478 s (1.01x) -> 3,929 s (1.14x, +13.7 km) because
         dropping the LCS branch also dropped `bw`-only L1 links from `list 3` and changed `par`/`list 2` ownership.

         **Level-3 network layer in `nav00001.dat` (newly mapped)**: ProcNav climbs levels 0..3 (`L*0 <- L*1 <- L*2 <-
         D*3 <- D*2 <- D*1 <- D*0`; `procnav_emu_README.md`). `nav00001.dat` has 32 link blocks: **30 level-2 blocks**
         (section-2 children are level-1 main blocks outside `nav00001.dat`; rebuilt by `level2` via `P2`) and **2 level-3
         blocks** (section-2 children are the level-2 blocks inside `nav00001.dat`; never rebuilt). On the card every
         level-2 owner `f2` equals the `counted` sum of its `list 3` members' `f2` across `list 4` group instances (kinds
         0/4/6, excluding flags `0x4000`/`0x400` and non-kind-0 members): **5,012/5,012** exact; level 3 **526/529** exact
         (3 native exceptions). `level2` changes level-2 `f2` but never refreshes level-3 `f2`: in both `cbench18` and
         `cbench19`, level-3 `f2 == member sum` drops to **407/529** (122 stale level-3 `f2` while the radio searches
         `D*3`). Also 22 extra level-2 `kind 0` owners have `f2 == 0` vs card (54 vs 32 on card; level-3 links pointing to
         one such member get member sum 0). Fix (`level2.l3_f2_block_patches`, called just before `relink` in
         `gen_region.py`): patch only level-3 `f2` `u16` words in place in `nav00001.dat` via `over`/`base` (same block
         size -> same block keys, zero `relink` moves; the 3 native groups and `sum == 0` groups left alone). Verified:
         on pristine card it patches 0 links (reproduces the exact card rule and finds the exact 3 native exceptions);
         on `cbench19` it updates 114 groups / 117 link words (`f2 == member sum` strict rises from 407/529 to 520/529,
         the remaining 9 being the 3 native + 1 u16 overflow sum 65,819 -> 65,535 + 5 with L2 member `f2 == 0`). Firmware
         converter accepts both patched L3 blocks and its converted output carries the new `f2` (140 and 36 bytes differ).
         A/B of all 56 trips on `cbench19` tree vs the same tree with only these L3 `f2` words patched (112 runs, 5 procs):
         **56/56 finish in both, 56/56 byte-identical resistance and route results** — level-3 `f2` is not a trip-cost
         driver (`D*3` bounds the corridor, `D*2`/`D*1` choose with L2/L1 costs), so this is a pure format-consistency fix
         with zero route regressions. Also noted for later (open): `level2` leaves `level-1 link in two level-2 links`
         at 300 summed over the 18 chunks (on card 0), and in `cbench19` 305 L2 `list 3` member entries (vs 0 of 16,129 on
         card) point to an L1 link whose `list 2` names a different L2 link (`par.setdefault(j, v)` keeps only the first
         L2 parent of an L1 link listed in several L2 courses). Refined exact card rule for L1 `list 2` (documented in
         `sd_map_format.md`, verified 16,129/16,129 on card with 0 changes when simulated on card): for a member
         `(t, ci)` in `list 3` of L2 instance `(b, k)` (`kind_L2` 0/4/6), the L1 instance `(kids[b][ci-1], t & 0x3ff)`
         carries `list 2` `v = k | (0x400 if kind_L2 in (4, 6) else 0) | (t & 0x8000)` — flag `0x400` follows the **L2
         instance's kind**, and `k` is that L2 instance's number in `b`. On `cbench19` only 20,569/21,455 member entries
         satisfy it; deriving `list 2` from `list 3` post-hoc (586 L1 `list 2` values changed, keeping `list 3` and `f2`
         untouched) raises exact matches to 21,155/21,455 (the residual 300 are only duplicate L2 parents of 271 L1
         instances). Verified: on `cbench19` tree via in-place `u16` `list 2` patches (no size/key changes, 50 L1 blocks
         patched) all 56 trips A/B **56/56 finish in both and 56/56 identical** (these `list 2` entries were not on the
         routes' L1<->L2 transitions); converter accepts all 50 patched blocks. Implemented in the generator as
         `level2.l1_list2_from_l2` called in `gen_region.py` on regenerated `mains` before the `list 4` closure pass
         (586 L1 instances updated across 55 blocks when simulated on `cbench19` models, all 55 re-encoded via `encode`
         and converter-accepted 55/55). Unit test `tools/tests/test_l1_list2.py`; 50/50 tests pass.

         **Rejected candidates**: `bwfix` alone (`level2.py` `course_whole` concatenating `sub[::-1]` for `bw`, so `seq_of`'s
         `bw[::-1]` LCS alignment and `ends`/`force` runs are not zig-zag) on pure `HEAD` `level2` tested in isolated A/B
         over exact pre-chunk trees of `cbench19` (groups: chunks `20,21,22`, chunks `52,53`, chunk `103`; `gen_region.py`
         `HEAD`): neutral on Valencia (14/16 identical; Sagunt -38 s, Gandia +6 s) and Tolosa groups (7/9 identical, ±13 s),
         and **worse on chunk 103** (1/5 identical; `Estepona->Marbella` 1,676 -> 1,844 s and 25.5 -> 32.4 km, `LaLinea`
         1,707 -> 1,728 s, `Ronda` 8,743 -> 8,756 s). Not committed.

         **Buñol -> Valencia (1.41x in `cbench19`) trace findings**:
         - Both card (2,554 s, 45.2 km) and `cbench19` (3,591 s, 50.7 km) take an **`L0 -> L1 -> L0` route** (level-change
           markers `u4 == 0` at indices 41 and 87 on card, 54 and 161 on `cbench19`; no L2 links in the route). Card's L1
           stretch (45 elements, L1 links in main blocks `nav28636:2326528`, `nav28437:16384/1835008`, `nav28873:16384/753664`,
           `nav28882:557056/16384/...`, `nav29000:2506752`) follows the straight A-3 corridor (`lat ~39.437 -> 39.473`).
           `cbench19` stays on L0 detail past `(-0.7765, 39.4317)` until `(-0.7051, 39.4672)` and then its L1 stretch (106
           links, many tiny 7–70 m links without `list 2`) climbs north via Llíria (`lat ~39.60`) to Valencia.
         - Search stage mapping (confirmed by `a3` set pointer at `0x2f8108` matching `glue + 0xc/0x10f0 + 0x14 +
           0x434*lv`, `glue` = `a1` at `0x312174`): the 7 calls `0x2f8108` run in order `D*0, D*1, D*2, D*3, L*2, L*1, L*0`
           (start side `S` has no level-3 set on this 45 km trip). `0x2f79dc` runs **once immediately before each**
           `0x2f8108` (`trans k` before search `k-1`). In `0x2f79dc` disassembly: virtual fill at `0x2f7a84` fills a
           record at `sp+0x30` (`w[0]` = source label cost `w0`, `-1` if unlabelled; `w[9], w[10]` = target block `key8`
           `(fl, sid)`; `w[11]` = target link `u16 k | 0x8000`). Safe hook points (not delay slots): `0x2f7a8c` (after fill,
           record readable, `s3` = index), `0x2f7aa8` (`w0 != -1` pass), `0x2f7ac4` (`0x20b04c` parent main block in level-1
           search pass), `0x2f7adc` (`0x2a2748` slot lookup non-null, seed written via `0x34d5a8`).
         - `L*2` (search 4) gets **identical initial seeds** (`trans 5` from `D*3`, 27 seeds with identical `k` and
           `w0` within ~3–8 % on `cbench19`). `L*1` is seeded from `L*2` labels (`trans 6`): card gets **8** L1 seeds
           (`w0` 1,713..11,827), `cbench19` gets **27** L1 seeds (`w0` 888..12,239) at different places (north near
           `(-0.3866, 39.4976)`, `(-0.4329, 39.5175)` etc.). Then `L*0` (start detail around Buñol) is seeded from `L*1`
           labels (`trans 7`): card 26 seeds (`w0` ~1,754–3,673), `cbench19` 34 seeds with **min `w0` 2,655** — `L*1` never
           labels Buñol's straight A-3 L1 entry cheaply. An independent directed L1 Dijkstra over `S,1` block instances
           finds a straight A-3 path of ~1,300–1,800 s in both maps, so the straight A-3 L1 links exist and connect.
         - Glue level-1 block set (`('S', 1)` and `('D', 1)` identical): on card 13 main blocks, on `cbench19` **the exact
           same 12 physical blocks (moved to new pages by `relink` and found by the radio under their new keys — `relink`
           key remapping works) minus `nav28636.dat:16384`** (`hdr` `(-9284719, 470484015)`, at `(-0.778, 39.436)` — the
           card's Buñol A-3 entry block with 1 owner L1 link `k=1` of 726 m `f0=0x433` and 8 L1 externals). Chunk 20 wrote
           `nav28636:16384` with **`s5 = []` and `s4 = []`** (keeping `s2` and `s3` from card) because `l1per[m]` was empty
           (L1 chains along that corridor got `L['main']` of neighbouring main blocks `2326528` / `nav28437:16384` via
           `sub` of their first member's detail block `blk` under `Owner` Voronoi areas, so `nodes_here` was empty and
           `plan1`/`copy1`/`nonown1` put no instances in `16384` either). Its child detail block `32768` got only 3 tiny
           `0x75` `kind 0` links (7–69 m) with empty `list 2`. On card, 108 of 2,050 L1 main blocks also have `kind0 == 0`
           (some `ns5 == 0`), so `ns5 == 0` alone is not a card invariant — the problem is losing this link vs card.
         - Also seen: `connect_l1` drops **island L1 networks** that cannot reach `'OUT'` (nodes near outer blocks)
           within `maxlen = 3 km` bridges: chunk 16 dropped **3,197** L1 links `'not joined'` with `main blocks too big: {}`,
           leaving island main blocks (`nav29489` in Ibiza/Formentera) with `kind0 == 0` (`nav29489:557056` went from 292
           card L1 links / 216 nodes to `s5=[]`, `s4=[]`). Across `cbench19` 8 main blocks dropped from card `kind0 > 0` to
           `kind0 == 0` (5 with `ns5 == 0`). Islands do not affect the 56 mainland bench trips, but Ibiza had a real route
           failure: **`Ibiza-ayto -> SanAntonio-ayto` failed `no route` (`9 -> 6`) in `cbench19` (and in `head` chunk 16
           A/B) while on the card it finishes `(9, 9)` in 1,755 s (15.8 km)** (`SanAntonio -> Ibiza` and `Ibiza airport
           -> San Antonio` also failed in `head`; Palma, in un-regenerated chunk 15, matched card exactly at 1,686 s).
           **Fix (`road_core_to_seeds`, `off_road_nodes` in `gen_region.py`)**: compute the two-way drivable road core
           to outer nodes over non-ferry `links` of any class (excluding `highway=ferry`). Links wholly inside
           `off_road_nodes` (components with no road path, even via local streets, to outer nodes — sea-separated
           islands) are exempt from `connect_l1`'s `'not joined'` drop and from the L1 one-way-pocket drop. Verified
           on isolated A/B of chunk 16 from exact `pre_016` (`head` vs `isl`): both converter-accepted `{'ok': 2067}`
           (0 errors); island trips go **2/5 -> 5/5** (`Ibiza-ayto -> SanAntonio-ayto` 1,662 s 15.8 km (card 1,755 s
           15.8 km), reverse 2,010 s 16.5 km, `Ibiza-aeropuerto -> SanAntonio-ayto` 1,732 s 22.2 km, `Ibiza-aeropuerto
           -> Ibiza-ayto` 1,199 s and `Palma` 1,686 s unchanged); all 16 mainland Valencia-group trips **16/16 identical
           to the second and km** between `head` and `isl` (`Bunol` 2,554 s = 1.00x in this partial chunk-16-only
           context on `pre_016` seams). Re-verified with the exact repo code committed for this fix (chunk 16 over
           `pre_016`): converter `{'ok': 2067}`, same 5/5 island times (1,662 / 2,010 / 1,199 / 1,732 / 1,686 s) and the
           same 16/16 mainland times. Unit tests 51/51 (`tools/tests/test_road_core.py`).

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

2. **Buñol → Valencia 1.37× (`cbench22`; 1.41× in `cbench18`), Tolosa 1.26×, Requena 1.18×, Girona → Vic 1.17× (`cbench22`). Ronda is
   fixed: 1.06× in `cbench22` (was 1.57×; see "Session 2027-01-02").**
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

Additional verified offsets (2027-01-02, transition lists and level-1→level-2 handoff):
- Transition iterator passed to `0x2f79dc` (`a1` at entry): `u32(s4_iter + 4)` = `arr` array (`u16(arr+8)` count, 28-byte
  records at `arr + 0x14 + 28*i`), method `vtable[0x28]` = `0x2f734c`; `0x2f79dc` rejects item `i` when `u32(sp+0x30) == -1`
  (`w0` = `ws[0]`). Record `ws[0..6]` (7 u32s): `ws[0]` = `w0` cost (label cost filled after list creation; `-1` = unusable),
  `ws[3]` = source linkref (`k = ws[3]&0x3ff`), `ws[5]` = destination linkref from `list 2` (`k_dst = ws[5]&0x3ff`).
- `0x34ce08` (`0x2f5b74` caller) builds transition arrays from `0x40000` slots; records start with `w0 = -1` (`0x2a278c`).
  Loop `0x34ce7c`–`0x34d1c8` keeps slots with `u32(s4) & 0x40000` (external with `list 2` setting up slot), reads `list 2`
  via `0x266e68` (`k2 = u16(ret) & 0x3ff`), writes `ws[3]` and `ws[5]`. A later pass fills `ws[0]` before `0x2f79dc` seeds.
  Safe non-delay hooks: `0x2f5b74` (save `a0 = arr`), `0x2f5b7c` (after `0x34ce08` returns), `0x2f79dc` entry (`a1` iter).
- Initial `c80` items of a stage: hook `0x2f8504` first time per stage (track by stage-call count, NOT `c80` pointer — buffer
  reused): `cnt = u16(c80+8)`, `linkref` at `c80 + 12 + 8*j` (`k = lr&0x3ff`, `d34 = (lr>>10)&0x3f`; `d34 = 0` in stage-2 `D1`).
- Search-context label lookups (used inside `0x2f8108`, unlike walk-only `0x2a385c`):
  `0x2a2748(base1, c18, d34, k)` → item ptr `base1 + 32*slot + 0x10`; `0x2a36b4(base2, c18, d34, k)` → label ptr
  `base2 + 16*slot + 0x20` (`u32` cost at `+0` dir 0 / `+8` dir 1, mask `0x3fffffff`). `slot = u16(c18 + u32(crec) + 2*(k&0x3ff))`
  with `crec = c18 + 0x18 + 12*d34` (valid iff `k < u16(crec+4)` and `slot < u16(base+8)` — `0x2a26c0`).
- Converted link record `B + 2*u16(B+0) + 40*(k-1)`: first u16 pairs are packed `(hw_off, cnt)` list descriptors — **`slot 0`
  (`+0x00/+0x02`) is `list 2`** (`cnt > 0` iff link has `list 2`, value `u16(B + 2*hw_off)`). Converted header and list offsets
  are half-words (`byte_off = 2*hw_off`). `+0x10/+0x12` point into ARM arrays, NOT canonical node IDs (do not use as node IDs).
- Level-1 `list 2` in main blocks on card: `kind 0` owners have `list 2` iff owner itself is in L2 `list 3` (`self_in_L2list3`
  True 4,305/4,305); `kind 4` copies and `kind 5` externals carry `list 2` equal to their `list 4` owner's `list 2`. Many card
  main blocks (e.g. Valencia `TM` `2506752`, `ci=77` of L2 block `458752`) have **0 `list 3` entries in their L2 parent block**
  (their local owners are not level-2 members) and still seed level 2 via `list 2` of border externals. L1 node positions:
  `fringe.node_pos(M, i)` is exact for `s4` index `i` and `r[4]` is its link arm list (`x & 0x3ff` = 1-based `s5` link); card L1
  `list 3` leaves out junction areas so a link's `s4` node can be 500–700 m from its first/last detail member.

### Measured card invariants from later audits (context for Buñol / Ronda / L1-L2 work, `cbench21` = `3c9da6a`)

- **Level-2 `list 3` member chain continuity in `P2` blocks**: on card, all **8,922/8,922 (100 %)** consecutive member
  pairs in `list 3` of L2 `kind 0` owners (2,381 owners with >=2 valid members) have their L1 link endpoints within
  **<50 m** of each other (no owner has a jump >50 m). On `cbench21` the same owners have **678/14,338 pairs >50 m**,
  and **237/2,587 owners (9.16 %) have a jump >150 m**, 149 (>500 m), 67 (>2 km, up to 21.9 km). Example: L2 link
  `1081344:137` (A-7 near San Pedro) lists its 14 km stretch twice with a ~14 km jump back in between. (Later
  `TRIP_DUMP` showed this `list 3` jump on `137` is a real format violation but **not** what causes Ronda's detour:
  card's L2 chain is `277 rev=0 -> 276 rev=1 -> 137 rev=1 -> 142...` and `cbench21` runs that exact same L2 sequence
  with `k=145` prepended and paying `145`'s whole `f2`; see the `l2chainbi`/`TRIP_DUMP` section below.) Tested fixes
  that did **not** work: `onec` (`seq_of` single course — worsened Xativa, see above) and sorting existing `list 3`
  `(t, ci)` entries by projection onto the L2 `list 5` polyline (tree A/B showed no improvement on Ronda), `chainbi`
  and `l2ends` (both documented below).
- **Level-1 node arm completeness by physical link (`list 4` root)** and `s5` <-> `s4` membership:
  - Hard membership invariant holds 100 % on both card and `cbench21`: every `kind 0` and `kind 4` L1 link in a main block
    is referenced by **exactly 2** `s4` node link lists, and every `kind 5` external by **exactly 1**.
  - Completeness of node arms (for each `s4` node in L1 main blocks: physical L1 roots that have a `kind 0` owner
    endpoint within 12 m of the node vs physical roots present in that node's `lk`): **card 426,013/432,352 (98.53 %)**
    overall and **118,911/120,068 (99.04 %)** at nodes holding copy arms; **`cbench21` 624,377/702,509 (88.88 %)** overall
    and **191,808/228,163 (84.07 %)** at copy nodes (12,601 copy nodes missing >=1 expected arm vs 572 on card).
    Also `cbench21` main blocks have ~45 % more L1 `s4` nodes than card in the same areas (finer L1 network).

### Update on the L2 `list 3` / `list 2` root cause (`cbench21`, after `14b125e`)

- `l1cfix` (L1 copy-node arm completion: simulating external placement, demoting copies whose nodes would miss an
  arm, and adding `kc_nodes` to `nodes_here`) was tested isolated in chunk groups `20-22`, `103` and `16`: groups `L`
  and `I` had **0 trip changes** (5/5 and 5/5 identical to `head`) despite leaving out 41/75 copies; group `V` failed
  with `ValueError: node out of block range` in `node_xy` because `kc_nodes` can lie outside the block's coordinate
  range. **Rejected, not applied to the repo** (logs kept in `$WORK/iso_kept_logs/l1cfix_ab_*`).
- Exact mechanism of the broken L2 `list 3` in `1081344:137` (and of the Ronda 1.57x detour):
  - Card L2 `1081344:137` (`a`=(-5.1375,36.4363), `b`=(-5.005,36.4997), `f2` 5,997) has `list 3` = `[0x0064, 0x0065]`
    (`fl=0`, 2 L1 links `k1=100,101` in `nav24323.dat:491520`, gaps 0 m, covering node `a` to node `b`). Those two L1
    links are **dual L1 links**: each one's own `list 3` holds both carriageways (`0x2000` + `0x4000`), and their
    `f2` sum (`475 + 5,522 = 5,997`) is the L2's `f2`. Card L1 `f2` rule verified **149,346/149,346 (100 %)**: sum of
    detail member `f2` with `t & 0x4000 == 0` (see `sd_map_format.md`).
  - In `cbench21` L2 `137` (`f2` 5,986, chain gaps internally 0–1 m for `fw`) `list 3` has 6 entries: the 4 `fw` links
    (`0x2000`, one simple-carriageway L1 `k1=40` plus small links `118,19,41` — continuous, 13.6 km from
    (-5.1325,36.4367) to (-5.0017,36.5007)) followed by 2 `bwR` links (`0x4000`, `k1=104` and `k1=17`) which **start
    again in the south at (-5.1325,36.4367)** — a **13,640 m backward jump** in the middle of `list 3` — and repeat the
    14 km again. Because the two carriageways in OSM are separate ways giving **disjoint L1 `j` sets**, `lcs(fw, bwR)`
    is **empty**, so `seq_of` concatenates `[all fw with 0x2000] + [all bwR with 0x4000]` **in series**. The whole L2
    block `1081344` `list 3` grew from 936 bytes on card to 2,332 bytes (`gen.log` of chunk 103).
  - Also L1 `list 2` <-> L2 `list 3` is an exact bijection on card (13,966/13,966 with `list 2` in that exact L2
    instance's `list 3`; 0 of 135,380 without `list 2` in any L2 `list 3`), but `level2.build` + `l1_list2_from_l2`
    leaves **stale `list 2`** on L1 `kind 0` owners that are no longer listed (kept links keep `inf['l2']` at
    `gen_region.py:2074`, and `l1_list2_from_l2` only writes listed members, never clears orphans; `cbench21` already
    has 42 `kind 0` with `list 2` pointing to an L2 `k` not listing them and 52 listed with no `list 2` in the `P2`
    audit). This also explains why `onec` (`fw` only) hurt Xativa: it dropped `bw`-only `j` from `list 3` while their
    `list 2` stayed pointing to that L2.
  - **A/B in progress (`l2chainbi`, isolated outside repo, pre-trees from `cbench19`)**: `bi` (drop orphan `list 2` on
    regenerated `kind 0` L1 links whose L2 owner/copy in `P2` has them as child yet does not list them, before
    `target_flags` so `list 4` `0x800/0x1000` flags follow) and `chainbi` (`bi` + in `seq_of` pick one continuous
    carriageway per LCS gap — min `(internal gaps >50 m, sum gaps)`, tie-break larger `l1f2` sum — with `fl=0`, so
    `list 3` and `counted`/`f2` agree), on groups `V` (chunks 20–22: Xativa, Buñol), `L` (chunk 103: Ronda) and `I`
    (chunk 16: Ibiza).

### Result of `l2chainbi` A/B and the L1 carriageway-flag finding (`cw`)

- `l2chainbi` A/B (chunks from `cbench19` pre-trees, converter OK in all chunks):
  - `bi` (dropping stale `list 2` on orphan kind-0 L1 links): **0 trip changes** in all 26 trips tested (`V` 16/16,
    `L` 5/5, `I` 5/5 identical to `head`), though it dropped 43/2/2 orphan `list 2` values. Neutral alone.
  - `chainbi` (`bi` + `seq_of` choosing a single carriageway per LCS gap with `fl=0`): **reproduced the exact
    `onec` regression** on `Xativa-est > Valencia-Nord` (`3,478 -> 3,932 s`, 72.7 -> 86.5 km, `1.01x -> 1.14x`) and
    did **not** improve Ronda (`8,743 -> 8,758 s`). **Rejected, not applied to the repo.**
- Corrected Ronda (`Ronda-est > Algeciras-est`) mechanism from `TRIP_DUMP` element-by-element comparison (card
  `5,572 s` / `48,506` `elem_length` units vs `cbench21` `8,743 s` / `69,693` units):
  - L2 segment in `cbench21` is `[k=145 rev=0] + card's exact L2 segment` (`277 rev=0 -> 276 rev=1 -> 137 rev=1 ->
    142 -> 115 -> 111 -> 112 -> 110...` — card also does that `277 -> 276` zig-zag). So `list 3` of `137` was NOT
    why Ronda detoured (cleaning it left Ronda unchanged three times).
  - `cbench21` leaves Ronda in L0 **northwards** to (-5.1483,36.7546), drives **43 L1 links** (`3,192 s` on L1 vs
    card's 11 L1 links / `2,148 s`), reaches San Pedro at (-5.0016,36.501) (`k1=43` in `nav24323.dat:1343488` whose
    `list 2` is `0x8091` -> L2 `k=145` with `rv` `0x8000`), then climbs to L2 through a seed on **`k=145`** (the 42 km
    A-369 L2 link from Ronda) and **pays all 42 km / `f2` 17,739 of `k=145`** between the first two L2 elements
    (`dl` drops `49,192 -> 31,407` over a 300 m ground move), continuing on `277 -> 276 -> ...` like the card.
  - Around San Pedro, `list 3` of L2 `277` in `cbench21` has a single member `k1=14` that heads south ending ~185 m
    short of L2 node `b` (-4.9989,36.4985); L1 links that do go east to that node (`k1=16,20,21,22`) have no `list 2`
    (no L2 parent). Root cause seen in `L2_DEBUG`: `guide_of` built L2 `277`'s guide from L1 `k1=35`'s **detail
    `list 3`**, which in `pre_103` only covered ~70 m of that L1's 190 m (end points of L1 at (-4.9988,36.4985) and
    (-5.001,36.5006), detail members ending at (-5.0005,36.5001)). `plan()` passes `sp=ep=None` to `course_whole`,
    so `course` used `g[0]`/`g[-1]` instead of the L2 link's own `s4` nodes (`t['nodes']`) for its end points.
  - Card L2 `list 3` chain endpoints rule: **5,044/5,044 (100 %)** L2 `kind 0` owners have their `list 3` chain
    starting and ending within **<50 m** of the L2's `s4` nodes (`cbench21`: 525/4,975 >50 m, 106 >500 m).
- **L1 `list 3` carriageway flags law** (documented in `sd_map_format.md`): on card, over **238,271** L1 links
  (kinds 0, 4 and 5), **0** have `0x2000` without `0x4000` or `0x4000` without `0x2000` in `list 3` (every L1 `list 3`
  lists both carriageways or neither; L1 `f2` = sum of `f2` of members with `0x4000` clear, **149,346/149,346** on
  `kind 0`). `gen_region.py` (owner loop ~line 2058 and instance loop ~line 2412) sets `fl = 0x2000` or `0x4000` from
  detail one-way direction `ow = f1 & 0x30` even on non-dual L1 links, while `l1f2` only excludes `0x4000` for
  `L1['flags']` — producing **40,942 `kind 0` L1 with `0x2000` alone** and **34,137 with `0x4000` alone** in `cbench21`
  (34,128 of the latter have `0x4000`-excluded detail sum = 0 while `f2 > 0`), plus 18,438 on `kind 4` and 6,119 on
  `kind 5`. On card, detail `list 2` `0x6000` bits equal the L1 `list 3` entry's `0x6000` bits **1,294,227/1,294,227**.
  - **A/B in progress (`cwrule`, isolated outside repo)**: pass over `list 3` of L1 links in `newblocks[m]` clearing
    `t & ~0x6000` on any `list 3` with `has_0x2000 != has_0x4000` (same length, same members/`ci`/`rv`/`f2`), placed
    immediately **before** the `memof` detail `list 2` pass so detail `list 2` picks up `t & 0xe000` cleanly. Groups:
    `V` (20–22), `L` (103, Ronda), `I` (16, Ibiza) compared to `l2chainbi` `head` runs on the same pre-trees, plus
    fresh `head` vs `cw` on chunk `12` (Girona/Vic) and chunks `53,54` (Tolosa/Donostia).

### Result of `cwrule` A/B and transition-seed trace on Ronda (later audit)

- `cwrule` (`cw`: clearing lone `0x2000`/`0x4000` flags in L1 `list 3` before `memof` so detail `list 2` also loses them):
  cleared 3,274–7,183 L1 `list 3` lists per chunk, converter OK on every chunk, and produced **52/52 trips identical**
  to `head` in seconds and km (`V` 16/16, `L` 5/5, `I` 5/5, `N12` chunk 12 7/7, `N53` chunks 53+54 13/13 — including
  Ronda 8,743 s and Tolosa 2,076 s). **Rejected, not applied to the repo**: the radio's routing on these trips does
  not react to lone carriageway bits in L1 `list 3` (even though card's `list 3` never has them).
- Ronda transition trace (`UC_HOOK_CODE` only at `0x2f79dc` entry and `0x2f7a8c`, reading `w0`, `key8` dest block and
  `k|flags` from `sp+0x30` — 7 transition calls `t=1..7`, same count on card and `cbench21`):
  - `t=5` (`L*2` seeds to L2 externals `kind 5` `k=305,307..321` in `nav00001.dat:1081344`): **14 seeds with the same
    `k` set on both maps** (`w0` only ~1–3 % higher in `cbench21`).
  - `t=6` (seeds into level-1 main blocks, at `kind 5` L1 externals): on **card** the seed into
    `nav24323.dat:1343488` lands on **`k1=82` (`w0=2,737`)**, which is the **L1 external whose `list 2` is `0x115` → L2
    `k=277`** (its owner is `k1=35` of `nav24532.dat:16384`, the L1 of L2 `277`). On **`cbench21` there is NO link at
    all in `1343488` (`kind` 0, 4 or 5) with `list 2` to `k=277` or `276`**, and `t=6` seeds that block at **`k1=193`**
    (`w0=5,003`), an L1 external whose `list 2` is `0x8091` → **L2 `k=145`** (the 42 km A-369 L2 link).
  - So Ronda climbs L1→L2 onto the 42 km A-369 L2 link `k=145` (paying its whole `f2` again) instead of onto the short
    L2 `k=277`, because in `1343488` no L1 instance carrying `list 2` to `k=277` exists — upstream of `list 3` of L2
    `277`/`276` being planned on a truncated `guide_of` course that missed the L2 `s4` nodes (`277`/`276` chains end
    ~185 m / ~300 m from their L2 nodes). A/B `l2ends` (use the L2's own `s4` node position `sp`/`ep` in
    `level2.plan` only when the old guide's end `g[0]`/`g[-1]` is >60 m from that node, with fallback to `None`) is
    being tested on groups V, L, I, N12 and N53.

### Result of `l2ends` A/B (rejected; `level2` course functions left untouched)

- `l2ends` (in `level2.plan`, pass `sp`/`ep` = the L2's own `s4` node positions when `g[0]`/`g[-1]` is >60 m away, with
  fallback to `None` when no course is found): converter OK in all tested chunks (`20,21,22`, `103`, `16`, `12`,
  `53,54`), but **worsened routes broadly**:
  - Ronda 8,743 → **9,189 s** (`1.65x`), Estepona→Marbella 1,676 → 1,878 s, La Línea→Algeciras 1,707 → 1,822 s.
  - Tolosa→Donostia 2,076 → **4,559 s (`2.77x`)**, Irun→Donostia 1,343 → 1,528 s, Bilbao→Donostia 4,529 → 4,711 s.
  - Xativa→Valencia 3,478 → **3,855 s** (`1.12x`), Valencia→Castelló 3,618 → 3,986 s, Requena→Valencia 4,042 → 4,366 s,
    Cuenca→Valencia 10,394 → 10,855 s, Barcelona→Girona 4,349 → 4,790 s.
  - Ibiza unchanged (5/5). Rejected and not applied to the repo (logs kept in `iso_kept_logs`).
  - Why it failed: steering `net.path` through the L2 `s4` node forced courses onto long local detours around the
    interchange (L2 `277` `f2` grew 25 → 116, `276` 21 → 295, `137` `f2` 5,986 → 7,591), inflating L2 costs.
- Summary of rejected `level2` course/member changes so far (all A/B tested, none applied): `chain40`, `bwfix`,
  `onec`, `list 3` projection reorder, `chainbi`, `l2ends`. Together with neutral `bi` (stale `list 2` cleanup alone,
  26/26 identical) and `l1cfix` (L1 copy arm completion) and `cwrule` (lone L1 carriageway bits, 52/52 identical),
  keep `level2.py` course planning (`plan`/`course`/`seq_of`/`guide_of`) and L1 member sets unchanged.

## Session 2027-01-02: Ronda fixed (urban bits, level-2 course end pieces), `cbench22`

Followed the line recommended at the end of the previous session (the start-side climb at Ronda). Tools of this
session (A/B harness over the `cbench19` pre-trees, card audits) are in
`$OPELNAVI_DATA/work/scratch_backup/tools_2027-01-02` (`run_ab4.py` = A/B harness, `abtab.py` = table of A/B logs,
`ciuniq.py`, `l2runs.py`, `l1bits.py`, `urbcal.py`, `l2par.py`, `l1mem.py`; the previous agent's `/tmp/opencode`
harness is copied in `opencode/`).

- **What Ronda → Algeciras really did** (blocks per stage with `loads.py`, links around San Pedro with `l2par.py`):
  the start-side level-1 stage loads the same three main blocks on card and `cbench21` (`nav24005:1622016`,
  `nav24323:1343488`, `2244608`). Two separate faults:
  1. *Speed*: most of the A-397 level-1 links had the urban bit (`f1` 0x40; a 20 km link `k1=94`), card none. Level-1
     `f1` took the first member's bits; the first member lay in San Pedro's built-up area. 3,192 s on level 1 vs 2,148 s.
  2. *Phantom 42 km*: the last 74 m of the A-397 before the A-7 junction (L2 node at (-5.001, 36.5006)) fell in detail
     block `nav24323:966656` (main `4112384`, the Marbella block, moved from `491520`). So `1343488` had no level-1
     link to that node and no external with list 2 = L2 `277` (the card's `k1=82`, list 2 `0x0115`); its only
     transition there was the external of the 74 m piece, list 2 = L2 `145` (the whole A-397), and the route paid
     `145`'s 42 km again after driving it on level 1.
- **Card rules found** (documented in `sd_map_format.md`, no exception on the whole card):
  - level-1 `f1` urban bit = all members urban (34,337/34,353 in 601 main blocks; first member: 27,192); level 2 the
    same over its level-1 members (1,080/1,080); `0x100` likewise. Level-2 `f1` is the card's own (kept) value.
  - **owners and copies list members of ONE child block**: level 1 121,154 owners + 32,940 copies, level 2 2,585 owners +
    456 copies; only externals mix. So level-1 links never cross detail-block borders and level-2 links never cross
    main-block borders. `cbench21`: 1,079 level-1 owners over two detail blocks (six files checked) and 276 level-2
    owners over two main blocks (143 with a short end piece, like San Pedro).
- **Applied** (A/B on `cbench19` pre-trees, groups L=103, V=20–22, I=16, N12=12, N53=53–54, 46 trips, then full bench):
  - `gen_region.py`: level-1 urban bit = all listed members (second carriageway left out, as `l1f2`). Alone: Ronda
    8,743 → 8,098 s, Girona → Vic 3,896 → 3,695, Ibiza −150..−200 s, nothing slower.
  - `gen_region.py` `urban()`: detail calibration against card links matched to OSM (chunks 21 + 103, `urbcal.py`):
    maxspeed ≤ 50 is urban only with a residential cell nearby (g ≥ 1; at g = 0 the card has 25 % urban over 2,319
    links), maxspeed 60 only at g ≥ 5 (12–37 % below). Small gains (Tarifa 1,789 → 1,685, Alzira 2,096 → 2,054).
  - `level2.rehome`: a short end piece (≤ 2 km, shorter than its neighbour run, in range) of a level-2 course that lies
    in another main block moves to the detail block of the adjacent piece (middle pieces were already handled).
    Ronda 8,072 → 5,884 s (1.06×); `1343488:43` now reaches the L2 node and `1343488` has an external with list 2 =
    `0x0115` (L2 `277`), as on the card. Only cost in A/B: Valencia → Gandía +67 s (in the full bench +33 s).
- **`cbench22`** (`bench.py` from card in plan order, 18 chunks, `run_cb22.sh`): converter OK on all 18; **61/61 finish**
  (45/45 battery, 11/11 all11, 5/5 Ibiza/Palma). Vs `cbench21`: 14 identical, 42 faster, 5 slower by 10–33 s (Estepona,
  Vitoria, Fraga, Terrassa, Gandía; all 0.84–1.03×). Ronda 1.57 → 1.06×, Zaragoza → Huesca 1.19 → 1.05×, Girona → Vic
  1.23 → 1.17×, Buñol 1.41 → 1.37×. Mean ratio to the card over 52 trips 1.010 → 0.989; trips > 1.25×: 3 → 2 (Buñol,
  Tolosa). Tortosa (`rnw_v24`): converter 1849/1849, 21/21, 18 same + 1 tie, −3..+55 s (unchanged). Unit tests 51/51.
- **Tried and NOT applied**: ending level-1 links at detail-block borders too (`is_l1_node` `li['blk'] != lj['blk']`,
  plus detail-border cuts in `dual_links`). It meets the card rule (0 multi-child regular owners in chunk 103) but
  San Antonio → Ibiza had no route (9 → 6) and Girona → Vic +190 s, Albacete +105, Buñol +97, Manises +110. Stage trace
  of the Ibiza failure (`loads.py`, tree `sep_bench_I_u12d`): on the destination side the detail → level-1 transition
  step fetched 1 block instead of 3 and the level-1 → level-2 step none (no level-2 seed). **Next step for this rule**:
  find with the transition trace (0x34ce08 items with `0x40000`, see cheat sheet) which externals with list 2 the extra
  level-1 nodes at detail borders removed near Ibiza-ayto, before trying again.
- The working machine changes after this session (owner moves from WSL to native Arch Linux with more RAM): recreate
  the venv (`unicorn==2.1.4` etc.) and re-check `navpaths.emu_procs()`.

### Gaps that remain (view at 2027-01-02)

1. Detours: Buñol 1.37× (copy nodes at level 1 with fewer arms than the owner's node: card 98.5 % complete, ours 88.9 %),
   Tolosa 1.26×, Requena 1.18×, Girona → Vic 1.17×, Eibar 1.11×, Alzira 1.10×.
2. Card structure not yet met: level-1 owners over two detail blocks (see above), level-2 owners over two main blocks in
   the middle of a course (~190 left), level-2 `list 3` chain jumps > 150 m (9 % of owners; card none), level-2 chains
   ending > 50 m from their node (10 %), level-2 `f2` outliers, a level-1 network ~45 % denser than the card's.
3. Coverage: the bench has 18 of 105 chunks and 61 trips; the rest of the peninsula was last run on full builds of v5.
4. Speed inputs (class, urban bit) come from OSM tags with card-calibrated rules that are right on most links, not all.
5. Not verified: whether the drawn map and the address search still come from the card's own data (new OSM roads might
   be routed over but not drawn or searchable); voice guidance; time-dependent bans and TMC.
6. Use in the car depends on the radio accepting the card (signature / CID check), which this project must not work around.
