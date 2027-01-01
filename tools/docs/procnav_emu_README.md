# procnav_emu.py — run ProcNav functions on a PC

`tools/emu/procnav_emu.py` loads `ProcNav.elf` from firmware v2.08 into a
[Unicorn](https://www.unicorn-engine.org/) MIPS64 little-endian CPU (NEC VR5432
model) and calls single functions. It is a test bench for checking our map
decoders and encoders against the radio's own code. It does not boot the
system and draws nothing.

The firmware is **not** in this repository. Extract your own `ProcNav.elf`
with `tools/xozl_tool.py` and pass its path.

```bash
pip install unicorn capstone
```

```python
from procnav_emu import ProcNav
emu = ProcNav('/path/to/ProcNav.elf')
buf = emu.alloc(0x100, b'...')
ret = emu.call(0x11c534, buf)          # args 1-4 in $a0-$a3, others on the stack
```

## How it works

- `ProcNav.elf` is a 32-bit MIPS IV executable for the O64 ABI (`e_flags`
  `0x30982001`): 64-bit registers and 32-bit pointers. Arguments 5 and up go
  in the caller's stack at `sp+0x20`, `sp+0x28`, … in 8-byte slots.
- Both `PT_LOAD` segments are mapped at their link addresses. The stack, a
  bump heap and a return page are mapped above them.
- `malloc` (`0x7fb778`) and `free` (`0x7fb970`) run in Python. Trace and log
  functions return 0.
- System calls go through stubs ending in `syscall 0x26` with the service code
  in `$v0` (for example `0x7fbb70`). Any system call, or a jump into
  `_Unwind_Resume` (`0x808060`), stops the run with an error naming it.

## v2.08 addresses found so far

Function bounds come from `.eh_frame`, which covers 57,304 functions (84 % of
`.text`). Small leaf functions have no entry there.

| Address | Function |
|---|---|
| `0x7fbb48` → `0x803844` | `memcpy` |
| `0x7fbb68` → `0x8037d8` | `memset` |
| `0x11c534` | builds the four CPRNAV_2 code tables (4 × 0x2c bytes) |
| `0x11bae8` | builds one code table `(table, index)` |
| `0x11464c` | initialises a block decoder state `(state, tables)` |
| `0x114694` | reads n bits from the stream (LSB first, refilled 32 bits at a time) |
| `0x114768` | reads the block header (u16 pair, u32 pair for 64 KiB blocks) |
| `0x1147f4` | selects the code table |
| `0x11481c` | `decode_block(state, src, dst, dst_len, block_size, mode)` → 1 if OK |
| `0x11c808` | parses and checks the CPRNAV_2 file header |
| `0x9a19c` | `dev_CompressionDecorator` read state machine |
| `0x18d6e4` | route calculation: converts one raw road block to its internal form `(conv, block, block2 or 0, key8, &status)`; `conv+0xc` = 128 KiB output buffer |
| `0x184ea4` | lookup in the country/class table at `conv+0x10` (entries of 0x84 bytes, u16 key, returns byte +2) |
| `0x190118` | lookup in the second resource at `conv+0x14`: `nav_root.dat` record `0x2b` |
| `0x187b78`, `0x187be4` | converter constructor and initialiser `(conv, size, country_table, resource2, byte, &status)` |
| `0x185134`, `0x185b14` | country table constructor and loader (records `0x16` and `0x39` of `nav_root.dat`) |
| `0x1900a4`, `0x190334` | second resource constructor and loader (`nav_root.dat` record `0x2b`) |
| `0x2f8108` | route search core loop (12.7 KiB), called from `rc_calc_control` |
| `0x2f4a5c` | turn-ban test `(node, …, arm A, arm B)`: bit `(A−1)·n + (B−1)` |
| `0x2f6dd8` | arm passability: `f1` bits 11/12, and bit 4 or 5 depending on which end the node is |
| `0x20f6bc` | mixes three cost components with the route profile's weights |
| `0x184f3c` | country table lookup → pointer to the 0x84-byte entry |
| `0x185848`, `0x1859d4` | copy default speed pairs into the profile; speed of one link by class and urban flag |
| `0x181bac` | position of a link number in a node's arm list |
| `0x179f2c`, `0x17e0c0` | static initialiser of the route database cache (`RCalcDatabase`, global at `0xfbf9b8`) and its init |
| `0x7ed100` | static initialiser of the time-domain cache (global at `0x1064818`, `.ctors` entry `0x7ed184`) |
| `0x1874bc` | looks up a link's time domain (text at `heap + 2·n`) in that cache and checks it against the trip times |
| `0x34f360` | gives the loaded links their slots (one item per physical link); `0x34f1bc` passes a slot through list 4, `0x30a01c` decides whether an external takes one itself, `0x34c744` checks that every item has one (`0x22800015`) |
| `0x34ce08` | builds the detail → level-1 transitions from the reached items with flag `0x40000` (level-1 members leaving the loaded blocks); `0x34d7c0` hands them to the level-1 search |
| `0x181364` | get a road block from the cache by its 8-byte key; on a miss loads it via `0x180668` and inserts it with vtable slot 28 (`0x1816b0`) |
| `0x217ae8`, `0x2193e4` | route process constructor (object of 0x67a8 bytes) and its thread init (member allocations) |
| `0x3262e0` | route process state machine; state at `+0x1ce8`, handlers in the table at `0xbf1a74` |
| `0x325f84`, `0x320584`, `0x32170c`, `0x324be4` | states 1 (start job), 5 (glue area around the start), 8 (calculate), 9 (build the route list) |
| `0x2f0254` | calculation main, called by state 8 |
| `0x20f584` | lookup in the per-country speed profile of the route options (`proc+0x2010`) |
| `0x20fe18` | time of a route element from the speed profile |
| `0xb64b10` | finds a typed record `(u16 size, u16 type)` in a list given by a (u16 offset, u16 count) pair |
| `0xb66910`, `0xb66814` | copy root header records `0x16` and `0x39` |
| `0xb67060` | copies a root data block (record `0x2b`) |
| `0xb64bb4` | finds a block section by number via the header's mask (+0x16) and table offset (+0x18) |

Decoder state: `+0` tables, `+4` bit stream, `+8` literals, `+0xc` output,
`+0x10` output length, `+0x1c`/`+0x20` bit count and buffer, `+0x24`–`+0x2c`
from the table, `+0x30` zero fill.

## Where the road network is read

- Map database readers: `components/mdbcomp/RoadData*` (about `0x2c0000`–`0x2f0000`). Route
  calculation: `components/rccomp` (about `0x180000`–`0x360000`).
- `0x18d6e4` is the only function in the binary that reads the road-block header fields +0x11 and
  +0x14 to +0x19. With an empty country table it runs through all 375 links of a Tortosa detail block
  and then stops at `0x190118`, which needs the second resource.
- With the country table and record `0x2b` loaded by the firmware's own loaders, the converter
  completes on a Tortosa detail block: it returns status 0 and builds a 32 KiB internal block from
  375 links and 266 nodes. The country lookup returns only one flag byte. Speeds are used later, in
  route calculation.
- The FPU must be on (Status CU1 and FR): the country loader uses doubles. The MIPS IV FPU
  extensions (`madd.d`, `ldxc1`, `cvt.d.l`, …) also need the XX bit (Status bit 31): without it
  Unicorn raises "reserved instruction" on them.
- A trace format in the firmware lists, per link: `nat` (country), `up'cl` (class), `likm`,
  `a'speed` (average speed) and `s'lim'ad`. Speed is therefore a per-link value in the firmware's
  model, not only a class default.

## Full route calculation

`tools/navmap/rcalc/rcalc_run.py` runs the radio's own route process on a
PC, from a start and a destination link to the finished route list:

1. The route database cache is built with the firmware's static initialiser. The time-domain cache is
   built by its own static initialiser too (`0x7ed100`): state 9 looks up the time domain of every route link
   that has one (types `0x71`/`0x72`, for example on some level-2 links), and without the cache that lookup
   dereferences a null pointer. The emulator does not run the other 535 `.ctors` entries. The trip times
   (`+0x1c80` departure, `+0x1c88` arrival, 64-bit) are left at 0, as the process constructor sets them.
   Road blocks are loaded
   on demand: the loader `0x180668` is replaced by Python, which converts the block with the
   firmware's converter (`0x18d6e4`) and inserts it through the cache's own insert method.
2. The route process object is built with its constructor and the member allocations of its thread
   init. Messages to other threads are logged and not sent.
3. The job is written directly into the process: the two location descriptors (start at `+0x1d14`,
   destination at `+0x1e04`), handles and database id at `+0x1c70`, the route type shares at
   `+0x1f10` (+0x3d fast, +0x3e short, +0x3f green, in %) and the per-country speed profile at
   `+0x2010`. In the radio the job comes from the HMI in a message handled by state 0.
4. States 1, 5, 8 and 9 run in turn. State 9 builds the route list; with the trace flag on it also
   prints the summary (`found a route … length … time …`).

Location descriptor (0xf0 bytes):

| Offset | Content |
|---|---|
| `+0x6c` | array of sub-locations (12 bytes: longitude, latitude in units of 360°/2³², two u16) |
| `+0x84` | array of road blocks (16 bytes: 8-byte key, level byte, u32 number of entry points in this block) |
| `+0x9c` | array of entry points (28 bytes: `+8` resistance, `+0xc` ROSA, `+0x10` GBWZ, `+0x11` position along the link in %, `+0x16` block index, `+0x18` link number, bit 15 = direction) |

Each array is `{+0 memory, +4 size in bytes, +8 direction 1, +0xc count, +0x14 init byte 1}`.

Route list: a container (flag `0x20000` at `+0x44`) holds one sub-list per level at
`+0xc0 + 0x3c·level`. A leaf holds a u16 count at `+0x7a` and elements of 0x74 bytes at
`list + u32(+0x6c)`. Element fields found so far:

| Offset | Content |
|---|---|
| `+0` | u16 link number in its road block (bit 15 = travelled against the link direction) |
| `+4` | u32; 0 on a marker element where the route changes network level (its coordinates are 0) |
| `+0x10` | u32 index, counted from 1, of the **next element**; `0x10000` (or 0) on the last one |
| `+0x24` | i32 lon, i32 lat of the link's **end point** in the direction of travel (360°/2³² units) |
| `+0x2c` | u32 distance still to go to the destination, in length units of about 2.39 m |
| `+0x30` | u32 time still to go, probably in seconds |

The route list is a **linked list** through `+0x10`. With one start entry point (start direction fixed) the
elements are stored in order, and `+0x10` of element `i` is `i + 2` (checked on all 3,552 elements of the 39
validation trips). With both directions of the start link given, the list holds one route per entry point and
the routes share their common tail. The car's own direction (the first entry point) can get "drive the start
link, turn round, then the best route": its head is the start link the other way, with the U-turn cost and the
link's time on top. The summary that state 9 prints describes the best route only: its length (the return of
`0x1ab5e0`) and time (`0x1ab560`) equal `+0x2c` and `+0x30` of the best route's first element.
`tools/navmap/rcalc/route_list.py` (`route_chain`) follows the list from that element; `radio_route` returns it as
`route`, and the whole list as `elems`.

**Route length.** `+0x2c` counts the start link whole and the destination link half, in `f2` units (256
coordinate units, 2.389 m), rounded down. Over generated Tortosa data (`tools/navmap/gen/gen_route_test.py`), on
every trip where the radio's route is link for link the reference router's (18 of 19 finished trips), the summary
length equals the sum of `f2` along the route (destination link half) to the unit.

**Route time.** The summary resistance is whole seconds, built link by link:
`round(f2 * 2.3842 m / speed)` for each link (half up), plus the turn cost into the next link (whole seconds
from the node's turn matrix, or the U-turn table), with the start link whole and the destination link as
`its whole seconds // 2`. For time the radio takes one f2 unit as `256 * 40,000,000 / 2^32 = 2.3842 m` (the
earth as 40,000 km round), not the `2.3887 m` of the length summary: one factor in 0.99777..0.99845 fits all
1,288 links of the 18 identical trips, and 40,000 / 40,075 = 0.99813. With this model the time of each of
the 19 radio routes, costed on the generated graph, equals the radio's summary to the second.

**Crossings count before cost.** The search compares two ways to the same link first by a small counter and only
then by cost (`0x2a266c`: counter, then cost, then a third value; lower wins). The counter travels with each
label (6 bits, stored at bits 19–24 of the label word `+0x10`) and has three 2-bit fields, each capped at 3
(search core `0x2f9200`–`0x2f9460`):
- bits 2–3: steps between a restricted and an unrestricted link, and, between two links of the same kind, steps
  into or out of class 7. Restricted means `f1` bits 10–11 (service road, pedestrian street) or a restricting
  attribute (`0x2f6c9c`, `0x2a8154`);
- bits 0–1: steps off a link with `f1` bit 3 onto one without it (only in one search mode);
- bits 4–5: steps from a block with flag bit 0 (`+4`) into one without it.
So the radio does not leave the streets for a service road and come back, even where that saves time: on
generated Tortosa blocks it drove 146 s and 7 s longer on two trips rather than use a few one-way service roads,
and clearing `f1` bit 10 in a copy of the blocks gave the reference router's routes. `gen_route_test.py` counts
the restricted and class-7 steps (`crossing`) and searches by (count, cost).

**No link twice.** A route does not use the same link twice, except to turn round on it at once (link back,
then the same link forward). On generated data a flat search turned round by driving out along a road, round a
service road and back along the same road; the radio took a dearer route without the loop (2 trips), and a
short emulated trip that needs a turn confirmed that turning round at once on one link is allowed.

Link numbers are local to each road block, and a link on a block border exists in both blocks, so
an element is identified by its number together with its end point. On longer trips the route
climbs to the main-road network: between two marker elements its links belong to the main-road
blocks (section mask `0x53f`), which are much longer (one link of 2.6 km on a Tortosa trip). The last
element repeats the final link and marks the destination point.

Without a speed profile the calculation still finishes, but state 9 cannot time the route list
(status `0x22800001`). With the three route type shares at 0 and the per-block entry point count
at 0, the calculation ran but the route list came out empty; which of the two caused it was not
tested separately.

## Search hierarchy

The trace of a long trip names seven search stages, one call of the search loop `0x2f8108` each:
`L*0 <-- L*1 <-- L*2 <-- D*3 <-- D*2 <-- D*1 <-- D*0`. The search starts at the destination (D),
climbs the network levels 0 to 3, then comes down again to the start (L).

All road blocks are chosen and loaded in state 5 (the "glue area", `0x3205f0`), before the search
starts. The driver is `0x312174`; its second argument is the glue object. That object has two sides
(`+0xc` and `+0x10f0`). Each side holds one set per level, at `side + 0x14 + 0x434·level`. The set's
container is at `+0x20` and holds:

- a u16 count at `+0xe`;
- a u8 header size in words at `+0x10`;
- 16-byte entries at `+4·header`, each an 8-byte block key followed by flags.

On a 12.6 km trip the sets held 16 detail blocks around the start and destination, 4 main-road
(level 1) blocks, and 2 blocks each at levels 2 and 3. These upper-level blocks are in `nav00001.dat`.
The detail blocks were:

- the start and destination blocks;
- some of their neighbours;
- a second ring added by `0x30f554`.

Running only states 1 and 5 took about 16 s, against about 3 minutes for the whole calculation (before the fake
objects shared one code hook; a whole route now takes 5–20 s). It
gives the radio's own selection.

What this means for the route:

- Detail roads are used only inside the selected detail blocks. Blocks overlap, so a road counts
  if any of its copies lies in one of them.
- Everywhere else the route uses main-road (level-1) links. In the final route time a level-1 link costs as
  much as its member detail links, plus the turns between them. Its member list can skip short pieces, and the
  short connector roads between two level-1 links appear in no member list. The radio counts both
  inside the level-1 link there. The search itself costs a level-1 or level-2 link by its own f2 (kept at
  `+0x24` of the converted record), which on the card leaves out the links inside junction areas (`f1` bit 13,
  see `sd_map_format.md`).
- A detail-only search therefore finds routes the radio cannot see. On one 12.6 km trip it found a
  route 20 s faster through a block the radio had not loaded.

A router built on these rules produced the radio's route on 38 of 39 test trips: 37 with the same
links, and one that takes the same roads through their copies in another block. The last one is an exact cost tie: two ways
round the same city block, with the same link lengths and turn costs in a different order.

## Start and destination on block borders and inside junctions

- **Block borders.** A link on a block border has a copy in each block. The copy carries `f0` bits 14
  and 15, and the radio translates it to the original. `radio_route` gives the radio every copy of
  the start and destination links, as map matching would. This changed none of the test routes.
- **Junction-internal links** are links inside a junction, marked by `f1` bit 1. When the start is on
  one of them, state 5 adds the junction node behind it as an extra start point (a "ZeroCell" in the
  job trace). The emulated radio then either builds a detour of 2 to 3 minutes, in one case through a
  one-way link driven backwards, or finds no route (state 9 ends in state 6).
  - This happened on all 5 such starts tried, and on none of the 39 ordinary test trips.
  - It is the radio's own code. Whether its map matching ever places the car on such a link has not
    been checked, so it is a point to watch in the car test.
  - Test trips should not start or end on these links.

## Countries (Andorra, Portugal, Gibraltar)

- **Country of a link.** The search reads it with `0x181d58`.
  - First it takes the converted block's `+0x50`. The converter (`0x18d930`) sets it from a type-`0x1d`
    record of the raw block, or else from the record set given as its third argument (the loader passes
    request `+0x18`; the emulator passes 0).
  - Detail blocks have one country (Spain `0x1670`, Andorra `0x5c4`). Main and level-2 blocks that hold
    more than one have 0 there. Their own links and copies then carry a list-0 record 29 (`0x1d`) with
    the country. Externals carry none, and the search reports `0x21800116` for them, which is harmless.
- **Speed profile.** With the country, the search looks up the job's per-country speed profile
  (`proc+0x2010`, lookup `0x20f584`, used by `0x210048` and `0x20fe18`).
  - A country without an entry, or with speed 0 there, stops state 9 with `0x22800001` (report at
    `0x20ff04`). A trip from Lisbon crashed on a null pointer instead.
  - The emulator used to give the profile one entry, Spain. Every trip in Andorra, to Gibraltar or in
    Portugal then failed, also with the original map.
  - Now every country of the country table gets an entry with its own default speeds (`+4` of its
    0x84-byte entry; the four IBE countries have the same speeds, and only Gibraltar's limits differ).
  - The radio's route elements on the 22 stored validation trips stay byte for byte as before.
- **End points.** Places must not snap to junction-internal links (`f1` bit 1, see above). `ibe_trips.py`
  skips them. La Seu d'Urgell's town hall had snapped to one, and every trip ending there found no route.

## Time restrictions and the radio's settings (registry)

- **Trip times.** `proc+0x1c80` (departure) and `+0x1c88` (arrival = departure + `0x178ebc(…)`) are 64-bit
  Unix seconds (`0x7ee730` turns them into a `struct tm`, epoch 1970). The emulator leaves both at 0
  (Thursday 1-1-1970 00:00).
- **Time-dependent restrictions are not applied by default.** Every restriction check goes through `0x187664`.
  When the restriction depends on the time (bits `& 7` from `0x187304`), a flag decides:
  - 1 = ignore it;
  - 2 = always apply it;
  - 0 = evaluate the time domain against the trip times (`0x1875e0` finds the text, `0x1874bc` evaluates it).

  The search takes the flag from `0x186d00(route options = proc+0x1f10)`: 1 unless options `+0xf4` is 1, then
  2 if byte `+0xf9` is 2, else 0. Options `+0xf4` is "avoid regular administrative closures". The HMI sends
  it with the job, and `0x31b6b4` sets it (with `+0xf9 = 1`) when the setting `FORCE_AVOIDREGULARADMINCLOSURES`
  is on. In the radio's registry that setting is 0, and so is `FORCE_AVOIDSEASONALCLOSURES`. On Valladolid →
  Burgos (card) all 8,663 checks passed flag 1 and no time domain was evaluated. So the trip times only matter
  if the HMI asks for the closures to be avoided.
- **Route calculation settings.** The processing thread's init method starts by loading its settings
  (`0x2193f8` → `0x218a18`). This fills the config objects at `proc+0x42c0` and `+0x43d4` from the registry
  key `HKLM\SOFTWARE\BLAUPUNKT\PROCESS\NAVAPP\NAVI\APP_CONFIG\RCCOMP\…`, through `0x215358` →
  `0x3e00` (OS registry read). There are 106 values, among them:
  - U-turn resistances per road class (normal, complex, urban);
  - glue-area punishments (distance, fuel, time, per level);
  - route resolution per level;
  - the `ROSA` avoid options;
  - `TIME_ARRIVAL_BASE_SUPPLEMENT`;
  - `VGSTACK_MEMORY_SIZE`.

  The values are in `registries.uli` of the update ISO (`dnl/bin/system/adit/g__eeu10` and `g_mpeu10`, which
  are identical here).
  - Before, the emulator did not run this step and kept the constructors' defaults, which differ in about 60
    values. For example, the U-turn resistance was 100/120/90 by class in the defaults and is 180 for every class
    in the registry (complex U-turns: 100).
  - Now `rcalc_run.Process` runs `0x218a18`, with `0x3e00` answered from the registry (`route/radio_settings.py`,
    file `navpaths.REGISTRY`, override `OPELNAVI_REGISTRY`). `EMU_REGISTRY=0` keeps the defaults. The PC routers
    take the U-turn table from the same place (`radio_settings.uturn_table()`, `route/uturn_tab.py` →
    `uturn.pkl`, `gen_route_test.py`).
  - Effect on the 39 validation trips of the original map:
    - 1 route changes (`batch_long2 random 2 (12.6 km)`: 156 elements instead of 171). With the 180 s U-turn
      it is now the hierarchy router's route.
    - The 17 Tortosa trips and the others keep their cost.
    - The stored routes were recomputed with the registry (old ones in `work/emu/out_defaults`). Hierarchy
      router: 38 identical + 1 exact tie, as before. Emulator regression on the 22 trips with a stored path:
      22/22 byte-identical.
  - Generated Tortosa map (`gen_route_test.py rnw_v7 21 2`): 19 trips finish; radio time = reference time on
    all 19 (18 same path, 1 exact tie). The other 2 have no route on either side.

## After the route: status, route list hand-over, guidance

- **Status properties.** The thread's init method makes two status properties (`0x218080`):
  - RouteStatus (FI function `0x903`, built by `0x326ec0`) at `proc+0x679c`;
  - ProcessStatus (`0x902`, built by `0x32702c`) at `proc+0x67a0`.

  States 1–11 update them: RouteStatus through `0x217190` → `0x327a70`, ProcessStatus through `0x327158` /
  `0x327528`. An update copies the new value to property `+0x3c` and calls `0x7dd020`, which notifies the
  registered clients in other threads. The emulator used to stub the senders. Now it makes the properties
  (`0x7dbe60`, the framework registration, is stubbed for the route process, which has no property server, and
  `0x7dd020` for its two properties) and keeps every update in
  `radio_route(...)['status']`. `EMU_PROPS=0` gives the old stubs. Routes do not change (regression 22/22).
- **Route list hand-over.** State 9 runs twice:
  - the first call computes the route;
  - the second (state 9 → 0) builds the final RouteStatus.

  `0x327a70` stores the route list in the shared memory pool (pool `+0xd0`, vtable `+0x70`). The handle goes into
  the status at `+0x84`, e.g. `0x27`. The radio then checks the route list's flag `+0x48` bit 3, "has decision
  points". Without it, the radio prints `found route contains NO DP for guidance` and signals an event
  (`0x7e11f4`). `gen/ibe_trips.py` reports this as `guidance_dp`, and `bench.py` flags it.
- **What happens next in the radio** (not emulated yet):
  1. The route-calculation master thread receives RouteStatus (`0x33afb0` → `0x33ad64` → `0x33a114`). It
     fetches the route list memory object by that handle and stores it in the trip handle database
     (`s32MergeAndStoreNewRouteList` `0x339c40` → `s32StoreRouteListInTHDB` `0x22c41c`).
  2. The route-info thread reacts to the same status (`s32OnRCalc_RouteStatus_Status` `0x27819c`).
  3. The route-info worker (`rc_ri_thread`, `vCreateRouteInfoListSets` `0x1a04f0`, per route handle
     `0x1a003c`) builds the route info database: crossroads, names, signposts, simple instructions (registry
     `APP_CONFIG/RCCOMP/RIDB`).
  4. Guidance (`components/guidance/Worker`) makes the manoeuvres, and `guidance/Acoustic` the voice.
  5. Crossroads are merged from neighbouring clusters through the map database (`mdbcomp`, `u16MdbReadCluster`).
- **TMC** is a separate component (`dapi/tmc`, tables in `data/data/tmc/`). It is not emulated.

### The route interface thread (RIF) in the emulator (`rcalc/ri_emu.py`, work in progress)

- `ri_emu.RouteInfo(pr)` makes the RIF thread (`rc_rif_tclThread`, `0x1a7c50` / init `0x1a8d4c`) and the RI worker
  (`rc_ri_tclThread`, `0x193d84` / init `0x1a0ad4`) next to the route process, with the OS parts replaced. Both get
  the trip handle database (THDB) at `0xfb7530`, a global that the application passes to both constructors
  (RIF: RouteInterface `rif+0x84c`, field `+0x34`; RI: `ri+0x624`). The RouteInterface also holds the map
  database (`+0x38`, `0xfbf9b8`).
- **Message map.** RIF dispatches CCA messages through a table that the static initialiser `0x1a125c` builds at
  `0xfc0198`: 16-byte entries `(u16 app, u16 service, u16 function, u16 opcode, handler)`. RCFI is service
  `0x2c` (`0x2c0045`). Function ids (names from the `0x216798` switch): `5` CreateTrip (`0x27f2ec`), `6` GetTrip,
  `7` KillTrip, `0xa` StartRouteCalculation (`0x27ec44`, master part `0x3408fc`), `0xb` Stop, `0xe`
  RouteInfoStatus, `0xf` GetAvailableRouteInfo, `0x10` GetRouteInfo (`0x27dbcc`), `0x903` RouteStatus
  (`0x27819c`, opcode 6 = status), `0x902` ProcessStatus, `0x911` SetCalculationJobAndActivateRoute, ...
  Service `0x1f` function `0x105` is the guidance status (`s32OnRG_GuidanceStatus_Status`). RTTI names are
  available: the typeinfo pointer is at `vtable - 4`, its name at `typeinfo + 4`.
- **AMT messages.** A message object holds data pointer `+4`, size `+8` and a shared-memory handle `+0xc`.
  `0x7b84` allocates it with `0x7c8f28(handle, size, kind)` and maps it with `0x7c8b20`. Kind 2 is the OS
  message pool and kind 1 the process heap. Turning kind 2 into kind 1 (a stub that changes `a2` and lets the
  original code run) is enough for the firmware to build, serialize and read messages: FI object → message
  `0x875fd4(msg, obj, version)`, message → object `0x875f20(msg, obj, version)`. FI vtables: slot 4 = Write,
  slot 5 = Read.
- **CreateTrip** (`rcfi_tclMsgCreateTripMethodStart`, `0x27ae88`): `+8` "use the car position" flag, `+0xc`
  start `fi_tcl_LocationDescription`, `+0x20` speed profiles, `+0x34` user profiles, `+0x54` vector of
  `fi_tcl_TripSegment` (destinations), `+0x64` vector of `fi_tcl_RouteDefinition` (one per route handle, route
  options per segment). The handler takes a free trip number (counting down from 10: the first trip is 10),
  adds the trip (`s32AddTripHandle` `0x22bba8`), and runs the FI → THDB visitor (`0x279834` / `0x29c074`). The
  visitor adds the trip segments (`s32AddTripSegment` `0x22e918`), the route handles (numbers from the global
  counter `0xfc0c68`, the first is 1; entries of 0xbcc bytes) and stores the raw message as the trip definition
  (`0x22833c`). `s32StartRCalc` (`0x331774`) later builds the route worker's job from that stored message.
- **Locations.** A `LocationDescription` is a list of 24-byte criteria. A location is a criterion of data type
  `0x15` (`+0x10`) whose binary container (`+0x14`) holds a serialized `fi_tcl_NavLocationBinContainer`:
  container type 2, then `fi_tcl_NavLocationDesc` type 1 → `fi_tcl_NavLocationDataDesc` (0x40 bytes):
  - `+8` DataSetId (must equal the map's, THDB `+0x83d8`, else "invalid DataSetId");
  - `+0x10` indexed destination type 1–4;
  - `+0x14`, `+0x24` vectors of `fi_tcl_PositionWGS84`;
  - `+0x38` nav data type: 1 intersection (`NavIntersectionDestinationZeroCellListSet`), 2 street
    (`NavStreetDestinationOneCellListSet`), 3 spot (`NavSpotDestinationOneCellListSet`);
  - `+0x3c` that list set.

  A spot list set holds a vector of `fi_tcl_NavClusterDesc` (16 bytes: level `+4`, u16 `+6`, u32 `+8`, u16 `+0xc`)
  and a vector of `fi_tcl_NavSpotDestinationOneCellDesc` (100 bytes): one-cell `+4` (link reference
  `+8 & 0x3ff`), direction `+0xc`, cluster index `+0x18`, side `+0x20`, three EMU offsets `+0x28`/`+0x30`/`+0x38`,
  WGS84 position `+0x40`. RIF converts them (`0x2912d0` spot, `0x291564` street, `0x2917f8` intersection) into
  the same cluster + one-cell tables that `rcalc_run.Process.set_locdesc` writes into the job by hand. **The
  HMI gives destinations as block keys + link references.**
- **What guidance reads from the map.** The RI worker builds one list set per kind of information
  (`rc_ri_tcl*ListSetCreator`, strings at `0xbdd3c8`–`0xbdd970`): country, state, county, city, city
  district and built-up area names; road names and road numbers; lane info; destinations; intersections; data
  and extra descriptions; POIs; traffic signs; signposts; required permissions; shape points; simple
  instructions; direction info; entry/exit points; time-dependent closures.
- **The whole request chain runs** (`radio_route(..., via_rif=True)`; `RouteInfo.announce_dataset`,
  `create_trip`, `start_route`, `activate`). On the Tortosa test trip it gives the same route as the hand-made job
  (same links, cost and length). What each step needs:
  - **DataSetId.** The database announces it with the `RDBAccessibility` status (`rcfi_tclMsgRDBAccessibilityStatus`,
    ctor `0x191114`, id at `+0xc`). RIF (`0x277d98`) and RI (`0x2317f4`) store it in the THDB (`+0x83d8`). The route
    process keeps it at `proc+0x624` (`0x314c74`). The value is `DATASET_ID` of `cryptnav/data/dataset.cfg`. The job
    carries it as the database id (`proc+0x1c78`), and opening a cache handle (`0x17dc8c`) fails with `0x21800c13`
    when it differs from the database's own id (`+0x598`; `rdb_emu` uses 1 on the hand-made path).
  - **Object point.** `NavLocationDataDesc +0x14` must hold at least one WGS84 position, else "ObjectPointRef list
    has no entries".
  - **Route criteria** (`fi_tcl_RouteSegmentDefinition +0x28`, vector of `fi_tcl_CurrentRouteOption`: type `+8`,
    weight `+0xc`). Checked by `0x285654`: the weights must add up to 100 (`0x247`); type 1 / 2 / `0x24` set the
    fast / short / economic flags, and at least one must be set (`0x227`). They become the shares at
    `proc+0x1f4d..0x1f4f`.
  - **The job.** `s32StartRCalc` builds RCFI `ActivateRouteCalculation` (function `0x904`, opcode 7) from the
    stored trip with the generic FI visitor `0x8a4d18` and sends it on RIF channel 1. The route process reads it in
    `s32OnActivateRouteCalculation` (`0x31c514`): the same visitor walks the message, and the read visitor
    `rc_rcalc_tclReadVisitorActivateRouteCalculation` (vtable `0xbf33a8`, one slot per FI type) copies it into the
    process: ids `proc+0x1c70`, locations `0x1d14`/`0x1e04` (`0x32b98c` positions; `0x32bf20` spot, `0x32bd10`,
    `0x32bb34` street and intersection list sets; FI field `0x247` = start, `0x246` = destination), route options,
    speed profiles (`0x356a68`).
  - **Spot one-cells.** One entry per link with a direction `+0x10` (`e8_NavOneCellDirection`, as read in
    `0x32bf20`: 1 both directions, 2 against the link only, 3 both, 0 none; there is no "with the link only"). The
    process sets bit 15 itself. RelLength = 100 · offset `+0x2c` / length `+0x34`. The resulting tables are
    `set_locdesc`'s, except that the first 8 bytes of a one-cell entry hold its WGS84 position (`set_locdesc`: -1,
    -1).
  - **Street and intersection destinations** reach the process as references to objects of a block (third table
    of the location descriptor, `+0xb4`, count `+0xc0`: cluster index, type 1 / 2 / 3). State 1 (`0x210ca0` →
    `0x214360` → `0x213f4c`) turns them into one-cells by reading the block's objects (`0x181c28`, `0x186cd0`).
    Address search therefore depends on block contents beyond the road graph.
  - **Speed profiles.** The job brings one entry per country of the database (`0x1d22`, `0x1670`, `0x05c4`,
    `0x4254` for IBE), with no speeds. In the car the HMI sends them (CreateTrip `+0x20`, `fi_tcl_SpeedProfiles`).
    `radio_route` fills each country's default speeds after state 1 on both paths.
  - **Emulator glue.** The handler asks the state chart (`proc+0x1c0`, absent here) whether it accepts an event
    (`0x7de394`): `activate` answers no while the job is taken. An empty object at `proc+0x1c0` instead made the
    route states loop. The handler answers the job at once (MethodResult, `0x31c95c`) through `proc+0x34`, a
    server channel of application `0x1e`; `activate` hands the answer to RIF (`0x27560c`).
- **After the route** (`RouteInfo.deliver_status`, works):
  - Message opcodes, from the thread message maps (entries of 16 bytes: service | 0x45, opcode << 16 | function,
    handler): 2 MethodStart, 5 abort, 6 error, 7 MethodResult, 8 status, 0xa/0xb/0xc result first/middle/last.
    The RIF map is filled by `0x1a125c` (table `0xfc0190`), the RI map by `0x193994` (`0xfc0020`).
  - The route process's property updates go to RIF as status messages: ProcessStatus (`0x902`) → `0x278694`,
    RouteStatus (`0x903`) → `0x27819c`. RIF takes them only for properties it is registered to: table at
    `rif+0x958`, one word per property (`+0x3c` / `+0x40` for these two; 1 registering, 2 unregistering,
    3 registered, 4 not registered). They are marked registering (1) at start-up by RIF's state-chart transition
    `rc_rif_tclTransitionToNormalPause` (`RouteInfo.rif_start`, see below); without it `deliver_status` marks the two
    itself. The first status moves them to 3.
  - The master (`s32ReceiveRouteStatusSt` `0x33afb0`) then moves trip 10 through TripStatus 1 → 2 → 3, stores the
    route in the THDB (`0x22c41c`) and sends RCFI function `0xd01` (trip, route, 5) on RIF channel 17.
  - `0xd01` is served by RI (`0x2353d8`, `s32UpdateRouteInfoList`): "Attach RL 1 TH:10 RH:1", RouteInfoStatus
    PARTIAL, and two requests to service `0x16` (IntNaviFI): **GetRoadPathInfo** (`0x602`) to thread `0x19`
    and function `0x142` to thread `0x14`.
  - GetRoadPathInfo is served by the map database thread (`mdb_tclMapDataBase`; map initialiser `0x165b70`,
    handler `0x16bbe0`). It answers in parts (first/middle/last) with the **clusters of the route's path**
    (`bSendReqCluster`, `bPackPathReadyClusters`); it gets them through service `0x56`. RI reads the clusters
    (`0x234328` → parser `0x234164`, generic read visitor `0x858a2c`, "Clustercount RoadPathInfoMsg") and then
    builds the route-info list sets (`0x1a04f0`). So names, manoeuvres and signposts for guidance come from blocks
    that MDB reads again, not from the route process.
- **The map database thread (MDB) in the emulator** (`rcalc/mdb_emu.py`, works; whole chain in
  `rcalc/guide_chain.py`, about 8 s and 250 MB for a short trip):
  - Thread id `0x19`; built by `mdb_tclComponent` (`0x1651c4`): constructor `0x166b2c(mdb, app, component,
    0x172a8c())`, size `0x4f4`, init = vtable slot 13 (`0x16867c`). The component's slot 6 opens its client
    channels (DAPI_INTNAVIFI, DAPI_TMCFI, DATASERVER_LI).
  - GetRoadPathInfo needs the internal state chart (`mdb+0x200`) out of NO_DATA_AVAILABLE
    (`s32CheckNLoadAllDataTable` `0x16b908`). `s32OnCheckAllDataSetStatus` (`0x16a9f0`) wants four flags:
    `+0x4b0` service 6 (ResInf) available, `+0x4b3` service 7 (RawData) available, `+0x4b4` service `0x12`
    available (service-state messages: header byte `0x18` = 0, handlers `0x16ae40`, `0x16b348`, `0x16b20c`), and
    `+0x4b5` DAPI data available from `dap_resinffi DefaultDatasetStatus` (service 6, property 7, handler
    `0x16ab7c`; FI constructor `0x6e610`, `fi_tcl_DapDataSetInfo` at FI `+0x18`: MediumID `+4`, DatasetID `+8`,
    `fi_tcl_e8_DapDataAvailable` value `+0x10`). The state chart also wants the system state Normal
    (`Normal::vOnEnter` only calls `0x1714b0` on the internal chart).
  - With those, MDB loads its tables (area header, prefix, language, traffic sense, speed limit, speed factors,
    ReqPerm) through the DAPI RNW loader (`dap_rnw_if_tclloader`, objects at `mdb+0x210` / `mdb+0x2c0`) and the
    internal chart goes to state 2 (data access). The loader creates a shared memory (`0x7fb730` / `0x7fbbc0`, name
    from `0x9fd624` at loader `+0x20`) and sends `dap_rnwfi` requests (service `0x12`, MethodStart) synchronously
    through the app object's slot 16. **No thread in ProcNav serves service `0x12`**: the RNW data server is
    another process on the radio, so `mdb_emu` serves it from the card files:
    - `0x100` GetRootFileHeader: the first `u32(root, 0)` bytes of `nav_root.dat`;
    - `0x102` GetGlobalInstructionRecord / `0x103` GetGlobalAreaRecord: the `nav_root.dat` ranges of root records
      `0x2c` / `0x2b` (`0x102` not asked yet);
    - `0x101` `dap_rnw_readcluster`: request `u8 order type, u32 DataSetId, u32, u32, shared memory name, string`,
      then a list of `(block key: u32 flags, u16 used size, u16 tile id >> 16; u8 parts)`. Result: the same list of
      `fi_tcl_ClusterResultInfo` = the key, `fi_tcl_StructureReference` (four `fi_tcl_MemPos` = offset, size in
      the shared memory), `u16` error. Parts (the loader's copy `0xb683ac`): bit 0 the block itself (its first
      `u16`, the used size, is checked against the key), bit 1 the block's **annex** in `aex/aexNNNNN.dat`
      (section 0 record `0x45` = `u32 offset, u16 size`), bit 3 a fourth position (not asked yet);
    - every answer is a MethodResult whose header has the client's application id at `+0xe` (the sync receiver
      checks it at `0xb679f4`).
  - Record `0x53` (ReqPerm table) is not in this card's root header: MDB reports it and goes on.
  - Emulator glue: the persistent cache file `/dev/ffs/cfg/navi/mdbcomp.ini` does not exist (`0x7d50dc` fails),
    MDB's error report `0x165088` is logged, and the static initialiser `0x523c(1, 0xffff)` builds the empty
    message part `0xfb3190` that every new AMT message starts with (without it the first answer crashes).
  - GetRoadPathInfo (`0x16bbe0`; request `intnavifi GetRoadPathInfo MethodStart` = priority, DataSetId,
    `fi_tcl_NavPlainPathListSet`: the route's clusters and its path elements, plus the wanted categories): the
    road data server (`mdb+0x204`) loads the clusters with readcluster (59 for an 8 km trip). The thread loop
    (`0x16cdfc`) calls `bProcessRoadDataRequests` (`0x206950`) while its request pool is not empty
    (`rds+0xcc`); each call sends one part with `bSendResultStream` (`0x1f9088`: one MethodResult, opcode 7, or
    First `0xa` / Middle `0xb` / Last `0xc`) through the thread's `+0x34` channel.
  - RI takes the parts with handlers `0x234694` (opcode 7), `0x234604` (First), `0x234574` (Middle) and
    `0x2344e4` (Last), all through `0x234328` with the part as `0x602 << 16 | opcode << 8`. RI's `0x194660`
    polls its message queue (thread `+0x40`, `0x7db9c4` = receive with timeout) for more parts of the same answer;
    when none is left, `0x240288` handles each changed route-info list (`0x23fa1c`). With the parts delivered in
    order, `vCreateRouteInfoListSets` reaches the route's last element (LastCompl = number of links) and RI sets
    RouteInfoStatus PARTIAL.
  - RI asks for categories 0 three times (its configured list); its own reader reports them as invalid.
- **RIF's channels** (`0x26df84`: open(thread id, service) through the channel factory, slot k at `rif + 4k`):
  1-10 the route processes
  (threads `0x1e`, `0x2a`-`0x32`, RCFI `0x2c`), 11 thread `0x26`, 12 thread `0x14` IntNaviFI (`0x16`), 13 thread
  `0x14` service `0xa`, 14 thread `0x27` **posfi** (`0x1e`, positioning), 15 thread `0x1f` **rgfi** (`0x1f`,
  guidance interface RGIF), 16 thread `0x33`, 17 thread `0x34` = RI, 18 thread `0x36` service `0x50`.
- **RIF's start-up registrations** (`RouteInfo.rif_start`, works): the transition
  `rc_rif_tclTransitionToNormalPause` (vtable `0xbe19d0`, execute `0x289638(transition, event, chart)`, RIF at
  `chart+0xa0`) raises the command counter and marks 'registering' in `rif+0x958` for each property and sends the
  UpRegs (send opcode 3): posfi `0x10` and `0x23`, GuidanceStatus `0x105` (RGIF), **RouteInfoStatus `0xe` for trips
  1-10** (to RI), `0xb01`, RouteStatus / ProcessStatus to the route processes, `0xc04`.
- **Traffic messages for the route** (`RouteInfo.deliver_no_traffic`, works): RI's `0x142` is IntNaviFI
  GetSpecificTrafficMessages to the traffic event manager (`edmcomp`, thread `0x14`; server handler `0x131918`).
  The emulator answers as that thread does with no traffic message: MethodResult (RI handler `0x233b40`) =
  `u32`, DataSetId, the request's path (`fi_tcl_NavPlainPathListSet`), an empty `fi_tcl_TMInfoListSet` (five empty
  lists), the request's route and trip handle bytes. The header's command counter (`+0x1c`) must be the one RI sent
  with (send argument 5, kept from `ri+0x724` in the route-info list `+0x1e`). Then RouteInfoStatus becomes
  **COMPLETE**.
- **RouteInfoStatus** (RCFI `0xe`, works): RI keeps one property per trip, `rc_rif_tclPropRouteInfoStatus`
  (`ri+0x654 + 4*trip`; index 0 is the dispatcher `rc_tclRHDispProperty`, handler `0x219660`, which picks the
  trip's property by the trip handle). The framework property (`rtf_tclProperty`, handler `0x7ddd38`: opcode 3
  UpReg → `0x7ddacc`) stores the sender's message context as a client (list `+0x28`, 0x1c bytes each, count
  `+0x2c`, room for 32) and sends it the current status at once. On every change RI marks the clients
  (`0x7dce74`) and sends to each (`0x7dd020` → slot 8 `0x1a5f88`, send opcode 6, addressed by the stored context).
  `RouteInfo.deliver_upreg` delivers RIF's UpRegs; `deliver_route_info_status` gives the statuses to RIF
  (map opcode 8 → `0x278c90`), which checks the trip's counter and state in `rif+0x958` (counters `+0x4c`,
  states `+0x60`), updates TripStatus (8) and "Update RouteInfoStatus".
- **GetRouteInfo** (RCFI `0x10`, `RouteInfo.get_route_info`, works): the guidance interface asks RIF
  (`s32OnGetRouteInfo_Start`, `0x27dbcc` → `0x27d3dc`, request `rcfi_tclMsgGetRouteInfoMethodStart` = trip,
  route, segment). While the THDB route (`0x274d44`) has `+0x1c` set, RIF parks the request as a
  `rc_rif_tclContextGetRouteInfo` (context manager, type 7) and answers it from the RouteInfoStatus handler
  (`0x27890c` → `0x2760f0`). With the statuses delivered, RIF answers with `rcfi_tclMsgGetRouteInfoMethodResult`
  (1216 bytes for a 20-link trip, FI version 22) on its own channel, addressed to the asker.
- RIF also wants the **vehicle's position**: posfi property `0x10` from thread `0x27` (RIF handler `0x279028` →
  `0x277b1c`, stored at THDB `+0x834c`: one-cell `+0x18`, direction `+0x20` (2 = against the link), key parts
  `+0x2a`/`+0x2c`/`+0x30`, longitude `+0xc`, latitude `+0x14`). `vUpdatePropertyRouteInfoFirstElement` (`0x270ac4`)
  compares it with the route's first element; otherwise "current pos not in routelist -> driver disregards
  route", and RIF asks the master for a new route (RCFI `0x906`).
- **Geometry units.** Static constructor `.ctors[395]` (`0x7a22b4` → `0x7a224c`) fills doubles in `.bss`
  `0x10645f8`-`0x1064618` (EMU → metres 2.384185791015625 at `0x1064608`, used by `0x7a1fa4`; 1609.344; ...).
  Without them RIF's position on the route divides by zero ("OneCellLength is 0"). `rcalc_run.Process` runs it
  (`EMU_UNITS=0` skips it, diagnosis only).
- Emulator glue found on the way:
  - A message object holds its data pointer twice (`+4` and the kind-1 handle at `+0x10`); receivers read the
    header through the handle, so a copied message must update both.
  - Properties keep their component through a second base at `+0x28` (`rtf_tclProperty +0x10`): its slot 10 is
    asked before notifying clients and slot 14 for a client's interface version. `Fakes.component` gives fake
    components that base.
  - `rcalc_run` catches the route process's RouteStatus / ProcessStatus notifications at `0x7dd020`; every other
    property goes through the framework's code.
- **Channels, dispatch, system state, FI versions** (`ri_emu`, the radio's own code except the OS send):
  - AMT header (0x20 bytes): `+0` source application, `+2` target application, `+4` size, `+8` version 2, `+0xb`
    type (`0x45` service data, `0x40`/`0x42`/`0x44` others), `+0xc`/`+0xe` source / target sub-id, `+0x10` time,
    `+0x14` service, `+0x16` register id, `+0x18` function, `+0x1a` opcode, `+0x1c` command counter.
  - Client channel `rtf_tclClientSideOutChannel` (vtable `0xc778a0`): slot 4 `0x7d9310(chan, msg, prio, fn,
    opcode, counter, ...)` writes version, type, function, opcode and tail-calls slot 6 `0x7d9420` (applications,
    service, register id, counter, time stamp from syscall `0x430064`), which calls slot 9, the OS send. Server
    channel `rtf_tclServerSideOutChannel` (`0xc77b70`): slot 4 `0x7d9fc4(chan, msg, prio, context, opcode, ...)`
    addresses the message from a message context (`rc_tclMsgContext`, ctor `0x12d8d0`; header → context
    `0x7da258`, context → header `0x7da2e4`); slot 8 is the OS send. The emulator's channel factory
    (`rtf_tclChannelFactory`: slot 4 input, 6 client, 8 server) gives fakes whose vtables hold these methods; the
    OS sends are kept in `RouteInfo.sent`.
  - Base thread init `0x173554` → `0x7e402c`: input channel `+0x30`, server channel `+0x34`, property server
    `+0x38` (`0x7dbdcc`), message receiver `+0x40`, dispatcher `+0x3c` (`rtf_tclMessageDispatcher`, slot 2
    `0x7e8e7c`: by header type; service messages go through the thread's message map, vtable slot 15, entries
    `{u8 tag, u16 service, u16 function, u16 opcode, u32 handler, u32 this-adjust}`; the dispatcher frees the
    message), client channel `+0x1bc` to application `0x22` service `0x1d` (system state) and the thread's system
    state chart (thread slot 48: `+0x1c8` definition, `+0x1c0` engine). It runs for RIF, RI and the guidance threads.
  - System state (CCA base map `0x10647d0`, service `0x1d`): the thread's start (slot 21) sends ConnectTask
    (function 1); the master (application `0x22`) answers it (opcode 7), sends TransitionRequest (function 5,
    status; FI ctor `0x7cab58`, `+0x10` the state), the thread answers StateReached (function 3). State 3 is Normal;
    the guidance threads refuse requests in other states (`0x38bb6c`: `0x7de394(chart, 3)`).
  - FI versions: a thread decodes and encodes with the version its client registered (application slot 35,
    `0x9c9774`; `0x357bd8` in guidance). The application's table (`0x11e550`, filled by static constructor 45
    `0x177a94`) gives rcfi `0x2c` 22.0, rgfi `0x1f` 22, IntNaviFI `0x16` 22, posfi `0x1e` 17, `0xa` 16, `0x18` 15;
    other services 0xffff (newest). `Fakes.component` answers these and `RouteInfo.fi_msg` serializes in them.
    With version 0 everywhere (the old fakes) the chain worked, but RIF's TripStatus property (always the newest
    format) could not be read by RGIF.
- **OS timers** (`ri_emu`): `rtf_tclTimer` (`0x7ca448`) creates an OS timer whose callback `0x7ca488` calls the
  timer object's slot 7 (vOnAlarm). Syscalls `0x3f0464` create, `0x420364` set (milliseconds, period; 0 stops),
  `0x400164` delete; `RouteInfo.advance(ms)` moves the OS clock (syscall `0x430064`) and fires what falls due.
- **Client channels and FI versions inside the threads.** The real client channel (`0xc794f0`, base ctor
  `0x7d8528`) keeps `+0xc` source, `+0xe` target, `+0x12` service, `+0x14`/`+0x16` FI major / minor, `+0x18`
  register id; slot 10 (`0x7d9060`) returns the major. The factory takes the version from the build's per-service
  table (entries `0x7d8b2c`: `+8` service, `+0xa` major, `+0xc` minor). The emulator's channels carry
  `Fakes.fi_version(service)` there. With version 0, RG decoded ExtrapolatedPositions in the wrong format and
  asked for a 290 MB buffer.
- **Positioning** (`rcalc/pos_emu.py`): the six pc threads (PCALCDIS `0x1a`, DR `0x1b`, LDB `0x1c`, PRESENT `0x1d`,
  HORIZON `0x25`, PCSELECT `0x27`) built as `0x4b11e0` does (`.ctors` 80-280), the resource information answer
  (DefaultDataset FULL), and `set_position(loc)` = posfi SetPositionByLocation (`0x31`):
  - `+0x20` is the car's direction, an e8 angle counterclockwise from north (1/256 turns, `0xff` any). With
    "any", DR keeps the link's own direction, so a car on a link driven against its digitising direction is
    "not in routelist". `guide_chain.route_locations` gives each location its travel heading.
  - `+0x28` deltaPos: DR puts the car that many metres back along the road (50 put it on the previous link); 0
    = at the point.
  - DR's spot handler `0x4f1c48` reads for each cell the link (`+8 & 0x3ff`), the WGS84 point and the distance
    `+0x3c` (smallest wins), then `vSetBestPositionOnOnecell` (`0x4ee450`) projects the point onto the link.
  - In the guidance destination list (`fi_tcl_NavSpotDestinationOneCellDesc`, 100 bytes, ctor `0x2b7acc`),
    `+0x60` is the index in the access point list. With an empty list it must be `0xffff`; 0 crashes
    StartGuidance in `0x451238`.
  - CreateTrip with FI `+8 = 1` and no start location starts at the vehicle position (THDB trip record `+8` =
    1, "tracked").
  - Sensors (cmb_sensorfi) are not emulated: the car stays where `set_position` put it.
- **The guidance threads** (`rcalc/guide_emu.py`): RGIF (`0x1f`, `rg_tclRGInterface`), RG (`0x20`,
  `rg_tclRouteGuidance`) and SPEECH (`0x23`, `rg_tclSpeech`), built as `0x357674` does: ctor(thread, guidance
  component, process application = component `+0x28`), init slot 13, after the component's static constructors
  (`.ctors` 68-78); then brought to state Normal. RG's ctor takes the SPEECH thread as a 4th argument (kept at
  `rg+0x298`, used by `0x3f3808` at StartGuidance). Without a trace device (`/dev/trace` refused), RG's init gets
  past its trace classes.
  - `Guidance.start(pc)` delivers the threads' start-up requests to positioning and to the system manager
    (`0x22`), and sends ServiceStatus "available" for the services their maps watch.
    - RG compares the DataSetId of every NavPosition with `rg+0x228` and drops positions of another data set
      ("inval.DatasetId", handler `0x42f790`).
    - `rg+0x228` comes from intnavifi MediumAvail (service `0x16`, function `0xf27`, ctor `0x12ded8`: `+8`
      MediumId, `+0xc` DataSetId, `+0x14` DataAvailability, `+0x1c` DataAccessEnabled), which `pos_emu` answers
      for the system manager.
  - StartGuidance (rgfi `0x101`; FI ctor `0x382af8`: trip `+0xc`, segment `+0x14`; `Guidance.start_guidance`):
    - RGIF registers to RIF's TripStatus (RCFI `0x8`; `rcfi_tclMsgTripStatusStatus`: trip, segment,
      **Tracked** byte `+0x18`, list of routes) and checks it (`0x38c108`; state at `rgif+0x284`, `0x3833f8`).
    - The trip must be Tracked: RIF builds TripStatus from the THDB trip record (`0x2746e0`: record `+8`
      tracked), so the trip has to be created from the vehicle position with the car on the route. Otherwise
      RGIF answers "StartGuidance RCCOMP error" (`0xd`).
  - CCA opcodes: 1 Get, 2 MethodStart, 3 UpReg, 4 RelUpReg, 6 Status, 7 MethodResult, 8 Error.
  - rgfi function ids: StartGuidance `0x101`, StopGuidance `0x102`, GuidanceMode `0x103`,
    ChangeGuidanceMode `0x104`, GuidanceStatus `0x105`, SetUserProfiles `0x107`, DistanceToNextManeuver
    `0x121`, TurnToInfo `0x122`, NextManeuverDescriptor `0x141`, NextMapManeuverDescriptor `0x142`,
    SignPostAndLaneInfo `0x143`, CurrentGuidanceDescriptor `0x150`, NextGuidanceDescriptors `0x151`,
    DistanceToCurrentManoeuvre `0x152`, RetriggerAcousticOutput `0x161`, CurrentLaneInfo `0x191`.
  - RGIF serves only GuidanceStatus and GuidanceMode. RG serves the manoeuvre properties itself
    (`Guidance.subscribe`: UpReg to `0x20`).
  - `python3 rcalc/guide_chain.py --drive` runs the whole chain on the Tortosa test trip and moves the car one
    position per link. RG updates the properties on every NavPosition. The distance to the next manoeuvre
    matches the link geometry within 4 m (210, 169, 152 ... m; 686 m on the next stretch).
  - **Voice:** SPEECH is not reached yet.
    - RG asks SPEECH for a sentence (`0x37fcb4` → `0x442194` → `0x364cf8`, cmb_voicefi SpeakSentence `0x20` /
      SpeakCategorizedSentence `0x25` to application `0x12`) only when the speech data is loaded.
    - That state lives in SPEECH's load decision (`LD_tclLoadDecision` at `speech+0x25c`): the guarded record
      `speech+0x31c` (`+8` and `+0xc`) is filled from the voice server's SpeechData statuses (Integrity `0x12`,
      Memory `0x13`, Format `0x14`, Customer `0x16`, Contents `0x15`, Download `0x10`) and TTS properties
      (`0x50`, `0x51`).
    - The voice server (cmb_voice) and its speech data are on the radio's flash, not on the card. Emulating it
      would mean inventing its answers.

## Unicorn pitfall: hooks and delay slots

Unicorn 2.1.4 mis-executes some **branch-likely** instructions (`beql`, `bnel`) when a hook is set:

- Any `UC_HOOK_MEM_WRITE` hook, even one that does nothing, changes ProcNav's results. In the item fill loop at
  `0x34dc88` the store sits in the delay slot of a `bnel`. With the hook, the restart after the store runs the
  loop counter twice, so only every other item is filled (219 of 438). Without hooks the loop is correct.
- A code hook placed on a delay slot is unsafe for the same reason.

`ProcNav` therefore wraps `uc.hook_add`. It raises `EmuError` for a code hook of fewer than 0x100 bytes that
starts on a delay slot (`ProcNav.in_delay_slot(addr)` decodes the instruction before it). It warns for memory
read/write hooks, unless `EMU_ALLOW_MEM_HOOKS` is set. Diagnose with code hooks on ordinary instructions
only. The validated results (all checks below) come from runs without memory hooks.

## Checks

- **CPRNAV_2.** 161 files from every folder of a 2019 Europe card (the largest
  and one random file per folder), 41,326 blocks. The firmware's
  `decode_block` gives output identical to `tools/cprnav.py` in every block.
- **Route block converter.** `0x18d6e4` run on all 380 road blocks of three Tortosa tiles: links,
  nodes, coordinates, adjacency and turn-ban records agree 100 % with our decoder (details in
  `sd_map_format.md`).
