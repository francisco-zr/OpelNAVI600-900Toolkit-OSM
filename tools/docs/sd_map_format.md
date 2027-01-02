# Navigation Map SD Card Format — Working Notes

What is known about the map SD card of the Navi 600/900, for the project of
building maps from OpenStreetMap. Each statement is marked:

- **Confirmed**: seen directly in firmware v2.08 (`GM10.8V208`, built
  2014-07-18), with the address or file where it can be checked.
- **Reported**: from another Bosch unit or from forums; likely but not
  checked here.
- **Open**: to be answered by scanning a real card with
  [`sd_map_inspect.py`](sd_map_inspect_README.md).

Firmware addresses are virtual addresses in the ELF files that
`xozl_tool.py extract` produces from the v2.08 ISO. Navi 600 (`g__eeu10`) and
Navi 900 (`g_mpeu10`) modules are byte-identical.

## Who reads the card

**Confirmed.** Map data is served by Bosch's **DAPI** component compiled into
`ProcNav.elf`; its source paths are in the binary
(`/components/dapi/...`). Parts relevant to the card:

| Component | Source files | Role |
|-----------|--------------|------|
| `cpr_*` | `devicehandler/compression/cpr_decompression.cpp`, `cpr_FileHeader.cpp`, `cpr_SectionDecompression.cpp`, … | CPRNAV_2 decompression |
| `dev_*` | `devicemanager/...` | medium detection, file access, job queues |
| `dap_MediumConfig` | `basics/source/dap_MediumConfig.cpp` | reads `MEDIUM.CFG` / `DATASET.CFG` |
| `lisa`, `LISA_*` | `components/dapi/lisa/*.cpp` | list/address search ("knitting" of regions) |
| `rnw_*` | | road network (routing) database |
| `dap_map_*` | | map display blocks, index files |

`ProcMap.elf` draws the map and asks DAPI for blocks; it does not open card
files itself.

## Card layout (real card: "sd2-GM-Mid-EUR_D_2019 v4")

**Confirmed** on a copy of a 2019/2020 Europe card (23,491 files, 8.1 GB;
scan report kept outside the repo). `cryptnav/info.txt` says:

- `Worm: sd2-GM-Mid-EUR_D_2019 v4`, "8. Update 2019", created 02.08.19
- `Boot-Reg.: g_mpeu10 g__eeu10`, so **the same card serves Navi 600 and 900**
- `F5 NAV-Server: DI_SWNAVI10.2 C3P12`
- road and map data built from `NT_X_Mid_EUR_2018.3` (supplier release 2018 Q3)
- 17 languages including Spanish

Top level of `cryptnav/`:

| Path | Content |
|------|---------|
| `info.txt`, `medium.cfg` | version text; medium description (`TCF` + `SDB` databases, `DATASET_PATH{'/data'}`) |
| `data/dataset.cfg` | dataset id, `USED_COMPRESSION{'5'}`, databases and 16 `REGION_CONFIG` rows |
| `data/data/rnw/<group>/<region>/` | road network: `nav_root.dat`, `navNNNNN.dat`, `aex/AEXnnnnn.DAT` (3.4 GB) |
| `data/data/lid/<group>/<region>/` | location index (address search): `LIDnnnnn.dat`, `REL*.dat`, `META*.dat`, `CONNECT.dat`, `MiniTile.dat` (2.8 GB) |
| `data/data/map/` | display map tiles by lat/lon grid: `N4W110I.map`, `.idx`, `.tci`, `mapWORLD.map` (612 MB) |
| `data/data/s_dialog/`, `cfg/s_dialog/`, `cfg/voice/`, `data/data/voice/` | speech recognition and voice prompts (about 1.1 GB) |
| `data/data/instruct/` | junction pictures (`.FGN`/`.FGS`) |
| `data/data/tmc/` | traffic message location tables |
| `data/data/misc/` | `SDX_META.DAT`, `tp_meta.dat`, `content.dat` |
| `data/connect/{rnw,lid,map,s_dialog}/` | cross-region connection data and indexes (`nav_root.dat`, `NAV____n.PTH`, `CONNECT.dat`, `*.idx`, `idx_cnt.tbl`, `RPItable.rpi`) |
| `dnl/bin/nav/` | three `navfm*.uli` packages dated 2014 (a ULI variant `uli_tool.py` cannot parse yet) |

`dataset.cfg` database versions: RNW 14.4, LID 11.8, MAP 10.23, TTC 3.1,
TMC 9.2, MID 1.9, PTH 1.2, SDN 4.0.

Region groups `CCP`: ACL, BNL, CHS, DEU, ELL, FRM, GBI, GRC, **IBE**
(Spain and Portugal), INT, ISV, POL, SCA, TUR; `ALPS`: EAD, EEU. IBE holds
481 MB of road network (725 entries), 453 MB of location index (91 files),
153 MB of speech data and 8.4 MB of TMC.

**Confirmed** in firmware strings (`sysprogosalio.elf`, `ProcNav.elf`): the
card is mounted at `/dev/card`, and the name patterns `NAV%05u.DAT`,
`NAV____%01u.PTH`, `LID%05u.dat`, `REL%05u.dat`, `META%04u.dat`,
`AEX%05u.DAT`, `%c%d%c%d%c%c.IDX`, matching the files above.

## Coordinates and tiles

**Confirmed.** Coordinates are signed 32-bit binary angles:
degrees = value × 360 / 2³² (about 1.07 cm per unit at the equator). The
same unit is used by the Nissan DAPI emulator and by TravelPilot DX discs.

**Map tiles** (`data/data/map/`, `data/connect/map/`): names follow the
firmware pattern `%c%d%c%d%c%c` for indexes (`N5E1AA.idx`) plus a level
suffix for tiles (`N5E110I.map`, `N5E1108.map`, …). Each `.idx` (unpacked)
starts with its bounding box at `+0x04`: `lon_min, lat_min, lon_max, lat_max`.
Latitude bands are 9.45° high (`N4` = 28.35–37.8°, `N5` = 37.8–47.25°,
`N6` = 47.25–56.7°); longitude cell width depends on the band (12° in `N4`,
15° in `N5`, 18° in `N6`). Example: Tortosa (40.81 N, 0.52 E) is in `N5E1`.

**Road network tiles** (`data/data/rnw/<group>/<region>/navNNNNN.dat`, after
CPRNAV_2 unpacking). All 723 files of `IBE` follow this layout:

| Offset | Type | Meaning |
|--------|------|---------|
| `0x00` | u32 | tile id (e.g. `0x72b70180`) |
| `0x04` | u32 | file size |
| `0x08` | u16, u16 | offsets of the name string and of a second table |
| `0x0C` | u16 | offset of the sub-tile table (`0x14`) |
| `0x0E` | u16 | number of sub-tiles (1–48) |
| `0x14` | 24 bytes × n | sub-tile: u32 flags (low 16 bits `0x0409`), u32 sub-tile id, i32 lon, i32 lat (reference point), u8, u8 (5), u16 offset of a 20-byte entry, u32 |

followed by the 20-byte entries, the name `databases/NNNNN.wrk`, a Bosch
copyright and build string, the marker `TPNAV2` and `CD-File von
databases/NNNNN.wrk`; the road data follows. The 2,086 sub-tile reference
points of `IBE` span 31.2 W–4.2 E, 27.7–43.7 N and outline Spain, Portugal
and the islands; sub-tiles are smaller where the network is dense. Around
Tortosa: `nav29317`, `nav29367`, `nav29090`.

**Road blocks.** Confirmed on the Tortosa area against OSM (December 2026
extract): 87–100 % of decoded points lie within 15 m of an OSM way. The data
after the file header is a series of blocks aligned to 4 KiB pages. A block
starts with:

| Offset | Type | Meaning |
|--------|------|---------|
| `0x00` | u16 | **used size** of the block in bytes; it is also the low 16 bits of the block's key id (see below) |
| `0x02` | u16 | kind; `mask 0x53f` blocks are 1, 9, 33, 41 (main roads), detail blocks 0, 8, 40 (bit 7 = extra flag) |
| `0x04` | u16 | sequence number in the file |
| `0x06` | u16 | `0xb800` |
| `0x08` | i32, i32 | lon, lat of the block origin (binary angles) |
| `0x10` | u8 | **coordinate shift** (2–10): a point is origin + (i16 << shift) |
| `0x11` | u8 | number of u32 words at `0x1a` (0, 4 or 5) |
| `0x12` | u16 | `0x1a` |
| `0x16` | u16 | section mask |
| `0x18` | u16 | offset of the section table (`0x1a + 4 × words`) |
| table | (u16 offset, u16 count) × popcount(mask) | one entry per set bit, in bit order, offsets from the block start |

The five u32 words at `0x1a` of a main-road block equal the sub-tile's
20-byte entry in the file header. Their meaning is unknown.

Sections identified so far (bit of the section mask):

- **bit 8, nodes:** `count × (i16 dx, i16 dy)` from the block origin, scaled by the block shift.
- **bit 4, node records:** 6 bytes each, `u8, u8, u16 n, u16 offset`. The offset points at `n − 1` pairs `(u16 offset, u16 count)`. The **last** pair is the node's link list: `count` u16 references.
  - Bits 0–9 of a reference: link number, 1-based, into section 5.
  - Bits 10 and 11 are flags. Bit 11 alone is set on links numbered after the block's own links. Bits 10 and 11 together mark an **external link** (see below).
  - Bit 15: clear at the link's start node, set at its end node.
  - When `n = 3`, the first pair points at another list, probably turn data (open).
  - **Joining blocks.** The last links of a detail block are external links: `f0` top 3 bits `111`,
    length 0, and only list bit 4, which holds `(u16 link, u16 neighbour)`. `neighbour` is 1-based into
    section 3, whose 24-byte entries hold `u32 flags` (page = `flags >> 12 << 12`), `u32 sub-tile id`,
    and lon/lat. The **file** of the neighbour is the `navNNNNN.dat` whose tile id (first u32) has the
    same upper 16 bits as the sub-tile id. Each tile id is unique among the 723 IBE files. The node at
    the border is stored in both blocks, about 0.1 m apart because of the different shifts. In the three
    files around Tortosa, all 11,082 external links resolve to a link in the neighbour block whose end
    lies within 2 m.
  - **Duplicated border links.** Links that cross a block border are stored in both blocks, with both
    ends in each block. On a normal link, list bit 4 `(u16 value, u16 neighbour)` names the copy:
    link `value & 0x3ff` in that neighbour. When both copies have the same length (about 21,000 cases
    in two files), they are the same road, and their end nodes must be merged. Other values of
    `value >> 10` (5, 0x23, 0x25 …) point at links of different length; their meaning is open.
- **Routing check.** A test router built from these rules routes 8 destinations from a Tortosa street
  and back. It uses one-way flags, turn bans, block joins and class-based speeds.
  - Every route is found.
  - With shortest-distance routing, card and OSM lengths differ by −18 % to +11 %, and by under 8 %
    in 13 of the 16 routes.
  - With class-based speeds, long routes share 79–100 % of their path with OSM. Urban routes share
    23–41 %, because the speed model picks a different one of two parallel avenues.
  - The hospital access road is ambulance-only, and the card marks it with attribute 8/116. When the
    router avoids those links, the hospital route is 2.77 km against 2.74 km in OSM.
  - Scripts: `tools/navmap/route/`.
- **bit 5, links:** 12 bytes each, `u16 f0, u16 f1, u16 f2, u16 f3, u16 list mask, u16 offset`. The offset points at one `(u16 offset, u16 count)` per set bit of the list mask.
  - `f0` low byte, **road class:** compared with OSM highway tags on 4,173 Tortosa links:

    | Value | Usual OSM class |
    |-------|-----------------|
    | `0x00` | motorway |
    | `0x11` | primary or trunk |
    | `0x22` | primary or secondary |
    | `0x33` | tertiary |
    | `0x75` | residential or unclassified |
    | `0x76` | track or minor |
  - `f1` bit 4, **one-way from start to end node**; bit 5, **one-way from end to start node**. The card agrees with OSM 2026 on 80.5 % of matched links, and only 61 of about 1,250 one-way links point the other way. Most of the differences are pedestrian streets and dual carriageways.
  - Other `f1` bits (by the OSM class of matching links):
    - bit 6: urban streets, probably «inside a built-up area»;
    - bit 11: pedestrian streets and steps;
    - bit 10: service roads;
    - bits 8 and 14: motorway;
    - bits 1, 2 and 13: mostly primary roads (meaning open).
  - **Speed:** no field matches OSM `maxspeed` directly; the probable source is road class plus these flags, or one of the undecoded attribute types. There is no separate speed data set on the card: `dataset.cfg` lists RNW, LID, MAP, TTC, TMC, MID, PTH and SDN.
  - `f2`, **length** in units of 256 coordinate units (about 2.39 m). The straight distance divided by `f2` gives a median of 2.37 m in every direction.
  - **Main-road blocks:** list bit 5 is the full polyline, as i16 pairs from the block origin.
  - **Detail blocks:** list bit 1 is the intermediate shape points, as `count × (i8 dx, i8 dy)` cumulative from the start node, each step × 256 units. The end node closes the line. List bit 0 is a shared `(u16, u16)` record (`6, 60` on most streets; meaning open).
- **Name area:** between the section table and the first section of every block. It is a heap of
  objects found through references, not a plain list:
  - **Street names**, referenced by attribute type `0x3c`: `u8 count`, then `count × (u8 language,
    u8 length)`, then the texts one after another, then a NUL, padded to an even offset. Some entries
    carry a few extra bytes between the last text and the NUL (meaning open). Language `0x07` is used
    for most Catalan street names; `0xb3` also occurs.
  - **Road numbers**, referenced by attribute type `0x3d`: a plain NUL-terminated string such as
    `CV\x011290` or `340`. Road numbers use `0x01` in place of the hyphen (`TV\x013022` = TV-3022).
  - Short records and u16 arrays whose references are still open.
- **Link list bit 0, attribute records:** `count × (u16 size, u16 type, payload)`, each record padded to an
  even length (the size counts the 4-byte record header). Most records are 6 or 8 bytes, which made
  earlier notes read them as fixed `(u16, u16, u32)` records. Several links share one record list.
  - Type `0x3c` (size 6), **street name:** the u16 payload is the offset of the name entry in the same block.
  - Names agree with OSM 2026 on 78 % of the 2,265 named Tortosa links that could be paired with a named
    OSM way. The rest are mostly renames, local spellings («CAMÍ GASOL» against «Carrer dels Hereus
    Gassol») and wrong pairings at junctions.
  - Type `0x3d` (size 8): u16 value (class, open), then the offset of a road-number string.
  - Type `0x74` (size 8), **restricted access** (probable). 55 % of the Tortosa-area links that carry it are
    access-restricted in OSM (pedestrian, `motor_vehicle=private` …), against 5 % of the other links. It
    marks, for example, an ambulance-only hospital access road. Its value is open.
  - Other types seen: `0x10`, `0x17`, `0x19`, `0x1b`, `0x40`, `0x47`, `0x4a`, `0x4c`, `0x4f`, `0x71`, `0x75`.
  - Types `0x71` and `0x72` name an object in the block's name heap at payload bytes 2–3: a binary time domain
    (head `13 00`), which the firmware converter reads in `time_counter.cpp`. Type `0x8071` is the same with a
    4-byte condition after it (`60 00 08 00`, `60 00 31 01`, as in `0x8077`). A rewritten block must move the
    object with the record: a stale offset makes the converter fail (error `0x800001d4`).
- **Node records with `n = 3`:** the first pair points at `count` records of
  `(u16 size, u16 type, payload)`, each padded to an even length.
  - Type `0x0f`, **turn geometry:** `u8 arms`, `u8 scale`, then an arms × arms byte matrix (row = incoming arm,
    column = outgoing arm, in node-list order). Seen values: 0 straight on, 3 slight turn (probably),
    5 right, 10 left, 90 U-turn (diagonal). Checked against OSM `only_straight_on` and
    `only_right_turn`.
    - **The values are turn costs in seconds.** In routes calculated by the firmware's own route
      process (emulated, Tortosa area), the time the radio adds at a node beyond the link's own time
      (length ÷ class speed) equals the matrix value within the 1 s rounding of its times: 106
      transitions with 0, 141 with 3, 43 with 5 and 17 with 10. At a 2-arm node without a matrix the
      cost is 0.
    - The second header byte is a scale: the cost is `value << scale` seconds. With scale 0 (about 93 %
      of nodes) the values are 0/3/5/10/90; with scale 1 they are 1/2/5/45, that is 2/4/10/90 s
      (checked: 1 → 1.6–2.0 s, 2 → 3.7 s). Scale 2 is seen at 2 nodes only. The rarer values with
      scale 0 also match the radio (1 → 0.9 s, 2 → 2.3 s, 4 → 3.9 s).
    - Values of 128 or more are plain numbers too: 152 and 155 with scale 1 cost 304 and 310 s
      (checked on 4 forced turns, within 0.4 s). They sit on turns into service or access-restricted
      roads (class 118 in 75 % of cases). This is how the radio keeps routes off such roads: the link
      itself is costed at its normal class speed, with no extra penalty.
    - Without a matrix the radio's rule, checked on 750 transitions, is: 0 at a node with 2 arms;
      otherwise 3 s when the turn is under about 60° (3 s seen up to 57.8°, 5 or 10 s from 65.1°),
      5 s for a sharper right turn and 10 s for a sharper left turn.
    - **U-turns** onto the same link are allowed at junctions unless banned. Their cost does not come
      from the matrix. The search loop (`0x2f9828`) reads it from a table in the route profile at
      `+0xd4`, indexed by the class of the link (`f0 & 7`) and its urban flag (`f1` bit 6):

      | Class | 0–2 | 3–7 |
      |---|---|---|
      | urban | 100 s | 120 s |
      | not urban | 90 s | 100 s |

      Every U-turn in the emulated routes fits: 89.5 s on a class-1 link, and 99.6 to 100.4 s on
      class-5 links, one of them at a node whose matrix diagonal says 90. The diagonal's 90 only
      matched because most test U-turns were on class 0–2 roads.
    - With link time = length ÷ class speed plus these turn costs, the radio's remaining time drops by
      the same amount as our model at every step of 16 test routes (99 km), within its 1 s
      rounding. Route totals agree within ±4 s, counting the first link whole and the last link half,
      as the radio does.
  - Type `0x77` (also `0x8077`, which adds a 4-byte condition), **prohibited turns:**
    `u8 arms`, then a bit set of arms × arms bits, LSB first. Bit `from × arms + to` is set when the turn
    is prohibited.
    - Checked against all 26,709 simple OSM turn restrictions in Catalonia, pairing arms by bearing
      (a match needs a node within 8 m and both arms within 25°).
      - Of 2,102 paired `no_*` restrictions, 840 have the bit set. With row and column swapped, only
        17 would.
      - In `only_*` restrictions, the allowed turn is wrongly set in only 13 of 6,592 cases (183 with
        rows and columns swapped).
      - The unmatched `no_*` are mostly newer than 2019 or mismatched arms.
    - Type `0x8077` adds 4 condition bytes after the bit set (853 of 870 records in the test area have
      `60 00 31 01`). **The radio applies these bans in the emulator:** in 515 transitions of its routes
      through such nodes it never takes a banned one. At one triangle junction such a ban (166→167)
      is what made the radio drive a U-turn loop instead of the left turn through the triangle.
    - The condition is `u16 flags, u16 value`. It is decoded by `0x187664`, `0x18745c` and `0x1873cc`:
      - **Flags `0x70`** mark a vehicle condition. The ban applies when `value & mask ≠ 0`, where the
        mask depends on the configured vehicle type: 0 → `0x0001`, 1 → `0x4001`, 2 → `0x0100`,
        3 → `0x4100`, 4 → `0x0060`, 5 → `0x4060`. With bit 15 of the value set, the test is inverted
        (all vehicles except those).
      - **Flags bits 0–2** mark a time condition, which points to a time-domain string. No record in
        the Iberia data has one.
      - The values in the test area are `0x0131` (853 records), `0x0031` (7) and `0x0039` (4), which
        apply to vehicle type 0, and `0x0120` (4) and `0x0008` (2), which do not.
      - Emulator check, with vehicle type 0: the radio drove through a `0x0120` turn and a `0x0008`
        turn, and it respects the `0x0131` bans. Type 0 is therefore probably the passenger car.
    - A symmetric pattern that bans every transition to and from one arm closes that link to cars,
      for example a private or pedestrian access road.
    - The bit set does not repeat one-way rules: only 36 of 1,443 exits against a one-way link are set.
    - About 12 % of the other turns are set, and 57 % of U-turns.
  - Type `0x01`, **turn codes** (guidance): `u16 n`, then n × n u16 cells, in-arm major. With bit 15
    set, a cell indexes the global manoeuvre table (97 words, the same in every converted block,
    converter pair 6); without it, the block's own table built from section 6 (pair 5). `0x181ce8`
    returns the word list behind a cell (words continue while bit 31 is set).
    - The radio needs these codes, or complex junctions (section 7 / type `0x21`), to finish a route:
      in state 9, `0x2a70f4` marks "destination reached" (bit 3 at +0x48) only after a word with bit 13
      set. Without either, long routes end `9 → 7` with the same cost. Removing them from the
      original blocks reproduces this; replacing them with predicted codes restores `9 → 9`.
    - On the card a node has a `0x01` record only together with a `0x0f` matrix (about 70 % of those
      nodes); a node with records but without `0x0f` makes state 8 fail with `0x2280001e`. Main-road
      blocks have no `0x01` records.
    - `gen/turncodes.py` predicts the cells from the card's own blocks (turn sector, arm count, class
      and urban flag of both links): 66 % exact, 72 % same direction code and bit 13.
  - Types `0x31` and `0x32` are open.
  - Type `0x21` (917 node copies in the test area): `u16 arm index, u16 n`, with n counted from 1 into
    section 7 of the block (see below). At a node on a block border, each copy points to its own
    block's section 7 entry.
- **Positional accuracy:** over 1,683 Tortosa junctions, the median offset between card and OSM is
  +0.4 m east and +0.6 m north. Half of the junctions are within 2.7 m and 90 % within 7.4 m. There is no
  datum shift.
- **bits 2 and 3 of main-road blocks:** 24-byte records (flags, sub-tile id, lon, lat, …). Section 3
  lists neighbouring sub-tiles. Section 2 lists the **child detail blocks** the main-road block
  covers: `u32 page | flags` (page = value >> 12 << 12), `u32 sub-tile id`, then position.
- **Main-road (level 1) links and their detail members.** The link record and shape of a main-road link
  hold only its two end nodes, with no intermediate shape points. List bit 3 of the link names the
  detail links it stands for, as pairs of u16:
  - first u16: bits 0–9 = link number in the child block, bit 15 = direction, bits 13 and 14 = carriageway
    (see below);
  - second u16: index, counted from 1, into section 2 (child block);
  - members are listed in the link's own direction;
  - on a divided road, the members come in pairs with consecutive numbers: bit 13 = carriageway used when
    the main-road link is travelled forward, bit 14 = carriageway used backward. Members with neither bit
    serve both directions;
  - a member can be a copy (kind 4/6) in the child block of a detail link owned by a block of another
    main-road block's area (a road along the area border);
  - field `f2` of a main-road link = sum of its members' lengths, in 2.39 m units (checked: 67, 155, 404,
    2557 and 691 m on 5 links). Exact rule over all **149,346** `kind 0` L1 owners of IBE (`f2` in raw `l[2]` units):
    `f2` equals the sum of the `f2` of its `list 3` members whose entry flag `t` has **`0x4000` clear**
    (**149,346/149,346**, 0 exceptions), and `t & 0xfc00` takes only the 12 combinations of direction `0x8000`,
    copy member `0x400` and carriageway `0x2000`/`0x4000`: `0x0` (397,827), `0x400` (24,800), `0x2000` (37,844),
    `0x2400` (1,323), `0x4000` (37,781), `0x4400` (1,320), `0x8000` (656,385), `0x8400` (55,241), `0xa000` (39,137),
    `0xa400` (1,683), `0xc000` (39,200), `0xc400` (1,686).
  - **Carriageway bits in level-1 `list 3` come in pairs (both carriageways or neither)** — universal rule over
    all **238,271** L1 links with non-empty `list 3` in IBE main blocks (**149,346** `kind 0` + **38,591** `kind 4` +
    **50,334** `kind 5`), **0 exceptions**: either `t & 0x6000 == 0` for every entry, or the `list 3` contains
    **both** `0x2000` and `0x4000` entries (`0` also allowed for shared two-way stretches). Counts
    `(has_0x2000, has_0x4000, has_0_in_t&0x6000)` on card:
    - `kind 0`: `(False, False, True)` 132,284; `(True, True, False)` 13,450; `(True, True, True)` 3,612.
    - `kind 4`: `(False, False, True)` 30,476; `(True, True, False)` 7,172; `(True, True, True)` 943.
    - `kind 5`: `(False, False, True)` 43,018; `(True, True, False)` 7,316.
    Never `0x2000` without `0x4000` (`(True, False, ...)` = **0** on card) and never `0x4000` without `0x2000`
    (`(False, True, ...)` = **0** on card; `cbench21` had **40,942** `kind 0` with `0x2000` alone and **34,137** with
    `0x4000` alone — over a third of all L1 owners with invalid lone-carriageway flags). Also **L1 `f1 & 0x30`
    (one-way) is 0** on dual L1 links carrying `0x2000`/`0x4000` (17,058 of 17,062).
  - **Detail `list 2` carriageway bits match the L1 `list 3` entry** (verified **1,294,227/1,294,227 = 100 %** on
    IBE for every `(t, ci)` member entry of an L1 `kind 0` owner whose detail link's `list 2` points back to that
    L1 `k1`, `v & 0x3ff == k1`): `v & 0x6000 == t & 0x6000` on every one.
  - **Both carriageways live in level-1 `list 3`, never in level-2 `list 3`.** A dual-carriageway L1 link holds
    carriageway A's detail links with `0x2000` and carriageway B's with `0x4000` (plus `0x8000` on members traversed
    backwards), and its `f2` counts one carriageway (the `0x4000` members excluded). Level-2 `list 3` then lists
    that single L1 link once with flags `0`/`0x8000` (or `0x400`/`0x8400` for an L1 copy instance). Example on IBE
    (`nav00001.dat:1081344` L2 `k=137`, 14 km): `list 3` has just 2 entries `0x0064` and `0x0065` (two L1 links in
    `nav24323.dat:491520`), each holding both carriageways in its own `list 3` (`0x2000`/`0x4000` flags; the 5,522-unit
    one has 27 `0x2000` + 25 `0x4000` + reversed `0xa000`/`0xc000` members), `f2(L1_1)+f2(L1_2) = 475 + 5,522 = 5,997`
    = exact `f2` of the L2 link.
  - between two consecutive main-road links of a route there can be short detail links that belong to
    neither member list. The radio counts them inside the main-road link that precedes them.
- **List 2 of detail links = level-1 parent, the inverse of list 3.** Checked on the whole card area around
  Tortosa (1874 blocks, `check_groups.py`): 120,917 member references agree; 56 differ only in the
  carriageway bits of a both-carriageway pair; there are no exceptions.
  - List 2 is the number of a level-1 link in the detail block's **own** main-road block, not in the owner's.
    That level-1 link may be an owner, a copy or an external, and its list 3 lists the detail link as a member.
  - Flags: those of the level-1 instance's kind, as in list 4 (owner 0, copy `0x400`, external `0x400 | 0x800`
    or `0x1000`). After them come the member entry's bit 15 (direction) and bits 13/14 (carriageway).
  - Level-1 copies and externals have a list 3 of their own. Their members are links of the children of the
    block that holds them: there, a road of a neighbouring level-1 link's area is a detail owner (or copy)
    whose level-1 parent is a copy.
  - Each instance of a level-1 link lists, for each of its detail links, **that detail link's instance in the
    children of its own main block**: the owner when the owner block is a child, else a copy or an external
    there. Around Tortosa: 26,815 members, about 21,000 owners in a child of the same main, 5,400 copies or
    externals whose owner is in another main's area (never a copy whose owner is a child of the same main).
    Owners (kind 0) and level-1 copies (kind 4) list owners and detail copies; level-1 externals (kind 5)
    list detail externals (kinds 5/7).
  - So a detail link can be a member of several level-1 instances, one per main block (4,665 of about 22,000
    physical detail links are listed twice), but no detail instance is a member twice, and every own link
    (kind 0) with list 2 is a member.
  - Copies and externals that are not members carry list 2 = the instance, in their own main-road block, of
    their owner's level-1 parent.
  - **A wrong list 2 makes the radio jump.** In the emulator, the route changes level where a detail link's
    list 2 points. The code path (which function reads list 2) has not been traced yet.
    - Generated data that kept card links with their card list 2, while the level-1 links of the main block
      had been renumbered, made the Ulldecona trip climb at the Amposta junction into what was now a link
      at La Sénia. The route jumped 20 km, cost 4811 s instead of about 2200 s, and had an "L1-Resolution Sim"
      of 48 km.
    - The Móra d'Ebre trip jumped 35 km the other way, giving a route that was too short.
    - `gen_region.py` now derives list 2 from list 3 for every member. It keeps the detail members of kept
      level-1 copies/externals out of the new level-1 network, and renumbers kept list 2 values and the list 3
      of kept level-1 instances.
- **Level 2 (`nav00001.dat`) over level 1: the same structure one level up.** A level-2 link's list 3 names
  level-1 links (`u16 number`, `u16` index into the level-2 block's section 2), in the link's direction.
  - **Member chains span the level-2 link's own `s4` nodes**: on all **5,044/5,044 (100 %)** L2 `kind 0` owner links
    with `list 3` in the 30 L2 blocks of `nav00001.dat` that have two `s4` nodes, the chain of `list 3` members
    (traversed in direction `t & 0x8000`) starts within **<50 m** of one L2 node and ends within **<50 m** of the
    other, with no consecutive-member endpoint gap >150 m. (`cbench21` had **525/4,975** chains with an endpoint
    >50 m from both L2 nodes — 403 >150 m, 106 >500 m, 24 >2 km — and 375 with an internal jump >150 m.)
  - **Flags of `list 3` entries `t` at level 2** (Confirmed on all `list 3` entries of level-2 blocks in IBE's
    `nav00001.dat`): `t` high bits (`t & 0xfc00`) are **only** `0x0000`, `0x0400`, `0x8000` or `0x8400` for
    level-2 instances of kind 0/4, and `0x0c00` or `0x8c00` for level-2 instances of kind 5 (`0x8000` =
    reversed direction). The `0x400`/`0xc00` bits follow **the kind of the target level-1 instance in child
    main block `m`**, as in `list 4` (kind 0 owner → 0, kind 4 copy → `0x400`, kind 5 external → `0xc00`), not
    carriageway bits (`0x2000`/`0x4000` occur **0** times in card level-2 `list 3`, against 4,377 such entries
    on owners in `cbench19`). Exact cross-tab `(kind_L2, kind_L1_target, t & 0xfc00)`: `(0,0,0x0)` 5,893,
    `(0,0,0x8000)` 7,004, `(0,4,0x400)` 457, `(0,4,0x8400)` 612, `(4,0,0x0)` 457, `(4,0,0x8000)` 612,
    `(4,4,0x400)` 392, `(4,4,0x8400)` 702, `(5,5,0xc00)` 833, `(5,5,0x8c00)` 307. Level-2 owners and copies
    list only level-1 instances of kind 0 and 4; level-2 externals (`kind 5`) list only level-1 externals
    (`kind 5`).
  - **List 2 of level-1 instances = inverse of level-2 list 3** (Confirmed on all level-2 blocks of IBE's
    `nav00001.dat`: 16,129 of 16,129 member entries match exactly, and no level-1 instance is listed by more
    than one level-2 instance). For a member entry `(t, ci)` in `list 3` of level-2 instance `(b, k)` (`k`
    is the instance's 1-based link number in level-2 block `b`, whose `kind` in `s5` is 0, 4 or 6), naming
    level-1 instance `(m, k1)` with `m = kids[b][ci-1]` (`s2` child main block of `b`) and `k1 = t & 0x3ff`,
    the level-1 instance's `list 2` is a single 2-byte `u16` `v`:
    `v = k | (0x400 if the level-2 instance's kind is 4 or 6 else 0) | (t & 0x8000)`.
    - The `0x400` flag follows **the level-2 instance's kind** (whether `k` numbers an L2 copy or an L2
      owner), not the L1 instance's kind: `(kind_L2, kind_L1, v & 0x7c00)` counts are `(0,0,0)` 12,897,
      `(0,4,0)` 1,069, `(4,0,0x400)` 1,069, `(4,4,0x400)` 1,094.
    - `(v & 0x3ff)` equals `k` on all 16,129 and `v & 0x8000` equals `t & 0x8000` on all 16,129; `list 2` is
      always 2 bytes here. L2 `list 3` (`kind` 0/4/6 links) lists only L1 `kind` 0 and `kind` 4 instances
      (no L1 externals).
    - **Exact `list 2` <-> `list 3` bijection for level-1 owners** (audited on the 30 L2 blocks in
      `nav00001.dat` and their 2,050 child L1 main blocks): all **13,966/13,966 (100 %)** `kind 0` L1 links with a
      2-byte `list 2` are listed in `list 3` of the L2 instance whose `k` (`v & 0x3ff`) equals `v & 0x3ff`, and **0**
      of the 135,380 `kind 0` L1 links without `list 2` appear in any L2 `list 3` (`kind` 0/4/6). Accordingly
      `v & 0xfc00` for `kind 0` L1 links is only `0x0` (5,893), `0x8000` (7,004), `0x400` (457), `0x8400` (612) —
      the exact counts of `(0,0,0x0)`, `(0,0,0x8000)`, `(4,0,0x400)` and `(4,0,0x8400)` in L2 `list 3`. Level-1
      copies (`kind 4`) with `list 2` number 2,163 (1,069 with `0x400` from L2 owners and 1,094 from L2 copies),
      giving `13,966 + 2,163 = 16,129` level-1 instances carrying `list 2`, matching the 16,129 `list 3` entries.
      So dropping a level-1 owner from an L2's `list 3` without clearing its `list 2` (or leaving `list 2` pointing
      at an L2 that no longer lists it) breaks a 100 % card invariant.
  - **Copies list their own part.** Like level-1 instances, a level-2 copy (kind 4) lists the level-1 links
    of the children of its own level-2 block. A level-2 link along the border of two level-2 blocks' areas
    has part of its members in the owner and the rest in the copy. A generator must rebuild every instance
    whose members lie in regenerated main blocks, not only the owner: an untouched copy keeps numbers that
    now name other links (a motorway listed level-1 links 60 km away).
  - **At a level-2 node, all member chains meet at one level-1 node.** For every level-2 node in Catalonia
    (596 of 596), the first or last member of each of its links ends at one level-1 node, at the level-2
    node's place.
    - At a grade-separated junction that level-1 node is **not a detail node**: it sits at the junction centre,
      and the member lists leave the interchange out. At L'Aldea (AP-7 exit, level-2 node 50 of block 278528)
      the motorway's detail members end 500 m before the level-1 node and start again 560 m after it, and the
      access road's members end 300 m before it. The radio fills that gap with detail links that are in no
      member list, as it does between level-1 links.
    - With generated data that missed this, the radio could not turn from one level-2 link to the next:
      - at Girona Sud (chains 250–800 m apart) it drove 7 km on to the next exit and came back on secondary
        roads (+45 % time);
      - at L'Aldea it drove 3 km away from the motorway and joined it one junction early (4642 s against the
        card's 3964 s for Tortosa → Tarragona).
    - `tools/navmap/gen/level2.py` (`junction_alias`) joins the course ends of all level-2 links at a level-2
      node into one level-1 node. The level-1 links between joined ends (the interchange) are left out of
      level 1. Tortosa → Tarragona then joins the AP-7 at L'Aldea, like the card (4075 s).
      - Course ends up to 2.5 km from the level-2 node count: at Girona's AP-7 junction (level-2 node 57 of
        block 344064) the motorway's chains ended 1.4 km from it.
      - A level-2 node is stored in each level-2 block that has one of its links, at slightly different
        places, so positions within 50 m count as one node. A course with gaps counts from its first and to
        its last real node.
      - Not joined: ends in another main block, and ends of kept card level-1 links.
    - The same holds at main-block borders, where the level-1 node is stored by both main blocks (each holds
      its own links and externals of the other's there). A generator that keeps card level-1 links at a seam
      must end them at the card's node, not at their member chains' ends: at Requena-east (A-3, level-2 node
      on the border of two main blocks) the chain ends lay 400 m on either side of the node, level 1 had no way
      across, and Requena → Valencia-Nord drove 35 km round a level-2 link (2.9 times the card's time).
- **Country of a link.** A detail block has its country in a section-0 record 29 (u16 code: Spain
  `0x1670`, Andorra `0x5c4`; `nav_root.dat` lists 4). A block that holds several countries (Andorra's main
  and level-2 blocks) has none, and each of its links, except externals, carries a list-0 record 29 instead
  (payload `c4 05` or `c4 05 00 00`). The search needs it for the link's speeds (see
  `procnav_emu_README.md`, "Countries"). `gen_region.py` gives new links in such blocks the country of the
  nearest card link that has one.
- **Level 1 in a route (radio route list).** A level change is an element with `+4 = 0`: going up, its
  point is (0, 0); coming down, its point is the transition node. Main-road elements report remaining
  distance and time shifted by one element. Over a whole main-road stretch, the radio's time equals the
  sum of the member detail links plus their turn costs: 288 s against 288.2 s (Camarles) and 683 s
  against 679.3 s over 106 links. In the 8 test trips that used level 1, the expanded route was the same
  detail route as the best detail-level route, except one. There, in the radio's own figures, the route it
  chose costs 4 s more than another it finds when started nearer: a limit of its hierarchical search
  (it searches backwards from the destination), not a rule in the map.
- **Section 7 of detail blocks: complex junctions** (532 in the test area; flags 1, 3, 5, 7). These are
  groups of nodes joined by short internal links, such as the triangle at a Y junction. 12-byte entries:
  - `u16 offset, u16 count` = in-arms, `u16 offset, u16 count` = out-arms, `u16 flags`,
    `u16 offset` of a header;
  - an arm is a node-arm u16 like those in node records: bits 0–9 = link, bit 15 = end, bits 10–11 set
    for an external link record;
  - the header is `u16 offset, u16 size` of an in × out byte table, then `u16 offset, u16 count` of a
    second list;
  - the table has **u16** cells, in-arm major (|in| × |out| values). Each cell is an index, counted
    from 1, into **section 6**: 4-byte entries, `u16 value, u16 flags`. Bits 9–11 of the value are a
    direction code that matches the geometry: 0 straight, 2 left, 4 U-turn (always on the diagonal),
    6 right. Bit 13 is clear on straight moves. The low 9 bits are a further reference (open).
  - **The search reads them too.** The converter gives the node record a pointer at `+6` to the junction
    (`+2` is the turn-code pointer), and sets bits 30/31 of `+0x18` in the converted record of the links
    in the junction's arm lists. When the search crosses such a link it marks the new label (bit 25 of label
    word `+0x10`, read back at `0x2f87a8`). Expanding that label, it reads the junction of the link's far
    node from the instance that holds the link's slot (`0x186cd0`, at `0x2fa008`). If that node has none,
    it reports `0x2280001d` and the route ends `8 → 11`.
    - Seen on a chunked build: an original block kept a junction whose nodes are shared with a generated
      block (it held a copy of a link the generated block owns). The generated node had no junction, and
      a trip there failed. On the card both blocks have the junction (each its own section 7 entry).
    - A `0x21` id with no section 7 entry is dropped by the converter. A card node never has both `0x01`
      turn codes and a `0x21` junction (1,314 of 1,314); with both, the converter drops the junction.
  - So complex junctions are mostly **guidance data**: which manoeuvre to announce for each entry and exit
    of the group. They are not routing restrictions. The radio's avoidance seen at a triangle junction came
    from a conditional ban (`0x8077`), not from this table.

Masks seen in `IBE` (31,239 blocks): `0x7fb` (18,100), `0x57b`, `0x5fb`, `0x77b`
(detail) and `0x53f` (main roads, 1,958).

**Coverage check (Tortosa, 0.49–0.55 E, 40.785–40.835 N).** Share of OSM way
length within 15 m of a decoded link:

| OSM class | Covered |
|-----------|---------|
| primary, secondary, tertiary | 100 % |
| living street | 99 % |
| residential | 94 % |
| pedestrian | 91 % |
| unclassified | 85 % |
| service | 60 % |
| track | 32 % |

The gaps are links that cross into neighbouring blocks (not joined yet), park
footways and some streets that are probably newer than 2019.

**Reported** (niz93/travelpilot-dx-research, MIT, TravelPilot DX discs of
about 2010): `TPNAV2` clusters are local node/link graphs joined across
clusters by shared boundary numbers; the firmware finds clusters by the
bounds in their headers, not by file name. Their discs use a
`TPNAV2_COMPRESSED` container with a remap table; ours (RNW format 14.4) do
not (0 of 724 files), so the internal layout must be checked again.

**Confirmed.** Names in the location index (`lid/.../LIDnnnnn.dat`) are
plain UTF-8, upper case (`HELADERÍA TORTOSA`).

## Compression

**Confirmed.** `ProcNav.elf` holds the `CPRNAV_2` signature at `0x00bb96d8`
and builds four LZ code tables at `0x0011bc10`–`0x0011c4e8`. The format is
documented in [`cprnav_README.md`](cprnav_README.md); `cprnav.py` reads
and writes it.

**Confirmed** on the real card: 20,712 of 23,491 files are CPRNAV_2
(5.3 GB packed, 11.7 GB unpacked), all with 16 KiB blocks, mode 3 and valid
headers. `cprnav.py` decoded a sample of every extension (27 files) to the
exact sizes in their headers. Unpacked entropy is 0.4–6.6 bits/byte, i.e.
plain structured data: **there is no encryption layer on the map data.**
The remaining files are plain (configs, speech data, some `LID*.dat` and
`REL*.dat`). The high-entropy plain files are all speech/voice data.

## Navigation software version on the card

**Confirmed.** The firmware ISO carries `NavMediumAccess.cfg` (identical for
600 and 900), a table of map-medium software versions the unit accepts:

```
NaviSoftware_installed_in_flash  NaviSoftware_on_map_data_medium  NaviPath  DownloadAction
***                              NM_10.2C1P5 … NM_10.2C2P3R1      nochange  Download_Disabled_AccessReleased
```

Seven versions are listed (`NM_10.2C1P5`, `C1P7`, `C1P10`, `C1P11`, `C2P2`,
`C2P3`, `C2P3R1`). `ProcNav.elf` contains `NM_10.2C3P06`.

**Open:** where the card states its version, and what the unit does with a
version missing from the table. Until known, a rebuilt card must keep the
original card's version files unchanged.

## Card authentication

**Confirmed.** On mount, the firmware checks a signed metadata file on the
card (`data/data/misc/SDX_META.DAT`, XML) bound to that physical card. A
card that fails the check is not used as a map medium. This matters only for
the final test in the car; analysis and conversion happen on copies in the
PC. It is out of scope of these tools.

**Confirmed** in the real card's `SDX_META.DAT`: its `HASH_FILE_LIST` names
seven files: `MEDIUM.CFG`, `TP_META.DAT`, `CONNECT/MAP/IDX_CNT.TBL`,
`CONNECT/MAP/RPITABLE.RPI` (whole files), and the first 2048 bytes of
`MISC/CONTENT.DAT`, `CONNECT/RNW/NAV_ROOT.DAT` and `CONNECT/LID/CONNECT.DAT`.
The regional road network, location index and map tile files are not
listed.

**Open:** whether replacing the Spain data also requires changes inside
those seven listed areas (for example if `NAV_ROOT.DAT` records sizes or
versions of regional files). That decides whether a rebuilt region can keep
the original card's metadata.

## Firmware check of the road-block decoding

The route calculation in ProcNav v2.08 converts each road block into an internal structure
(`0x18d6e4`, see `procnav_emu_README.md`). Run in the emulator on all 380 blocks of the three
Tortosa tiles (352 detail and 28 main-road blocks), its output agrees with this document's decoding:

| Item | Checked | Agree |
|---|---|---|
| link `f0`, `f1`, `f2` | 160,550 links | 100 % |
| link start and end node | 160,550 links | 100 % (including external links) |
| node coordinates (origin + value << shift) | 115,720 nodes | 100 % |
| node adjacency list | 115,720 nodes | 100 % |
| turn-ban records `0x77` and `0x8077` | 115,720 nodes (26,369 with bans) | 100 % |

What the converter keeps and drops:

- It keeps the turn-ban records `0x77` and `0x8077`, padded to 4 bytes. It drops the turn geometry
  matrix `0x0f`.
- It drops link names and shapes. From list bit 2 it keeps the first value, and it copies list bit
  4 (neighbour link) exactly.
- From the attribute records it builds link flags. Attribute 8/116 sets a flag in all 1,765 links
  that have it, which confirms it as a routing restriction (restricted access). Attributes 6/16,
  6/27 and 12/25 set other flag bits (0x08, 0x40, 0x02 in one byte). The name attribute 6/60 is
  ignored.
- The bitmap orientation of the turn bans is decided later, in route calculation. The converter
  only copies them.

**Turn bans and one-way flags in the route search (static analysis of v2.08).**

- `0x2f4a5c` reads the ban bitmap. `n` is the node's arm count. A and B are converted to 1-based arm
  positions by `0x181bac`, and the bit read is `(A−1)·n + (B−1)`, from byte +5 of the `0x77` record.
  For `0x8077` records it first calls `0x187664`, which checks the vehicle condition (and a time
  condition, if there is one) described above.
- The search loop in `0x2f8108` passes the arm it is exploring as A and the link it has already
  reached as B.
- Before that, `0x2f6dd8` tests the explored arm:
  - `f1` bits 11 or 12 block it;
  - if the node is the arm's start (ref bit 15 clear), `f1` bit 4 blocks it;
  - if the node is the arm's end, `f1` bit 5 blocks it.
- With bit 4 meaning "one way, start to end" (checked against OSM), the explored arm is entered
  *towards* the node. The search therefore runs backwards from the destination, the explored arm is
  the incoming link, and **the bitmap row is the incoming arm**: `bit = from·n + to`. This agrees with
  the check against 26,709 OSM restrictions (840 against 17).

**Link cost in the route search (static analysis of v2.08).**

- In the search loop (`0x2f8108`) the per-link cost component comes from a table of 16 u32 values,
  indexed `8·(1 − urban) + (f0 & 7)`. `urban` is `f1` bit 6. The table is in the calculation's
  parameter object at +0xd4. If the link has its own speed value, that value is used instead,
  probably for traffic data.
- `0x20f6bc` mixes three cost components with weights from the route profile (bytes +0x3d, +0x3e,
  +0x3f): `(c1·8w₁ + c2·w₂ + c3·w₃/114) / (8w₁ + w₂ + w₃/114)`. These are probably the fast, short and
  economical options. `0x20f688` adds 24-bit costs with saturation.
- The speeds come from the country entry (`nav_root.dat` record `0x16`, see below):
  - `0x185848` copies the 8 (in town, out of town) pairs at entry +0x44 into the route profile,
    except where the user has set a value;
  - `0x1859d4` reads a link's pair at entry `+0x44 + 2·(f0 & 7)` and picks by `f1` bit 6;
  - `0x18689c` compares the motorway value (entry +0x45, 110) with a user setting, ±10 km/h, and
    chooses a factor of 70, 80 or 90;
  - `lfw_CalcAreaTable` (`0x356a68`) copies the pair tables at +0x24, +0x34, +0x54 and +0x74.
- **Routing class is `f0 & 7`, and `f1` bit 6 (urban) selects the in-town speed.** A network built
  from OSM therefore needs the right class and urban flag on each link. Speeds need not be stored.

Internal structure: a 0x54-byte header of (u16 offset in half-words, u16 count) pairs, then 40-byte
link records (`f0` at +0x14, `f1` at +0x16, `f2` at +0x24, end node at +0x10, start node at +0x12),
28-byte node records (arm list, ban records) and 8-byte absolute node coordinates.

## Road block layout (for writing blocks)

Checked on all 380 blocks of `nav29317`, `nav29367` and `nav29090` with
`tools/navmap/gen/blockio.py`.

- Header word `0x00` is the **used size** of the block (in 33 of 424 blocks it is a few bytes larger than the
  bytes actually used); the rest of its 4 KiB pages is zeros. A block key is `u32 flags` (page in bits 12–31,
  low bits `0x409`/`0x9`) plus `u32 id` = `(tile id >> 16) << 16 | used size`. **Resizing a block changes its
  key**, and the key is cited by the neighbour (section 3), parent (section 1) and child (section 2) entries
  of other blocks, by other tiles' files, and by the display map's `map/*.tci` files. Neither the address data
  nor the signed files cite it.
- **Where keys are cited** (whole 2020 card, every file searched): the sub-tile table of each tile file (main
  blocks), the section 1/2/3 entries of blocks in any tile file (a level-2 block of `nav00001.dat` is cited by
  about 20 tile files), and the `.tci` files of the display map, which hold plain lists of 8-byte keys (e.g.
  `N5E1109.tci` cites one detail block 16 times). 345,180 citations, all at 4-byte aligned file offsets (one
  unaligned match, in a far tile, is a coincidence). No file records a tile file's size or tile id besides the
  tile file itself (`nav_root.dat` does not); the tile header's u32 at `0x04` is the file size.
- So a block can take any size up to `0xffff` (the card's largest is `0xe39c`, 99.9 % are below `0xbbc8`): keep
  it in its pages when it fits, else append it to its file (new page), zero its old pages, set the file size,
  and rewrite every aligned citation of its old key (`gen/relink.py`). The firmware converter accepts such
  blocks and the emulator routes over them; the loader must then read a block no further than its used size
  rounded to pages, not up to the next block.
- The 20-byte value of each sub-tile (file header table, header words of its main block, section 3 payload of
  neighbouring main blocks) is an identifier: it is no hash of the blocks, it appears in no other file, and
  changing it, even in one place only, does not change the emulated route search.
- Sections 6, 7 and 9 (guidance) can be emptied without changing emulated routes; section 0 cannot.
- List 0 record type `0x40` is a **signpost**: `u8 kind, u8 n, u16 offset`, then n × `(u16 type, u16 offset)`
  into the name area (type 1 = name entry, `0x31`/`0x32` = a size/type record holding a road number).
- Section 0 record type `0x08` (10 bytes: five u16) holds the block's **counts** (`blockmodel.counts8`; checked
  on all 352 road blocks of the three Tortosa files):
  - `[1]` links of kind 0 (`f0 >> 13`); they come first in section 5;
  - `[2]` shape points: list 1 entries (2 bytes) plus list 5 entries (4 bytes) over all links;
  - `[3]` links of kind 6 or 7;
  - `[0]` about the leading nodes whose arms all lie on links of kind 0 or 7 (exact on 287 blocks);
  - `[4]` is 0.

  The positioning map library sizes its copy of the cluster from `[1]`-`[3]` (`ldb_u32GetClusterSize`,
  `0x56b458`), with one 0x24-byte record per own link, indexed by link number. A regenerated block that kept
  the card's record was read past its end (a link number above `[1]`; seen as an unaligned read in
  `0x562e08` while the car moved under guidance). The route search does not use the record.
- Region file `IBE/nav_root.dat` is not covered by the card signature (the signed one is
  `connect/rnw/nav_root.dat`). `IBE/aex/aexNNNNN.dat` ("TPNAV_ANNEXPORT") holds one annex per block,
  found through the block's section 0 record type `0x45` (offset, 0, size); its contents look like speed
  limits (values 50–100) and are not used by the route search.
- Every variable part is reached through a u16 offset from the block start, so the parts can be placed
  in any order:
  - section table entries;
  - node record offsets and their `(offset, count)` pairs;
  - link list heads and list pairs;
  - section 7 entries (`u16 in, u16 n_in, u16 out, u16 n_out, u16 flags, u16 header`). The header holds
    one `(offset, count)` per set bit of flags bits 0–2; bit 2 points at size/type records;
  - section 9 entries: 12 bytes, three `(offset, count)` pairs (u16 list, u16 list, size/type records);
  - sections 2 and 3, 24-byte entries: `u32 flags, u32 sub-tile id, i32 lon, i32 lat, u16, u16 offset,
    u16 count, u16`. The offset points at `4 × count` bytes, sometimes followed by zeros.
  - Section 0: size/type records (2-byte aligned).
- Usual order: header, header words, section table, name area, section 0, section 1, (2), 4, node pairs,
  node extras, node link lists, section 5, link list heads, attribute lists and shapes, section 6,
  section 7 and its data, section 8, section 10, section 9 and its data, section 3 and its data.
- **Model encoder** (`tools/navmap/gen/blockmodel.py`: block → offset-free model → new block). All 380 blocks
  give back the same model; 359 give identical route-converter output. The other 21 still differ, most
  likely through name-area objects not yet modelled (signposts).
- **Round trip.**
  - Rewritten in place, 376 of 380 blocks are byte-identical; the other 4 differ only in zero padding.
  - With all movable parts in **reverse order**, every block that still fits (374 of 380) gives
    identical output from the firmware's route converter (`0x18d6e4`, run in the emulator).
  - The rebuilt `nav29317.dat`, packed with `cprnav.py`, unpacks byte for byte through the firmware's
    decoder.
- The name area holds objects that reference each other, so the round trip keeps it in place. A
  generated block writes its own name area.

## Link instance groups (list 4) — what the route search needs

A physical link is stored once by its **owner** block (kind 0, `f0 >> 13`). Around it, other blocks hold
**copies** (kinds 4/6, with geometry) and **externals** (kinds 5/7, `f0` bit 13). All of them are
*instances* of one link. Link list 4 holds `(u16 entry, u16 neighbour index in section 3)` pairs. Every
instance lists **all the other instances** (the owner too), with one exception: **two externals that hold
opposite ends of the link never list each other** (7,258 such pairs in the IBE files around Tortosa, 2,906 of
them in different blocks; externals at the same end list each other in all 13,716 cases). The radio uses these
lists to give all instances one identity, a "slot" in a per-cluster u16 item array.

- **Entry flags depend on the target link only.** This holds with no exception for 8,666 targets in
  `nav29317`/`nav29367`:

  | target | flags in the entry (on top of the link index, bits 0–9) |
  |---|---|
  | owner (kind 0) | none |
  | copy (kind 4/6) | `0x400` |
  | external (kind 5/7) | `0x400`, plus `0x800` if it has list 2 (level-1 parent) or `0x1000` if not, plus `0x8000` if its node in its own block is its end node |

- **How slots are given** (v2.08, code `0x34f3xx`–`0x34f6xx`, check `0x34c744`):
  - For each loaded cluster, owners and copies get a new slot. The slot is passed through list 4 to every
    loaded instance (`0x34f1bc`).
  - An external asks `0x30a01c`, which returns 1 ("take a slot yourself") unless a loaded instance's entry
    has none of the bits `0x1800`, or has `0x800` while the asking link's flag `+0x1c` bit 0 is clear.
  - In detail (`0x34f41c` loop, over every link of each cluster whose block has bit `0x8000` at +8), the
    converted link word at +0x14 is `f1 << 16 | f0`. An external (bit `0x2000`, f0 bit 13) with f0 bit 3 set
    never takes a slot itself. An owner or copy that already holds a slot passes it on again only when f0 bit 3
    is set. So when one instance gives the owner its slot, the owner does not forward it, and an external that
    waits for the owner gets a slot only if the first instance lists it too. Seen on a generated Zarautz trip:
    a kept A-8 link had a copy and an external in two blocks that were not neighbours of each other. The copy
    gave the owner the slot and the external never got one (`0x22800015`).
  - The slot's 32-byte item records flags: `0x20000` = the instance that set it up is an external,
    `0x40000` = that external also has link +0x1c bit 0 (it has list 2). Since an external sets up the slot
    only when its owner's block is not loaded, `0x40000` marks a level-1 member that leaves the loaded blocks.
  - After loading, every item except item 0 must hold a slot. If one doesn't, `0x34c744` reports
    `0x22800015` and the route ends in state 11.
- **Consequences for a generator:**
  - The groups must be closed: every instance lists all the others.
  - The flags must follow the table above. With plain `0x400`, two externals of one link wait for each other.
  - A block may hold **only one instance of a link**, because a block cannot list itself. Two instances in
    one block never share a slot. `tools/navmap/gen/gen_region.py` therefore ends with a closure pass that
    rebuilds every group, fixes the flags and detaches duplicates. `tools/navmap/gen/check_groups.py`
    checks a set of files offline.
  - A detached duplicate must stay off routes: when the route is built, `0x183a14` looks up the owner of
    each copy or external on it through the owner entry of its list 4 (flags none of `0x1c00`) and reports
    `0x21800402` (state 9 → 11) if there is none. The generator sets `f1` bits 11–12 on it, which
    `0x2f6dd8` treats as closed.
- **Node arms carry the link's kind.** Bits 10–11 of a node arm are 0 for an own link, `0x800` for a copy
  (kind 4/6) and `0xc00` for an external (kind 5/7), in detail and main blocks alike, and a block's own links
  (kind 0) come first in section 5 (copies and externals may interleave after them). No exception in the card
  blocks `check_groups.py` reads; generated blocks had copies with plain arms (kept card copies numbered among
  the own links).
- **A level-2 link's length** (f2) is the sum of the f2 of the members of all its instances (owner and copies,
  each listing the level-1 links in its own level-2 block's area), leaving out level-1 copy instances (`0x400`)
  (and second-carriageway members `0x4000` in the older formula below — note `0x4000` occurs **0** times in card
  L2 `list 3`, so excluding `0x400` and `0x4000` is identical to excluding `0x400` alone on the card; L1 carriageway
  bits belong in L1 `list 3`, not L2 `list 3`): the copy of a level-1 link has the owner's length and
  another instance lists the owner. 5,538 of 5,541 level-2 links on the card (the other 3 sum 3 to 20 times their f2; not examined).
  An owner can list only level-1 copies, its copy the owners (a level-2 link east of Lleida).
- **Level-1 members are not service roads:** 3 of 243,460 detail links with list 2 have `f1` bit 10.
- **`f1` bit 13 marks links inside a junction area, and these are never level-1 members:** 75,341 detail owner links
  carry it (one file in six), none has list 2. Matched to OSM around Málaga (chunk 103): 89 % of the roundabout
  links carry it, 60 % of the slip roads (74 % of those 100 m to 1 km long, 36 % of those under 100 m) and 41 % of
  the motorway pieces, against 2–10 % of ordinary roads. They are the links inside an interchange or a junction of
  dual carriageways (motorway pieces at the A-15's Andoain junction, the ramps of the AP-7/A-7/A-397 interchange at
  San Pedro de Alcántara). Level 1 steps over them: a level-1 node stands for the whole junction, and a level-1
  link's members are the pieces between junctions. So a level-1 link's f2 (the sum of its members) leaves the
  junction out: the A-397 → A-7 connector at San Pedro (level-1 link nav24532 16384:0x20, level-2 links
  1081344:275/276) has one 53 m member, while its two nodes are 550 m apart.
  - The route search costs the links of every level by their f2: the converter copies f2 to `+0x24` of the
    converted record (nav24532 16384:0x20 keeps 22) and the search loop reads it there. The gaps that the member
    lists leave count in the route's final time, not in the search's choice.
  - The search tests bits 13 and 1 together (`0x20020000` in the converted word, `0x2f3194` and `0x2f325c`): such
    links are exempt from the penalties of the avoid options (each part checks its option, e.g. `+0x64`, `+0xe4` of
    the options, and adds a flag and the link's f2). Turn costs stay: generated Tortosa blocks gave the same 21
    emulated routes and times with and without the bit on its 1,456 roundabout links.
  - The generator sets the bit on OSM roundabouts and slip roads and leaves those links out of the level-1 length
    (`mem_f2` in `gen_region.py`). The card's slip roads between a motorway and another junction are members
    (at Fuengirola the A-7 ramps to the A-387 roundabout, level-2 links 1081344:132/134, 657 m and 413 m), so
    leaving every slip road out makes such level-2 links too short; no OSM rule separates the two yet.
- **An external has one local node, a copy two.** On the card every owner and copy (kinds 0, 4, 6) is named
  by exactly two node arms of its block and every external (kinds 5, 7) by exactly one (no exception in about
  790,000 links). A link of another block whose two ends both lie in a block is stored there as a copy, not as
  an external. All members of an instance group have the owner's class byte (5 exceptions in about 150,000
  groups) and a copy has the owner's length and one-way bits. `check_groups.py` checks all of this.
- **A copy's nodes hold every link of the node.** On the card each node of a copy (kinds 4/6) has as many
  arms as the owner's node at that end: 6,834 of 6,834 copy nodes in 66 Tortosa blocks, and no exception in the
  1,874 blocks `check_groups.py` reads (detail and level 1). The links of the node that the block does not own
  are there as copies or externals. This matters because the search keeps one label per slot and expands
  whichever instance of a link holds the slot: when that is a copy whose node lacks a link, the search never
  takes that link at that node.
  - Seen on a generated Tortosa trip (3.9 km): the search entered a roundabout through the halo copies of a
    neighbouring block. The copy's node had no arm for the road joining the roundabout there (its block was not
    a neighbour of the third block, so no external could be added). The owner in its own block was never
    expanded (no item at all for its links in any of the five search calls), and the radio drove 3.2 km through
    the old town instead (689 s against 567 s).
  - `gen_region.py` therefore places a halo copy only where both its nodes can be completed (a copy at an own
    node becomes an external), and new OSM roads join the kept card links only at nodes that no outer block
    stores (an outer block is not rewritten, so its node would miss the new road). On the generated Tortosa set
    the mismatching copy nodes went from 1,179 to 180 and 6 of 6 sample trips became link-for-link the reference
    route (one had been 22 % slower). The remaining ones are level-1 instances of the frozen fringe.
- **Every copy and external must name its owner.** When a route passes a copy or external, `0x183a14`
  looks in its list 4 for the entry naming the owner (none of the bits `0x1c00`) to get the owner's block key.
  Without one it reports `0x21800402` and state 9 ends in state 11. Seen on long emulated trips over
  generated data, on the copies left without a group (`check_groups.py`: "not named by any own link").
- **Externals of one link at opposite ends must not list each other.** An external's converted record holds
  only its local node: at `+0x10` when the node arm has bit 15 set, at `+0x12` when it is clear (the other field
  is 0). The search loop (`0x2f8108`) expands a node arm by taking the instance that holds the link's slot and
  reading its node at the far end, chosen by the **local** arm's bit 15 (`0x186d2c` reads `+0x10`, `0x186d48`
  reads `+0x12`). When the owner block is not loaded, an external takes the slot itself and passes it through
  list 4. If it passes it to an external at the other end, the search later asks that one for the end it does not
  hold, reads 0, and `0x186cd0` dereferences a null pointer (unmapped access at `0x6`).
  - Seen in the emulator on 11 of 21 trips over generated Tortosa data (three links), where the generator's
    closure pass had made every instance list every other. With the card's rule the same 21 trips run without
    error.
  - The generator also left many such groups by cutting short road pieces at both ends where a narrow strip of
    a third block lay between two others (252 in the three Tortosa files, against 194 on the card counting kinds
    5 and 7). `gen_region.py` folds those pieces (`fold_middles`, `fold_links`): X | O | X becomes one X piece,
    X | O | Y is split in the middle between X and Y. This also left fewer external links (7,333 → 4,112) and
    fewer roads dropped for block size (1,276 → 911).
- Node size/type records (`0x0f` turn costs, `0x77` turn bans) must have an **even total size**. Pad inside
  the payload. An odd size makes the converter jump to address 0 (`0x18ecd8`). The card bans U-turns at most
  nodes with a `0x77` record (2 arms: payload `02 09`).
- **Level-1 instance kinds** (main blocks, around Tortosa): only owner (0), copy (4) and external (5); no
  kind 6/7. Order: owners, copies, externals. A level-1 copy has the owner's `f0` (kind bits 4), `f1` and
  `f2`, an `f3` of its own (0x100–0xf00, meaning unknown), two nodes with arms `0x800`/`0x8800`, lists 3 and
  4, often 2, sometimes 0, never 5 (shape). Externals: kind 5, `f3 = 0`, one node, always list 3.
- **Owners and copies list members of one child block only** (whole card, no exception): at level 1, 121,154
  owners (kind 0) and 32,940 copies (kind 4) each have a single child index (`ci`) in list 3; at level 2,
  2,585 owners and 456 copies each list level-1 links of a single main block. Only externals (kind 5) mix
  children (7,064 of 13,268 at level 1). So a level-1 link lies in one detail block and a level-2 link in one
  main block: the card's level-2 nodes lie on main-block borders. Generated blocks (`cbench21`) had 1,079
  level-1 owners over two detail blocks in six files (`gen_region.py` ends level-1 links at main-block borders
  only) and 276 level-2 owners over two main blocks, 143 of them with a short last piece in another main block.
  - One such piece decided a whole trip: at San Pedro the last 74 m of the A-397 before the A-7 junction fell in
    the Marbella main block. The Ronda main block, the one the search loads near the start, then had no level-1
    link up to the node where the A-7 level-2 link starts (the card's block has an external there whose list 2
    is that link), so level 2 was entered only through the A-397 link, and the route paid its 42 km twice
    (Ronda → Algeciras 1.57 times the card). `level2.rehome` now also moves a short end piece of a level-2
    course to the main block of the rest of the course: 1.06 times the card.
  - Ending level-1 links at detail-block borders as well (in `is_l1_node` and `level2.dual_links`) met the rule
    but gave a trip with no route on Ibiza (San Antonio → Ibiza, state 9 → 6) and slower routes around Valencia
    and Girona; not applied (cause not found yet).
- **Level-1 and level-2 `f1` flags follow all members.** The urban bit (`f1` bit 6) of a level-1 owner is set
  only when every member (second carriageway `0x4000` left out) is urban: 34,337 of 34,353 owners in 601 main
  blocks (the first member alone: 27,192). Level 2 follows its level-1 members the same way (1,080 of 1,080),
  and so does `0x100` (746 of 750 at level 1, 767 of 767 at level 2). The generator took the first member's
  flags, and a 20 km A-397 link south of Ronda that starts in San Pedro's built-up area was urban.
- **Members by kind** (24,000 list-3 entries, no exception): owners and copies list detail owners and copies
  (kinds 0/4/6) only; externals list detail externals (kinds 5/7) only. So the main block of a child holding
  a copy of a member holds the level-1 link as a copy. In the emulator, the last detail search is seeded from
  these members; an external listing copies left out the seed and the route walk failed (state 9 → 6).
- **Blocks sharing a node are neighbours** (section 3) on the card. If two non-neighbour blocks met at a node,
  neither could hold the other's link there, and the node would be a dead end for the radio.
- **How the search climbs from detail to level 1** (v2.08). Each per-level search (`0x2f8108`) loads a few
  blocks around its seed: 4 detail blocks around the start or destination in the trips traced. After the
  detail search, `0x2f5b74` calls `0x34ce08`, which goes through the reached items (`0x17ba90`). It takes only
  items with flag `0x40000`, that is level-1 members that leave the loaded blocks through an external (see slots
  above). For each, it reads the link's list 2 (`0x266e68`) and checks that the parent's main block is in the
  level-1 search (`0x20b04c`). It then adds a transition (0x1c bytes) to the list that `0x34d7c0` hands to the
  level-1 search.
  - If no such item is reached, the list stays empty: level 1 gets no seed from that end (0 relaxations) and
    the trip ends with no route (state 9 → 6). Short trips that never climb still work.
  - Seen on generated data at Donostia: the four central blocks had no level-1 member at all (241 own members on
    the card). Every trip to Donostia station longer than a few km had no route. Cause in the generator: the
    pruning of dead-end level-1 stubs counted node degrees without the kept and forced level-1 links, so the
    slip roads into the centre, which met the network only on kept links, were pruned one after the other.
- **The start is reached from above.** The search runs from the destination: detail, level 1, level 2 and 3
  around it, then level 2, level 1 and detail around the start (`D*0 … D*3`, `L*2`, `L*1`, `L*0`; the blocks
  each stage fetches can be seen at `0x181364`, the stages at `0x2f8108`). Level 1 near the start gets its
  seeds where level-2 members enter its blocks, and the last detail search gets them from level-1 links that
  enter the start's detail blocks. A detail road that no level-1 link leads to is therefore used near the start
  only from wherever level 1 does reach the detail blocks, however short it is.
  - Seen on generated data at Requena: level 1 had no street into the town centre (the card has three, class 3
    unnumbered streets). Every start in the two central blocks went 4 km south at level 0, 25 km west on level 1
    and got onto level 2 at Utiel (2.9 times the card's cost), while a start 500 m north, on the road to the
    A-3, cost 1.2 times the card. Both searches had the same blocks and the same transitions.
  - Glue area, start side (observed): `0x311b4c` first asks `0x353a1c`/`0x353dc0` for blocks across the start
    link's border nodes; only when none is found (`0x2f3620`: the start block is the set's last entry) does
    `0x311848` add up to 8 neighbours from section 3. A start link on a block border therefore loads the block
    across that border instead of the ring of neighbours.
- External links on the card copy the target's `f0` flags (`0xe000 | f0 & 0x1fff`) and its `f1`, have
  `f3 = 0`, and carry list 2 when the target is a level-1 member.

## Network root file (`nav_root.dat`)

Each road-network folder (`rnw/CCP/IBE`, …) has a `nav_root.dat` with data for the whole region. The
header's u16 pair at +0x10 is (offset, count) of a list of typed records, each `(u16 size, u16 type,
payload)`. This is the same record format as the node extra records. The firmware finds a record by
type (`0xb64b10` in v2.08). In the 2019 IBE file the list is at 0x3724 and holds 18 records. Types
seen there:

| Type | Content |
|---|---|
| `0x16` | **speed table**: u16 number of countries (4), then per country a u16 key and, for 8 routing classes, three km/h values; then more per-class values |
| `0x39` | second per-country table (208 bytes), merged with `0x16` into the country table |
| `0x2b` | (u32 offset, u32 size) of a block in the same file (0x3d18, 4240 bytes) that the route converter needs (two tables, 97 and 100 entries) |
| `0x2c` | (u32 offset, u32 size) of another block (0x4da8, 8736 bytes); not yet identified |
| `0x03`, `0x11`, `0x3e`, `0x41`, `0x4d`, `0x4e`, `0x55`, `0x56`, `0x60`, `0x7c` | not yet identified |

- Type `0x4d` (Open, observed on IBE 2020): `(u32 offset, u32 size)` = `(0x1f6df4, 0x68e8)` of a sub-block at
  the end of `nav_root.dat`. Its header starts with `u32 size` (`0x68e8`), then `(u32 off, u32 count)` table
  descriptors (`+4`/`+8` give `off = 0x2b50`, `count = 184`). The first table has 184 records of 32 bytes
  whose first 8 bytes `(fl, sid)` are block keys (`fl = page | 0x409`, `sid = tile_hi << 16 | used size`):
  on the card 184/184 match a block at that page in a file with that tile hi and with `w0 == sid & 0xffff`
  (blocks of all kinds across the region: ~110 detail, ~74 main, 13 in `nav00001.dat`). `gen/relink.py` never
  rewrites `nav_root.dat` (its `tile_files()` excludes it), so after blocks move, entries of this table point
  at old pages/sizes (110/184 still exact on `cbench19`). During an emulated Buñol route calculation
  (`radio_route`), the root-record lookup `0xb64b10` is never called and `conv.py` only reads `root[:0x3d18]`
  and record `0x2b`; which component reads this `0x4d` table at runtime is Open.

The firmware's route calculation builds a country table from records `0x16` and `0x39`: 0x84 bytes
per country, keyed by u16 country code. The IBE file has 4 countries (keys 0x1d22, 0x1670, 0x5c4,
0x4254). Tortosa links use 0x1670. For 8 routing classes each entry holds several (in town, out of
town) km/h pairs. The loader rounds some of them after multiplying by 0.9. For the Tortosa country:

| Class | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|---|
| speed (+4) | 100/110 | 50/80 | 40/70 | 30/50 | 20/40 | 13/25 | 5/10 | 5/10 |
| limit × 0.9 (+0x24) | 110/110 | 45/81 | 45/81 | 45/81 | 45/81 | 13/81 | 5/10 | 5/10 |

Further pair tables at +0x34, +0x64 and +0x74 are capped at 72 or 80, probably for other vehicle
profiles. The routing class is very likely the low nibble of the link's `f0`: motorway 0, main roads
1–3, residential 5, track 6. So **speed is not stored per link**: it comes from class, urban flag and
country. With these speeds, the test router matches OSM on 91–96 % of the urban routes that differed
before.

## Next questions

1. Road blocks: node record types `0x01`, `0x21`, `0x31`
   and `0x32`; sections 6, 7 and 9; and how the LID address index refers to
   links (house numbers). This matters for generated maps: the HMI hands
   destinations to the route interface as clusters (block keys) and link
   references ("one-cells", `procnav_emu_README.md`, "The route interface
   thread"). If the address index or TMC tables lead to one-cells of the
   original blocks, address search and traffic messages break when blocks are
   replaced. Street and intersection destinations are references to objects
   of a block, turned into links in state 1 (`0x213f4c`, readers `0x181c28` and
   `0x186cd0`): those objects are not yet identified in the block format.
2. What `nav_root.dat`, `content.dat` and `CONNECT.dat` record about the
   regional files.
3. Compare with the user's original 2016 card when its copy is available.
4. The ULI variant used by `dnl/bin/nav/*.uli`.
