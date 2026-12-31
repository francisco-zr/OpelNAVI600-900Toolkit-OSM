# AGENTS.md — notes for coding agents

This is a fork of the Opel Navi 600/900 firmware toolkit. It adds map work: reading the navigation SD card,
running the radio's route calculation in an emulator, and generating road data from OpenStreetMap
(`tools/navmap/`). Read `tools/navmap/README.md`, `tools/docs/sd_map_format.md` and
`tools/docs/procnav_emu_README.md` before changing anything there.

## Hard rules

1. **Never write to an SD card** (original or any other) unless the owner explicitly says so at that moment. Work
   on copies.
2. **Keep private and copyrighted data out of git**: map files, card images, card IDs (CID), firmware images or
   ELFs, OSM extracts, generated blocks, logs. They live in the data folder (`$OPELNAVI_DATA`, see
   `tools/navmap/navpaths.py`). `.gitignore` covers the usual names; check `git status` before every commit.
3. **No personal data** in code, docs, test cases or commit messages: no home address or street, no coordinates
   of the owner's home, no e-mail, no card ID. Test points must be public places (stations, town halls,
   hospitals). The default origin is `navpaths.ORIGIN`.
4. **Do not flash firmware** (modified or official) and do not run update media on the car without the owner's
   explicit permission at that moment. Do not try to circumvent the card signature/CID check.
5. Commits only when asked. Do not push unless asked.

## Environment

- Python 3.11+, `unicorn==2.1.4`, `capstone`, `pyelftools`, `numpy`, `osmium`.
- Unit tests: `python3 -m unittest discover -s tools/tests` (they need no private data).
- Scripts under `tools/navmap/` start with `import navpaths`, which sets the data paths and adds `dec/`,
  `rcalc/`, `route/`, `gen/` and `tools/emu/` to `sys.path`. Modules import each other by bare name.

## Emulator (`tools/emu/procnav_emu.py`, `tools/navmap/rcalc/`)

- ProcNav v2.08 is MIPS IV, O64 ABI, little endian: disassemble as MIPS64 (`capstone` MIPS64 mode).
- **Do not add `UC_HOOK_MEM_WRITE`/`MEM_READ` hooks** to runs whose results matter. Unicorn 2.1.4 mis-executes
  stores in branch-likely delay slots when a memory hook is present, and the results change. Do not put code
  hooks on delay slots. `ProcNav` refuses such code hooks and warns about memory hooks (override:
  `EMU_ALLOW_MEM_HOOKS=1`, for diagnosis only).
- One full route takes 5–20 s and about 1.5 GB of RAM. Use a process pool sized to the memory.
- Fake C++ objects (`rcalc/fakes.py`) share one code hook for the whole fake page. Do not give each fake method its
  own hook: Unicorn walks the whole hook list on every hooked instruction, and thousands of one-address hooks made
  every route about ten times slower.
- The emulated process loads the radio's route settings from `registries.uli` of the update ISO
  (`route/radio_settings.py`, `navpaths.REGISTRY`): U-turn 180 s, glue-area punishments, resolution per level.
  The PC routers use the same values. `EMU_REGISTRY=0` gives the old constructor defaults (diagnosis only).
- A good route ends in states `(1,5) (5,8) (8,9) (9,9)`. `8 → 11` with status `0x22800015` means a link got no
  slot: check the list-4 instance groups (`tools/navmap/gen/check_groups.py`). Report function: `0x17a1cc(status,
  code)`. `0x21800151` and `0x22000342` also appear with the original map and are harmless.

## Map format essentials (details in `sd_map_format.md`)

- The block key holds the block's used size: resizing a block changes its key, and other blocks, other tiles and
  `map/*.tci` refer to it.
- Node size/type records must have an even total size, with the padding inside the payload.
- List 4 = instance group: every instance of a link lists all the others. Entry flags follow the target: owner
  0, copy `0x400`, external `0x400 | (0x800 if list 2 else 0x1000) | (0x8000 if local node is its end)`. Only
  one instance of a link per block.
- Speeds are not per link: they come from class (`f0 & 7`), the urban flag (`f1` bit 6) and the country table in
  `nav_root.dat`.

## Validation expectations

- A format change is done when the firmware's own converter (`rcalc/conv.py`) accepts the blocks
  (`gen/conv_gen.py`) and emulated routes finish with the same cost as the reference router
  (`gen/gen_route_test.py`).
- Changes to routers or the emulator must keep the 39-trip validation with the original map (`rcalc/hier_batch.py`,
  `rcalc/batch_report.py`) at its current result (38 identical, 1 exact tie).
