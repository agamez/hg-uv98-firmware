# docs/COVERAGE.md — the completeness ledger (GOAL.md §5.4)

**Addressing convention (settled 2026-11-28).** The distributed app image
`firmware/MAIN-MCU-HG-UV98-V1.0.1-190416.bin` (273,303 bytes = 0x42B97) maps
1:1 onto flash `[0x08004000, 0x08046B97)`: every address below = flash
address = image-file offset + 0x08004000. Decisive checks: (a) VTOR is
programmed to 0x08004000 (research log); (b) all 76 vector words resolve to
in-file targets only under this base (the fault-stub cluster 0x0804468x =
the six `b .` words at file 0x40684, the PendSV 0x0802B21B = real Micrium
code at file 0x2721B); (c) the boot-splash blit FUN_0801D334 reads exactly
0xA000 bytes from 0x08004130 (128×160 RGB565 = 40,960 B = the whole zone to
the code start 0x0800E130).

**Classes (§5.4; per-row status vocabulary):**
- **RECOVERED** = [A] the decompile-traceable C mirror (the recon C with the
  cite; REA-first: the decompile artifact under docs/rea/ = the source of the
  recovered C),
- **DATA** = [B] the original's own bytes (the layout with the cite),
- **VENDOR** = [C] the vendored/known third-party code (with the identity
  evidence).
UNCLASSIFIED = ZERO. The image is fully partitioned: the zone map (§1)
totals exactly 273,303 B with no overlap and no gaps; the function rows (§2)
+ the negative-verification rows (§3a) account for every executable byte.

## §1 The zone map (the whole-binary byte census, 2026-11-28)

Certified by the byte-class census pass over all 0x42B97 bytes (the
BEEF/9EEF-fill, 00, FF, STR, mixed-T classes per 16-B window; the boundary
words disassembled where a zone cap meets code) + the established
RESEARCH_LOG verifications. Totals: 304 + 40,960 + 129,584 + 21,488 +
53,424 + 27,543 = 273,303 = the whole file. Zero unaccounted bytes.

| range | bytes | class | evidence / note |
|---|---|---|---|
| [0x08004000, 0x08004130) | 304 | RECOVERED | the app vector table, 76 words (decoded word-by-word from the image, 2026-11-28): [0] MSP 0x20006780; [1] reset 0x08044691 (the literal reset words = the 2× NOP.W neuter at file 0x40690 — per the objective the literal reset-handler words past the distribution neuter are out of scope; the recon's Reset_Handler = the decompiled in-image C runtime init mirror, startup.c s74 cites); [2..13] the core-fault entries 0x08044685..0x0804468F = the six `b .` stub words (file 0x40684) [mirrored: Default_Handler, startup.c]; [14] PendSV 0x0802B21B REAL (the decompile-verified Micrium context switch); [15] SysTick 0x0802BD69 REAL (SR save + OSIntNesting++ + OSTimeTick + OSIntExit); [16..75] the 60 IRQ-entry values 0x0802AF4F+e×10 (the §2 trampoline stair) — recon mirror `reconstruction/src/startup.c` .isr_vector + irq_dispatcher/irq_install (the decompile-cited comment block) |
| [0x08004130, 0x0800E130) | 40,960 | DATA | the boot-splash bitmap: 0xA000 B = exactly 128×160×2 (RGB565); FF-background + pixel classes verified by the census; the boot splash blit FUN_0801D334 dereferences 0x08004130 w/ the 0xA000 count (RESEARCH_LOG); no code bytes inside (no BL/pointer targets; the census class-mix = pure bitmap tiles) |
| [0x0800E130, 0x0802DB60) | 129,584 | RECOVERED | the application + RTOS code arc, from the first row 0x800e130 to the arc end 0x0802DB60 (verified: the last function POP at file 0x29AB0, its literal/reference pool 0x0802DAC0..0x0802DB20, the tail accessors 0x0802DB20..0x0802DB50, the MMIO-pointer pool 0x0802DB54..0x0802DB60 closing the arc exactly at the wipe boundary). The interior bytes = the Σ of the published function bodies (the 60-row trampoline stair + the §2 rows over the arc + the ≤6-B armcc inter-function pad words per the census rule). No executable byte in this zone drops outside a §2 row+cite. |
| [0x0802DB60, 0x08032F50) | 21,488 | DATA | the vendor-neutered wipe zone: the 0xBEEF/0x9EEF alternating fill + zero pads (the fill census: the runs 0x29B60 = 0x290 hw; every surviving fragment = the 4-90-B pad shape; zero BL call targets land in the zone — the whole-image 654-target BL closure; the clean-wipe closure in RESEARCH_LOG). The log's quoted fence 0x08032E02 = the last big-run island; the byte census extends the residual fill words to 0x08032F50 (the fill's final 320-B BEEF island ends there and pure 00 padding begins). Nothing recoverable; no RAM-table content was lost here (the tables were recovered armlink-compressed elsewhere — the fixed .tables question). |
| [0x08032F50, 0x08040000) | 53,424 | DATA | the post-wipe asset arc: zero padding + the shard/index table blocks (the 00-separated word patterns) + the 0xFF-background glyph/sprite blocks + the internal asset tables (the class-1..9 blocks per the log); the census byte-classes (00/FF/MX patterns, no STR beyond the isolated anchor words); no BL/pointer access (orphaned/legacy asset payload per the log's own boundary statement) |
| [0x08040000, 0x08046B97) | 27,543 | DATA | the Z4 string + glyph + packed-data tail: the .uistrings region byte-identical 27,543/27,543 (the recon table mirror); the glyph tables (the 6×10/other-size columns); the tail = the armlink compressed-RW-data stream whose end = exactly the file end 0x08046B97 (the file = COMPLETE, no truncation). The 40 prologue-scan false-positive DATA islands (§3a table) live here; negative-verified by the bad-instruction decompiles 0x08043016/0x08046002. One RECOVERED micro-carve-out inside this zone: 0x08044684..0x08044698 = the six `b .` fault stubs + the 2× NOP.W neutered-reset words (already represented in the vector-table row evidence + the startup.c Default_Handler mirror). |

## §2 The function ledger

Generated by the static pass (covgen.py: the prologue scan, the BL closure,
the task entries, the pointer tables) + the decompile-corpus matching
(docs/rea/*) + the class-boundary decompile sampling. The `kind` column =
the reachability witness (not the class): `bl` = a BL-reachable call
target; `uncalled` = no BL/MOVW pointer caller (the callback/entry-only
handlers; the census-swept islands); `stub` = a small accessor. The status
column = one of the three §5.4 classes. Every RECOVERED row's cite = the
REA artifact it was recovered from (the REA-first doctrine) or the recon
source annotation; every VENDOR row = the vendored-source tree + the
identity evidence; every DATA row = the layout cite.

| original address | kind | status |  cite / note|
| --- | --- | --- | ---|
| 0x800e130 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800e2a6 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800e2d6 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800e398 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800e3d4 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800e4c0 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800e4f8 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800e5dc | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800e618 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800e8e8 | bl | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x800ea78 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800eb58 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800eb88 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800ec1e | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800ec76 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800ecb0 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800ece0 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800ed16 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800ed48 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800ed7e | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800edb0 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800edec | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800ee20 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800ee56 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800ee9c | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800efb0 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f050 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f086 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f0b6 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f0f0 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f130 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f1d8 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f20c | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f242 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f270 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f2a6 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f2d4 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f30a | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f338 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f36e | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f3a0 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f3f4 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f428 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f464 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f494 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f4ca | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f504 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f55a | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f578 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f5d0 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f640 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f7a0 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800f8c8 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800fa0c | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800fa6c | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800fc48 | bl | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x800fc74 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800fe48 | bl | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x800fe64 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800fe9c | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800fed0 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800ff08 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800ff3c | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800ff78 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x800ffd0 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0800e000_080ffff.c (the REA decompile)|
| 0x80100e4 | bl | RECOVERED |  docs/rea/rea_decompile_step_201aa_scan_214e4_2601e_ea04.c|
| 0x801065c | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80109bc | bl | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x8010aa0 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8010e20 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8010e6a | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8010ef8 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8011254 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8011304 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x801145c | bl | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x8011f98 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x801219c | bl | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x8012d24 | uncalled | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x8012f0c | uncalled | RECOVERED |  docs/rea/rea_decompile_step_201aa_scan_214e4_2601e_ea04.c|
| 0x8012fcc | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x801300c | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8013044 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8013088 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80130c4 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8013104 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x801313c | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x801317c | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80131b4 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80131f0 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8013228 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x801326c | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80132ac | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80132e8 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8013318 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8013354 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8013384 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8013408 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8013438 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80134b4 | bl | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x8013610 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8013e58 | uncalled | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x8014128 | uncalled | RECOVERED |  docs/rea/rea_decompile_step_201aa_scan_214e4_2601e_ea04.c|
| 0x8014302 | uncalled | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x8014530 | uncalled | RECOVERED |  docs/rea/rea_decompile_step_201aa_scan_214e4_2601e_ea04.c|
| 0x8014660 | uncalled | RECOVERED |  docs/rea/rea_fn_08017218.c|
| 0x801471e | uncalled | RECOVERED |  docs/rea/rea_fn_08017218.c|
| 0x80147cc | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x8014950 | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x8014a7a | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x8014c50 | uncalled | RECOVERED |  docs/rea/dispatch_08019dcc.c|
| 0x8014ca2 | uncalled | RECOVERED |  docs/rea/rea_fn_08017218.c|
| 0x8014cd4 | uncalled | RECOVERED |  docs/rea/rea_fn_08017218.c|
| 0x8014d60 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8014dea | bl | RECOVERED |  main.c:49|
| 0x8014f60 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8015b04 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8015b38 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8015c44 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8015c84 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8015e2e | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8015e78 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80160f4 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x801612c | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016296 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80162d0 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016520 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016554 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x801667c | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80166a8 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x801676a | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x801679c | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80167d8 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x801680c | bl | RECOVERED |  ui.c:341|
| 0x8016868 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016896 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80168e8 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016924 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80169a2 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80169d2 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016a30 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016a6c | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016ac8 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016b00 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016bcc | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016bfe | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016c34 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016c64 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016ca0 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016cd0 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016d10 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016d40 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016d76 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016da6 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016ddc | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016e10 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016e46 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016e7c | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016ed4 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016f08 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016f96 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8016fd0 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8017064 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x801709c | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80171dc | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8017218 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x801735c | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x801739c | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8017534 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8017640 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x801791c | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8017a7c | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8017ab8 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8017af0 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8017b70 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8017ba4 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8017bda | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8017c0a | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8017c40 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8017c70 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8017ca6 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8017cd8 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8017d1e | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8017d54 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8017dde | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8017e28 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018206 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018222 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018264 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80182ac | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x801850c | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018594 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018692 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80186e8 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018744 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018788 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x801887c | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x801894c | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80189f0 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018a24 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018a86 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018ab6 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018aec | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018b1c | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018b52 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018b82 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018bb8 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018be8 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018c1e | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018c54 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018c8a | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018cba | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018cf0 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018d24 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018d5a | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018d8a | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018dc0 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018df0 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018e20 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8018ed4 | bl | RECOVERED |  ui.c:1407|
| 0x8018f1a | bl | RECOVERED |  ui.c:1344|
| 0x8018f70 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80190bc | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8019134 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8019278 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80192e2 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8019318 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8019354 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8019464 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80194b4 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80194ea | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8019520 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8019584 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80195b8 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8019640 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x801967c | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8019696 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80196ec | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8019706 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x801978c | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80197a6 | bl | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x8019824 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x801983e | bl | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x801988c | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x80198a6 | bl | RECOVERED |  docs/rea/rea_decompile_batch_08010000_08019fff.c (the REA decompile)|
| 0x8019910 | bl | RECOVERED |  docs/rea/rea_decompile_queue_260a4_19910_264b4_23678.c|
| 0x8019d4c | bl | RECOVERED |  docs/rea/rea_decompile_queue_260a4_19910_264b4_23678.c|
| 0x8019dcc | uncalled | RECOVERED |  ui.c:1318|
| 0x801a3a8 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801a3c0 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801a3d8 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801a454 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801a62c | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801a69c | uncalled | RECOVERED |  docs/rea/rea_fn_08018222.c|
| 0x801a6ba | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801a6d8 | uncalled | RECOVERED |  ui.c:206; ui.c:256|
| 0x801a6ea | uncalled | RECOVERED |  ui.c:1367|
| 0x801a702 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801a76c | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801a7aa | uncalled | RECOVERED |  ui.c:51|
| 0x801a7d4 | uncalled | RECOVERED |  docs/rea/rea_decompile_step_201aa_scan_214e4_2601e_ea04.c|
| 0x801a800 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801a818 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801a832 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801a84c | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801a8aa | uncalled | RECOVERED |  rf.c:390|
| 0x801a8da | uncalled | RECOVERED |  ui.c:50|
| 0x801a91a | uncalled | RECOVERED |  rf.c:381|
| 0x801ab38 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801acfe | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801b15c | uncalled | RECOVERED |  docs/rea/rea_fn_08017218.c|
| 0x801b198 | uncalled | RECOVERED |  docs/rea/rea_decompile_step_201aa_scan_214e4_2601e_ea04.c|
| 0x801b2e8 | uncalled | RECOVERED |  ui.c:212; ui.c:232|
| 0x801b5a8 | uncalled | RECOVERED |  ui.c:204|
| 0x801b664 | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x801b704 | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x801b738 | uncalled | RECOVERED |  ui.c:202; main.c:167|
| 0x801b9c8 | uncalled | RECOVERED |  display.c:113|
| 0x801ba30 | uncalled | RECOVERED |  display.c:6; display.c:20|
| 0x801ba6a | uncalled | RECOVERED |  display.c:6; display.c:24|
| 0x801ba8c | uncalled | RECOVERED |  display.c:6; display.c:31|
| 0x801bac0 | uncalled | RECOVERED |  display.c:54|
| 0x801bb22 | uncalled | RECOVERED |  display.c:8; display.c:54|
| 0x801bd3c | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801bfb8 | uncalled | RECOVERED |  display.c:226; display.c:257|
| 0x801c914 | uncalled | RECOVERED |  display.c:531|
| 0x801c95e | uncalled | RECOVERED |  display.c:529|
| 0x801cb60 | uncalled | RECOVERED |  ui.c:221; ui.c:425|
| 0x801cc0c | uncalled | RECOVERED |  docs/rea/rea_decompile_step_201aa_scan_214e4_2601e_ea04.c|
| 0x801cd32 | uncalled | RECOVERED |  ui.c:219; ui.c:260|
| 0x801cdfc | uncalled | RECOVERED |  docs/rea/rea_decompile_step_201aa_scan_214e4_2601e_ea04.c|
| 0x801ce0c | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801cebc | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801cf5e | uncalled | RECOVERED |  docs/rea/rea_fn_0801cfd0.c|
| 0x801cfd2 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801d072 | uncalled | RECOVERED |  docs/rea/rea_decompile_ptt_ab_chain_19f70_22930.c|
| 0x801d334 | uncalled | RECOVERED |  ui.c:220; display.c:211|
| 0x801d3b4 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801d4f8 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801d68c | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801da10 | uncalled | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x801db54 | uncalled | RECOVERED |  docs/rea/dispatch_08019dcc.c|
| 0x801dc4e | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801deb6 | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x801df70 | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x801e09c | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x801e1a0 | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x801e240 | uncalled | RECOVERED |  docs/rea/rea_decompile_ptt_ab_chain_19f70_22930.c|
| 0x801e286 | uncalled | RECOVERED |  docs/rea/rea_decompile_ptt_ab_chain_19f70_22930.c|
| 0x801e28e | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801e296 | uncalled | RECOVERED |  ui.c:51|
| 0x801e2d0 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801e5e0 | uncalled | RECOVERED |  ui.c:437; ui.c:656|
| 0x801e7e4 | uncalled | RECOVERED |  ui.c:437; ui.c:691|
| 0x801ea04 | uncalled | RECOVERED |  docs/rea/rea_decompile_step_201aa_scan_214e4_2601e_ea04.c|
| 0x801f028 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801f05c | uncalled | RECOVERED |  docs/rea/rea_fn_08017218.c|
| 0x801f0b8 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801f104 | uncalled | RECOVERED |  docs/rea/dispatch_08019dcc.c|
| 0x801f21a | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801f2a2 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801f308 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801f3bc | uncalled | RECOVERED |  docs/rea/rea_decompile_step_201aa_scan_214e4_2601e_ea04.c|
| 0x801f3f8 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801f46a | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801f510 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801f57c | uncalled | RECOVERED |  ui.c:656|
| 0x801f5cc | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801f616 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801f660 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801f6aa | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801f6f4 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801f738 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801f8a4 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801f970 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801fb26 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801fb5e | uncalled | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x801fc50 | uncalled | RECOVERED |  docs/rea/dispatch_08019dcc.c|
| 0x801fcd0 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801fd76 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x801fddc | uncalled | RECOVERED |  ui.c:466|
| 0x80200b0 | uncalled | RECOVERED |  docs/rea/rea_decompile_queue_260a4_19910_264b4_23678.c|
| 0x802017c | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x80201aa | uncalled | RECOVERED |  ui.c:53|
| 0x80203d0 | uncalled | RECOVERED |  ui.c:49; ui.c:193|
| 0x80209cc | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8020b38 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8020bfe | uncalled | RECOVERED |  docs/rea/rea_fn_08017218.c|
| 0x8020c9e | uncalled | RECOVERED |  docs/rea/dispatch_08019dcc.c|
| 0x8020cee | uncalled | RECOVERED |  docs/rea/rea_fn_08020c9e.c|
| 0x8020da6 | uncalled | RECOVERED |  docs/rea/dispatch_08019dcc.c|
| 0x8020e78 | uncalled | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x8020fa4 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8021090 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8021238 | uncalled | RECOVERED |  docs/rea/dispatch_08019dcc.c|
| 0x80214e4 | uncalled | RECOVERED |  docs/rea/rea_decompile_step_201aa_scan_214e4_2601e_ea04.c|
| 0x802166c | uncalled | RECOVERED |  docs/rea/dispatch_08019dcc.c|
| 0x802195a | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8021a94 | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x8021bb8 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8022044 | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x8022320 | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x80224f4 | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x80225dc | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x80226f4 | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x8022740 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8022854 | uncalled | RECOVERED |  docs/rea/rea_decompile_step_201aa_scan_214e4_2601e_ea04.c|
| 0x8022930 | uncalled | RECOVERED |  docs/rea/rea_decompile_ptt_ab_chain_19f70_22930.c|
| 0x80229c6 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x80229fa | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8022a24 | uncalled | RECOVERED |  docs/rea/rea_decompile_ptt_ab_chain_19f70_22930.c|
| 0x8022a98 | uncalled | RECOVERED |  docs/rea/rea_decompile_step_201aa_scan_214e4_2601e_ea04.c|
| 0x8022b68 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8022bac | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8022cb4 | uncalled | RECOVERED |  ui.c:1359|
| 0x8022f0c | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8023000 | uncalled | RECOVERED |  docs/rea/rea_decompile_squelch_serial_chain_2692e_272e2_23610.c|
| 0x8023084 | uncalled | RECOVERED |  docs/rea/rea_decompile_step_201aa_scan_214e4_2601e_ea04.c|
| 0x8023334 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8023408 | uncalled | RECOVERED |  docs/rea/rea_decompile_queue_260a4_19910_264b4_23678.c|
| 0x80234cc | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x8023542 | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x80235d2 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8023678 | uncalled | RECOVERED |  rf.c:202; rf.c:255|
| 0x8023798 | uncalled | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x8023810 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x80238d4 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8023920 | uncalled | RECOVERED |  protocol.c:124|
| 0x80239f0 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8023eaa | uncalled | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x8023f4c | uncalled | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x8023fb0 | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x8024044 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x80240e8 | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x8024106 | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x80241bc | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x80242b8 | uncalled | RECOVERED |  docs/rea/dispatch_08019dcc.c|
| 0x802445e | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8024606 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x80247cc | uncalled | RECOVERED |  docs/rea/rea_decompile_task1_calls_234cc_226f4.c|
| 0x8024a1a | uncalled | RECOVERED |  docs/rea/rea_decompile_task1_calls_234cc_226f4.c|
| 0x8024c24 | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x8024cf8 | uncalled | RECOVERED |  ui.c:218; ui.c:352|
| 0x8024d08 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8024d18 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8024d3c | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8024d76 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8024e5c | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8024f56 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8025080 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x802519e | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x80252ac | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x8025496 | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x8025780 | uncalled | RECOVERED |  docs/rea/rea_decompile_queue_260a4_19910_264b4_23678.c|
| 0x80257a8 | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x80258f8 | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x8025acc | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x8025d08 | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x8025e74 | uncalled | RECOVERED |  docs/rea/rea_decompile_ptt_ab_chain_19f70_22930.c|
| 0x8025f04 | uncalled | RECOVERED |  docs/rea/rea_decompile_ptt_ab_chain_19f70_22930.c|
| 0x8025fd8 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8025ff8 | uncalled | RECOVERED |  docs/rea/rea_decompile_queue_260a4_19910_264b4_23678.c|
| 0x802601e | uncalled | RECOVERED |  docs/rea/rea_decompile_step_201aa_scan_214e4_2601e_ea04.c|
| 0x80260a4 | uncalled | RECOVERED |  docs/rea/dispatch_08019dcc.c|
| 0x80261a6 | uncalled | RECOVERED |  docs/rea/rea_decompile_task1_calls_234cc_226f4.c|
| 0x8026200 | uncalled | RECOVERED |  docs/rea/rea_decompile_task_bodies_21238_14c50.c|
| 0x8026318 | uncalled | RECOVERED |  docs/rea/rea_fn_08020c9e.c|
| 0x80264b4 | uncalled | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x80266d4 | uncalled | RECOVERED |  rf.c:205; rf.c:212|
| 0x80266f6 | uncalled | RECOVERED |  rf.c:201; rf.c:221|
| 0x8026712 | uncalled | RECOVERED |  rf.c:92|
| 0x8026786 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x80267aa | uncalled | RECOVERED |  rf.c:92; rf.c:253|
| 0x8026838 | uncalled | RECOVERED |  docs/rea/rea_decompile_squelch_serial_chain_2692e_272e2_23610.c|
| 0x802689a | uncalled | RECOVERED |  rf.c:519|
| 0x802692e | uncalled | RECOVERED |  rf.c:13; rf.c:219|
| 0x8026a1e | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8026c46 | uncalled | RECOVERED |  rf.c:413|
| 0x8027020 | uncalled | RECOVERED |  rf.c:326|
| 0x8027092 | uncalled | RECOVERED |  rf.c:334|
| 0x8027110 | uncalled | RECOVERED |  rf.c:319|
| 0x8027156 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x80272a4 | uncalled | RECOVERED |  rf.c:345|
| 0x80272e2 | uncalled | RECOVERED |  rf.c:343|
| 0x802732e | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x802737c | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x80273ce | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8027474 | uncalled | RECOVERED |  rf.c:371|
| 0x802760c | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x80276d4 | uncalled | RECOVERED |  rf.c:357|
| 0x80278e8 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8027926 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8027964 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8027bc6 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8027e10 | uncalled | RECOVERED |  docs/rea/dispatch_08019dcc.c|
| 0x8027ef4 | uncalled | RECOVERED |  docs/rea/dispatch_08019dcc.c|
| 0x80281a6 | uncalled | RECOVERED |  ui.c:768|
| 0x80282fc | uncalled | RECOVERED |  ui.c:778|
| 0x80283f4 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8028448 | uncalled | RECOVERED |  eeprom.c:2; eeprom.c:40|
| 0x802846a | uncalled | RECOVERED |  eeprom.c:2; eeprom.c:32|
| 0x8028490 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x80284f2 | uncalled | RECOVERED |  eeprom.c:2; eeprom.c:47|
| 0x8028532 | uncalled | RECOVERED |  eeprom.c:3; eeprom.c:147|
| 0x8028566 | uncalled | RECOVERED |  eeprom.c:3; eeprom.c:104|
| 0x80285b6 | uncalled | RECOVERED |  eeprom.c:3; eeprom.c:61|
| 0x8028666 | uncalled | RECOVERED |  eeprom.c:4; eeprom.c:124|
| 0x80286c0 | uncalled | RECOVERED |  eeprom.c:4; eeprom.c:165|
| 0x802873c | uncalled | RECOVERED |  eeprom.c:4; eeprom.c:189|
| 0x80287f6 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x802883a | uncalled | RECOVERED |  display.c:15; display.c:464|
| 0x80288f0 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x80289a4 | uncalled | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x8028a6c | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8028afc | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8028b94 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8028c78 | uncalled | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x8028cc6 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8028dac | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8028e10 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8028e78 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8028f28 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8028f8c | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x802910c | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x80293bc | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8029454 | uncalled | RECOVERED |  docs/rea/rea_decompile_queue_260a4_19910_264b4_23678.c|
| 0x8029468 | uncalled | RECOVERED |  docs/rea/rea_decompile_queue_260a4_19910_264b4_23678.c|
| 0x8029504 | uncalled | RECOVERED |  docs/rea/rea_decompile_task1_calls_234cc_226f4.c|
| 0x8029632 | uncalled | RECOVERED |  docs/rea/rea_decompile_task1_calls_234cc_226f4.c|
| 0x80296ca | uncalled | RECOVERED |  ui.c:764|
| 0x8029798 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8029adc | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8029d04 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x8029f70 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0801a000_08029fff.c (the REA decompile)|
| 0x802a07c | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802a18e | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802a1d4 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802a600 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802a874 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802a9ea | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802abc8 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802ac5c | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802ad32 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802ae26 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802af14 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802af1c | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802af30 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802af4e | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802af58 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802af62 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802af6c | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802af76 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802af80 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802af8a | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802af94 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802af9e | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802afa8 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802afb2 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802afbc | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802afc6 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802afd0 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802afda | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802afe4 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802afee | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802aff8 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b002 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b00c | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b016 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b020 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b02a | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b034 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b03e | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b048 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b052 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b05c | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b066 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b070 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b07a | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b084 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b08e | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b098 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b0a2 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b0ac | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b0b6 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b0c0 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b0ca | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b0d4 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b0de | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b0e8 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b0f2 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b0fc | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b106 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b110 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b11a | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b124 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b12e | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b138 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b142 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b14c | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b156 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b160 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b16a | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b174 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b17e | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b188 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b192 | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b19c | bl | RECOVERED | [RECOVERED] the 60-entry IRQ-entry stub stair (e = 0..59): 10 B each at image file 0x26F4E+e*10 (PUSH{r0,lr}; MOVS r0,#e; BL 0x080271A6; POP{r0,pc} - disasm verified) -> the recon mirror reconstruction/src/startup.c irq_stub_* + irq_dispatcher + OSIntExit tail; vector word [16+e] = 0x0802AF4F+e*10 (decoded 2026-11-28)|
| 0x802b1a6 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802b22e | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802b280 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802b2e6 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802b31a | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802b392 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802b3cc | uncalled | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x802b40e | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802b4f2 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802b6a8 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802b786 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802b7c2 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802b7fe | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802b86c | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802b918 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802b938 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802b9a4 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802b9f4 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802bb88 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802bc28 | uncalled | RECOVERED |  ui.c:352|
| 0x802bc9a | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802bca6 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802bcae | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802bd36 | bl | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802bd3e | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802bd4a | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802bd68 | bl | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802bd88 | uncalled | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x802bdc0 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802bdf4 | uncalled | RECOVERED |  main.c:160|
| 0x802bec8 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802bf68 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802bf78 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802c268 | uncalled | RECOVERED |  ui.c:789|
| 0x802c4a0 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802c5b8 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802c646 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802c768 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802ca00 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802cb1c | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802cb6c | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802cba4 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802cbb2 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802cc60 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802cd56 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802cd66 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802cd74 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802ce30 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802cf90 | uncalled | VENDOR | [VENDOR] Micrium uC/OS-II v2 kernel + CPU-CPU + the ARMv7-M port + the aeabi compiler runtime (the reconstruction/ucos2 tree carries the vendored sources + UCOS2-/UCCPU-/UCLIB-LICENSE: ucos2/os_core.c..., port/os_cpu_a.S, cpu/cpu_core.c; the PendSV 0x0802B21B + SysTick 0x0802BD69 REAL per the decompiles (research log; vector[14]/[15]); the vendored identity = the constant-cluster cocr analysis/vendor_const_hits.json)|
| 0x802d080 | uncalled | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x802d0d0 | uncalled | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x802d120 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d178 | uncalled | RECOVERED |  ui.c:1272|
| 0x802d1dc | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d1ec | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d1f6 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d200 | uncalled | RECOVERED |  docs/rea/rea_decompile_main_task_helpers.c|
| 0x802d208 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d216 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d224 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d230 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d2f8 | bl | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d32c | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d3f8 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d42a | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d448 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d47c | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d4a6 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d528 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d5b4 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d5f4 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d62a | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d63a | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d65a | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d6a0 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d710 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d730 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d738 | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802d89a | uncalled | RECOVERED |  docs/rea/rea_decompile_batch_0802d000_0802dfff.c (the REA decompile; the RTOS-entry/main-task region)|
| 0x802db20 | stub | RECOVERED | the code-arc tail accessor: MOVS r1,r0; UXTH r1; LDR r2,[0x0802DB54]; STR r1,[r2]; BX lr = *(u16*)0x40003000 = r0 (the 0x40003000/304/308 DMA-portal pool) - decompile: docs/rea/rea_decompile_batch_0802d000_0802dfff.c (func_0x0802db20, called by FUN_0802D710(0x5555)) |
| 0x802db2a | stub | RECOVERED | tail accessor: MOVS r1,r0; UXTB r1; LDR r2,[0x0802DB58]; STR r1,[r2]; BX lr = *(u8*)0x40003004 = r0 - same decompile (func_0x0802db2a, the call arg 6) |
| 0x802db34 | stub | RECOVERED | tail accessor: MOVS r1,r0; UXTH r1; LDR r2,[0x0802DB5C]; STR r1,[r2]; BX lr = *(u16*)0x40003008 = r0 - same decompile (func_0x0802db34, the call arg 200) |
| 0x802db3e | stub | RECOVERED | tail accessor: MOVW r0,#0xAAAA; LDR r1,[0x0802DB54]; STR r0,[r1]; BX lr = *(u32*)0x40003000 = 0xAAAA - same decompile (func_0x0802db3e) |
| 0x802db48 | stub | RECOVERED | tail accessor: MOVW r0,#0xCCCC; LDR r1,[0x0802DB54]; STR r0,[r1]; BX lr = *(u32*)0x40003000 = 0xCCCC - same decompile (func_0x0802db48); the armcc pad word 0x0802DB52 + the pool words 0x0802DB54..0x0802DB60 close the code arc exactly at the wipe boundary 0x0802DB60 |
| 0x8042900 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8042b02 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8042d54 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8042e56 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x804300c | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x804301c | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043034 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043044 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x804311c | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043168 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043acc | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043b30 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043b9e | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043ba6 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043bd8 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043bfe | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043c22 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043c36 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043c50 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043c82 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043cde | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043cf0 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043cfc | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043d02 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043d06 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043d20 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043d34 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043ece | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043eda | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043ee6 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043ef2 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043efe | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8043f5e | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x804405a | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x80440c6 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x804412c | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x804415c | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8044162 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8044570 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|
| 0x8046b12 | uncalled | DATA |  const/data region - the prologue-scan false positive (the decompile = bad-instruction/data-as-code; 0x08043016, 0x08046002 verified)|

## §3 The per-row evidence conventions

- **§3a The negative-verification DATA rows** (the 40 islands 0x8042900..0x8046b12
  inside the Z4 tail): each verified by the REA decompile producing
  bad-instruction / data-as-code bodies (the anchors 0x08043016, 0x08046002)
  — the prologue scanner cannot distinguish data-looking-starts from code;
  the negative decompile = the cite.
- **§3b The §5.0 REA-validation ledger**: the deep-validated subset (the REA
  pseudocode compared against the recon C, zero divergences) = docs/rea/README.md
  ("Validated clean") + the RESEARCH_LOG marks; per-row cite = the validation pointer.
- **§3c The census anchors** (2026-11-28, RESEARCH_LOG): the zone fences
  (0x08004130 / 0x0800E130 / 0x0802DB60 / 0x08032F50 / 0x08040000 / 0x08046B97)
  re-derived from the byte census and cross-checked vs the established log
  claims (the splash 0xA000 blit, the 654-BL no-BEEF-target scan, the
  .uistrings 27,543 identity, the armlink pack-stream end = the file end).
- **§3d The θ-addressing note**: the log's early-session lines using the
  "labels" wording (file + 0x08000000) mutate to the flash addresses = the
  same underlying file bytes re-based by 0x4000; this ledger anchors to the
  flash space uniformly (the log's own retraction note).
