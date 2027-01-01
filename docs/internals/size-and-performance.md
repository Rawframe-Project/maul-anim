# Size and performance

The library is held to measured targets against the best open alternatives: ACL for compressed size, compression time and sampling, ozz-animation for blending, the model pass and code size, and no allocation at run time. Each is reported by a tool or a scheduled job, never asserted. This page lists how each is measured and where it stands.

## Code size

`tools/size_report.py` reads a runtime-only archive (`MAUL_ANIM_OFFLINE=OFF`) with `size(1)` and groups its objects into the parts `tools/size-budget.txt` names: core, skinning, graph, IK, full-body IK, springs, ragdoll, retargeting, mirroring, matching, learned matching, morph targets and the elementary functions. The core takes its listed modules and every module they use that no other part lists; a module no part takes is reported as unplaced and fails, so a new module is placed when it lands.

Each part has a ceiling at `-O2` and `-O3` (GCC 14, x86-64), for the scalar and the AVX2 archive: its measure rounded up to the next thousand bytes, which is the tolerance a change has before the ceiling must move. The core's is tighter, its measure plus 250 bytes rounded up to the next 250, so that it cannot grow unnoticed. A ceiling is lowered when a part shrinks past a thousand bytes and raised only by a pull request that names what the bytes buy; the scalar and vector backends do not take different algorithms to fit one.

The core is the like-for-like measure against ozz-animation's runtime (its animation and base libraries, 69,698 bytes of text at `-O2` and 74,225 at `-O3`, from `tools/ozz_runtime_size.sh`): sampling, blending, the model pass, skeletons and root motion. Skinning is a part of its own, as ozz's skinning job lives in its geometry library. At `-O3` the compiler unrolls and inlines the eight-lane loops and the core grows past ozz, buying fewer instructions in blending and the model pass. Both are held: a host that needs the smallest runtime builds with `-O2`.

At `-O2` the core is 74,366 bytes, 4,668 (6.7%) past ozz's runtime: the checks ozz does not make, 376 bytes for making a clip's check without a branch for each comparison and for the checked view's own entries to events and root motion, 180 bytes for reading a compressed clip's channels eight at a time, which takes a sixth off a subset's time and brings random access to ACL's, and 531 bytes of the blend's group loop (#40), which keeps the rare steps (a share of the rest, bones nothing weighs, a last group's padding) out of the loop for a blend under ozz's instructions. This is a decided trade: neither the checks nor the samplers' and the blend's speed is given up for size. Taken apart by module, the checks were 3,467 of the core's bytes (`-O2`, scalar, GCC 14), measured before those 376, which are most of all in `clip`:

| Module | Bytes | What they buy |
|---|---|---|
| `clip` | 1,232 | `maniClipValid` in every call that takes a clip: the cookie, the counts in range and every section within the file at its counts; the full-precision sampler's bounds on each track's bone and channels |
| `clip_compressed` | 344 | the compressed samplers' bounds, read where the bytes are: a segment's data offset and every bit it reads within the segment data, each lane's bone within the skeleton, the float constants and animated floats within the view's counts |
| `clip_tracks` | 804 | the track, event and marker getters' check, and their names, keys and ranges read only within their sections |
| `skeleton` | 589 | `maniSkeletonValid` in every getter, and each parent, subtree end, name span and name order entry bounded where it is read |
| `pose` | 288 | a pose matched to its skeleton's view, and the model pass's bound on each parent |
| `root_motion` | 156 | the root motion source and its section read through the checked clip view |
| `mask`, `clip_cursor`, `clip_expand`, `clip_compressed_open` | 54 | the view check at the mask's and the cursor's entries |

ozz-animation trusts its runtime structures: a count, an offset or an index changed after loading reads where it points. Here no view and no byte changed after the open makes a call read outside the file, the state or the caller's arrays (`file-formats.md`).

## No allocation, by symbols

The same tool fails when the runtime archive references any function that returns memory to free: the C and POSIX allocators, functions that allocate a result (`strdup`, `asprintf`, `getline` and the rest), and the Windows CRT's, as ELF, COFF and Mach-O spell them. This covers every runtime path, where a counting allocator in a test covers only the calls a test makes. CI runs it on GCC and Clang archives on Linux and the clang-cl archive on Windows.

## Speed

Timings are never a CI gate: wall time is not repeatable on shared runners. A change meant to affect performance is measured before and after on one machine, by instruction count first (which the machine's load does not change) and by time in a quiet window where the two disagree; the pull request gives both numbers.

Where the targets stand, measured on main by the programs named, on an AMD Ryzen 9 5900X (24 logical CPUs, Linux 6.8) at a load average of about 6 to 9: the differentials built with the `linux-differential` preset (Clang 20, Release), on ozz-animation's Quaternius file (53 bones, 46 clips, 67.7 s). Instructions are user instructions a call from the kernel's counter, the difference of two runs, which the load does not change; the nanoseconds beside them are the best run's and move with the load. A target not met links the issue that pursues it. Compressed size counts as met at or below 1.10 times ACL's bytes on the reference clips: the compressed clip spends that much on storing its constants as a sample holds them and its channels' bones, which random access reads instead of walking the bitsets ([#39](https://github.com/Rawframe-Project/maul-anim/issues/39)). The random access and forward playback rows are counted by cachegrind (`valgrind --tool=cachegrind`, the difference of two runs) on an AMD Ryzen 9 9950X; random access's times are the medians of 9 rounds, both sides in turn, pinned to one CPU at a load average of 4 to 6, and forward playback's the medians of 7 runs pinned to one CPU at 14 to 18, so the latter only indicate. The forward loops play one clip after another in 600 steps each, so their two runs differ by whole passes over the 46 clips (27,600 and 55,200 repetitions): a shorter pair counts only the first clips. The view checks' share of random access (598 instructions a pose: `maniClipValid`, `maniSkeletonValid`, `maniPoseMatches`) is callgrind's attribution. The blend, the model pass and the two IK rows are counted by cachegrind (`valgrind --tool=cachegrind`, the difference of two runs) and timed on an AMD Ryzen 9 9950X. The blend's times are the medians of 12 rounds, each round Maul Anim's side and ozz's in turn, each a separate process pinned to one CPU, at a load average of about 11. The two-bone row's times are the medians of 15 rounds, each round the batch, ozz and the single solve in turn, each a separate process pinned to one CPU (`taskset`), at a load average of 6 to 9. The aim row's batch and ozz times are the medians of 15 rounds, each round the batch and ozz in turn, pinned the same way, at a load average of about 4; the single aim's were taken the same way at a load average of about 6. The model pass's times are the medians of 15 runs, each timing ozz's job and Maul Anim's pass in turn, pinned to one CPU at a load average of about 7. The two-bone target is time: ozz's job saves its instructions with reciprocal square root estimates, whose bits differ between CPUs, and the solve here keeps exact square roots and divisions ([determinism.md](determinism.md)). The glTF and FBX rows' instructions come from cachegrind, the difference of two runs, and their times are medians on the 9950X, pinned to one CPU: FBX's of 9 rounds, each round both sides in turn in one process, at a load average of 7 to 13; glTF's of 5 rounds, each side a separate process, at a load average of about 15, so they only indicate.

| Target | Reference | Maul Anim | Reference's | Status | Program |
|---|---|---|---|---|---|
| Compressed size | ACL at its default settings, 0.1 mm | 291,072 bytes, largest error 0.0999 mm | 265,493 bytes, 0.3061 mm | met: 1.096 of ACL's bytes at a third of its largest error | `acl_differential` |
| Compression time | ACL | 0.06 s | 0.96 s | met: 0.06 of ACL's time, on a Ryzen 9 9950X | `acl_differential` |
| Random access sampling | ACL's decompression | 7,374 (371 ns) a pose; 6,776 without the view checks ACL does not make | 7,790 (368 ns) | met: 0.95 times ACL's instructions with the checks, 0.87 without them, in the same time ([#39](https://github.com/Rawframe-Project/maul-anim/issues/39)) | `acl_differential`, loops 2 and 0 |
| Forward playback | ACL's forward decompression | 2,743 (183 ns) a pose with the group cursor; 6,654 (429 ns) at full precision | 7,691 (541 ns) | met: 0.36 times ACL's instructions with the cursor, 0.87 at full precision | `acl_differential`, loops 3, 4 and 1 |
| Two-pose blend | ozz-animation's `BlendingJob` | 1,850 (83 ns, 77 to 107) | 2,054 (102 ns, 94 to 118) | met: 0.90 of ozz's instructions ([#40](https://github.com/Rawframe-Project/maul-anim/issues/40)) | `ozz_differential`, sides 1 and 0 |
| Model pass | ozz-animation's `LocalToModelJob` | 4,340 (154 ns, 147 to 199) | 5,238 (231 ns, 223 to 260) | met: 0.83 of ozz's instructions and 0.67 of its time ([#41](https://github.com/Rawframe-Project/maul-anim/issues/41)) | `ozz_differential`, sides 3 and 2 |
| Two-bone IK | ozz-animation's `IKTwoBoneJob`, its whole cost to a host | 1,298 (99 ns, 94 to 109) a chain in `maniPose_SolveTwoBones`, four a call; 2,237 (250 ns) a single solve | 975 (124 ns, 121 to 128) | met on time: 0.80 of ozz's time in the batch, at 1.3 times its instructions ([#42](https://github.com/Rawframe-Project/maul-anim/issues/42)) | `ik_differential`, loops 8, 0 and 2 |
| Aim IK | ozz-animation's `IKAimJob`, its whole cost to a host | 1,216 (76 ns, 75 to 77) an aim in `maniPose_SolveAims`, four a call; 1,954 (196 ns) a single solve | 570 (72 ns, 72 to 76) | not met: 1.06 of ozz's time in the batch, at 2.1 times its instructions ([#295](https://github.com/Rawframe-Project/maul-anim/issues/295)) | `ik_differential`, loops 9, 3 and 5 |
| CCD and FABRIK | Godot 4.7.2's `CCDIK3D` and `FABRIK3D` in its release template, their modifier's own cost taken off | CCD 12,801 (1,827 ns) a solve of 3 bones and 103,879 (13.2 µs) of 8, FABRIK 8,877 (1,131 ns) and 17,972 (2,036 ns), 16 iterations at most | CCD 31,914 (3.7 µs) and 394,894 (45.7 µs), FABRIK 21,084 (2.3 µs) and 27,448 (3.3 µs) | met: 0.40 and 0.26 of Godot's instructions for CCD, 0.42 and 0.65 for FABRIK ([below](#chain-solvers)) | `chain_godot`; `ik_differential`, loops 6 and 7, times other chains |
| Motion matching search | Holden's search | | | an exact k-d tree with his picks: 1.1 to 16.5 times fewer instructions than his bounds over runs from about 20,000 frames up, up to 27% more at 5,000 frames with 45 features ([motion-matching.md](motion-matching.md#the-search)) | `bench/bench_match.c` |
| Spring bones | Godot's spring bone simulator | | | not measured ([#34](https://github.com/Rawframe-Project/maul-anim/issues/34)) | none yet |
| Draco and meshopt decoding | Google's and meshoptimizer's scalar decoders | 22 to 147 instructions a decoded byte for Draco, 4 to 15 for meshopt's streams, 2 to 9 for its filters ([below](#mesh-codecs)) | 23 to 143; 4 to 15; 1 to 9 | results the same. Met for Draco's sequential coding and meshopt's triangles, attributes of version 1 and indices; attributes of version 0 are level (1.01). Not met for Draco's edgebreaker (1.03 to 1.12 times, [#337](https://github.com/Rawframe-Project/maul-anim/issues/337)), nor the filters (1.02 to 1.29), which pay for the same bits everywhere ([below](#mesh-codecs)) | `mesh_codec_differential` |
| Opening glTF | cgltf's `cgltf_parse`, `cgltf_load_buffers` and `cgltf_validate` | 3.75 million instructions (234 µs) for Khronos's BrainStem (3.2 MB); 1.66 million (14.7 µs a file) for the nine fixtures of `test/data/gltf` both open (45 KB) | 6.92 million (563 µs); 1.73 million (14.0 µs a file) | met: 0.54 of cgltf's instructions for the character, 0.42 of its time; 0.96 of its instructions for the small files, at 1.05 times its time | `gltf_differential`, sides 0 and 1 |
| Opening FBX | ufbx's `ufbx_load_memory`, the comparison's options | 252 million instructions (23 ms) for ozz-animation's Quaternius `ual.fbx` (20.6 MB); 1,605 million (118 µs a file) for the 677 files of ufbx's corpus both open (36.1 MB) | 1,223 million (95 ms); 2,113 million (189 µs a file) | met: 0.21 and 0.76 of ufbx's instructions. `maniOpenFbx` checks every record, token and length but decodes no array until asked; ufbx builds the whole scene, so this is the cost of opening, not of a whole import | `fbx_differential --open`, sides 0 and 1 |

ozz-animation's IK jobs work on model matrices and return corrections, where `maniPose_SolveTwoBone` and `maniPose_SolveAim` start from the pose's locals and write them back; so ozz's whole cost to a host that holds the same locals is the chain's model pass with ozz's affine maths, the job, and the corrections multiplied into the locals. Its jobs alone take 706 and 309 instructions a solve (`ik_differential`, loops 1 and 4). `maniPose_SolveTwoBones` takes 1,298 instructions a chain in calls of four (`ik_differential`, loop 8), 1.3 times ozz's whole cost, in less time: 99 against 124 ns, the medians of the rounds above, and faster in every round.

The differentials in `tools/` time both sides on the same data ([development.md](../operations/development.md#differentials)); the benchmark program in `bench/` times the library's own hot paths on fixed scenes, with their instruction counts ([development.md](../operations/development.md#benchmarks)).

### Mesh codecs

`mesh_codec_differential` encodes a surface of 131,072 triangles with the references' encoders (positions, normals, texture coordinates, joints and weights for Draco; 16 bytes a vertex and 4 an index for meshopt) and decodes it with both sides, whose results are the same. Its triangles come row by row, and once more in meshoptimizer's vertex cache order, as an exporter leaves them. Google's Draco and meshoptimizer's scalar code are built for the library's instruction set (`-mavx2 -mfma` here) and with its math flags, so both sides give the compiler the same to work with. Instructions are cachegrind's, the difference of two runs, on the 9950X; the rates are the medians of 5 rounds of 10 or 20 decodes a side, pinned to one CPU at a load average of 4 to 23, so they only indicate.

| Stream | Decoded bytes | Instructions a byte | Reference's | Ratio | MB/s | Reference's |
|---|---|---|---|---|---|---|
| Draco edgebreaker, speed 5 | 5,259,272 | 86.7 | 77.5 | 1.12 | 170 | 183 |
| Draco edgebreaker, speed 0 | 5,259,272 | 147.5 | 143.0 | 1.03 | 107 | 119 |
| Draco sequential, speed 5 | 5,271,608 | 22.2 | 23.3 | 0.95 | 625 | 619 |
| meshopt attributes, version 0 | 1,056,784 | 15.4 | 15.3 | 1.01 | 1,418 | 1,546 |
| meshopt attributes, version 1 | 1,056,784 | 10.4 | 10.6 | 0.98 | 1,817 | 2,230 |
| meshopt triangles, row by row | 1,572,864 | 6.3 | 6.3 | 0.99 | 5,152 | 4,702 |
| meshopt triangles, cache order | 1,572,864 | 3.8 | 4.2 | 0.90 | 6,794 | 5,394 |
| meshopt indices | 1,572,864 | 4.8 | 4.8 | 1.00 | 4,688 | 4,353 |
| octahedral filter | 264,196 | 4.0 | 3.5 | 1.14 | 2,453 | 2,985 |
| quaternion filter | 528,392 | 9.1 | 8.9 | 1.02 | 1,653 | 2,381 |
| exponential filter | 792,588 | 1.5 | 1.3 | 1.19 | 21,192 | 36,865 |
| color filter | 264,196 | 3.9 | 3.0 | 1.29 | 5,052 | 6,757 |

The filters stay above meshoptimizer's by 1.5 to 3.5 instructions an element for three things meshoptimizer's leave out: every value is clamped to its range, with NaN as 0, before it becomes an integer, so malformed input never converts out of range; the octahedral and quaternion filters divide in the specification's order, whose bits a host may have pinned, where one division by the product would round otherwise; and the exponential filter gives the two exponents below the normal ones their subnormal values.

### Chain solvers

`chain_godot` gives 256 random bent chains with goals in reach to `maniPose_SolveCcd` and `maniPose_SolveFabrik` and to Godot 4.7.2's `CCDIK3D` and `FABRIK3D`, from the same poses, with a tolerance of 1 mm, 16 iterations at most and no limits. FABRIK is one method on both sides and puts the joints in the same places: within 0.4 µm on chains of 3 bones, and within 0.17 mm on 8, where Godot's end rests that far from the goal because it rebuilds the joints from rotations each iteration. The CCDs differ: an iteration of Godot's sweeps once from each joint out to the end, the library's once from the end's parent to the root. Both reach 248 of the 256 goals with 3 bones; with 8 the library reaches 120 and Godot 67.

| Solver, bones | Maul Anim | Without AVX2 | Godot | Godot's modifier alone |
|---|---|---|---|---|
| CCD, 3 | 12,801 (1,827 ns) | 16,140 (1,948 ns) | 40,155 (4,461 ns) | 8,241 (777 ns) |
| FABRIK, 3 | 8,877 (1,131 ns) | 10,966 (1,214 ns) | 29,325 (3,068 ns) | 8,241 (777 ns) |
| CCD, 8 | 103,879 (13,177 ns) | 135,259 (15,764 ns) | 418,155 (47,780 ns) | 23,261 (2,062 ns) |
| FABRIK, 8 | 17,972 (2,036 ns) | 22,715 (2,521 ns) | 50,709 (5,344 ns) | 23,261 (2,062 ns) |

Maul Anim's figures are the whole call with the chain set back to its rest. Godot's are a skeleton's update with every chain in one modifier, divided by the chains; its last column is the same update with no iteration, which reads the pose, finds the targets and writes the joints back, and the table above takes it off.

Godot is the project's official release template, the build a game ships with: `-O3 -msse4.2`, without `DEBUG_ENABLED`'s checks. It cannot be rebuilt here for AVX2, so the third column builds the library without it to set beside Godot's; the library still takes 0.34 to 0.83 of its instructions. The editor binary (`-O2`, with those checks), which the nightly runs, puts every joint in the same place and takes more: 124,443 instructions for a CCD of 3 bones, 89,056 of them the modifier's own.

Instructions are cachegrind's, the difference of two runs, on the 9950X; times are the medians of 5 rounds (3 without AVX2), pinned to one CPU at a load average of 4 to 18, so they only indicate.

## Graph overhead

A graph's own work, what a frame costs beyond the samples, root motion and blends it orders, should stay within 2,500 instructions for a graph that samples two compressed clips and blends them. It is 1,946 with Clang 20 (17,237 for the frame, 15,291 for the same work made by hand) and 2,347 with GCC 14 (18,971 and 16,624), on x86-64 (`tools/bench.sh`, `graph.frame` against `graph.byhand`): about a tenth of a microsecond. The target is a count and not a share, since the share grows whenever sampling or blending gets faster, though the graph does no more. The graph checks each clip's and skeleton's view once for what one step does with it, and evaluates a whole pose straight into the caller's. The clip nodes' step is a unit of its own, `src/graph_clip_step.c`, and its calls from the update cost a frame 59 instructions, 0.21% ([#62](https://github.com/Rawframe-Project/maul-anim/pull/62)). A node kind's cost is its work (samples, blends, solves) plus a small update; state machines cost about their weighted states.
