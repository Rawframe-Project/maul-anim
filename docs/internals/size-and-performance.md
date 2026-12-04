# Size and performance

The library is held to measured targets against the best open alternatives: ACL for compressed size, compression time and sampling, ozz-animation for blending, the model pass and code size, and no allocation at run time. Each is reported by a tool or a scheduled job, never asserted. This page lists how each is measured and where it stands.

## Code size

`tools/size_report.py` reads a runtime-only archive (`MAUL_ANIM_OFFLINE=OFF`) with `size(1)` and groups its objects into the parts `tools/size-budget.txt` names: core, skinning, graph, IK, full-body IK, springs, ragdoll, retargeting, mirroring, matching, learned matching, morph targets and the elementary functions. The core takes its listed modules and every module they use that no other part lists; a module no part takes is reported as unplaced and fails, so a new module is placed when it lands.

Each part has a ceiling at `-O2` and `-O3` (GCC 14, x86-64), for the scalar and the AVX2 archive: its measure rounded up to the next thousand bytes, which is the tolerance a change has before the ceiling must move. The core's is tighter, its measure plus 250 bytes rounded up to the next 250, so that it cannot grow unnoticed. A ceiling is lowered when a part shrinks past a thousand bytes and raised only by a pull request that names what the bytes buy; the scalar and vector backends do not take different algorithms to fit one.

The core is the like-for-like measure against ozz-animation's runtime (its animation and base libraries, 69,698 bytes of text at `-O2` and 74,225 at `-O3`, from `tools/ozz_runtime_size.sh`): sampling, blending, the model pass, skeletons and root motion. Skinning is a part of its own, as ozz's skinning job lives in its geometry library. At `-O3` the compiler unrolls and inlines the eight-lane loops and the core grows past ozz, buying fewer instructions in blending and the model pass. Both are held: a host that needs the smallest runtime builds with `-O2`.

At `-O2` the core is 73,765 bytes, 4,067 (5.8%) past ozz's runtime: the checks ozz does not make, and 531 bytes of the blend's group loop (#40), which keeps the rare steps (a share of the rest, bones nothing weighs, a last group's padding) out of the loop for a blend under ozz's instructions. This is a decided trade: neither the checks nor the samplers' and the blend's speed is given up for size. Of the core's bytes, the checks take 3,964, by module (`-O2`, scalar, GCC 14):

| Module | Bytes | What they buy |
|---|---|---|
| `clip` | 1,232 | `maniClipValid` in every call that takes a clip: the cookie, the counts in range and every section within the file at its counts; the full-precision sampler's bounds on each track's bone and channels |
| `clip_compressed` | 841 | the compressed samplers' bounds, read where the bytes are: a segment's data offset and every bit it reads within the segment data, the bitset walks within their tracks, the float constants and animated floats within the view's counts |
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

Where the targets stand, measured on main by the programs named, on an AMD Ryzen 9 5900X (24 logical CPUs, Linux 6.8) at a load average of about 6 to 9: the differentials built with the `linux-differential` preset (Clang 20, Release), on ozz-animation's Quaternius file (53 bones, 46 clips, 67.7 s). Instructions are user instructions a call from the kernel's counter, the difference of two runs, which the load does not change; the nanoseconds beside them are the best run's and move with the load. A target not met links the issue that pursues it. The blend, the model pass and the two IK rows are counted by cachegrind (`valgrind --tool=cachegrind`, the difference of two runs) and timed on an AMD Ryzen 9 9950X. The blend's times are the medians of 12 rounds, each round Maul Anim's side and ozz's in turn, each a separate process pinned to one CPU, at a load average of about 11. The two-bone row's times are the medians of 15 rounds, each round the batch, ozz and the single solve in turn, each a separate process pinned to one CPU (`taskset`), at a load average of 6 to 9. The aim row's batch and ozz times are the medians of 15 rounds, each round the batch and ozz in turn, pinned the same way, at a load average of about 4; the single aim's were taken the same way at a load average of about 6. The model pass's times are the medians of 15 runs, each timing ozz's job and Maul Anim's pass in turn, pinned to one CPU at a load average of about 7. The two-bone target is time: ozz's job saves its instructions with reciprocal square root estimates, whose bits differ between CPUs, and the solve here keeps exact square roots and divisions ([determinism.md](determinism.md)). The FBX row's instructions come from cachegrind, the difference of two runs, and its times are the medians of 9 rounds, each round both sides in turn in one process pinned to one CPU, at a load average of 7 to 13.

| Target | Reference | Maul Anim | Reference's | Status | Program |
|---|---|---|---|---|---|
| Compressed size | ACL at its default settings, 0.1 mm | 284,288 bytes, largest error 0.0999 mm | 265,493 bytes, 0.3061 mm | met: 1.071 of ACL's bytes at a third of its largest error | `acl_differential` |
| Compression time | ACL | 0.18 s | 1.22 s | met: 0.15 of ACL's time | `acl_differential` |
| Random access sampling | ACL's decompression | 10,115 (680 ns) a pose | 7,790 (523 ns) | not met: 1.30 times ACL's instructions ([#39](https://github.com/Rawframe-Project/maul-anim/issues/39)) | `acl_differential`, loops 2 and 0 |
| Forward playback | ACL's forward decompression | 2,589 (193 ns) a pose with the group cursor; 5,809 (392 ns) at full precision | 7,586 (510 ns) | met: 0.34 times ACL's instructions | `acl_differential`, loops 3, 4 and 1 |
| Two-pose blend | ozz-animation's `BlendingJob` | 1,850 (83 ns, 77 to 107) | 2,054 (102 ns, 94 to 118) | met: 0.90 of ozz's instructions ([#40](https://github.com/Rawframe-Project/maul-anim/issues/40)) | `ozz_differential`, sides 1 and 0 |
| Model pass | ozz-animation's `LocalToModelJob` | 4,340 (154 ns, 147 to 199) | 5,238 (231 ns, 223 to 260) | met: 0.83 of ozz's instructions and 0.67 of its time ([#41](https://github.com/Rawframe-Project/maul-anim/issues/41)) | `ozz_differential`, sides 3 and 2 |
| Two-bone IK | ozz-animation's `IKTwoBoneJob`, its whole cost to a host | 1,298 (99 ns, 94 to 109) a chain in `maniPose_SolveTwoBones`, four a call; 2,237 (250 ns) a single solve | 975 (124 ns, 121 to 128) | met on time: 0.80 of ozz's time in the batch, at 1.3 times its instructions ([#42](https://github.com/Rawframe-Project/maul-anim/issues/42)) | `ik_differential`, loops 8, 0 and 2 |
| Aim IK | ozz-animation's `IKAimJob`, its whole cost to a host | 1,216 (76 ns, 75 to 77) an aim in `maniPose_SolveAims`, four a call; 1,954 (196 ns) a single solve | 570 (72 ns, 72 to 76) | not met: 1.06 of ozz's time in the batch, at 2.1 times its instructions ([#295](https://github.com/Rawframe-Project/maul-anim/issues/295)) | `ik_differential`, loops 9, 3 and 5 |
| CCD and FABRIK | Godot's chain solvers | 17,533 and 17,363 (2,584 and 2,894 ns) a solve of 3 bones, 16 iterations at most | none run | not measured ([#35](https://github.com/Rawframe-Project/maul-anim/issues/35)) | `ik_differential`, loops 6 and 7 |
| Motion matching search | Holden's search | | | an exact k-d tree with his picks: 1.1 to 16.5 times fewer instructions than his bounds over runs from about 20,000 frames up, up to 27% more at 5,000 frames with 45 features ([motion-matching.md](motion-matching.md#the-search)) | `bench/bench_match.c` |
| Spring bones | Godot's spring bone simulator | | | not measured ([#34](https://github.com/Rawframe-Project/maul-anim/issues/34)) | none yet |
| Draco and meshopt decoding | Google's and meshoptimizer's scalar decoders | | | not measured ([#36](https://github.com/Rawframe-Project/maul-anim/issues/36)) | none yet |
| Opening glTF | cgltf | | | not measured ([#37](https://github.com/Rawframe-Project/maul-anim/issues/37)) | none yet |
| Opening FBX | ufbx's `ufbx_load_memory`, the comparison's options | 252 million instructions (23 ms) for ozz-animation's Quaternius `ual.fbx` (20.6 MB); 1,605 million (118 µs a file) for the 677 files of ufbx's corpus both open (36.1 MB) | 1,223 million (95 ms); 2,113 million (189 µs a file) | met: 0.21 and 0.76 of ufbx's instructions. `maniOpenFbx` checks every record, token and length but decodes no array until asked; ufbx builds the whole scene, so this is the cost of opening, not of a whole import | `fbx_differential --open`, sides 0 and 1 |

ozz-animation's IK jobs work on model matrices and return corrections, where `maniPose_SolveTwoBone` and `maniPose_SolveAim` start from the pose's locals and write them back; so ozz's whole cost to a host that holds the same locals is the chain's model pass with ozz's affine maths, the job, and the corrections multiplied into the locals. Its jobs alone take 706 and 309 instructions a solve (`ik_differential`, loops 1 and 4). `maniPose_SolveTwoBones` takes 1,298 instructions a chain in calls of four (`ik_differential`, loop 8), 1.3 times ozz's whole cost, in less time: 99 against 124 ns, the medians of the rounds above, and faster in every round.

The differentials in `tools/` time both sides on the same data ([development.md](../operations/development.md#differentials)); the benchmark program in `bench/` times the library's own hot paths on fixed scenes, with their instruction counts ([development.md](../operations/development.md#benchmarks)).

## Graph overhead

A graph adds little to the work it orders: a frame of a graph that samples two compressed clips and blends them takes 27,556 instructions, 5.1% more than the same samples, root motion and blend made by hand at 26,213 (`tools/bench.sh`, `graph.frame` against `graph.byhand`, Clang 20); the target is within 10%. The clip nodes' step is a unit of its own, `src/graph_clip_step.c`, and its calls from the update cost a frame 59 instructions, 0.21% ([#62](https://github.com/Rawframe-Project/maul-anim/pull/62)). A node kind's cost is its work (samples, blends, solves) plus a small update; state machines cost about their weighted states.
