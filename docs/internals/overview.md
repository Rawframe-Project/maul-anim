# Overview

Maul Anim samples, blends and evaluates skeletal animation, solves inverse kinematics, and builds, compresses and imports the data it plays. It follows the family rules in [maul-conventions.md](maul-conventions.md); this page states what the library's domain adds to them and how the parts fit.

## Library profile

- **Determinism:** bit-exact. Identical input gives identical output on every platform, compiler, architecture and SIMD backend, for every output: local and model poses, palettes, skinned vertices, track values, events, root motion, instance state, IK results, retargeted and mirrored poses, compressed bytes, imported files, trained networks. Servers compute hit-test poses and root motion that clients must agree with, replays repeat motion from parameters alone, and tests pin results by hash. [determinism.md](determinism.md) explains how.
- **Threads:** none. Every function runs on the caller's thread. Opened files are immutable views, safe from any thread; a pose, a graph instance, a scratch block, a builder or a trainer is used by one thread at a time. The learned trainer hands work to the host's task hooks, and its results do not depend on how the host splits it.
- **Memory:** the runtime has no owner objects and allocates nothing. Its data are files whose bytes the caller holds, checked once when opened into fixed-size views; poses, instances, cursors and scratch are caller memory of the size and alignment the library reports. The offline side (builders, importers, the compressor, the trainer) has owner objects created with the family allocator. [memory-and-threads.md](memory-and-threads.md) explains the split.
- **Operating system:** no call. No file is opened and no clock is read; the host passes bytes and time.
- **Platform dependencies:** none beyond `<stddef.h>`, `<stdint.h>`, `<string.h>` and the exactly rounded `<math.h>` functions in `tools/libm-allowed.txt`.
- **Misuse and stale ids:** the library has no ids. Its owner objects count one misuse for each call a correct program never makes: a builder for a call back in from the host's code, a NULL argument, a bad option or an index past a count (`maniBuilder_GetMisuse`), a trainer for a call back in (`maniLearnedTrainer_GetMisuse`). Bad untrusted data (a file, JSON text, a saved state, a checkpoint) is refused with its status and location and counts none, so whoever controls the data cannot move the counter. A fixed bound (a `MANI_MAX_*` constant; the `MANI_*_MAX_*` names are ranges and internal caps that give no limit) is reported by where it is checked: a builder's or the trainer's source past one is `mani_errorLimit` with the reason and item, as for any refused source, and counts no misuse; a direct argument of a call on a live owner object past one is `mani_errorLimit` and counts one misuse where the object has a counter (no call does so today); a runtime call's argument past one is `mani_errorLimit`, with no counter to move; a file past one, checked while opening it, is malformed and gives `mani_errorFormat`.
- **Data formats:** every file kind is an asset format ([file-formats.md](file-formats.md)). The library has three state formats: a saved graph instance (`maniGraphInstance_Save`), a saved spring state (`maniSpringState_Save`) and a learned checkpoint (`maniLearnedTrainer_SaveCheckpoint`). None is read across 1.y: only a release of the ABI version that wrote one reads it, and any other refuses it with `mani_errorVersion`. Before 1.0.0 that is the whole version, so even a patch release refuses them; from 1.0.0 it is the major and minor version, so the patch releases of one minor version read each other's. A host keeps its assets, and its own record of what a character was doing, across an upgrade, not saved states. The saved instance and spring state start with the family's state prefix, as maul2d's and maul3d's states do: the magic (`MGST`, `MSST`), the writer's `MANI_ABI_VERSION`, the format's own version and the header's size, each a little-endian u32, checked in that order (another magic or a short prefix is `mani_errorFormat` at 0, another ABI or format version `mani_errorVersion` at 4 or 8, another header size `mani_errorFormat` at 12). The checkpoint is a container, whose header already holds the writer's version at 16; restoring compares it the same way.
- **Root defs:** the builder and the learned trainer are the library's two creations, and neither takes an object another creation made (the trainer reads opened files), so both are roots and both defs carry `MANI_ABI_VERSION`. Files are opened from bytes without a def and carry their own format versions.

## The parts

The runtime is one static or shared library. Its parts, as the size report groups them (`tools/size-budget.txt`):

| Part | What it does | Page |
|---|---|---|
| core | skeletons, poses, clips (full and compressed), cursors, sampling, blending, masks, the model pass, root motion | [clips-and-compression.md](clips-and-compression.md) |
| skinning | skins, palettes, influences, the skinning jobs | [skinning.md](skinning.md) |
| morph | morph targets | [skinning.md](skinning.md) |
| graph | graphs, instances, every node kind | [graphs.md](graphs.md) |
| ik, ikbatch, bodyik | two-bone, aim, CCD, FABRIK, joint limits; two-bone chains four at a time; full-body XPBD and SDLS | [ik.md](ik.md) |
| springs, ragdoll | spring bones and the seam to a physics engine | [physics-seam.md](physics-seam.md) |
| retarget, mirror | poses carried between skeletons and across a plane | [retargeting-and-mirroring.md](retargeting-and-mirroring.md) |
| match, learned | motion databases and their search, learned motion matching | [motion-matching.md](motion-matching.md) |
| elementary | the family's binary32 sine, cosine and arc functions | [determinism.md](determinism.md) |

The offline side, built when `MAUL_ANIM_OFFLINE` is on (the default), is part of the same library: the builder of every file kind, the JSON forms of graphs and maps, the clip compressor, the bakers of retargeted and mirrored clips, the database builder, the learned trainer, and the glTF and FBX importers ([gltf-import.md](gltf-import.md), [fbx-import.md](fbx-import.md)). A runtime-only build (`MAUL_ANIM_OFFLINE=OFF`) leaves all of it out.

## How data flows

```text
glTF / FBX bytes ──importer──┐
source structs ──────────────┼──builder──> file bytes (caller memory)
JSON text (graphs, maps) ────┘                  │
                                          maniOpen... (checked once)
                                                │
                                              views ──bind──> graph binding
                                                │                  │
                                    pose, cursor, scratch      instances
                                    (caller memory)            (caller memory)
```

Every asset kind shares one container ([file-formats.md](file-formats.md)). Files built against a skeleton record its identity, so a clip, skin, map or graph is refused with the wrong skeleton rather than played wrongly.

Within `src/`, each module is one `.c` file and its header; `tools/modules.txt` declares which module may include which and `tools/check_modules.py` enforces it. Builders sit beside the views they build (`clip_build.c` beside `clip.c`), and nothing in the runtime includes a builder.

## Hostile input and invariants

Every file, JSON text, glTF or FBX document, saved instance and argument is hostile: it is validated and refused with a status in every build. Opening a file checks every byte once, so later calls read without checks; a file that passes but was not made by the builder can give a wrong pose, never an unsafe access. A refusal names where: `maniFileResult.offset` for a file, `maniBuildResult` (`reason`, `item`, `other`) for a source, `maniImportResult` (reason, offset, item) for an import. One kind of bad data passes every check: a learned model's finite weights can carry a value past the float range at run time. The learned calls then return `mani_errorFormat` and write nothing; a graph's update and evaluation return it after completing, the node held at its last finite state and named by `maniGraphInstance_InspectNode`, every output finite. It is the one failure after which a call's outputs are valid.

Internal invariants are asserted with `MANI_ASSERT` ([`src/invariant.h`](../../src/invariant.h)): states that cannot occur unless the library is wrong, such as a parent composed after its child or a graph slot past the file's count. It traps in Debug, sanitizer and fuzz builds, where a broken invariant stops the run at the fault, and compiles out of Release builds, whose per-bone loops must not pay for it.

## Testing

Each suite in `test/` is one executable registered with CTest and labeled with its name. What the tests rely on:

- **References in binary64.** Sampling, blending, IK, retargeting, mirroring, springs and root motion are tested against straightforward binary64 implementations of the same rule, written in the test from the method's description.
- **Pinned hashes.** Sixteen golden values in sixteen suites hash scenes that together give every output promised above a check ([determinism.md](determinism.md) lists them); every platform and backend CI runs must give the same values.
- **Hostile files.** Every opener is tested with files changed at the byte each check reads, and fuzzed (`test/fuzz_*.c`).
- **Differentials.** Programs in `tools/` compare with ufbx, ACL, ozz-animation and Godot on their corpora; they run every night, not in the pull request check ([development.md](../operations/development.md#differentials)).
- **Guide snippets.** Every C block of `docs/user/` is built and run by `test/test_guide.c` or `test/test_guide_import.c`.

## Where the code comes from

These files of `src/` follow other projects' code. Each opens with both copyright lines, both license identifiers where the other license is not MIT, and what is theirs and what is ours.

| Source and license | Files |
|---|---|
| Draco, Apache License 2.0 (`LICENSES/Apache-2.0-draco.txt`) | `gltf_draco.c`, `gltf_draco_corner.c` and `.h`, `gltf_draco_edgebreaker.c`, `gltf_draco_predict.c`, `gltf_draco_read.c`, `gltf_draco_transform.c`, `gltf_draco_traverse.c` |
| libvpx, on whose rANS decoder Draco's is based, BSD (`LICENSES/BSD-3-Clause-libvpx.txt`) | `gltf_draco_read.c` |
| ufbx, MIT (`LICENSES/MIT-ufbx.txt`) | `fbx_anim.c`, `fbx_blend.c`, `fbx_curve.c`, `fbx_influences.c`, `fbx_keys.c`, `fbx_legacy.c`, `fbx_morph.c`, `fbx_object.c`, `fbx_skin.c`, `fbx_take.c`, `fbx_transform.c`, `fbx_world.c`; in `morph.c` a channel's weights between its keys, in `fbx_ascii.c` the spellings of an infinity, in `fbx_value.c` the UTF-8 test, and one rule each in `fbx_binary.c`, `fbx_model.c`, `fbx_sample.c` and `fbx_units.c` |
| Motion-Matching by Daniel Holden, MIT (`LICENSES/MIT-motion-matching.txt`) | `trajectory.c`, `learned_eval.c`, `train_decompress.c`, `train_decompress_loss.c`, `train_projector.c`, `train_stepper.c`; in `graph_learned_step.c` the test for a jump, in `match_build.c` the normalization, in `match_search.c` the cost and a box's bound, in `train_data.c` which values a frame gives the networks, in `train_kinematics.c` a rotation from two columns, in `learned_train_run.c` the stages' order and the rate's decay |
| Dead blending by Daniel Holden: his article, his MIT code in Spring-It-On (the same text as `LICENSES/MIT-motion-matching.txt`) and his node in Unreal Engine, whose source has no open license | `graph_dead_blend.c`, which is being replaced |
| PyTorch, BSD (`LICENSES/BSD-3-Clause-pytorch.txt`) | `train_adam.c` |
| ozz-animation, MIT (`LICENSES/MIT-ozz-animation.txt`) | `ik.c`, `ik_aim.c`, and `ik_batch.c` and `ik_aim_batch.c`, which run the same steps on four lanes |
| Samuel R. Buss's Inverse Kinematics software, zlib license (`LICENSES/Zlib-buss-ik.txt`) | `body_sdls.c` (the step) |
| Godot Engine, MIT (`LICENSES/MIT-godot.txt`) | `graph_space.c` (outside the triangles) |
| ACL, MIT (`LICENSES/MIT-acl.txt`) | `clip_search.c`, `clip_shell.c` |
| meshoptimizer, MIT (`LICENSES/MIT-meshoptimizer.txt`) | `gltf_meshopt.c` (the triangle codes and the spare bytes) |
| UniVRM and the VRMC_springBone specification, MIT (`LICENSES/MIT-univrm.txt`) | `spring_step.c`, `spring_shape.c` |
| fast_float, MIT (`LICENSES/MIT-fast_float.txt`), and Go's strconv, BSD (`LICENSES/BSD-3-Clause-go.txt`) | `decimal.c` |
| puff, zlib license (`LICENSES/Zlib-puff.txt`) | `inflate.c` (building a code and reading one bit by bit) |
| fdlibm, Sun's notice (`LICENSES/SunPro-fdlibm.txt`) | `elementary_float.c` (the logarithm, sine and cosine); in `scalar.c` constants |

In `test/`, `test_trajectory.c`, `test_train_decompress.c`, `test_train_stages.c`, `test_fbx_transform.c` and `test_spring_motion.c` hold references that follow the same sources and say so.

The rest is this library's own code, some of it written from published methods, which the files and these pages name. `train_random.c` is xoshiro256** and SplitMix64, which their authors gave to the public domain. The differentials fetch the projects they compare with when they are built; nothing of those programs is linked into the library or shipped with it.

Whoever passes the library on, as source or inside a program, passes on `LICENSE` and these texts with it. `cmake --install` puts them all in `share/licenses/maul-anim/`, and the package test checks that they are there.
