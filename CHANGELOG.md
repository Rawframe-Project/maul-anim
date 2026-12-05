# Changelog

All notable changes to this project are recorded here, grouped as
Added, Changed, Fixed, Removed and Security. The project uses
[Semantic Versioning](https://semver.org/). Before 1.0.0, any release
may change the API, the ABI and every data format.

## [0.11.0](https://github.com/Rawframe-Project/maul-anim/compare/v0.10.0...v0.11.0) (2026-12-05)


### ⚠ BREAKING CHANGES

* **clip:** the clip format version is 6. A clip file of version 5 or earlier, compressed or full precision, is refused with mani_errorVersion and is built or compressed again from its source; there is no reader for older versions. Compressed clips store their constants as a sample holds them and list their channels' bones, so their bytes change; sampled poses are unchanged.
* **skeleton:** the skeleton format version is 3. A skeleton file of version 2 is refused with mani_errorVersion and is built again from its source; there is no reader for version 2. maniSkeleton's sections array holds eight offsets, so sizeof(maniSkeleton) grows by 8 bytes.
* **learned:** `maniLearnedModel` changes its fields: a base, a size and each section's offset replace the section pointers, and `valueCount`, `weightCount` and a cookie are added. Every call checks the view, refusing a view no open wrote, or one whose counts do not fit its file, with `mani_errorInvalid`, 0 or the getter's documented none. An evaluation whose networks, in bytes changed after the open, need more values or weights than the file holds gives `mani_errorFormat`, and a graph whose bound model's view no longer checks holds its learned nodes.
* **match:** `maniMotionDatabase` changes its fields: a base, a size and each section's offset replace the section pointers, and a cookie is added. Every call checks the view, refusing a view no open wrote, or one whose counts do not fit its file, with `mani_errorInvalid`, 0 or the getter's documented none; the learned model builder and trainer refuse such a database. `maniMotionDatabase_GetChannel` and `maniMotionDatabase_GetEntry` cut or replace values that bytes changed after the open put out of range, and a graph whose bound database's view no longer checks holds its matching nodes.
* **spring:** `maniSpringSet` changes its fields: a base, a size and each section's offset replace the section pointers, and a cookie is added. Every call checks the view, refusing a view no open wrote, or one whose counts do not fit its file, with `mani_errorInvalid`, 0 or the getter's documented none. A spring's joints and links that bytes changed after the open put past the set's are cut at their end, a link's collider past the colliders is skipped, and a graph whose bound set's view no longer checks passes its spring nodes' input through.
* **ragdoll:** `maniRagdoll` changes its fields: a base, a size and each section's offset replace the section pointers, and a cookie is added. Every call checks the view, refusing a view no open wrote, or one whose counts do not fit its file, with `mani_errorInvalid` or the getter's documented none. `maniRagdoll_GetBody` gives `MANI_NO_BONE`, the root body, a sphere or an empty name for a bone, parent, shape or name that bytes changed after the open put out of range.

### Added

* **clip:** cubic Bezier keys for float tracks ([#305](https://github.com/Rawframe-Project/maul-anim/issues/305)) ([81b9931](https://github.com/Rawframe-Project/maul-anim/commit/81b99311169f35b82d1871ef851bedbee7ab527b))
* **graph:** a foot lock node holding planted feet in the world ([#315](https://github.com/Rawframe-Project/maul-anim/issues/315)) ([a50f057](https://github.com/Rawframe-Project/maul-anim/commit/a50f0571708781003fe40987a8da57957ff1dcd5))
* **graph:** a modify node running bone modifiers as a graph stage ([#314](https://github.com/Rawframe-Project/maul-anim/issues/314)) ([1aec886](https://github.com/Rawframe-Project/maul-anim/commit/1aec886025084f204771845b07dd682433564f8e))
* **graph:** evaluate float tracks as the graph blends its clips ([#303](https://github.com/Rawframe-Project/maul-anim/issues/303)) ([46a3425](https://github.com/Rawframe-Project/maul-anim/commit/46a3425a87c556ec3b46faf65b09919663826f17))
* **ik:** aim several bones of one pose, four at a time ([#312](https://github.com/Rawframe-Project/maul-anim/issues/312)) ([7ebfd87](https://github.com/Rawframe-Project/maul-anim/commit/7ebfd876eff3b67c606e3286cdb0c5db37844409))
* **ik:** bone modifiers: copy, twist spread and limit on a pose ([#311](https://github.com/Rawframe-Project/maul-anim/issues/311)) ([5741e14](https://github.com/Rawframe-Project/maul-anim/commit/5741e1459c3413dba7a6e51c35a7d99a9f0ce181))
* **ik:** place feet on uneven ground, in a pose and a graph node ([#310](https://github.com/Rawframe-Project/maul-anim/issues/310)) ([45f1d4d](https://github.com/Rawframe-Project/maul-anim/commit/45f1d4d80d8a9d620733cef96a0315f572f80605))
* **ik:** solve two-bone chains four at a time ([#292](https://github.com/Rawframe-Project/maul-anim/issues/292)) ([693ce84](https://github.com/Rawframe-Project/maul-anim/commit/693ce84b3b113e084a08ba72d798e27e0efc5a29))
* **retarget:** build a humanoid map from bone roles ([#306](https://github.com/Rawframe-Project/maul-anim/issues/306)) ([ecf2b3b](https://github.com/Rawframe-Project/maul-anim/commit/ecf2b3b7c5c48f5d6b5bd59416af20a6fd4c4c9f))
* **skeleton:** store the rests again in the pose's group layout ([#323](https://github.com/Rawframe-Project/maul-anim/issues/323)) ([9064d2b](https://github.com/Rawframe-Project/maul-anim/commit/9064d2b3679a453e8148f06d77544d4e8469747b))
* **tools:** time opening FBX files against ufbx ([#317](https://github.com/Rawframe-Project/maul-anim/issues/317)) ([fd84730](https://github.com/Rawframe-Project/maul-anim/commit/fd847305beb86929aa19927bab9fa5699613d0db))
* **tools:** time opening glTF files against cgltf ([#321](https://github.com/Rawframe-Project/maul-anim/issues/321)) ([e5736ba](https://github.com/Rawframe-Project/maul-anim/commit/e5736ba7405bf94f1e03566903e839bf05e496c0))


### Fixed

* **bench:** time with a monotonic clock, sync .github v0.0.67 ([#291](https://github.com/Rawframe-Project/maul-anim/issues/291)) ([175e8e5](https://github.com/Rawframe-Project/maul-anim/commit/175e8e5bd818c99172de400dc29db57ab6342074))
* **learned:** check the learned model view on every call ([#282](https://github.com/Rawframe-Project/maul-anim/issues/282)) ([a1e929f](https://github.com/Rawframe-Project/maul-anim/commit/a1e929f0424e671f62a063339a91bfdcaca40b7c))
* **match:** check the motion database view on every call ([#281](https://github.com/Rawframe-Project/maul-anim/issues/281)) ([f03cbe7](https://github.com/Rawframe-Project/maul-anim/commit/f03cbe7de31ee1f37fbeb73130e5e7017c49ba01))
* **ragdoll:** check the ragdoll profile view on every call ([#278](https://github.com/Rawframe-Project/maul-anim/issues/278)) ([3c57455](https://github.com/Rawframe-Project/maul-anim/commit/3c57455ca6a61c19e7f048ea9cabc9caa3f081fb))
* **spring:** check the spring set view on every call ([#280](https://github.com/Rawframe-Project/maul-anim/issues/280)) ([d1a9634](https://github.com/Rawframe-Project/maul-anim/commit/d1a9634b6bd552280bac5fd41a5852bad4ea5e7a))


### Changed

* **blend:** a two-pose blend under ozz-animation's instructions ([#302](https://github.com/Rawframe-Project/maul-anim/issues/302)) ([4cef786](https://github.com/Rawframe-Project/maul-anim/commit/4cef7869834315e25ddd7652bbfceea0fb7645b2))
* **clip:** share the track and event getters, hold the core size ([#283](https://github.com/Rawframe-Project/maul-anim/issues/283)) ([4419aaf](https://github.com/Rawframe-Project/maul-anim/commit/4419aaf48cf1c95335def0d4bbdbc7c3e126923a))
* **clip:** store constants as sampled and list each channel's bone ([#325](https://github.com/Rawframe-Project/maul-anim/issues/325)) ([e714026](https://github.com/Rawframe-Project/maul-anim/commit/e7140260ef0a9727f058b9d4a7d51c5ff0664916))
* **gltf:** find JSON members without scanning keys for escapes ([#322](https://github.com/Rawframe-Project/maul-anim/issues/322)) ([b313362](https://github.com/Rawframe-Project/maul-anim/commit/b3133621e7eb16dab0fed4677d40247b3fcc92af))
* **ik:** binary32 lengths and root-first model frames ([#290](https://github.com/Rawframe-Project/maul-anim/issues/290)) ([d9c62de](https://github.com/Rawframe-Project/maul-anim/commit/d9c62de14afa557a04d9dc54d2018a8f1bb33397))
* **ik:** compose the aim batch's parent frames on four lanes ([#316](https://github.com/Rawframe-Project/maul-anim/issues/316)) ([e045e37](https://github.com/Rawframe-Project/maul-anim/commit/e045e37bffba1f6a711eab83b070b667420d7375))
* **ik:** drop repeated work from the two-bone and aim solves ([#287](https://github.com/Rawframe-Project/maul-anim/issues/287)) ([988ccfc](https://github.com/Rawframe-Project/maul-anim/commit/988ccfc6b63920221d20070245ddc6e17cdb78d1))
* **ik:** four-lane quaternion maths in the two-bone and aim solves ([#289](https://github.com/Rawframe-Project/maul-anim/issues/289)) ([f7c275e](https://github.com/Rawframe-Project/maul-anim/commit/f7c275e57fb671db30e2baf721a3397e2313c20e))
* **ik:** the two-bone batch reads and writes the pose's storage ([#294](https://github.com/Rawframe-Project/maul-anim/issues/294)) ([98bfd60](https://github.com/Rawframe-Project/maul-anim/commit/98bfd608361d6c76f58763df6bfcbf100ad9fd73))
* **pose:** compose the model pass on four lanes ([#313](https://github.com/Rawframe-Project/maul-anim/issues/313)) ([87a54a0](https://github.com/Rawframe-Project/maul-anim/commit/87a54a055ede2e0cd6b5bd30a0dd74edd2369621))

## [0.10.0](https://github.com/Rawframe-Project/maul-anim/compare/v0.9.0...v0.10.0) (2026-11-28)

### Changed

- **Breaking: the views of skeletons, clips, skins, influences, morph
  targets, mirror maps and retargeting maps change their fields, and
  every call checks them.** `maniSkeleton`, `maniClip`, `maniSkin`,
  `maniInfluences`, `maniMorphTargets`, `maniMirrorMap` and
  `maniRetargetMap` hold the file's base and size, each section's offset
  from the base and a cookie, in place of section pointers. Their fields
  are the library's: read a view through its functions, and code that
  read a section pointer or a count field directly moves to the getters.
  A view stays immutable and copyable, and its base and size must stay
  the bytes the open was given. Every call refuses a view no open wrote,
  or one whose counts do not fit its file, with `mani_errorInvalid` or
  the getter's documented none, where it read the fields unchecked
  before. Bytes changed after the open give some result, read only
  within the file ([#248](https://github.com/Rawframe-Project/maul-anim/pull/248),
  [#249](https://github.com/Rawframe-Project/maul-anim/pull/249),
  [#251](https://github.com/Rawframe-Project/maul-anim/pull/251),
  [#252](https://github.com/Rawframe-Project/maul-anim/pull/252),
  [#272](https://github.com/Rawframe-Project/maul-anim/pull/272),
  [#273](https://github.com/Rawframe-Project/maul-anim/pull/273)). Also:
  - `maniPose_ComputeModel`, `maniPose_SetRest` and `maniInitPose` give
    `mani_errorFormat` for a parent in the skeleton's bytes that is not
    a lower index.
  - `maniClip_GetEventRange` writes an empty range for a view that does
    not check.
  - `maniMorphTargets_GetChannelTargets` gives 0 targets for a range
    that falls outside the targets.
- **Breaking: four file formats move to a new version; rebuild those
  files.** Each kind's header loses a field it held at its default
  nearly always, which becomes an optional section written only off
  its default. Files of the old version are refused with
  `mani_errorVersion`; build, compress or train them again from their
  source. The bytes and identity of every such file change.
  - Clips are format version 5: the loop policy (tag 17) and the
    additive basis (tag 18) leave the header, as does the form word. The
    bytes of a graph that names a clip change with it
    ([#221](https://github.com/Rawframe-Project/maul-anim/pull/221)).
  - Motion databases are format version 5: the leaf size is section 14,
    and the node count moves to +48
    ([#225](https://github.com/Rawframe-Project/maul-anim/pull/225)).
  - Retargeting maps are format version 4: the header holds only the
    skeletons' identities and bone counts, and the pelvis block is
    section 5
    ([#223](https://github.com/Rawframe-Project/maul-anim/pull/223)).
  - Learned models are format version 3: the weight format is section
    12, written only for 16-bit weights, and the step rate and axes move
    4 bytes earlier
    ([#227](https://github.com/Rawframe-Project/maul-anim/pull/227)).
- **Breaking: opening a file is stricter.** Every opener refuses, with
  `mani_errorFormat`, a section not placed where the writer puts it, a
  nonzero byte between sections, bytes past the last section, an empty
  section and a tag of 0. Every asset opener refuses a section tag past
  its kind's last with `mani_errorVersion`, where it gave
  `mani_errorFormat`, or ignored the section for retargeting maps,
  mirror maps, ragdoll profiles and spring sets. No file the library
  writes is refused
  ([#218](https://github.com/Rawframe-Project/maul-anim/pull/218)).
- **Breaking: the JSON readers refuse what they do not know with
  `mani_errorVersion`.** `maniBuildGraphJson`, `maniBuildRetargetMapJson`
  and `maniBuildMirrorMapJson` refuse a key they do not know, and an
  integer `version` other than 1, with `mani_errorVersion` (reason
  `maniBuildReasonForm`, `maniGraphFormMember` or
  `maniGraphFormVersion`, and the byte offset), where they gave
  `mani_errorInvalid`
  ([#229](https://github.com/Rawframe-Project/maul-anim/pull/229)).
- The JSON writers leave out every key at the value its reader gives an
  absent one, so `maniWriteGraphJson`, `maniWriteRetargetMapJson` and
  `maniWriteMirrorMapJson` write shorter texts. Every text the readers
  took before still builds the same file
  ([#231](https://github.com/Rawframe-Project/maul-anim/pull/231),
  [#233](https://github.com/Rawframe-Project/maul-anim/pull/233)).
- `maniSpringSet_GetStateSize` grows by the size of the two views a
  spring state now keeps a copy of
  ([#276](https://github.com/Rawframe-Project/maul-anim/pull/276)), and
  a graph's evaluation needs 64 bytes less scratch
  ([#262](https://github.com/Rawframe-Project/maul-anim/pull/262)).
- Sampling a clip reads its sections and counts once a call, winning
  back part of what the checked view costs
  ([#254](https://github.com/Rawframe-Project/maul-anim/pull/254)).
- The graph guide and the retargeting and mirroring guide list every
  optional JSON key and what it reads as.

### Fixed

- A graph's evaluation trusted the caller's scratch between calls. It
  kept a head there and, finding it again, skipped making its slot
  poses, so a host that used the scratch for other work in between could
  make the next evaluation read hundreds of gigabytes past it in
  Release, or trap in Debug. Each evaluation now makes its poses'
  headers again
  ([#262](https://github.com/Rawframe-Project/maul-anim/pull/262)).
- A graph's bytes changed after the open or the bind could make the
  binding, an instance, its update, its evaluation, saving, restoring
  and planning a subset read or write outside the caller's memory, trap
  in Debug, or loop for a very long time. Every index read from the
  bytes is now bounded where it is read, and the instance keeps the
  layout its bind recorded
  ([#263](https://github.com/Rawframe-Project/maul-anim/pull/263),
  [#269](https://github.com/Rawframe-Project/maul-anim/pull/269),
  [#274](https://github.com/Rawframe-Project/maul-anim/pull/274)).
- A spring state is checked by every call. Memory no init wrote is
  refused with `mani_errorInvalid` by step, apply, save and restore,
  where step read through a null pointer. The state keeps copies of the
  set's and skeleton's views as its init saw them, so a view changed
  after the init no longer makes a step write past the state; only the
  views' bytes must outlive it
  ([#276](https://github.com/Rawframe-Project/maul-anim/pull/276)).
- `MANI_NODISCARD` was empty under GCC 14 in C23, which reports
  `__STDC_VERSION__` as `202000L`, so a program built with GCC could
  drop any status from the library without a warning. Any C dialect
  after C17 whose compiler has the attribute now gets it
  ([#256](https://github.com/Rawframe-Project/maul-anim/pull/256)).
- IK solvers handle vectors far from unit length and scaled frames.
  These change results only for the inputs named:
  - `maniPose_SolveTwoBone` turns a chain whose bones' largest
    component is past 2^24 or below 2^-24 the same as at unit size,
    where it turned wrongly from about 2^32 and 2^-32 on. Every solver
    gives different turns under a mirrored parent whose determinant
    underflowed to zero in binary32, such as a uniform scale below about
    2^-50 ([#235](https://github.com/Rawframe-Project/maul-anim/pull/235)).
  - `maniPose_SolveAim` aims where its goal or offset is longer than
    about 2^64 or shorter than about 2^-75, which it aimed wrongly or not
    at all. `maniPose_SolveCcd` and `maniPose_SolveFabrik` turn chains
    whose bones are shorter than about 2^-75, which they left as they
    were. A FABRIK pole, a two-bone hinge, or an aim's up or pole shorter
    than about 2^-75 acts as given instead of as none
    ([#239](https://github.com/Rawframe-Project/maul-anim/pull/239)).
  - `maniPose_SolveAim` carries `offset`
    ([#240](https://github.com/Rawframe-Project/maul-anim/pull/240)),
    and `forward` and `up`
    ([#242](https://github.com/Rawframe-Project/maul-anim/pull/242)),
    by the aiming bone's whole model frame. Under a bone whose model
    frame holds a scale other than 1 or a mirror, the turns change: the
    bone's real forward now points at the goal, and the offset moves
    with the scale and mirror.
  - `maniPose_SolveBodySdls` and `maniPose_SolveBodyXpbd` solve a part
    whose offsets' largest component is past 2^24 or below 2^-24, which
    they solved wrongly from about 2^64 and 2^-70 on
    ([#243](https://github.com/Rawframe-Project/maul-anim/pull/243)).

Results change for the IK inputs above, for clips, motion databases,
retargeting maps and learned models (new format versions: rebuild
them), and for graphs that name clips. Every other pose, sample, skinned
vertex, motion, file byte and format version is the same. As with every
release before 1.0.0, a graph instance, spring state or trainer
checkpoint saved by 0.9.0 is refused with `mani_errorVersion`: keep
assets, not saved states, across the upgrade.

## [0.9.0](https://github.com/Rawframe-Project/maul-anim/compare/v0.8.0...v0.9.0) (2026-11-02)

### Changed

- **Breaking: `maniSkeleton_BlendPoses` refuses a threshold below
  `FLT_MIN`.** The threshold must be at least `FLT_MIN` (2^-126) and at
  most 1. A subnormal threshold, which 0.8.0 accepted and which could
  blend translations and scales to infinity or NaN, now returns
  `mani_errorInvalid` and leaves the output pose as it was. Graphs blend
  at `MANI_BLEND_THRESHOLD` (1e-5) and are not affected
  ([#216](https://github.com/Rawframe-Project/maul-anim/pull/216)).

### Fixed

- Sampling a clip between two rotation samples in opposite hemispheres
  could give the identity rotation. A clip file may hold such samples,
  for example (1, 0, 0, 2^-80) and (-1, 0, 2^-80, 0); halfway between
  them, the interpolated rotation is too short for its squared length to
  be a normal binary32. It is now scaled by a power of two before it is
  normalized, so it keeps its direction. The builder keeps consecutive
  samples in one hemisphere, so built clips do not reach this case
  ([#211](https://github.com/Rawframe-Project/maul-anim/pull/211)).
- The skinning jobs gave a zero normal or tangent for a direction that
  had not collapsed when the palette's scale was far from 1: a uniform
  scale of about 2^-40 or 2^40 for normals, and 2^-70 or 2^70 for
  tangents. They now keep its direction. Only a zero direction, or one
  that is not finite, still comes out zero
  ([#214](https://github.com/Rawframe-Project/maul-anim/pull/214)).

Results change only for the inputs above, which gave the identity or a
zero direction before. Every other pose, sample, skinned vertex, file
byte and format version is the same, and no pinned hash moves. As with
every release before 1.0.0, a graph instance, spring state or trainer
checkpoint saved by 0.8.0 is refused with `mani_errorVersion`: keep
assets, not saved states, across the upgrade.

## [0.8.0](https://github.com/Rawframe-Project/maul-anim/compare/v0.7.0...v0.8.0) (2026-10-31)

### Changed

- **Breaking: kinds, modes and choices are `int32_t`, and flag sets have
  `uint32_t` typedefs.** All 33 kind, mode and choice typedefs, such as
  `maniLoopPolicy`, are `int32_t`; a negative value is refused like one
  past the last value. New flag-set typedefs are `maniGraphSyncFlags`,
  `maniGraphClipFlags`, `maniRootAxes` and `maniMatchEntryFlags`, and the
  fields that hold them take them, as does `maniClipSource.loop`, now a
  `maniLoopPolicy`. Rename `MANI_MATCH_LOOP`, `MANI_MATCH_NO_JUMP` and
  `MANI_MATCH_MIRRORED` to `maniMatchEntryLoop`, `maniMatchEntryNoJump`
  and `maniMatchEntryMirrored`. `maniMorphTargets_GetAttribute` returns
  -1 past the count, where it returned `UINT32_MAX`. Code that keeps a
  kind in a `uint32_t` variable or compares it with an unsigned value
  updates its types
  ([#199](https://github.com/Rawframe-Project/maul-anim/pull/199)).
- **Breaking: two names follow the family's naming rules.**
  `maniLearnedTrainerReport.iteration` is `iterationCount`, and
  `maniRootMoveIdentity` is `maniMakeRootMoveIdentity`
  ([#198](https://github.com/Rawframe-Project/maul-anim/pull/198)).
- **Breaking: the CPU checks return `bool`, and `maniHash64` takes an
  `int64_t` count.** `maniIsCpuBackendSupported` and `maniCheckCpu`
  return `bool` instead of an `int32_t` 1 or 0, so a caller comparing
  the result with 1 tests it as a `bool`. `maniHash64` hashes any byte
  count up to `INT64_MAX`; pass the count without narrowing it. Hash
  values are unchanged
  ([#176](https://github.com/Rawframe-Project/maul-anim/pull/176)).
- **Breaking: a refused call or a "no" clears its outputs.** A call on a
  builder, a glTF or FBX document or a trainer clears its sizes, counts,
  reports, structs and handles before any check, so a failed call never
  leaves an earlier call's value to be read as its answer.
  `maniBuilder_CopyBuilt`, `maniBuilder_CopySkeletonOrder`,
  `maniGltf_GetMorphWeights`, `maniFbx_GetMorphWeights` and
  `maniLearnedTrainer_SaveCheckpoint` also zero the caller's array up to
  its capacity; a short skeleton order is no longer filled as far as it
  goes. A too-small buffer still reports the size or count it needed.
  `maniBuildGltfClip` and `maniBuildFbxClip` write `boundOut` only when
  the clip builds. `maniClip_GetRootMotionSource` and
  `maniInfluences_GetCenter` clear their output when they return false,
  and the name getters of learned models and motion databases clear
  `lengthOut` when they return NULL. The headers say what each output
  holds after a failure
  ([#165](https://github.com/Rawframe-Project/maul-anim/pull/165),
  [#174](https://github.com/Rawframe-Project/maul-anim/pull/174)).
- **Breaking: a call refused as busy leaves its outputs.** A builder or
  trainer call that its own allocator or task hook made is refused with
  `mani_errorBusy` and writes none of its outputs, since they may be the
  ones the call in progress is filling. `maniOpenGltf` and
  `maniOpenFbx` still set their handle to NULL
  ([#173](https://github.com/Rawframe-Project/maul-anim/pull/173)).
- **Breaking: more calls back in from host code are refused as busy.**
  `maniGltf_SupplyBuffer`, `maniGltf_ReadSprings` and
  `maniGltf_ReadRagdoll` return `mani_errorBusy` when called from the
  builder's allocator. `maniLearnedTrainer_SaveCheckpoint` and
  `maniBuildLearnedModelFromTrainer` return it when called from the
  trainer's allocator or task hooks. While a model is built from a
  trainer, `maniLearnedTrainer_Train`,
  `maniLearnedTrainer_RestoreCheckpoint` and
  `maniDestroyLearnedTrainer` on that trainer return it too. Each
  refusal counts one misuse
  ([#187](https://github.com/Rawframe-Project/maul-anim/pull/187),
  [#197](https://github.com/Rawframe-Project/maul-anim/pull/197)).
- The headers say which outputs may be their input:
  `maniBlendRootMotion`'s `moveOut` may be one of `moves`,
  `maniLearnedModel_Project`'s `stateOut` may be `query`, and
  `maniMorphTargets_ComputeTargetWeights`' `targetWeightsOut` may be
  `channelWeights`
  ([#195](https://github.com/Rawframe-Project/maul-anim/pull/195)).

### Fixed

- `maniMorphTargets_ComputeTargetWeights` gave wrong weights when its
  output was its own channel weights. It now computes them in place with
  the same bits as apart
  ([#193](https://github.com/Rawframe-Project/maul-anim/pull/193)).
- `maniRetargetMap_RetargetPose` gave a wrong pose when the target pose
  was the source pose, or shared memory with it. It now refuses any
  overlap of the two poses with `mani_errorInvalid` and writes nothing
  ([#194](https://github.com/Rawframe-Project/maul-anim/pull/194)).
- Destroying a builder or a trainer, or closing a glTF or FBX document,
  let the host's free hook call back into the object: a hook could
  build on a builder being destroyed, free it twice, or read a closing
  document's freed names. Every call from those frees is now refused
  with `mani_errorBusy`, and a closing document reads as empty
  ([#187](https://github.com/Rawframe-Project/maul-anim/pull/187)).
- Host code running while a model was built from a trainer could
  destroy or retrain the trainer under the build, which then read freed
  memory. The trainer is now marked busy for the whole build
  ([#197](https://github.com/Rawframe-Project/maul-anim/pull/197)).

Poses, samples, file bytes and format versions do not change. As with
every release before 1.0.0, a graph instance, spring state or trainer
checkpoint saved by 0.7.0 is refused with `mani_errorVersion`: keep
assets, not saved states, across the upgrade.

## [0.7.0](https://github.com/Rawframe-Project/maul-anim/compare/v0.6.0...v0.7.0) (2026-10-29)

### Changed

- **Breaking: every call is named by the Maul family's naming rule.** A
  call on one object is named `maniObject_Verb`: a getter
  `maniObject_GetThing`, a predicate `maniObject_IsThing`. The object is
  the library object the call takes first, such as a clip, a pose, a
  skeleton, a graph instance, a builder or a glTF document, even where
  the call only reads it: `maniSampleClip` is `maniClip_Sample`,
  `maniClipDuration` is `maniClip_GetDuration`, `maniPoseIsDifference`
  is `maniPose_IsDifference` and `maniBlendPoses` is
  `maniSkeleton_BlendPoses`. Creation, destruction and calls with no
  object keep a verb first: every `maniOpen...`, `maniInit...`,
  `maniCreate...` and `maniBuild...` keeps its name, and the importers'
  builds take that shape (`maniGltfBuildClip` is `maniBuildGltfClip`).
  The misuse counts are `maniBuilder_GetMisuse` and
  `maniLearnedTrainer_GetMisuse`, `maniResultName` is
  `maniGetResultName`, the CPU check is `maniIsCpuBackendSupported`, and
  the task hook types end in `Function`. Math on plain values keeps its
  name (`maniRootMoveIdentity`, `maniComposeRootMotion`,
  `maniDecomposeAffine`, `maniHash64`). Rename every call in the table
  below; the parameters stay the same, except for `maniPose_AddLayers`
  ([#156](https://github.com/Rawframe-Project/maul-anim/pull/156)).
- **Breaking: `maniPose_AddLayers` takes the pose first.** A pose a call
  changes in place is its object, so `maniAddPoses(skeleton, pose,
  layers, count)` is `maniPose_AddLayers(pose, skeleton, layers,
  count)`. Swap the first two arguments; a compiler refuses or warns
  about the old order, since the two pointers have different types. The
  IK solvers already took the pose first and keep their order as
  `maniPose_SolveTwoBone` and the others
  ([#156](https://github.com/Rawframe-Project/maul-anim/pull/156)).
- The user guides and the API reference use the new names
  ([#156](https://github.com/Rawframe-Project/maul-anim/pull/156)).

Poses, samples and file bytes do not change; only the names do. As
with every release before 1.0.0, a graph instance, spring state or
trainer checkpoint saved by 0.6.0 is refused with `mani_errorVersion`:
keep assets, not saved states, across the upgrade.

| Before | After |
|---|---|
| `maniResultName` | `maniGetResultName` |
| `maniTaskFn` | `maniTaskFunction` |
| `maniEnqueueTaskFn` | `maniEnqueueTaskFunction` |
| `maniFinishTaskFn` | `maniFinishTaskFunction` |
| `maniPoseDifference` | `maniSkeleton_ComputePoseDifference` |
| `maniBlendPoses` | `maniSkeleton_BlendPoses` |
| `maniBuildMask` | `maniSkeleton_BuildMask` |
| `maniAddPoses` | `maniPose_AddLayers` |
| `maniBodyIkScratchSize` | `maniSkeleton_GetBodyIkScratchSize` |
| `maniSolveBodyXpbd` | `maniPose_SolveBodyXpbd` |
| `maniSolveBodySdls` | `maniPose_SolveBodySdls` |
| `maniBuilderMisuses` | `maniBuilder_GetMisuse` |
| `maniMeasureClip` | `maniBuilder_MeasureClip` |
| `maniCopyBuilt` | `maniBuilder_CopyBuilt` |
| `maniCopySkeletonOrder` | `maniBuilder_CopySkeletonOrder` |
| `maniClipCompressed` | `maniClip_IsCompressed` |
| `maniClipDuration` | `maniClip_GetDuration` |
| `maniClipSampleRate` | `maniClip_GetSampleRate` |
| `maniClipSampleCount` | `maniClip_GetSampleCount` |
| `maniClipLoopPolicy` | `maniClip_GetLoopPolicy` |
| `maniClipAdditiveBasis` | `maniClip_GetAdditiveBasis` |
| `maniClipIdentity` | `maniClip_GetIdentity` |
| `maniClipSkeletonIdentity` | `maniClip_GetSkeletonIdentity` |
| `maniSampleClip` | `maniClip_Sample` |
| `maniClipFloatTrackCount` | `maniClip_GetFloatTrackCount` |
| `maniClipFloatTrackName` | `maniClip_GetFloatTrackName` |
| `maniSampleClipBones` | `maniClip_SampleBones` |
| `maniClipCursorSize` | `maniClip_GetCursorSize` |
| `maniClipCursorCompactSize` | `maniClip_GetCursorCompactSize` |
| `maniSampleClipCursor` | `maniClipCursor_Sample` |
| `maniSampleClipFloatsCursor` | `maniClipCursor_SampleFloats` |
| `maniClipFindFloatTrack` | `maniClip_FindFloatTrack` |
| `maniSampleClipFloats` | `maniClip_SampleFloats` |
| `maniClipDiscreteTrackCount` | `maniClip_GetDiscreteTrackCount` |
| `maniClipDiscreteTrackName` | `maniClip_GetDiscreteTrackName` |
| `maniClipFindDiscreteTrack` | `maniClip_FindDiscreteTrack` |
| `maniClipDiscreteValue` | `maniClip_GetDiscreteValue` |
| `maniClipEventCount` | `maniClip_GetEventCount` |
| `maniClipEventAt` | `maniClip_GetEvent` |
| `maniClipEventRange` | `maniClip_GetEventRange` |
| `maniClipMarkerCount` | `maniClip_GetMarkerCount` |
| `maniClipMarkerAt` | `maniClip_GetMarker` |
| `maniGraphIdentity` | `maniGraph_GetIdentity` |
| `maniGraphSkeletonIdentity` | `maniGraph_GetSkeletonIdentity` |
| `maniGraphNodeCount` | `maniGraph_GetNodeCount` |
| `maniGraphParameterCount` | `maniGraph_GetParameterCount` |
| `maniGraphFindParameter` | `maniGraph_FindParameter` |
| `maniGraphParameterTypeOf` | `maniGraph_GetParameterType` |
| `maniGraphParameterName` | `maniGraph_GetParameterName` |
| `maniGraphClipCount` | `maniGraph_GetClipCount` |
| `maniGraphClipIdentity` | `maniGraph_GetClipIdentity` |
| `maniGraphClipName` | `maniGraph_GetClipName` |
| `maniGraphDatabaseCount` | `maniGraph_GetDatabaseCount` |
| `maniGraphDatabaseIdentity` | `maniGraph_GetDatabaseIdentity` |
| `maniGraphDatabaseName` | `maniGraph_GetDatabaseName` |
| `maniGraphModelCount` | `maniGraph_GetModelCount` |
| `maniGraphModelIdentity` | `maniGraph_GetModelIdentity` |
| `maniGraphModelName` | `maniGraph_GetModelName` |
| `maniGraphSpringSetCount` | `maniGraph_GetSpringSetCount` |
| `maniGraphSpringSetIdentity` | `maniGraph_GetSpringSetIdentity` |
| `maniGraphSpringSetName` | `maniGraph_GetSpringSetName` |
| `maniGraphRetargetMapCount` | `maniGraph_GetRetargetMapCount` |
| `maniGraphRetargetMapIdentity` | `maniGraph_GetRetargetMapIdentity` |
| `maniGraphMirrorMapIdentity` | `maniGraph_GetMirrorMapIdentity` |
| `maniGraphRetargetMapSourceIdentity` | `maniGraph_GetRetargetMapSourceIdentity` |
| `maniGraphClipRetargetMap` | `maniGraph_GetClipRetargetMap` |
| `maniGraphNodeKindOf` | `maniGraph_GetNodeKind` |
| `maniGraphNodeInputCount` | `maniGraph_GetNodeInputCount` |
| `maniGraphNodeInput` | `maniGraph_GetNodeInput` |
| `maniGraphOutputNode` | `maniGraph_GetOutputNode` |
| `maniGraphNodeSourcePlace` | `maniGraph_GetNodeSourcePlace` |
| `maniGraphBindingSize` | `maniGraph_GetBindingSize` |
| `maniGraphInstanceSize` | `maniGraphBinding_GetInstanceSize` |
| `maniSetGraphParameter` | `maniGraphInstance_SetParameter` |
| `maniSetGraphPose` | `maniGraphInstance_SetPose` |
| `maniGetGraphPose` | `maniGraphInstance_GetPose` |
| `maniGetGraphParameter` | `maniGraphInstance_GetParameter` |
| `maniInspectGraphNode` | `maniGraphInstance_InspectNode` |
| `maniSaveGraphInstance` | `maniGraphInstance_Save` |
| `maniRestoreGraphInstance` | `maniGraphInstance_Restore` |
| `maniUpdateGraph` | `maniGraphInstance_Update` |
| `maniGraphScratchSize` | `maniGraphBinding_GetScratchSize` |
| `maniEvaluateGraph` | `maniGraphInstance_Evaluate` |
| `maniGraphSubsetSize` | `maniGraphBinding_GetSubsetSize` |
| `maniGraphSubsetBones` | `maniGraphSubset_GetBones` |
| `maniEvaluateGraphSubset` | `maniGraphInstance_EvaluateSubset` |
| `maniSolveTwoBone` | `maniPose_SolveTwoBone` |
| `maniSolveAim` | `maniPose_SolveAim` |
| `maniSolveCcd` | `maniPose_SolveCcd` |
| `maniSolveFabrik` | `maniPose_SolveFabrik` |
| `maniGltfBufferCount` | `maniGltf_GetBufferCount` |
| `maniGltfBufferUri` | `maniGltf_GetBufferUri` |
| `maniGltfSupplyBuffer` | `maniGltf_SupplyBuffer` |
| `maniGltfSkeletonCount` | `maniGltf_GetSkeletonCount` |
| `maniGltfSkinCount` | `maniGltf_GetSkinCount` |
| `maniGltfSkinSkeleton` | `maniGltf_GetSkinSkeleton` |
| `maniGltfNodeCount` | `maniGltf_GetNodeCount` |
| `maniGltfBuildSkeleton` | `maniBuildGltfSkeleton` |
| `maniGltfBuildNodeSkeleton` | `maniBuildGltfNodeSkeleton` |
| `maniGltfSkeletonPlacement` | `maniGltf_GetSkeletonPlacement` |
| `maniGltfBuildSkin` | `maniBuildGltfSkin` |
| `maniGltfNodeBoneName` | `maniGltf_GetNodeBoneName` |
| `maniGltfRenamedCount` | `maniGltf_GetRenamedCount` |
| `maniGltfRenamedNode` | `maniGltf_GetRenamedNode` |
| `maniGltfAnimationCount` | `maniGltf_GetAnimationCount` |
| `maniGltfAnimationName` | `maniGltf_GetAnimationName` |
| `maniGltfBuildClip` | `maniBuildGltfClip` |
| `maniGltfReadSprings` | `maniGltf_ReadSprings` |
| `maniGltfReadRagdoll` | `maniGltf_ReadRagdoll` |
| `maniGltfMeshCount` | `maniGltf_GetMeshCount` |
| `maniGltfPrimitiveCount` | `maniGltf_GetPrimitiveCount` |
| `maniGltfPrimitiveTargetCount` | `maniGltf_GetPrimitiveTargetCount` |
| `maniGltfNodeMesh` | `maniGltf_GetNodeMesh` |
| `maniGltfNodeSkin` | `maniGltf_GetNodeSkin` |
| `maniGltfMorphWeights` | `maniGltf_GetMorphWeights` |
| `maniGltfBuildInfluences` | `maniBuildGltfInfluences` |
| `maniGltfBuildMorphTargets` | `maniBuildGltfMorphTargets` |
| `maniFbxVersion` | `maniFbx_GetVersion` |
| `maniFbxModelCount` | `maniFbx_GetModelCount` |
| `maniFbxModelBoneName` | `maniFbx_GetModelBoneName` |
| `maniFbxRenamedCount` | `maniFbx_GetRenamedCount` |
| `maniFbxRenamedModel` | `maniFbx_GetRenamedModel` |
| `maniFbxSkeletonCount` | `maniFbx_GetSkeletonCount` |
| `maniFbxSkinCount` | `maniFbx_GetSkinCount` |
| `maniFbxSkinSkeleton` | `maniFbx_GetSkinSkeleton` |
| `maniFbxSkinModel` | `maniFbx_GetSkinModel` |
| `maniFbxReadSettings` | `maniFbx_ReadSettings` |
| `maniFbxBuildSkeleton` | `maniBuildFbxSkeleton` |
| `maniFbxBuildModelSkeleton` | `maniBuildFbxModelSkeleton` |
| `maniFbxSkeletonPlacement` | `maniFbx_GetSkeletonPlacement` |
| `maniFbxBuildSkin` | `maniBuildFbxSkin` |
| `maniFbxSkinMethod` | `maniFbx_GetSkinMethod` |
| `maniFbxBuildInfluences` | `maniBuildFbxInfluences` |
| `maniFbxMorphCount` | `maniFbx_GetMorphCount` |
| `maniFbxMorphModel` | `maniFbx_GetMorphModel` |
| `maniFbxMorphTargetCount` | `maniFbx_GetMorphTargetCount` |
| `maniFbxBuildMorphTargets` | `maniBuildFbxMorphTargets` |
| `maniFbxMorphWeights` | `maniFbx_GetMorphWeights` |
| `maniFbxClipCount` | `maniFbx_GetClipCount` |
| `maniFbxClipName` | `maniFbx_GetClipName` |
| `maniFbxBuildClip` | `maniBuildFbxClip` |
| `maniFbxModelPlacement` | `maniFbx_GetModelPlacement` |
| `maniLearnedModelIdentity` | `maniLearnedModel_GetIdentity` |
| `maniLearnedModelSkeletonIdentity` | `maniLearnedModel_GetSkeletonIdentity` |
| `maniLearnedModelDatabaseIdentity` | `maniLearnedModel_GetDatabaseIdentity` |
| `maniLearnedModelChannel` | `maniLearnedModel_GetChannel` |
| `maniLearnedModelNormalization` | `maniLearnedModel_GetNormalization` |
| `maniLearnedModelProjector` | `maniLearnedModel_GetProjector` |
| `maniLearnedModelFloatTrackCount` | `maniLearnedModel_GetFloatTrackCount` |
| `maniLearnedModelEventCount` | `maniLearnedModel_GetEventCount` |
| `maniLearnedModelFloatTrackName` | `maniLearnedModel_GetFloatTrackName` |
| `maniLearnedModelEventName` | `maniLearnedModel_GetEventName` |
| `maniLearnedScratchSize` | `maniLearnedModel_GetScratchSize` |
| `maniLearnedProject` | `maniLearnedModel_Project` |
| `maniLearnedStep` | `maniLearnedModel_Step` |
| `maniLearnedDecompress` | `maniLearnedModel_Decompress` |
| `maniLearnedTrainerMisuses` | `maniLearnedTrainer_GetMisuse` |
| `maniTrainLearned` | `maniLearnedTrainer_Train` |
| `maniSaveLearnedCheckpoint` | `maniLearnedTrainer_SaveCheckpoint` |
| `maniRestoreLearnedCheckpoint` | `maniLearnedTrainer_RestoreCheckpoint` |
| `maniMotionDatabaseIdentity` | `maniMotionDatabase_GetIdentity` |
| `maniMotionDatabaseMirrorMapIdentity` | `maniMotionDatabase_GetMirrorMapIdentity` |
| `maniMotionDatabaseSkeletonIdentity` | `maniMotionDatabase_GetSkeletonIdentity` |
| `maniMotionDatabaseClipIdentity` | `maniMotionDatabase_GetClipIdentity` |
| `maniMotionDatabaseChannel` | `maniMotionDatabase_GetChannel` |
| `maniMotionDatabaseChannelName` | `maniMotionDatabase_GetChannelName` |
| `maniMotionDatabaseEntry` | `maniMotionDatabase_GetEntry` |
| `maniMotionDatabaseFrame` | `maniMotionDatabase_GetFrame` |
| `maniMotionDatabaseFeatures` | `maniMotionDatabase_GetFeatures` |
| `maniMotionDatabaseNormalization` | `maniMotionDatabase_GetNormalization` |
| `maniSearchMotionDatabase` | `maniMotionDatabase_Search` |
| `maniMirrorMapIdentity` | `maniMirrorMap_GetIdentity` |
| `maniMirrorMapSkeletonIdentity` | `maniMirrorMap_GetSkeletonIdentity` |
| `maniMirrorMapAxis` | `maniMirrorMap_GetAxis` |
| `maniMirrorPartner` | `maniMirrorMap_GetPartner` |
| `maniMirrorBoneFlags` | `maniMirrorMap_GetBoneFlags` |
| `maniMirrorMapUnmatchedBone` | `maniMirrorMap_GetUnmatchedBone` |
| `maniMirrorName` | `maniMirrorMap_MirrorName` |
| `maniMirrorNameHash` | `maniMirrorMap_MirrorNameHash` |
| `maniMirrorPose` | `maniMirrorMap_MirrorPose` |
| `maniMirrorRootMotion` | `maniMirrorMap_MirrorRootMotion` |
| `maniMorphVertexCount` | `maniMorphTargets_GetVertexCount` |
| `maniMorphChannelCount` | `maniMorphTargets_GetChannelCount` |
| `maniMorphTargetCount` | `maniMorphTargets_GetTargetCount` |
| `maniMorphAttributeCount` | `maniMorphTargets_GetAttributeCount` |
| `maniMorphAttribute` | `maniMorphTargets_GetAttribute` |
| `maniMorphChannelName` | `maniMorphTargets_GetChannelName` |
| `maniMorphFindChannel` | `maniMorphTargets_FindChannel` |
| `maniMorphTargetName` | `maniMorphTargets_GetTargetName` |
| `maniMorphFindTarget` | `maniMorphTargets_FindTarget` |
| `maniMorphChannelTargets` | `maniMorphTargets_GetChannelTargets` |
| `maniMorphTargetFullWeight` | `maniMorphTargets_GetTargetFullWeight` |
| `maniMorphTargetWeights` | `maniMorphTargets_ComputeTargetWeights` |
| `maniPoseSize` | `maniSkeleton_GetPoseSize` |
| `maniPoseBoneCount` | `maniPose_GetBoneCount` |
| `maniPoseLocal` | `maniPose_GetLocal` |
| `maniPoseSetLocal` | `maniPose_SetLocal` |
| `maniPoseReadLocals` | `maniPose_ReadLocals` |
| `maniPoseWriteLocals` | `maniPose_WriteLocals` |
| `maniPoseSetRest` | `maniPose_SetRest` |
| `maniComputeModel` | `maniPose_ComputeModel` |
| `maniPoseModelCurrent` | `maniPose_IsModelCurrent` |
| `maniPoseIsDifference` | `maniPose_IsDifference` |
| `maniPoseModel` | `maniPose_GetModel` |
| `maniPoseReadModels` | `maniPose_ReadModels` |
| `maniPoseModelTransform` | `maniPose_GetModelTransform` |
| `maniRagdollIdentity` | `maniRagdoll_GetIdentity` |
| `maniRagdollSkeletonIdentity` | `maniRagdoll_GetSkeletonIdentity` |
| `maniRagdollBodyCount` | `maniRagdoll_GetBodyCount` |
| `maniRagdollReadBody` | `maniRagdoll_GetBody` |
| `maniRagdollBodiesFromPose` | `maniRagdoll_ComputeBodiesFromPose` |
| `maniRagdollJointTargets` | `maniRagdoll_ComputeJointTargets` |
| `maniRagdollPoseFromBodies` | `maniRagdoll_ComputePoseFromBodies` |
| `maniRagdollGetUpPlacement` | `maniRagdoll_ComputeGetUpPlacement` |
| `maniRetargetMapIdentity` | `maniRetargetMap_GetIdentity` |
| `maniRetargetMapSourceIdentity` | `maniRetargetMap_GetSourceIdentity` |
| `maniRetargetMapTargetIdentity` | `maniRetargetMap_GetTargetIdentity` |
| `maniRetargetScratchSize` | `maniRetargetMap_GetScratchSize` |
| `maniRetargetPose` | `maniRetargetMap_RetargetPose` |
| `maniRetargetRootMotion` | `maniRetargetMap_RetargetRootMotion` |
| `maniClipRootMotion` | `maniClip_GetRootMotion` |
| `maniRestoreRootMotion` | `maniClip_RestoreRootMotion` |
| `maniClipRootMotionSource` | `maniClip_GetRootMotionSource` |
| `maniSkeletonBoneCount` | `maniSkeleton_GetBoneCount` |
| `maniSkeletonIdentity` | `maniSkeleton_GetIdentity` |
| `maniSkeletonParent` | `maniSkeleton_GetParent` |
| `maniSkeletonSubtreeEnd` | `maniSkeleton_GetSubtreeEnd` |
| `maniSkeletonRest` | `maniSkeleton_GetRest` |
| `maniSkeletonBoneName` | `maniSkeleton_GetBoneName` |
| `maniSkeletonFindBone` | `maniSkeleton_FindBone` |
| `maniSkinJointCount` | `maniSkin_GetJointCount` |
| `maniSkinSkeletonIdentity` | `maniSkin_GetSkeletonIdentity` |
| `maniSkinIdentity` | `maniSkin_GetIdentity` |
| `maniSkinJoint` | `maniSkin_GetJoint` |
| `maniSkinInverseBind` | `maniSkin_GetInverseBind` |
| `maniComputePalette` | `maniPose_ComputePalette` |
| `maniInfluencesVertexCount` | `maniInfluences_GetVertexCount` |
| `maniInfluencesPerVertex` | `maniInfluences_GetPerVertex` |
| `maniInfluencesFitSkin` | `maniInfluences_IsSkinFit` |
| `maniInfluence` | `maniInfluences_GetInfluence` |
| `maniInfluencesDualQuaternionWeight` | `maniInfluences_GetDualQuaternionWeight` |
| `maniInfluencesCenter` | `maniInfluences_GetCenter` |
| `maniPaletteDualQuaternions` | `maniConvertPaletteToDualQuaternions` |
| `maniPaletteRows` | `maniConvertPaletteToRows` |
| `maniSpringSetIdentity` | `maniSpringSet_GetIdentity` |
| `maniSpringSetSkeletonIdentity` | `maniSpringSet_GetSkeletonIdentity` |
| `maniSpringSetSpringCount` | `maniSpringSet_GetSpringCount` |
| `maniSpringSetSpringName` | `maniSpringSet_GetSpringName` |
| `maniSpringSetStepRate` | `maniSpringSet_GetStepRate` |
| `maniSpringStateSize` | `maniSpringSet_GetStateSize` |
| `maniStepSprings` | `maniSpringState_Step` |
| `maniApplySprings` | `maniSpringState_Apply` |
| `maniResetSprings` | `maniSpringState_Reset` |
| `maniSaveSpringState` | `maniSpringState_Save` |
| `maniRestoreSpringState` | `maniSpringState_Restore` |
| `maniTrajectoryFeatures` | `maniMotionDatabase_ComputeTrajectoryFeatures` |
| `maniCpuSupportsBackend` | `maniIsCpuBackendSupported` |

## [0.6.0](https://github.com/Rawframe-Project/maul-anim/releases/tag/v0.6.0) (2026-10-29)

### Changed

- **Breaking: a saved state is read only by the release that wrote
  it.** A saved graph instance and a saved spring state start with the
  Maul family's 16-byte state prefix (magic, `MANI_ABI_VERSION`, format
  version, header size), so their headers are 32 bytes and every saved
  state's bytes change. `maniRestoreGraphInstance`,
  `maniRestoreSpringState` and `maniRestoreLearnedCheckpoint` refuse a
  state written by a release of another ABI version with
  `mani_errorVersion`: before 1.0.0 that is any other release, from
  1.0.0 another minor release. A state saved by 0.5.0 or earlier is
  refused. Keep assets, not saved states, across an upgrade. Poses,
  samples and file bytes do not change
  ([#134](https://github.com/Rawframe-Project/maul-anim/pull/134)).
- **Breaking: each save call reports the saved size.**
  `maniSaveGraphInstance`, `maniSaveSpringState` and
  `maniSaveLearnedCheckpoint` take a `sizeOut` after the capacity, and a
  NULL buffer with capacity 0 measures. `maniGraphStateSize`,
  `maniSpringSavedSize` and `maniLearnedCheckpointSize` are removed:
  call the save with a NULL buffer instead
  ([#129](https://github.com/Rawframe-Project/maul-anim/pull/129)).
- **Breaking: every call that fills an array takes its capacity and
  reports the count.** `maniMotionDatabaseFeatures`,
  `maniMotionDatabaseNormalization`, `maniLearnedModelNormalization`,
  `maniMorphTargetWeights` and `maniLearnedProject` take a capacity and
  a `countOut` after the array; `maniGltfMorphWeights` and
  `maniFbxMorphWeights` take a capacity in place of the exact count, and
  a `countOut`; `maniRagdollBodiesFromPose`, `maniRagdollJointTargets`
  and `maniBuildMask` take a `countOut` after the capacity.
  `maniLearnedOutput` gains `floatTrackCapacity` and `eventCapacity`
  after its arrays. A NULL array with capacity 0 measures
  ([#133](https://github.com/Rawframe-Project/maul-anim/pull/133)).
- **Breaking: name lengths are `size_t`.** Every name getter (the
  skeleton's bones, a clip's tracks, the graph's slots and parameters, a
  motion database's channels, a learned model's tracks and events, morph
  channels and targets, a spring set's springs, and the glTF and FBX
  importers' names) reports a length through `size_t*`, and every name
  length a public struct carries is `size_t`, so a name read from one
  call passes into a source unchanged. A builder refuses a name longer
  than the new `MANI_MAX_NAME_BYTES` (2^31 - 1 bytes) with
  `mani_errorLimit`, at the reason and item it gives that name
  otherwise; before, a morph channel name past it was refused with
  `mani_errorInvalid`, and a graph event name past it was hashed as if
  empty
  ([#135](https://github.com/Rawframe-Project/maul-anim/pull/135),
  [#138](https://github.com/Rawframe-Project/maul-anim/pull/138)).
- **Breaking: the graph's retargeting maps are named as such.**
  `maniGraphMapCount`, `maniGraphMapIdentity`,
  `maniGraphMapSourceIdentity` and `maniGraphClipMap` are
  `maniGraphRetargetMapCount`, `maniGraphRetargetMapIdentity`,
  `maniGraphRetargetMapSourceIdentity` and `maniGraphClipRetargetMap`;
  `MANI_MAX_GRAPH_MAPS` is `MANI_MAX_GRAPH_RETARGET_MAPS`;
  `maniGraphClipSource.map` is `retargetMap`, and `maniGraphAssets.maps`
  and `mapCount` are `retargetMaps` and `retargetMapCount`
  ([#136](https://github.com/Rawframe-Project/maul-anim/pull/136)).
- Every builder's reference names the `MANI_MAX_NAME_BYTES` refusal, and
  the getting-started guide gives the bound as an example of a fixed one
  ([#155](https://github.com/Rawframe-Project/maul-anim/pull/155)).

### Fixed

- **The motion database builder no longer writes past its names.**
  Channels may name one track, and their names' total was kept in 32
  bits: two channels naming one track of 2^31 + 1 bytes wrapped it, and
  copying the names wrote past the block it sized. Names past 4 GiB in
  all are refused with `mani_errorInvalid` and `maniBuildReasonCount`,
  before any name is read, and where `size_t` has 32 bits, sections past
  what one allocation holds are refused with `mani_errorCapacity`
  ([#143](https://github.com/Rawframe-Project/maul-anim/pull/143)).
- **The mirror map builder sizes its working memory in 64 bits.** Where
  `size_t` has 32 bits (WebAssembly), listed names totalling 4 GiB wrapped
  the room for their partners, which were then written past it; such a
  source is refused with `mani_errorCapacity`
  ([#142](https://github.com/Rawframe-Project/maul-anim/pull/142)).
- **The graph and mirror map builders refuse names past their files'
  32-bit offsets.** Names or partners past 4 GiB in all were laid out
  with wrapped offsets, so the file built pointed at other bytes; they
  are refused with `mani_errorInvalid` and `maniBuildReasonCount`, and
  the mirror map's sections past `size_t` with `mani_errorCapacity`
  ([#144](https://github.com/Rawframe-Project/maul-anim/pull/144),
  [#151](https://github.com/Rawframe-Project/maul-anim/pull/151)).
- **An imported name past 4 GiB is refused, not cut short.** The glTF
  and FBX importers cut a name's decoded length to 32 bits, handing the
  builder the first bytes of the real name; the whole name now reaches
  the builder, which refuses it with `mani_errorLimit`
  ([#153](https://github.com/Rawframe-Project/maul-anim/pull/153)).

## [0.5.0](https://github.com/Rawframe-Project/maul-anim/releases/tag/v0.5.0) (2026-10-28)

### Changed

- **Breaking: every file kind's layout and format version change, and
  an opener reads only its own version.** The reserved words are gone
  from the files: the container header is 48 bytes, not 64, and the
  clip, retargeting map, influences, learned model, learned checkpoint,
  spring set, ragdoll profile and mirror map lose their zero words.
  Every kind's format version goes up by one: skeleton 2, clip 4, graph
  7, retargeting map 3, skin 2, influences 2, morph targets 2, motion
  database 4, learned model 2, learned checkpoint 2, spring set 3,
  ragdoll profile 2, mirror map 3. An opener now refuses any format
  version but its own with `mani_errorVersion`, an earlier one included;
  it used to accept an earlier version and read it with the current
  layout. Build every stored file again from its source. Poses, samples
  and other outputs do not change; only hashes of file bytes move
  ([#113](https://github.com/Rawframe-Project/maul-anim/pull/113)).
- **Breaking: results take the Maul family's values.**
  `mani_errorVersion` is -7 (was -4) and `mani_errorFormat` is -8 (was
  -3). `mani_errorState` is removed: a call from an object's own host
  code (its allocator or task hooks) is refused with the new
  `mani_errorBusy` (-10) in its place, and still counts one misuse. Code
  that compares results by name only renames `mani_errorState` to
  `mani_errorBusy`
  ([#115](https://github.com/Rawframe-Project/maul-anim/pull/115)).
- **Breaking: a fixed bound passed returns `mani_errorLimit` (-9).** An
  argument, or a builder's or the trainer's source, past a bound the
  library publishes returns `mani_errorLimit` in place of
  `mani_errorInvalid`, with the same reason and item. This covers the
  aim, CCD, FABRIK and full-body IK solvers, the motion database search,
  and the skeleton, skin, influences, clip, morph targets, spring set,
  retargeting map, motion database, learned model, trainer and graph
  builders. A bound checked while opening a file is still
  `mani_errorFormat`, and a range of a parameter's meaning (a weight in
  [0, 1], a cone up to pi) is still `mani_errorInvalid`. Full-body IK
  scratch that is too small returns `mani_errorCapacity`, not
  `mani_errorInvalid`
  ([#117](https://github.com/Rawframe-Project/maul-anim/pull/117)).
- **Breaking: the bound constants are named `MANI_MAX_*`.**
  `MANI_AIM_MAX_BONES` is `MANI_MAX_AIM_BONES`, `MANI_IK_CHAIN_MAX_BONES`
  is `MANI_MAX_IK_CHAIN_BONES`, `MANI_IK_MAX_ITERATIONS` is
  `MANI_MAX_IK_ITERATIONS`, `MANI_SPRING_MAX_RATE` is
  `MANI_MAX_SPRING_RATE`, `MANI_MORPH_MAX_ATTRIBUTES` is
  `MANI_MAX_MORPH_ATTRIBUTES`, and the `MANI_BODY_IK_MAX_*`,
  `MANI_MATCH_MAX_*`, `MANI_LEARNED_MAX_*` and `MANI_GRAPH_MAX_*` names
  are `MANI_MAX_BODY_IK_*`, `MANI_MAX_MATCH_*`, `MANI_MAX_LEARNED_*` and
  `MANI_MAX_GRAPH_*`. A name that keeps the old form (`MANI_AIM_MAX_CONE`,
  `MANI_SPRING_MAX_STEPS`, `MANI_GRAPH_LEARNED_MAX_STEPS`) is a range or
  an internal cap, not a bound refused with `mani_errorLimit`
  ([#117](https://github.com/Rawframe-Project/maul-anim/pull/117)).
- **Breaking: public structs have no `reserved` field.** The field is
  removed from every public struct, and builders no longer refuse a
  source for a nonzero one. Remove it from initializers.
  `maniFileResult` is `{result, tag, offset}`: `tag` names the section
  the first wrong byte lies in, 0 in the header and table, so positional
  initializers take the tag second
  ([#109](https://github.com/Rawframe-Project/maul-anim/pull/109)).
- **Breaking: a root graph's slots are checked against the root's own
  lists.** `maniBuildGraph` refuses, with `maniBuildReasonNode` at the
  node's place, a root node that names a clip, sync group, database,
  model or spring set slot past the root's own list. In a graph with a
  subgraph such a node used to build with the subgraph's slot of that
  number: with 1 clip in the root and 1 in the subgraph, a root clip
  node naming slot 1 played the subgraph's clip. Only a host's own
  `maniGraphSource` structs reach this; the JSON form resolves each name
  within its own graph. Every other graph builds to the same bytes. To
  migrate, list in the root every asset and sync group its nodes name
  ([#93](https://github.com/Rawframe-Project/maul-anim/pull/93)).
- `MANI_MAX_INFLUENCES` (64 weighted influences on a vertex) and
  `MANI_MAX_GRAPH_DEPTH` (16 levels of subgraphs) are public
  ([#117](https://github.com/Rawframe-Project/maul-anim/pull/117)).
- On WebAssembly, the public calls no longer go through the
  floating-point environment's out-of-line entries, which have nothing
  to switch there, so the static library is about 14.7 KB smaller.
  Results do not change
  ([#101](https://github.com/Rawframe-Project/maul-anim/pull/101)).
- The user guide's getting started page explains `mani_errorLimit`,
  `mani_errorBusy` and the one format version a release reads, and its
  examples drop the `reserved` field and use the new constant names.

### Fixed

- The FBX importer bounds a file's property count. A file with 2^32 - 1
  properties or more wrapped the count, and the importer wrote past the
  property array it had allocated from it. Such a file is now refused
  at the property past the bound; every file under it reads as before
  ([#105](https://github.com/Rawframe-Project/maul-anim/pull/105)).
- A motion database file whose entry is too long for a frame count and
  stores `0xFFFFFFFF` as its count is refused at that entry's count. It
  was still refused, but at a later, wrong place. Valid databases open
  and build as before
  ([#107](https://github.com/Rawframe-Project/maul-anim/pull/107)).

## [0.4.0](https://github.com/Rawframe-Project/maul-anim/releases/tag/v0.4.0) (2026-10-25)

### Changed

- **Breaking: a subgraph's lists and slots are checked like the
  root's.** `maniBuildGraph` refuses with `maniBuildReasonNode`, at the
  node's place, a node inside a subgraph that names a clip, sync group,
  database, model or spring set slot past the subgraph's own list. Such
  a graph used to build when the root had a slot of that number, which
  the node then named: with 2 clips in the subgraph and 9 in the root,
  a clip node naming slot 3 played the root's clip 3. It also refuses
  with `maniBuildReasonCount` a subgraph with a list whose count is not
  zero and whose pointer is NULL; its clip, sync group, database, model
  and spring set lists used to be read through that pointer when a node
  named one of their slots. Only a host's own `maniGraphSource` structs
  reach either case; the JSON form resolves and checks its lists. Every
  other graph builds to the same bytes. To migrate, list in each
  subgraph every asset and sync group its nodes name
  ([#77](https://github.com/Rawframe-Project/maul-anim/pull/77)).
- On 32-bit x86 the library is built with SSE2 math
  (`-msse2 -mfpmath=sse`), so it needs a processor with SSE2, and every
  build now leaves trapping math at the compiler's default, from the
  family's compiler flags. 64-bit builds' tests and pinned hashes pass
  unchanged
  ([#73](https://github.com/Rawframe-Project/maul-anim/pull/73)).

### Fixed

- `maniBuildGraph` refuses a subgraph's sync group whose name is NULL
  with `maniBuildReasonCount` at item 0, before anything is laid out, as
  it refuses a subgraph's list that is not given. A root's own nameless
  group is still refused by the check with the sync group list's Name
  reason. Only a host's own `maniGraphSource` structs reach this; the
  JSON form always gives a name. Every graph that built before builds to
  the same bytes
  ([#81](https://github.com/Rawframe-Project/maul-anim/pull/81)).

## [0.3.0](https://github.com/Rawframe-Project/maul-anim/releases/tag/v0.3.0) (2026-10-25)

### Changed

- **Breaking: a graph's time scales are bounded.** On any path from the
  output, the product of the time scales' sizes must be at most
  `MANI_GRAPH_MAX_TIME_FACTOR` (1e6), which is far past any playback
  rate a graph needs. A scale that reads a parameter counts at the
  larger size of the parameter's bounds, and a time scale may read only
  a parameter with bounds. Scales on parallel branches never multiply.
  `maniBuildGraph` refuses a source past either rule with
  `maniBuildReasonScalar`, and `maniOpenGraph` refuses such a file with
  `mani_errorFormat`. Each node record now holds its time factor, so
  the graph format goes from 5 to 6, and `maniOpenGraph` refuses an
  earlier format with `mani_errorVersion`. To migrate, give bounds to
  each parameter a time scale reads, and build every graph file again.
  Results do not change for any graph still taken.
  ([#66](https://github.com/Rawframe-Project/maul-anim/pull/66))

### Fixed

- A clip node's step that is not finite moves nothing, and the marker
  walk's count is bounded by two loops of markers. Results do not
  change for steps shorter than about 2^53 clip lengths.
  ([#64](https://github.com/Rawframe-Project/maul-anim/pull/64))
- A graph's binary32 timers saturate at `FLT_MAX`: the fade time of a
  machine and of a one-shot, and an inertialize node's step and elapsed
  time. Every timer value below `FLT_MAX` gives the same bits as
  before.
  ([#67](https://github.com/Rawframe-Project/maul-anim/pull/67))

## [0.2.1](https://github.com/Rawframe-Project/maul-anim/releases/tag/v0.2.1) (2026-10-24)

### Changed

- The runtime's core (sampling, blending, the model pass, skeletons and
  root motion) is about 1.0 KB smaller at `-O2` with GCC: 68,562 bytes,
  against ozz-animation's 69,698. The skeleton's opener and the file
  checks are compiled for size under GCC and Clang. With GCC, opening a
  skeleton takes about 7% more instructions and opening a compressed
  clip about 9% more. Opening a full clip or a motion database does not
  change, and neither does any call made every frame. Results do not
  change.
  ([#29](https://github.com/Rawframe-Project/maul-anim/pull/29))

### Fixed

- The host's allocator and task hooks run in the host's own
  floating-point setting, like the rest of the host's code. In 0.2.0
  they ran in the library's setting while a public call was in
  progress.
  ([#27](https://github.com/Rawframe-Project/maul-anim/pull/27))

## [0.2.0](https://github.com/Rawframe-Project/maul-anim/releases/tag/v0.2.0) (2026-10-24)

### Changed

- **Breaking:** motion matching searches a motion database through an
  exact k-d tree, in place of bounds over runs of frames. Every search
  returns the same frame and cost as before. On large databases a search
  takes far fewer instructions: about 6 times fewer at 100,000 frames
  and up to 16 times fewer at 300,000 frames with the default leaf. On
  small databases with many features (around 5,000 frames and 45
  features) it can be slightly slower. The index takes about 49 bytes a
  frame at the default leaf, up from about 17.
  The motion database format version is 3, and
  `maniOpenMotionDatabase` refuses any other format version with
  `mani_errorVersion`. Build databases again from their sources, along
  with the graphs that name them, since a database's identity changes.
  A learned trainer's checkpoint does not resume against a rebuilt
  database.
  `maniMotionDatabaseSource` gains `leafFrames` (8, 16 or 32 frames a
  leaf, 0 for 16) and a reserved word that must be 0, so positional
  initializers must name them.
  ([#24](https://github.com/Rawframe-Project/maul-anim/pull/24))

### Fixed

- A host that runs its threads with flush-to-zero, denormals-are-zero
  or another rounding mode now gets the same bits as every other host.
  Every public call that computes switches to the library's
  floating-point setting and restores the host's on return, and so do
  the learned trainer's tasks on the host's worker threads. Results in
  the default setting do not change.
  ([#26](https://github.com/Rawframe-Project/maul-anim/pull/26))

## [0.1.0](https://github.com/Rawframe-Project/maul-anim/releases/tag/v0.1.0) (2026-10-24)

### Changed

- Compressed clips keep each kind of sub-track together and decode
  several sub-tracks at once: sampling at a random time takes about 28%
  fewer instructions and a forward cursor about 15% fewer, and poses and
  float tracks are the same bits as before.
  The clip format version is 3, and `maniOpenClip` refuses a clip of
  any other format version, compressed or full precision, with
  `mani_errorVersion`. Build stored clips again from their sources, or
  compress them again from full-precision clips made with this release.

### Fixed

- A learned motion matching node whose model gives a value past the
  float range, or whose root velocity moves past it over the step, no
  longer passes it on: `maniUpdateGraph`, `maniEvaluateGraph` and
  `maniEvaluateGraphSubset` complete the call with valid, finite
  outputs and return `mani_errorFormat`, and `maniLearnedStep`,
  `maniLearnedProject` and `maniLearnedDecompress` return
  `mani_errorFormat` instead of success. `maniGraphNodeView`'s reserved
  word is now `failed`.

## [0.0.1](https://github.com/Rawframe-Project/maul-anim/releases/tag/v0.0.1) (2026-10-24)

The first release: skeletal animation from import to the skinned
vertex, with the same results on every platform, compiler and SIMD
backend, and no allocation at run time.

### Added

- Skeletons, poses in local and model space composed as glTF composes
  nodes, and the polar decomposition of model matrices.
- Clips on a uniform grid sampled at the same cost at any time, with
  float and discrete tracks, events and sync markers; a forward cursor
  with the same results, in a faster form and a compact one.
- Clip compression within an error measured on a shell around each
  bone, close to ACL's sizes at a third of its error.
- Blending with per-bone masks, pose differences and additive layers
  and clips, and root motion taken out at build and read as moves
  across any number of loops, forward or backward.
- Animation graphs: clip, blend, mask, additive, select, time scale
  and seek nodes; 1D, triangulated and banded blend spaces; state
  machines with conditions on parameters, time, a clip's phase, end or
  events; one-shots; inertialization and dead blending; sync groups by
  phase or markers; subgraphs; a JSON form; saved and restored
  instances; node inspection for debuggers; evaluation of a subset of
  bones.
- Motion matching: motion databases with weighted feature channels, an
  exact pruned search, a trajectory predictor and a graph node;
  learned motion matching with a model format, a graph node and an
  in-library trainer whose results are the same on every platform and
  with any number of threads.
- Inverse kinematics: two-bone, aim and look-at over a chain, CCD and
  FABRIK chains with cone, twist and hinge limits, full-body XPBD and
  SDLS solvers, a turn limit node, each also a graph node.
- Spring bones as `VRMC_springBone` 1.0 defines them, with its extended
  colliders and limits, the same motion at any frame rate.
- Ragdoll profiles mapping bones to a physics engine's bodies and
  joints, bodies and motor targets from poses, poses from bodies, and
  get-up placement; a pose input for graphs.
- Retargeting between skeletons with different names, chain lengths,
  rests and proportions, and mirroring on rigs whose sides do not have
  mirrored axes, for poses, baked clips, graphs and motion databases;
  JSON forms for both maps.
- Skinning: skins, palettes, linear, dual quaternion and blended
  skinning and centers of rotation over one influence format, as jobs
  over strided vertex streams; morph targets with in-betweens.
- glTF 2.0 import (JSON and GLB, `EXT_meshopt_compression`,
  `KHR_meshopt_compression`, `KHR_draco_mesh_compression`,
  `KHR_animation_pointer`, `VRMC_springBone` and the `OMI_physics_*`
  extensions) and FBX import (binary and ASCII, versions 3000 to 7700):
  skeletons, skins, influences, morph targets and clips.
- Validation of every file, JSON text and saved state as it is opened,
  in every build: bad data is refused with a status and the offset of
  the first wrong byte, and counts no misuse on the builder; a misuse
  count reports only calls a correct program never makes.
- A CPU check for the AVX2 build, a portable scalar build with the same
  results, a CMake package and a pkg-config module.
- Support for Linux on x86-64 and arm64, macOS, Windows with
  `clang-cl`, and WebAssembly.
