# Skeletons, clips and poses

A program builds its skeletons and clips offline (or imports them, see [Importing](importing.md)), opens the files at run time, and samples clips into poses, which it blends and takes to model space for rendering.

## Contents

- [Skeletons](#skeletons)
- [Clips](#clips)
- [Poses and sampling](#poses-and-sampling)
- [Blending](#blending)
- [The model pass](#the-model-pass)
- [Root motion](#root-motion)
- [Not obvious](#not-obvious)

## Skeletons

A skeleton is built from its bones: a name, a parent (-1 for a root) and a rest transform. The builder orders bones so that parents come first; `maniBuilder_CopySkeletonOrder` says where each source bone went.

```c
maniBuilderDef def = maniDefaultBuilderDef();   // the C library's allocator
maniBuilder* builder = NULL;
maniResult made = maniCreateBuilder(&def, &builder);

const maniBoneSource bones[3] = {
    {"hips", 4, -1, {{0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
    {"spine", 5, 0, {{0.0f, 0.2f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
    {"head", 4, 1, {{0.0f, 0.4f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}}};
maniSkeletonSource source = {bones, 3};
maniBuildResult built = maniBuildSkeleton(builder, &source);
// built.result; when refused, built.reason, built.item and built.other.

size_t size = 0;
maniResult copied = maniBuilder_CopyBuilt(builder, file, capacity, &size);   // file 16-byte aligned
maniSkeleton skeleton;
maniFileResult opened = maniOpenSkeleton(file, size, &skeleton);
// opened.result; on mani_errorFormat, opened.offset is the first bad byte.
```

`maniSkeleton_GetBoneCount`, `maniSkeleton_GetParent`, `maniSkeleton_GetRest` and `maniSkeleton_FindBone` read an opened skeleton. Its identity (`maniSkeleton_GetIdentity`) is a hash of its bones that every asset built for it records, so a clip of another skeleton is refused, not played wrongly.

## Clips

A clip holds bone tracks (translation, rotation and scale channels of keys), float and discrete tracks, events and markers, and root motion, sampled on a uniform grid. Keys may be at any times, with step, linear or cubic spline interpolation, and a float track's keys also as Bezier curves with in and out handles, as editors draw property curves; the builder resamples them at the clip's rate, and `maniBuilder_MeasureClip` reports how far the samples are from the keys' curve. A Bezier handle reaches no farther than its neighbouring key: a host shortens a longer one to the span before building.

```c
static const float times[2] = {0.0f, 1.0f};
static const float turns[8] = {0.0f, 0.0f, 0.0f, 1.0f,             // at 0 s
                               0.0f, 0.38268343f, 0.0f, 0.92387953f}; // 45 degrees about y
const maniBoneTrackSource tracks[1] = {
    {1, {NULL, NULL, 0, 0}, {times, turns, 2, maniInterpolationLinear}, {NULL, NULL, 0, 0}}};
const maniEventSource clipEvents[1] = {{0.2f, 0, "trail", 5, 0.4f}}; // from 0.2 s to 0.6 s
maniClipSource clipSource = {.skeleton = &skeleton,
                             .boneTracks = tracks,
                             .boneTrackCount = 1,
                             .events = clipEvents,
                             .eventCount = 1,
                             .loop = maniLoopRepeat,
                             .sampleRate = 30.0f,
                             .duration = 1.0f};
maniBuildResult clipBuilt = maniBuildClip(builder, &clipSource);
size_t clipSize = 0;
maniResult clipCopied = maniBuilder_CopyBuilt(builder, clipFile, clipCapacity, &clipSize);
maniClip clip;
maniFileResult clipOpened = maniOpenClip(clipFile, clipSize, &clip);
```

An event is a moment for the program (a footstep, a hit), or with a duration a stretch of the clip: a weapon's trail, a hit window, a sound that loops. A duration is at most the clip's. In a clip that repeats, an event may run past the clip's end into the next loop; in one that plays once it ends with the clip. A graph lists a begin and an end for it ([graphs.md](graphs.md#events-that-last)).

A channel without keys stays at the rest. The rate decides where step keys land (each on the first sample at or after it) and how closely curves are followed; `maniBuilder_MeasureClip` reports both against the source. A compressed clip plays through the same calls ([Importing](importing.md#compression)).

## Poses and sampling

A pose holds a skeleton's local transforms and, once composed, its model matrices. Its memory is the program's: `maniSkeleton_GetPoseSize` bytes aligned to `MANI_POSE_ALIGNMENT`.

```c
maniPose* pose = NULL;
maniResult ready = maniInitPose(&skeleton, poseMemory, maniSkeleton_GetPoseSize(&skeleton), &pose);
maniResult sampled = maniClip_Sample(&clip, &skeleton, 0.5f, pose);   // half a second in
maniTransform spine = maniPose_GetLocal(pose, 1);
```

Sampling at a time is random access: any clip, any time, the same cost. To play forward, a cursor (`maniInitClipCursor`, `maniClipCursor_Sample`) keeps the samples it decoded and gives the same bits for less work. A cursor given `maniClip_GetCursorSize` bytes keeps its samples laid out for eight-lane playback, which is faster and takes 92 bytes a bone; given `maniClip_GetCursorCompactSize` bytes it keeps the animated values alone, 32 bytes for a rotation and 24 for a translation or a scale. A crowd of large rigs picks the compact size. Both give random access's bits. A cursor pays for a compressed clip with about as many samples a second as you take poses, or fewer: at 30 samples and 60 poses a second it takes a third off. At 120 samples each pose needs two new ones, and a cursor saves nothing, whether the floats are read after the pose or before it, so leave it out and keep its memory.

A pose holds no pointers: copying its bytes copies it.

## Blending

Blending takes layers, each a pose, a weight and optional per-bone weights:

```c
const maniBlendLayer layers[2] = {{walking, 0.25f, NULL}, {running, 0.75f, NULL}};
maniResult blended = maniSkeleton_BlendPoses(&skeleton, layers, 2, 0.1f, pose);
```

A bone whose layers' weights add to less than the threshold (here 0.1) takes the rest for the remainder. Layers are summed in order. Per-bone weights come from `maniSkeleton_BuildMask`, which turns chains (a bone, or a bone and its subtree) into a weight per bone.

Additive animation works on differences: `maniSkeleton_ComputePoseDifference` takes one pose from another, and `maniPose_AddLayers` adds weighted differences onto a pose. An additive clip, built with a basis (the rest or its first frame), samples straight into a difference. A pose remembers which kind it holds, and calls refuse to mix them.

## The model pass

Model matrices are composed on demand:

```c
maniResult composed = maniPose_ComputeModel(pose, &skeleton);
maniAffine head = maniPose_GetModel(pose, 2);   // the head in model space
```

Setting a local marks the model stale; `maniPose_IsModelCurrent` says whether it is current, and calls that need the model refuse a stale one. `maniPose_GetModelTransform` and `maniDecomposeAffine` split a model matrix back into translation, rotation and scale.

## Root motion

A clip can declare one bone whose motion moves the character: its translation along chosen axes and its rotation (none, the turn about one axis, or all of it), measured from the rest, the first sample or the origin. The builder takes that motion out of the bone, so the clip plays in place, and keeps it beside the clip. Each frame the program reads the move over its step and moves the character:

- `maniClip_GetRootMotion` gives the move from a time over a signed step: across any number of loops, backward too, and a step split into parts composes to the whole.
- `maniComposeRootMotion` and `maniBlendRootMotion` combine moves as poses combine.
- `maniClip_RestoreRootMotion` puts the motion back into a sampled pose, for a program that keeps it there.

Importers take the root motion source per clip in `maniImportClipOptions`.

## Not obvious

- The file bytes must outlive every view opened over them and stay where they were opened.
- A skeleton view is checked by every call that takes it. One never opened is refused as a NULL one is, with `mani_errorInvalid` or the getter's documented none; one whose counts or sections were changed or taken from another view reads only within the bytes it names, or is refused the same way. The bytes and size it names are those the open was given; a view changed to name others is outside the contract. A parent or name in bytes changed after the open is bounded too, and refuses a pose with `mani_errorFormat`.
- A clip view is checked the same way by every call that takes it. A clip's bytes changed after the open sample to some pose, read only within the file; a name, a discrete track's keys or an event read from them outside their sections gives the getter's documented none.
- Opening checks everything, so it is the slow call; open once at load, never per frame.
- A loop whose last sample does not match its first pops at the seam; the clip's loop policy and the root motion source's loop option decide how the seam is closed.
