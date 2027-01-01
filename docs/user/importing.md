# Importing

The offline side (built with `MAUL_ANIM_OFFLINE`, on by default) imports glTF 2.0 and FBX files into the library's files: skeletons, skins, influences, morph targets, clips, spring sets and ragdoll profiles. A program usually imports in its asset pipeline, compresses the clips, and ships the files.

A built file does not name the version of the library that wrote it, so a program may store and deliver files by the digest of their bytes: the same source gives the same bytes until a release changes what the builders or the compressor write, which its notes say. `maniGetVersion` names the version a program is linked with.

## Contents

- [glTF](#gltf)
- [FBX](#fbx)
- [Refusals](#refusals)
- [A memory budget for untrusted files](#a-memory-budget-for-untrusted-files)
- [Compression](#compression)
- [As text](#as-text)

## glTF

A document opens from JSON or GLB bytes the program keeps alive; external buffers are supplied by the program (`maniGltf_GetBufferUri`, `maniGltf_SupplyBuffer`), since the library opens no files. Meshopt-compressed files, as gltfpack writes them, and Draco-compressed meshes are read.

```c
maniGltf* gltf = NULL;
maniImportResult read = maniOpenGltf(builder, bytes, size, &gltf);   // bytes kept alive
maniGltfOptions options = maniDefaultGltfOptions();
maniImportResult skeletonImported = maniBuildGltfSkeleton(builder, gltf, 0, &options);
size_t skeletonSize = 0;
maniResult skeletonCopied = maniBuilder_CopyBuilt(builder, skeletonFile, skeletonCapacity, &skeletonSize);
maniSkeleton skeleton;
maniFileResult skeletonOpened = maniOpenSkeleton(skeletonFile, skeletonSize, &skeleton);

maniImportClipOptions clipOptions = maniDefaultImportClipOptions();   // the keys' own rate
maniImportResult clipImported =
    maniBuildGltfClip(builder, gltf, 0, &skeleton, &options, &clipOptions, NULL);
size_t clipSize = 0;
maniResult clipCopied = maniBuilder_CopyBuilt(builder, clipFile, clipCapacity, &clipSize);
maniClip clip;
maniFileResult clipOpened = maniOpenClip(clipFile, clipSize, &clip);
maniCloseGltf(gltf);
```

glTF has no skeleton object: skins whose joints share nodes form one skeleton, numbered by their lowest skin (`maniGltf_GetSkeletonCount`). A node's bone name is its name, or its name followed by `#` and its index when it has none or repeats an earlier one; `maniGltf_GetRenamedNode` lists those, so a program binding by name across exports can warn. The options choose the target axes (a signed permutation, for a Z-up engine) and whether the transform above the root is folded into it or reported (`maniGltf_GetSkeletonPlacement`).

glTF names no frame rate, so the clip finds it in the keys: an animation keyed 24 times a second becomes a clip of 24 samples a second, and its samples are its keys. It knows the usual rates (30, 24, 25, 60, 50, 48, 120, and film's and television's 23.976 and the like), any other whole one up to 240 when enough keys show it, and times rounded to milliseconds. Keys that lie on no rate are cut short between samples, so the clip takes the first of 30, 60, 120 and 240 samples a second at which no bone strays by more than 1 mm, or 240 (a very long clip stops sooner). Each doubles the clip's size; name a `sampleRate` to decide yourself.

The last argument takes a report (`maniGltfClipReport`): the rate, and how far the bones lie from the document's curves at worst, in meters as the scene shows them (also where the skeleton is in centimeters under a node of scale 0.01), with the bone and the time. Look at it for fast motions: playback goes straight from sample to sample where glTF turns along the arc, so a shin that turns by 60 degrees between two keys strays by a few millimeters even at the keys' own rate. Twice the rate takes most of that away.

Clip options (`maniImportClipOptions`) set the sample rate, loop policy, additive basis and root motion source per clip. Morph weights become float tracks named node `/` target; `KHR_animation_pointer` channels to other properties become float tracks named by the pointer.

## FBX

`maniOpenFbx` reads binary and ASCII FBX files from version 3000 to 7700, and the same calls build skeletons, skins, influences, morph targets and clips (`maniBuildFbxSkeleton`, `maniBuildFbxClip` and the rest). FBX's pivots, pre- and post-rotations and scale inheritance modes are evaluated as ufbx evaluates them and land on the library's one transform rule; where a file's scale inheritance cannot be expressed that way, a helper bone named `<parent>#unscaled` is added. Each animation stack is a clip; blend shape weights become float tracks named `mesh/shape`.

## Refusals

A refused file says why: the result's reason (`maniImportReasonJson`, `...Layout`, `...Data`, `...Unsupported` and the rest), the byte offset in the file or buffer, and an item. Values out of range, broken layouts and features the importer cannot represent faithfully (a sheared rest, an additive FBX cluster) are refused rather than approximated.

## A memory budget for untrusted files

An importer never takes more memory than a file's declared counts justify: compressed data may expand at most 1,024 times, and a Draco stream is bounded by its primitive's accessors. The declared counts, though, are the file's own. An accessor with no buffer view stands for zeros and costs nothing in the file, at most 16,777,216 elements each, and one primitive may declare many, so a two-kilobyte file can ask for gigabytes.

The builder's allocator is where a program sets its limit: the importer asks it for every block with its size, and a block it refuses fails the call with `mani_errorCapacity` and keeps nothing. The C library's allocator is not a limit everywhere: Linux overcommits by default, so `malloc` may grant a block larger than the machine has and the process dies when the block is first touched. A program that imports files it does not trust gives its builder a budget:

```c
typedef struct Budget
{
    size_t used;
    size_t limit;
} Budget;

static void* BudgetAlloc(size_t size, size_t alignment, void* context)
{
    Budget* budget = context;
    if (alignment > alignof(max_align_t) || size > budget->limit - budget->used)
    {
        return NULL;
    }
    void* memory = malloc(size);
    budget->used += memory != NULL ? size : 0;
    return memory;
}

static void BudgetFree(void* memory, size_t size, size_t alignment, void* context)
{
    Budget* budget = context;
    (void)alignment;
    if (memory != NULL)
    {
        budget->used -= size;
        free(memory);
    }
}
```

```c
Budget budget = {0, (size_t)256 << 20};   // 256 MiB for one file's import
maniBuilderDef guarded = maniDefaultBuilderDef();
guarded.allocator = (maniAllocator){BudgetAlloc, BudgetFree, &budget};
maniBuilder* careful = NULL;
maniResult created = maniCreateBuilder(&guarded, &careful);
```

The budget is a limit on time too. An FBX clip may name any length and rate, and what it stores at each sample is the host's memory, so the importer lets a clip that stores more take longer. Beyond a few seconds that comes to about 17 seconds for each gigabyte, on a Ryzen 9 9950X, and a clip of float tracks alone may take more. A file of 870 KB made to be slow took two minutes and 7 GB for one clip without a budget; with the one above, the same clip is refused in 4 ms. Work that stores nothing has a bound of its own, and a clip past it is refused with `maniImportReasonBuild` and `maniBuildReasonTiming`. A lower `sampleRate` in the clip options may take such a clip.

The allocator's functions must not call the builder they serve; such a call is refused and counted (`maniBuilder_GetMisuse`).

## Compression

A full-precision clip compresses within an error the program chooses, measured on a shell of points around each bone:

```c
maniCompressOptions tolerance = maniDefaultCompressOptions();   // 0.1 mm at 3 cm
maniCompressReport report;
maniResult compressed = maniCompressClip(builder, &clip, &skeleton, &tolerance, &report);
size_t smallSize = 0;
maniResult smallCopied = maniBuilder_CopyBuilt(builder, smallFile, smallCapacity, &smallSize);
maniClip small;
maniFileResult smallOpened = maniOpenClip(smallFile, smallSize, &small);
// report.shellError is the largest error found at any sample.
```

A compressed clip opens and plays through the same calls as a full one, with the same cursors. Precision and shell distance can be set per bone, for a character whose fingers matter less than its hands.

Keep the full clip or its source: a library that changes the clip format refuses older clips with `mani_errorVersion`, and they are compressed again from it.

## As text

Graphs and the retargeting and mirror maps have a JSON form, read and written (`maniBuildGraphJson`, `maniWriteRetargetMapJson`, `maniBuildRetargetMapJson`, `maniWriteMirrorMapJson`, `maniBuildMirrorMapJson`), so a tool can edit them as text and a repository can review them as diffs.
