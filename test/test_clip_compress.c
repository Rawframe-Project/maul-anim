// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Compressed clips: compressing a full-precision clip (default, constant
// and animated channels, several segments and one, constants within a
// segment, raw values, float tracks), playing it against the full clip,
// the report, the same bytes from the same input, every refusal of
// opening and of compressing, and the bytes pinned. Run as
// test_clip_compress --seed <file> it writes the fuzz target's seed.

// The seed writer uses fopen, which the Microsoft C library deprecates;
// the request comes before any header that reaches the C library.
#define _CRT_SECURE_NO_WARNINGS

#include "bytes.h"
#include "cleared.h"
#include "clip_codec.h"
#include "clip_file.h"
#include "clip_view.h"
#include "container.h"
#include "file_tag.h"
#include "pose_memory.h"
#include "source_padding.h"
#include "test_harness.h"

#include "maul-anim/base.h"
#include "maul-anim/blend.h"
#include "maul-anim/build.h"
#include "maul-anim/clip.h"
#include "maul-anim/pose.h"
#include "maul-anim/skeleton.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define PINNED_COMPRESSED_HASH 0xc50a4e02d338ea79ull

static _Alignas(16) uint8_t s_skeletonFile[4096];
static _Alignas(16) uint8_t s_fullFile[65536];
static size_t s_fullSize;
static _Alignas(16) uint8_t s_file[65536];
static size_t s_size;
static _Alignas(32) uint8_t s_poseA[4096];
static _Alignas(32) uint8_t s_poseB[4096];
static maniSkeleton s_skeleton;
static maniClip s_full;

#define BONE(n, p, y)                                                                              \
    {                                                                                              \
        n, sizeof(n) - 1, p,                                                                       \
        {                                                                                          \
            {0.0f, y, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}                          \
        }                                                                                          \
    }

// A chain of five and a branch, rests 0.3 apart in y.
static const maniBoneSource kBones[6] = {
    BONE("root", -1, 0.0f), BONE("spine", 0, 0.3f), BONE("chest", 1, 0.3f),
    BONE("arm", 2, 0.3f),   BONE("hand", 3, 0.3f),  BONE("leg", 0, -0.3f),
};

#define KEYS 21
static float s_times[KEYS];
static float s_rootT[3 * KEYS];
static float s_rootR[4 * KEYS];
static float s_spineR[4 * KEYS];
static float s_armR[4 * KEYS];
static float s_handT[3 * KEYS];
static float s_legR[4 * KEYS];
static float s_wave[KEYS];
static float s_wide[KEYS];
static const float kChestT[3] = {0.0f, 0.35f, 0.0f};
static const float kChestR[4] = {0.0f, 0.0f, 0.0f, 1.0f};
static const float kArmS[3] = {1.0f, 1.0f, 1.0f};
static const float kOneTime[1] = {0.0f};
static const float kHalf[1] = {0.5f};
static const float kGateTimes[2] = {0.0f, 0.75f};
static const float kGateValues[2] = {1.0f, 0.0f};

static const maniChannelSource kNone = {NULL, NULL, 0, maniInterpolationLinear};
static maniBoneTrackSource s_tracks[6];
static maniFloatTrackSource s_floats[4];

static void StoreAxisAngle(float* q, float ax, float ay, float az, float angle)
{
    float s = sinf(angle * 0.5f);
    q[0] = ax * s;
    q[1] = ay * s;
    q[2] = az * s;
    q[3] = cosf(angle * 0.5f);
}

// Keys every 0.1 s over 2 s: smooth motion; the hand still after 1 s;
// the leg turning from 0.5 to 5.5 radians about x, so w passes 0 and x
// stays clear of it.
static void FillKeys(void)
{
    for (int k = 0; k < KEYS; ++k)
    {
        float t = 0.1f * (float)k;
        s_times[k] = t;
        s_rootT[3 * k] = 0.4f * sinf(t * 2.0f);
        s_rootT[3 * k + 1] = 0.9f + 0.05f * cosf(t * 5.0f);
        s_rootT[3 * k + 2] = 1.5f * t;
        StoreAxisAngle(&s_rootR[4 * k], 0.0f, 1.0f, 0.0f, 0.3f * sinf(t * 3.0f));
        StoreAxisAngle(&s_spineR[4 * k], 1.0f, 0.0f, 0.0f, 0.2f * sinf(t * 4.0f + 1.0f));
        StoreAxisAngle(&s_armR[4 * k], 0.0f, 0.0f, 1.0f, 1.2f * sinf(t * 2.5f));
        float still = t < 1.0f ? t : 1.0f;
        s_handT[3 * k] = 0.02f * still;
        s_handT[3 * k + 1] = 0.3f;
        s_handT[3 * k + 2] = 0.0f;
        StoreAxisAngle(&s_legR[4 * k], 1.0f, 0.0f, 0.0f, 0.5f + 2.5f * t);
        s_wave[k] = sinf(t * 6.0f);
        s_wide[k] = 5000.0f * t;
    }
}

static maniChannelSource Linear(const float* values, uint32_t count)
{
    return (maniChannelSource){count == 1 ? kOneTime : s_times, values, count,
                               maniInterpolationLinear};
}

static maniClipSource Source(float duration)
{
    s_tracks[0] = (maniBoneTrackSource){0, Linear(s_rootT, KEYS), Linear(s_rootR, KEYS), kNone};
    s_tracks[1] = (maniBoneTrackSource){1, kNone, Linear(s_spineR, KEYS), kNone};
    // Chest: a constant translation, a rotation at the rest (default).
    s_tracks[2] = (maniBoneTrackSource){2, Linear(kChestT, 1), Linear(kChestR, 1), kNone};
    // Arm: a scale at the rest.
    s_tracks[3] = (maniBoneTrackSource){3, kNone, Linear(s_armR, KEYS), Linear(kArmS, 1)};
    s_tracks[4] = (maniBoneTrackSource){4, Linear(s_handT, KEYS), kNone, kNone};
    s_tracks[5] = (maniBoneTrackSource){5, kNone, Linear(s_legR, KEYS), kNone};
    s_floats[0] = (maniFloatTrackSource){"wave", 4, Linear(s_wave, KEYS)};
    s_floats[1] = (maniFloatTrackSource){"half", 4, Linear(kHalf, 1)};
    s_floats[2] =
        (maniFloatTrackSource){"gate", 4, {kGateTimes, kGateValues, 2, maniInterpolationStep}};
    // Wide enough that the float precision needs more than 23 bits.
    s_floats[3] = (maniFloatTrackSource){"wide", 4, Linear(s_wide, KEYS)};
    return (maniClipSource){.skeleton = &s_skeleton,
                            .boneTracks = s_tracks,
                            .floatTracks = s_floats,
                            .boneTrackCount = 6,
                            .floatTrackCount = 4,
                            .loop = maniLoopClamp,
                            .sampleRate = 30.0f,
                            .duration = duration};
}

static maniBuilder* NewBuilder(void)
{
    maniBuilderDef def = maniDefaultBuilderDef();
    maniBuilder* builder = NULL;
    CHECK(maniCreateBuilder(&def, &builder) == mani_success, "builder");
    return builder;
}

static void OpenSkeleton(void)
{
    maniBuilder* builder = NewBuilder();
    maniSkeletonSource source = {kBones, 6};
    CHECK(maniBuildSkeleton(builder, &source).result == mani_success, "skeleton builds");
    size_t size = 0;
    CHECK(maniBuilder_CopyBuilt(builder, s_skeletonFile, sizeof s_skeletonFile, &size) ==
              mani_success,
          "copies");
    maniDestroyBuilder(builder);
    CHECK(maniOpenSkeleton(s_skeletonFile, size, &s_skeleton).result == mani_success, "opens");
}

// The full clip of a source, opened into s_full.
static void BuildFullFrom(const maniClipSource* source)
{
    maniBuilder* builder = NewBuilder();
    CHECK(maniBuildClip(builder, source).result == mani_success, "full clip builds");
    CHECK(maniBuilder_CopyBuilt(builder, s_fullFile, sizeof s_fullFile, &s_fullSize) ==
              mani_success,
          "copies the full clip");
    maniDestroyBuilder(builder);
    CHECK(maniOpenClip(s_fullFile, s_fullSize, &s_full).result == mani_success, "full opens");
}

static void BuildFull(float duration)
{
    maniClipSource source = Source(duration);
    BuildFullFrom(&source);
}

// s_full compressed into s_file.
static maniResult Compress(const maniCompressOptions* options, maniCompressReport* report)
{
    maniBuilder* builder = NewBuilder();
    maniResult r = maniCompressClip(builder, &s_full, &s_skeleton, options, report);
    if (r == mani_success)
    {
        CHECK(maniBuilder_CopyBuilt(builder, s_file, sizeof s_file, &s_size) == mani_success,
              "copies the compressed clip");
    }
    maniDestroyBuilder(builder);
    return r;
}

static maniFileResult Open(maniClip* clip)
{
    return maniOpenClip(s_file, s_size, clip);
}

static float Distance(const maniAffine* a, const maniAffine* b)
{
    float dx = a->m[9] - b->m[9];
    float dy = a->m[10] - b->m[10];
    float dz = a->m[11] - b->m[11];
    return sqrtf(dx * dx + dy * dy + dz * dz);
}

// The farthest any bone's origin and float track lies from the full
// clip's over times across the clip and past its ends.
static void Compare(const maniClip* packed, float* boneOut, float* floatOut)
{
    maniPose* a = NULL;
    maniPose* b = NULL;
    CHECK(maniInitPose(&s_skeleton, s_poseA, sizeof s_poseA, &a) == mani_success, "pose a");
    CHECK(maniInitPose(&s_skeleton, s_poseB, sizeof s_poseB, &b) == mani_success, "pose b");
    *boneOut = 0.0f;
    *floatOut = 0.0f;
    for (float t = -0.1f; t < s_full.duration + 0.1f; t += 0.0071f)
    {
        CHECK(maniClip_Sample(&s_full, &s_skeleton, t, a) == mani_success, "full samples");
        CHECK(maniClip_Sample(packed, &s_skeleton, t, b) == mani_success, "compressed samples");
        CHECK(maniPose_ComputeModel(a, &s_skeleton) == mani_success, "full models");
        CHECK(maniPose_ComputeModel(b, &s_skeleton) == mani_success, "compressed models");
        for (uint32_t bone = 0; bone < 6; ++bone)
        {
            maniAffine ma = maniPose_GetModel(a, bone);
            maniAffine mb = maniPose_GetModel(b, bone);
            *boneOut = fmaxf(*boneOut, Distance(&ma, &mb));
        }
        float fa[4];
        float fb[4];
        uint32_t n = s_full.floatTrackCount;
        CHECK(maniClip_SampleFloats(&s_full, t, fa, 4, NULL) == mani_success, "floats");
        CHECK(maniClip_SampleFloats(packed, t, fb, 4, NULL) == mani_success, "floats");
        for (uint32_t i = 0; i < n; ++i)
        {
            *floatOut = fmaxf(*floatOut, fabsf(fa[i] - fb[i]) / fmaxf(1.0f, fabsf(fa[i])));
        }
    }
}

// A section of an opened clip's file by its tag, through the view.
static const uint8_t* Section(const maniClip* clip, uint32_t tag)
{
    return clip->base + clip->offsets[tag - maniClipTagTracks];
}

// A bone track's channel (0 translation, 1 rotation, 2 scale) form, from
// its kind's bitsets and the track's mask.
static uint32_t FormOf(const maniClip* clip, uint32_t track, uint32_t channel)
{
    uint32_t kind = channel == 1 ? maniClipKindRotation
                                 : (channel == 0 ? maniClipKindTranslation : maniClipKindScale);
    uint64_t bytes = maniClipBitsetBytes(clip->trackCount);
    const uint8_t* constant = Section(clip, maniClipTagForms) + 2 * kind * bytes;
    if (((constant[track / 8] >> (track % 8)) & 1u) != 0)
    {
        return maniClipFormConstant;
    }
    if (((constant[bytes + track / 8] >> (track % 8)) & 1u) != 0)
    {
        return maniClipFormAnimated;
    }
    bool present = ((Section(clip, maniClipTagTracks)[4 * (size_t)track + 2] >> channel) & 1u) != 0;
    return present ? maniClipFormDefault : maniClipFormAbsent;
}

// The forms' offset of the 2-bit dropped fields: past the bitsets, the
// float forms and a lane a constant or animated bone channel.
static uint64_t DroppedAt(const maniClip* clip)
{
    return 2 * maniClipKinds * maniClipBitsetBytes(clip->trackCount) + clip->floatTrackCount +
           2 * ((uint64_t)clip->constantChannels + clip->animatedChannels);
}

// The component the i-th animated rotation leaves out (0 x to 3 w).
static uint32_t DroppedOf(const maniClip* clip, uint32_t i)
{
    const uint8_t* dropped = Section(clip, maniClipTagForms) + DroppedAt(clip);
    return 3u - ((dropped[i / 4] >> (2 * (i % 4))) & 3u);
}

// The forms' offset of a float track's form.
static uint64_t FloatFormAt(uint32_t tracks, uint32_t i)
{
    return 2 * maniClipKinds * maniClipBitsetBytes(tracks) + i;
}

// The rate bytes of every segment: how many at 0 and at the raw rate.
static void CountRates(const maniClip* clip, uint32_t* zeros, uint32_t* raws)
{
    *zeros = 0;
    *raws = 0;
    uint32_t n = clip->animatedChannels + clip->animatedFloats;
    for (uint32_t s = 0; s < clip->segmentCount; ++s)
    {
        const uint8_t* rates = Section(clip, maniClipTagSegmentData) +
                               maniLoadU32(Section(clip, maniClipTagSegments) + 20 * (size_t)s + 8);
        for (uint32_t j = 0; j < n; ++j)
        {
            *zeros += rates[j] == 0 ? 1 : 0;
            *raws += rates[j] == 24 ? 1 : 0;
        }
    }
}

// A sample reads bytes changed after the open only within the file, and
// ends: every bit of the forms cleared, so the bitset walks run out
// before the view's counts; every bit set; a rate the codec does not
// have; a segment's data offset past the data; a segment's first sample
// past the sample; a track's bone past the skeleton. Each samples to some
// pose with success, by the clip, by a cursor and for the floats, and the
// clip as opened samples again once the bytes are back. The file is a
// heap copy of exactly its length, so AddressSanitizer sees a read past
// it.
static void TestChangedBytes(void)
{
    BuildFull(0.0f);
    maniCompressOptions options = maniDefaultCompressOptions();
    CHECK(Compress(&options, NULL) == mani_success, "compresses");
    uint8_t* block = NULL;
    uint8_t* bytes = TestAlignedCopy(s_size, &block);
    memcpy(bytes, s_file, s_size);
    maniClip clip;
    CHECK(maniOpenClip(bytes, s_size, &clip).result == mani_success && clip.segmentCount == 4,
          "opens the copy");
    maniPose* pose = NULL;
    CHECK(maniInitPose(&s_skeleton, s_poseA, sizeof s_poseA, &pose) == mani_success, "pose");
    static _Alignas(64) uint8_t cursorMemory[16384];
    maniClipCursor* cursor = NULL;
    CHECK(maniClip_GetCursorSize(&clip) <= sizeof cursorMemory &&
              maniInitClipCursor(cursorMemory, sizeof cursorMemory, &cursor) == mani_success,
          "cursor");
    uint8_t* forms = bytes + clip.offsets[maniClipTagForms - maniClipTagTracks];
    uint64_t bitset = maniClipBitsetBytes(clip.trackCount);
    // The first segment's rates, and the last segment's data offset.
    uint8_t* segments = bytes + clip.offsets[maniClipTagSegments - maniClipTagTracks];
    uint8_t* rates = bytes + clip.offsets[maniClipTagSegmentData - maniClipTagTracks];
    uint8_t* last = segments + 3 * 20;
    uint8_t* tracks = bytes + clip.offsets[0];
    uint64_t formsSize = clip.sizes[maniClipTagForms - maniClipTagTracks];
    struct
    {
        uint8_t* at;
        uint64_t size;
        uint8_t value;
        const char* what;
    } changes[6] = {{forms, formsSize, 0x00, "every forms bit cleared"},
                    {forms, 2 * maniClipKinds * bitset, 0xFF, "every bitset bit set"},
                    {rates, 1, 200, "a rate the codec does not have"},
                    {last + 11, 1, 0x7F, "a segment's data offset past the data"},
                    {last + 3, 1, 0x7F, "a segment's first sample past the sample"},
                    {tracks + 1, 1, 0xFF, "a track's bone past the skeleton"}};
    static uint8_t kept[4096];
    float values[8];
    uint32_t count = 0;
    float duration = maniClip_GetDuration(&clip);
    for (uint32_t i = 0; i < 6; ++i)
    {
        CHECK(changes[i].size <= sizeof kept, "room to keep the bytes");
        memcpy(kept, changes[i].at, changes[i].size);
        memset(changes[i].at, changes[i].value, changes[i].size);
        CHECK(memcmp(kept, changes[i].at, changes[i].size) != 0, changes[i].what);
        // The first sample, in the first segment, and the end, in the last.
        for (uint32_t end = 0; end < 2; ++end)
        {
            float time = end != 0 ? duration : 0.0f;
            CHECK(maniClip_Sample(&clip, &s_skeleton, time, pose) == mani_success &&
                      maniClipCursor_Sample(cursor, &clip, &s_skeleton, time, pose) ==
                          mani_success &&
                      maniClip_SampleFloats(&clip, time, values, 8, &count) == mani_success,
                  changes[i].what);
        }
        memcpy(changes[i].at, kept, changes[i].size);
        CHECK(maniClip_Sample(&clip, &s_skeleton, 0.0f, pose) == mani_success, "samples again");
    }
    free(block);
}

// Each kind's channels are tied to the tracks: an opened view's track
// count set to 0, its tracks moved to the file's end with size 0 (and its
// forms, without float tracks), passes every section's extent, and is
// refused for its channels. Without the tie a forms walk would give track
// 0 and read its bone past the file. The file is a heap copy of exactly
// its length.
static void TestKindsTiedToTracks(void)
{
    BuildFull(0.0f);
    maniCompressOptions options = maniDefaultCompressOptions();
    CHECK(Compress(&options, NULL) == mani_success, "compresses");
    uint8_t* block = NULL;
    uint8_t* bytes = TestExactCopy(s_size, &block);
    CHECK(bytes != NULL, "a block of the file's length");
    memcpy(bytes, s_file, s_size);
    maniClip clip;
    CHECK(maniOpenClip(bytes, s_size, &clip).result == mani_success, "opens the copy");
    maniClip moved = clip;
    moved.trackCount = 0;
    moved.offsets[maniClipTagTracks - maniClipTagTracks] = clip.size;
    moved.sizes[maniClipTagTracks - maniClipTagTracks] = 0;
    if (clip.floatTrackCount == 0)
    {
        moved.offsets[maniClipTagForms - maniClipTagTracks] = clip.size;
        moved.sizes[maniClipTagForms - maniClipTagTracks] = 0;
    }
    maniPose* pose = NULL;
    CHECK(maniInitPose(&s_skeleton, s_poseA, sizeof s_poseA, &pose) == mani_success, "pose");
    CHECK(maniClip_GetSampleCount(&moved) == 0 &&
              maniClip_Sample(&moved, &s_skeleton, 0.0f, pose) == mani_errorInvalid,
          "channels without tracks refused");
    CHECK(maniClip_Sample(&clip, &s_skeleton, 0.0f, pose) == mani_success, "the view as opened");
    free(block);
}

static void TestSegments(void)
{
    BuildFull(0.0f);
    maniCompressOptions options = maniDefaultCompressOptions();
    maniCompressReport report;
    CHECK(Compress(&options, &report) == mani_success, "compresses");
    maniClip clip;
    CHECK(Open(&clip).result == mani_success, "opens");
    CHECK(maniClip_IsCompressed(&clip) && !maniClip_IsCompressed(&s_full), "forms");
    CHECK(maniClip_GetSampleCount(&clip) == 61 && clip.segmentCount == 4, "four segments");
    CHECK(maniClip_GetDuration(&clip) == maniClip_GetDuration(&s_full), "duration");
    CHECK(report.bytes == s_size && s_size < s_fullSize / 2, "smaller");
    CHECK(report.shellError > 0.0 && report.shellError <= 0.0001, "shell error within precision");
    CHECK(report.floatError <= 0.00001, "float error within precision");
    // Translation, rotation per bone track; the chest's constant and its
    // default, the arm's default scale.
    CHECK(clip.animatedChannels == 6 && clip.animatedFloats == 3, "animated sub-tracks");
    CHECK(FormOf(&clip, 2, 0) == maniClipFormConstant, "chest translation constant");
    CHECK(FormOf(&clip, 2, 1) == maniClipFormDefault, "chest rotation default");
    CHECK(FormOf(&clip, 3, 2) == maniClipFormDefault, "arm scale default");
    CHECK(FormOf(&clip, 1, 0) == maniClipFormAbsent, "the spine's translation absent");
    // The animated rotations in track order: root, spine, arm, leg.
    CHECK(DroppedOf(&clip, 0) == 3, "the root's rotation leaves w out");
    CHECK(DroppedOf(&clip, 3) == 0, "the leg's leaves x out");
    CHECK(Section(&clip,
                  maniClipTagForms)[FloatFormAt(6, maniClip_FindFloatTrack(&clip, "half", 4))] ==
              maniClipFormConstant,
          "half constant");
    CHECK(clip.animatedKinds[maniClipKindRotation] == 4 &&
              clip.animatedKinds[maniClipKindTranslation] == 2 &&
              clip.animatedKinds[maniClipKindScale] == 0 &&
              clip.constantKinds[maniClipKindTranslation] == 1 && clip.constantChannels == 1,
          "the sub-tracks by kind");
    uint32_t zeros = 0;
    uint32_t raws = 0;
    CountRates(&clip, &zeros, &raws);
    CHECK(zeros > 0, "the still hand at rate 0");
    CHECK(raws >= 2, "the wide track raw");
    float bone = 0.0f;
    float value = 0.0f;
    Compare(&clip, &bone, &value);
    // Between samples too, a little more: interpolation.
    CHECK(bone < 0.0002f, "bones play near the full clip");
    CHECK(value < 0.0001f, "floats play near the full clip");
    // A finer precision: the error follows it down.
    options.precision = 1e-7f;
    CHECK(Compress(&options, &report) == mani_success, "compresses finely");
    CHECK(Open(&clip).result == mani_success, "opens");
    Compare(&clip, &bone, &value);
    // Playback in binary32 adds its own rounding between samples.
    CHECK(report.shellError <= 1e-7 && bone < 1e-6f, "finely");
}

// The hand's height wobbling by 0.8 of the precision about 0.8: neither
// the rest nor its first value folds it, but one value at the middle
// would; with one segment there are no segment ranges, so rate 0 is no
// choice.
static float s_handWobble[3 * KEYS];

static void TestOneSegment(void)
{
    for (int k = 0; k < KEYS; ++k)
    {
        s_handWobble[3 * k] = 0.0f;
        s_handWobble[3 * k + 1] = 0.8f + 0.8e-4f * cosf(0.5f * (float)k);
        s_handWobble[3 * k + 2] = 0.0f;
    }
    maniClipSource source = Source(0.5f);
    s_tracks[4].translation = Linear(s_handWobble, KEYS);
    BuildFullFrom(&source);
    maniCompressOptions options = maniDefaultCompressOptions();
    CHECK(Compress(&options, NULL) == mani_success, "compresses");
    maniClip clip;
    CHECK(Open(&clip).result == mani_success, "opens");
    CHECK(maniClip_GetSampleCount(&clip) == 16 && clip.segmentCount == 1, "one segment");
    uint32_t zeros = 0;
    uint32_t raws = 0;
    CountRates(&clip, &zeros, &raws);
    CHECK(zeros == 0, "no rate 0 in one segment");
    float bone = 0.0f;
    float value = 0.0f;
    Compare(&clip, &bone, &value);
    CHECK(bone < 0.0002f && value < 0.0001f, "plays near the full clip");
}

static void TestOneSample(void)
{
    // Keys only at 0: one sample, nothing animated.
    maniClipSource source = Source(0.0f);
    source.boneTracks = &s_tracks[2];
    source.boneTrackCount = 1;
    source.floatTracks = &s_floats[1];
    source.floatTrackCount = 1;
    BuildFullFrom(&source);
    CHECK(maniClip_GetSampleCount(&s_full) == 1, "one sample");
    maniCompressOptions options = maniDefaultCompressOptions();
    CHECK(Compress(&options, NULL) == mani_success, "compresses");
    maniClip clip;
    CHECK(Open(&clip).result == mani_success, "opens");
    CHECK(clip.segmentCount == 1 && clip.animatedChannels == 0 && clip.animatedFloats == 0,
          "nothing animated");
    float bone = 0.0f;
    float value = 0.0f;
    Compare(&clip, &bone, &value);
    CHECK(bone == 0.0f && value == 0.0f, "plays the full clip");
}

// Channels that move less than the precision fold: a translation
// wobbling by a micrometre keeps its first value, a rotation by a
// microradian is the rest.
static float s_chestT[3 * KEYS];
static float s_chestR[4 * KEYS];

static void TestFoldWithinPrecision(void)
{
    for (int k = 0; k < KEYS; ++k)
    {
        float wobble = 1e-6f * sinf((float)k);
        s_chestT[3 * k] = wobble;
        s_chestT[3 * k + 1] = 0.35f;
        s_chestT[3 * k + 2] = 0.0f;
        StoreAxisAngle(&s_chestR[4 * k], 0.0f, 1.0f, 0.0f, wobble);
    }
    maniClipSource source = Source(0.0f);
    s_tracks[2].translation = Linear(s_chestT, KEYS);
    s_tracks[2].rotation = Linear(s_chestR, KEYS);
    BuildFullFrom(&source);
    maniCompressOptions options = maniDefaultCompressOptions();
    maniCompressReport report;
    CHECK(Compress(&options, &report) == mani_success, "compresses");
    maniClip clip;
    CHECK(Open(&clip).result == mani_success, "opens");
    CHECK(FormOf(&clip, 2, 0) == maniClipFormConstant, "a wobbling translation constant");
    CHECK(FormOf(&clip, 2, 1) == maniClipFormDefault, "a wobbling rotation the rest");
    CHECK(report.shellError <= 0.0001, "within precision");
    // At a precision below the wobble they stay animated.
    options.precision = 1e-7f;
    CHECK(Compress(&options, &report) == mani_success, "compresses finely");
    CHECK(Open(&clip).result == mani_success, "opens");
    CHECK(FormOf(&clip, 2, 0) == maniClipFormAnimated, "the translation animated");
    CHECK(FormOf(&clip, 2, 1) == maniClipFormAnimated, "the rotation animated");
}

// A precision no rate meets (below binary32's resolution at these
// values): the search keeps what misses by least.
static void TestNoRatePasses(void)
{
    BuildFull(0.0f);
    maniCompressOptions options = maniDefaultCompressOptions();
    options.precision = 1e-12f;
    maniCompressReport report;
    CHECK(Compress(&options, &report) == mani_success, "compresses");
    CHECK(report.shellError > 1e-12 && report.shellError < 1e-6, "misses by little");
    maniClip clip;
    CHECK(Open(&clip).result == mani_success, "opens");
    uint32_t zeros = 0;
    uint32_t raws = 0;
    CountRates(&clip, &zeros, &raws);
    // More than the wide float track's.
    CHECK(raws > 4, "raw rates");
}

// Random hierarchies and motion: every bone within its precision at
// every sample, whatever the tolerances.
// Random skeletons draw 2 to RANDOM_DRAW - 1 bones; the arrays hold up
// to RANDOM_BONES, for the batch tails' fixed counts.
#define RANDOM_BONES 16
#define RANDOM_DRAW  12
static uint32_t s_random = 12345;
static maniBoneSource s_randomBones[RANDOM_BONES];
static float s_randomT[RANDOM_BONES][3 * KEYS];
static float s_randomR[RANDOM_BONES][4 * KEYS];
static float s_randomS[RANDOM_BONES][3 * KEYS];
static maniBoneTrackSource s_randomTracks[RANDOM_BONES];

static float Random(void)
{
    s_random = s_random * 1664525u + 1013904223u;
    return (float)(s_random >> 8) / 16777216.0f;
}

static void RandomSkeleton(uint32_t bones)
{
    for (uint32_t b = 0; b < bones; ++b)
    {
        s_randomBones[b] =
            (maniBoneSource){"b",
                             1,
                             b == 0 ? -1 : (int32_t)(Random() * (float)b),
                             {{Random() - 0.5f, 0.1f + 0.4f * Random(), Random() - 0.5f},
                              {0.0f, 0.0f, 0.0f, 1.0f},
                              {1.0f, 1.0f, 1.0f}}};
    }
    // Names must differ: one letter each.
    static char names[RANDOM_BONES][2];
    for (uint32_t b = 0; b < bones; ++b)
    {
        names[b][0] = (char)('a' + b);
        s_randomBones[b].name = names[b];
    }
    maniBuilder* builder = NewBuilder();
    maniSkeletonSource source = {s_randomBones, bones};
    CHECK(maniBuildSkeleton(builder, &source).result == mani_success, "random skeleton builds");
    size_t size = 0;
    CHECK(maniBuilder_CopyBuilt(builder, s_skeletonFile, sizeof s_skeletonFile, &size) ==
              mani_success,
          "copies");
    maniDestroyBuilder(builder);
    CHECK(maniOpenSkeleton(s_skeletonFile, size, &s_skeleton).result == mani_success, "opens");
}

// Bone b's keys: a translation drifting, a rotation swinging about a
// random axis, a scale breathing unevenly.
static void RandomKeys(uint32_t b)
{
    float axis[3] = {Random() - 0.5f, Random() - 0.5f, Random() - 0.5f};
    float length = sqrtf(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]) + 1e-3f;
    float swing = 3.0f * Random();
    // Half the bones keep their rotations' negatives: the same turns, with
    // the component left out negative.
    float flip = Random() < 0.5f ? -1.0f : 1.0f;
    float speed = 1.0f + 4.0f * Random();
    for (int k = 0; k < KEYS; ++k)
    {
        float t = s_times[k];
        for (int c = 0; c < 3; ++c)
        {
            s_randomT[b][3 * k + c] = 0.3f * sinf(speed * t + (float)c);
            s_randomS[b][3 * k + c] = 1.0f + 0.2f * sinf(speed * t * (float)(c + 1));
        }
        StoreAxisAngle(&s_randomR[b][4 * k], axis[0] / length, axis[1] / length, axis[2] / length,
                       swing * sinf(speed * t));
        for (int c = 0; c < 4; ++c)
        {
            s_randomR[b][4 * k + c] *= flip;
        }
    }
    uint32_t pick = (uint32_t)(Random() * 8.0f);
    s_randomTracks[b] = (maniBoneTrackSource){b, (pick & 1) ? Linear(s_randomT[b], KEYS) : kNone,
                                              (pick & 2) ? Linear(s_randomR[b], KEYS) : kNone,
                                              (pick & 4) ? Linear(s_randomS[b], KEYS) : kNone};
}

// The random hierarchies held within their precision: each of the three
// precisions with each of the three shell distances once, and in the
// dense test (`test_clip_compress dense`) 24 of them.
static int s_precisionRounds = 9;

static void TestRandomWithinPrecision(void)
{
    static const float kPrecisions[3] = {1e-3f, 1e-4f, 1e-5f};
    static const float kShells[3] = {0.01f, 0.03f, 0.1f};
    for (int round = 0; round < s_precisionRounds; ++round)
    {
        uint32_t bones = 2 + (uint32_t)(Random() * (RANDOM_DRAW - 2));
        RandomSkeleton(bones);
        uint32_t tracks = 0;
        for (uint32_t b = 0; b < bones; ++b)
        {
            RandomKeys(b);
            bool any = s_randomTracks[b].translation.keyCount +
                           s_randomTracks[b].rotation.keyCount + s_randomTracks[b].scale.keyCount >
                       0;
            s_randomTracks[tracks] = s_randomTracks[b];
            tracks += any ? 1 : 0;
        }
        maniClipSource source = {.skeleton = &s_skeleton,
                                 .boneTracks = s_randomTracks,
                                 .boneTrackCount = tracks,
                                 .sampleRate = 30.0f,
                                 .duration = 0.5f + 1.5f * Random()};
        BuildFullFrom(&source);
        maniCompressOptions options = maniDefaultCompressOptions();
        options.precision = kPrecisions[round % 3];
        options.shellDistance = kShells[(round / 3) % 3];
        maniCompressReport report;
        CHECK(Compress(&options, &report) == mani_success, "random compresses");
        CHECK(report.shellError <= (double)options.precision, "random within precision");
        if (report.shellError > (double)options.precision)
        {
            printf("  round %d: %g over %g at bone %u sample %u\n", round, report.shellError,
                   (double)options.precision, report.shellBone, report.shellSample);
        }
    }
    OpenSkeleton();
}

// Two poses' locals, bit for bit.
static bool SameLocals(const maniPose* a, const maniPose* b)
{
    for (uint32_t bone = 0; bone < maniPose_GetBoneCount(a); ++bone)
    {
        maniTransform ta = maniPose_GetLocal(a, bone);
        maniTransform tb = maniPose_GetLocal(b, bone);
        if (memcmp(&ta, &tb, sizeof ta) != 0)
        {
            return false;
        }
    }
    return true;
}

static _Alignas(8) uint8_t s_cursorMemory[4096];

// A walk of times: steps forward of a fraction of a sample and of
// several, jumps back, past both ends, NaN.
static float WalkTime(uint32_t step, float t, float duration)
{
    switch (step % 7)
    {
    case 0:
        return t + 0.004f;
    case 1:
        return t + 0.0333f;
    case 2:
        return t + 0.21f * Random();
    case 3:
        return duration * Random();
    case 4:
        return t - 0.02f;
    case 5:
        return step % 3 == 0 ? -1.0f : duration + 1.0f;
    default:
        return step % 5 == 0 ? NAN : t;
    }
}

// A clip played through a cursor, against random access: the same bits.
static void CursorWalk(const maniClip* clip, maniClipCursor* cursor)
{
    maniPose* a = NULL;
    maniPose* b = NULL;
    CHECK(maniInitPose(&s_skeleton, s_poseA, sizeof s_poseA, &a) == mani_success, "pose a");
    CHECK(maniInitPose(&s_skeleton, s_poseB, sizeof s_poseB, &b) == mani_success, "pose b");
    float t = 0.0f;
    bool same = true;
    for (uint32_t step = 0; step < 2000; ++step)
    {
        t = WalkTime(step, t, clip->duration);
        CHECK(maniClip_Sample(clip, &s_skeleton, t, a) == mani_success, "samples");
        CHECK(maniClipCursor_Sample(cursor, clip, &s_skeleton, t, b) == mani_success, "cursor");
        float fa[4];
        float fb[4];
        uint32_t n = 0;
        CHECK(maniClip_SampleFloats(clip, t, fa, 4, &n) == mani_success, "floats");
        CHECK(maniClipCursor_SampleFloats(cursor, clip, t, fb, 4, &n) == mani_success,
              "cursor floats");
        same = same && SameLocals(a, b) && memcmp(fa, fb, n * sizeof(float)) == 0 &&
               maniPose_IsDifference(a) == maniPose_IsDifference(b);
        t = t == t ? t : 0.0f;
    }
    CHECK(same, "the cursor plays random access's bits");
}

static void TestCursor(void)
{
    BuildFull(0.0f);
    maniCompressOptions options = maniDefaultCompressOptions();
    CHECK(Compress(&options, NULL) == mani_success, "compresses");
    maniClip packed;
    CHECK(Open(&packed).result == mani_success, "opens");
    size_t size = maniClip_GetCursorSize(&packed);
    CHECK(size > maniClip_GetCursorSize(&s_full) && size <= sizeof s_cursorMemory, "cursor size");
    maniClipCursor* cursor = NULL;
    CHECK(maniInitClipCursor(s_cursorMemory, size, &cursor) == mani_success, "cursor");
    CursorWalk(&packed, cursor);
    // Another clip rebinds it, and so does the same clip at another
    // address; then back.
    CursorWalk(&s_full, cursor);
    maniClip copy = packed;
    CursorWalk(&copy, cursor);
    CursorWalk(&packed, cursor);
    // One view, one address: another clip of the same shape (another
    // precision) rebinds by identity; a count edited past what the file
    // holds is refused as a view no open wrote.
    static uint8_t other[65536];
    size_t otherSize = s_size;
    memcpy(other, s_file, s_size);
    maniCompressOptions finer = maniDefaultCompressOptions();
    finer.precision = 0.00005f;
    CHECK(Compress(&finer, NULL) == mani_success, "compresses finer");
    static maniClip view;
    CHECK(maniOpenClip(other, otherSize, &view).result == mani_success, "opens the first");
    maniClip second;
    CHECK(Open(&second).result == mani_success, "opens the second");
    CHECK(maniClip_GetCursorSize(&second) == maniClip_GetCursorSize(&view), "the same shape");
    CursorWalk(&view, cursor);
    // The same time on both: the first clip's samples held at the address
    // must not play for the second.
    maniPose* held = NULL;
    maniPose* fresh = NULL;
    CHECK(maniInitPose(&s_skeleton, s_poseA, sizeof s_poseA, &held) == mani_success, "pose");
    CHECK(maniInitPose(&s_skeleton, s_poseB, sizeof s_poseB, &fresh) == mani_success, "pose");
    CHECK(maniClipCursor_Sample(cursor, &view, &s_skeleton, 0.37f, held) == mani_success, "first");
    view = second;
    CHECK(maniClipCursor_Sample(cursor, &view, &s_skeleton, 0.37f, held) == mani_success, "second");
    CHECK(maniClip_Sample(&view, &s_skeleton, 0.37f, fresh) == mani_success, "random");
    CHECK(SameLocals(held, fresh), "rebound by identity");
    CursorWalk(&view, cursor);
    view.animatedFloats += 1000;
    maniPose* grownPose = NULL;
    CHECK(maniInitPose(&s_skeleton, s_poseA, sizeof s_poseA, &grownPose) == mani_success, "pose");
    CHECK(maniClipCursor_Sample(cursor, &view, &s_skeleton, 0.5f, grownPose) == mani_errorInvalid,
          "a count grown past the file at the same identity and address");
    CHECK(Compress(&options, NULL) == mani_success, "compresses again");
    CHECK(Open(&packed).result == mani_success, "opens again");
    // Too small for the compressed clip: refused, nothing written.
    maniClipCursor* small = NULL;
    CHECK(maniInitClipCursor(s_cursorMemory, maniClip_GetCursorSize(&s_full), &small) ==
              mani_success,
          "small cursor");
    maniPose* pose = NULL;
    CHECK(maniInitPose(&s_skeleton, s_poseA, sizeof s_poseA, &pose) == mani_success, "pose");
    CHECK(maniClipCursor_Sample(small, &s_full, &s_skeleton, 0.5f, pose) == mani_success,
          "a small cursor plays a full clip");
    CHECK(maniClipCursor_Sample(small, &packed, &s_skeleton, 0.5f, pose) == mani_errorCapacity,
          "too small");
    float values[4];
    uint32_t n = 0;
    CHECK(maniClipCursor_SampleFloats(small, &packed, 0.5f, values, 4, &n) == mani_errorCapacity &&
              n == 4,
          "too small for floats");
    // The smallest cursor: no larger, the same bits; below it, refused.
    size_t compact = maniClip_GetCursorCompactSize(&packed);
    CHECK(compact > 0 && maniClip_GetCursorCompactSize(NULL) == 0, "compact size");
    // Smaller where a vector backend holds the groups, the same on the
    // scalar one.
    bool scalar = strcmp(maniGetSimdBackend(), "scalar") == 0;
    CHECK(scalar ? compact == size : compact < size, "the groups' bytes");
    maniClipCursor* small2 = NULL;
    CHECK(maniInitClipCursor(s_cursorMemory, compact, &small2) == mani_success, "compact cursor");
    // Nothing past its memory is written: a guard pattern after it stays.
    memset(s_cursorMemory + compact, 0xA5, sizeof s_cursorMemory - compact);
    CursorWalk(&packed, small2);
    bool guarded = true;
    for (size_t i = compact; i < sizeof s_cursorMemory; ++i)
    {
        guarded = guarded && s_cursorMemory[i] == 0xA5;
    }
    CHECK(guarded, "a compact cursor stays within its memory");
    CHECK(maniInitClipCursor(s_cursorMemory, compact - sizeof(float), &small2) == mani_success,
          "too small a cursor");
    CHECK(maniClipCursor_Sample(small2, &packed, &s_skeleton, 0.5f, pose) == mani_errorCapacity,
          "below the compact size");
    // Memory between the two sizes plays as the compact cursor does, and
    // each size is all a cursor writes.
    const size_t less = size > compact ? size - sizeof(float) : size;
    const size_t sizes[3] = {size, less, (size + compact) / 2};
    for (int k = 0; k < 3; ++k)
    {
        maniClipCursor* cut = NULL;
        memset(s_cursorMemory, 0xA5, sizeof s_cursorMemory);
        CHECK(maniInitClipCursor(s_cursorMemory, sizes[k], &cut) == mani_success, "a cut cursor");
        CursorWalk(&packed, cut);
        bool kept = true;
        for (size_t i = sizes[k]; i < sizeof s_cursorMemory; ++i)
        {
            kept = kept && s_cursorMemory[i] == 0xA5;
        }
        CHECK(kept, "a cursor stays within its memory at any size");
    }
    // Float tracks alone, then a pose at the same time: made from samples
    // no pose was made from yet, with random access's bits.
    maniClipCursor* late = NULL;
    memset(s_cursorMemory, 0xA5, sizeof s_cursorMemory);
    CHECK(maniInitClipCursor(s_cursorMemory, size, &late) == mani_success, "a cursor again");
    maniPose* played = NULL;
    CHECK(maniInitPose(&s_skeleton, s_poseB, sizeof s_poseB, &played) == mani_success, "a pose");
    CHECK(maniClipCursor_SampleFloats(late, &packed, 0.52f, values, 4, &n) == mani_success &&
              maniClipCursor_Sample(late, &packed, &s_skeleton, 0.52f, played) == mani_success &&
              maniClip_Sample(&packed, &s_skeleton, 0.52f, pose) == mani_success,
          "floats, then a pose");
    CHECK(SameLocals(pose, played), "a pose after floats alone: random access's bits");
    // Misuse.
    CHECK(maniClip_GetCursorSize(NULL) == 0, "no clip");
    CHECK(maniInitClipCursor(NULL, size, &cursor) == mani_errorInvalid, "no memory");
    CHECK(maniInitClipCursor(s_cursorMemory, size, NULL) == mani_errorInvalid, "no out");
    CHECK(maniInitClipCursor(s_cursorMemory + 4, size, &cursor) == mani_errorInvalid, "misaligned");
    CHECK(maniInitClipCursor(s_cursorMemory, 8, &cursor) == mani_errorCapacity, "no room");
    CHECK(maniInitClipCursor(s_cursorMemory, size, &cursor) == mani_success, "again");
    CHECK(maniClipCursor_Sample(NULL, &packed, &s_skeleton, 0.5f, pose) == mani_errorInvalid,
          "no cursor");
    CHECK(maniClipCursor_Sample(cursor, NULL, &s_skeleton, 0.5f, pose) == mani_errorInvalid,
          "no clip to sample");
    CHECK(maniClipCursor_SampleFloats(NULL, &packed, 0.5f, values, 4, &n) == mani_errorInvalid,
          "no cursor for floats");
    CHECK(maniClipCursor_SampleFloats(cursor, &packed, 0.5f, NULL, 4, &n) == mani_errorInvalid,
          "no values");
    CHECK(maniClipCursor_SampleFloats(cursor, &packed, 0.5f, values, 3, &n) == mani_errorCapacity,
          "few values");
    static _Alignas(8) uint8_t zeros[256];
    CHECK(maniClipCursor_Sample((maniClipCursor*)(void*)zeros, &packed, &s_skeleton, 0.5f, pose) ==
              mani_errorInvalid,
          "not a cursor");
}

// Play that passes so many samples a pose, forward and back, then slower and
// by jumps: the cursor's poses and floats are random access's, whether it
// holds a pose's samples or lets the pose pass it by.
static void TestCursorPassing(void)
{
    static const float kFrames[8] = {2.0f, 0.25f, 2.5f, 1.0f, 3.0f, -2.0f, -0.5f, 7.0f};
    BuildFull(2.0f);
    maniCompressOptions options = maniDefaultCompressOptions();
    CHECK(Compress(&options, NULL) == mani_success, "compresses");
    maniClip clip;
    CHECK(Open(&clip).result == mani_success, "opens");
    maniPose* a = NULL;
    maniPose* b = NULL;
    CHECK(maniInitPose(&s_skeleton, s_poseA, sizeof s_poseA, &a) == mani_success &&
              maniInitPose(&s_skeleton, s_poseB, sizeof s_poseB, &b) == mani_success,
          "poses");
    const size_t sizes[2] = {maniClip_GetCursorSize(&clip), maniClip_GetCursorCompactSize(&clip)};
    for (int c = 0; c < 2; ++c)
    {
        maniClipCursor* cursor = NULL;
        CHECK(maniInitClipCursor(s_cursorMemory, sizes[c], &cursor) == mani_success, "a cursor");
        float frame = 0.0f;
        bool same = true;
        for (int pose = 0; pose < 400; ++pose)
        {
            // Ten poses at each speed, wrapped into the clip's 60 frames.
            frame = fmodf(frame + kFrames[pose / 10 % 8] + 60.0f, 60.0f);
            float time = frame / 30.0f;
            float fa[4];
            float fb[4];
            same = same && maniClip_Sample(&clip, &s_skeleton, time, a) == mani_success &&
                   maniClipCursor_Sample(cursor, &clip, &s_skeleton, time, b) == mani_success &&
                   SameLocals(a, b);
            // The floats after the pose, and now and then of another time.
            float at = pose % 7 == 0 ? 2.0f - time : time;
            same = same && maniClip_SampleFloats(&clip, at, fa, 4, NULL) == mani_success &&
                   maniClipCursor_SampleFloats(cursor, &clip, at, fb, 4, NULL) == mani_success &&
                   memcmp(fa, fb, sizeof fa) == 0;
        }
        CHECK(same, "the same bits at any speed");
    }
}

// Two clips of the same bones and the same decoded floats a sample, split
// otherwise between bones and float tracks, at one address with one
// identity, as a crafted file may have: the cursor must not take the one
// laid out for the other.
static void TestCursorOfAnotherSplit(void)
{
    static uint8_t files[2][65536];
    maniClip clips[2];
    float waves[3][KEYS];
    for (uint32_t i = 0; i < 3; ++i)
    {
        for (uint32_t k = 0; k < KEYS; ++k)
        {
            waves[i][k] = sinf((float)k * 0.7f + (float)i);
        }
    }
    for (uint32_t c = 0; c < 2; ++c)
    {
        maniClipSource source = Source(0.0f);
        maniFloatTrackSource floats[7];
        memcpy(floats, s_floats, 4 * sizeof floats[0]);
        // The hand's translation is keyed in the first clip, three more
        // float tracks in the second.
        uint32_t keys = c == 1 ? KEYS : 1;
        floats[4] = (maniFloatTrackSource){"more0", 5, Linear(waves[0], keys)};
        floats[5] = (maniFloatTrackSource){"more1", 5, Linear(waves[1], keys)};
        floats[6] = (maniFloatTrackSource){"more2", 5, Linear(waves[2], keys)};
        if (c == 1)
        {
            s_tracks[4].translation = Linear(kChestT, 1);
        }
        source.floatTracks = floats;
        source.floatTrackCount = 7;
        BuildFullFrom(&source);
        maniCompressOptions options = maniDefaultCompressOptions();
        CHECK(Compress(&options, NULL) == mani_success, "compresses");
        memcpy(files[c], s_file, s_size);
        CHECK(maniOpenClip(files[c], s_size, &clips[c]).result == mani_success, "opens");
    }
    CHECK(clips[1].animatedFloats == clips[0].animatedFloats + 3 &&
              clips[1].animatedChannels + 1 == clips[0].animatedChannels &&
              maniClip_GetCursorCompactSize(&clips[0]) == maniClip_GetCursorCompactSize(&clips[1]),
          "the same floats, split otherwise");
    size_t size = maniClip_GetCursorSize(&clips[1]);
    CHECK(size >= maniClip_GetCursorSize(&clips[0]) && size <= sizeof s_cursorMemory, "the larger");
    clips[1].identity = clips[0].identity;
    maniPose* played = NULL;
    maniPose* fresh = NULL;
    CHECK(maniInitPose(&s_skeleton, s_poseA, sizeof s_poseA, &played) == mani_success, "pose");
    CHECK(maniInitPose(&s_skeleton, s_poseB, sizeof s_poseB, &fresh) == mani_success, "pose");
    for (uint32_t from = 0; from < 2; ++from)
    {
        maniClipCursor* cursor = NULL;
        memset(s_cursorMemory, 0xA5, sizeof s_cursorMemory);
        CHECK(maniInitClipCursor(s_cursorMemory, size, &cursor) == mani_success, "cursor");
        maniClip view = clips[from];
        CHECK(maniClipCursor_Sample(cursor, &view, &s_skeleton, 0.37f, played) == mani_success,
              "the first");
        view = clips[1 - from];
        CHECK(maniClipCursor_Sample(cursor, &view, &s_skeleton, 0.37f, played) == mani_success &&
                  maniClip_Sample(&view, &s_skeleton, 0.37f, fresh) == mani_success,
              "the second");
        CHECK(SameLocals(played, fresh), "rebound where the split differs");
    }
}

// A random subset of a random clip's bones, its groups filled in part:
// the listed bones as random access samples them, the others left.
static void RandomSubset(const maniClip* clip, uint32_t bones)
{
    maniPose* a = NULL;
    maniPose* b = NULL;
    CHECK(maniInitPose(&s_skeleton, s_poseA, sizeof s_poseA, &a) == mani_success, "pose a");
    CHECK(maniInitPose(&s_skeleton, s_poseB, sizeof s_poseB, &b) == mani_success, "pose b");
    uint32_t list[RANDOM_BONES];
    uint32_t count = 0;
    for (uint32_t bone = 0; bone < bones; ++bone)
    {
        if (Random() < 0.5f)
        {
            list[count++] = bone;
        }
    }
    const maniTransform marker = {{9.0f, 9.0f, 9.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {2.0f, 2.0f, 2.0f}};
    bool right = true;
    for (float t = 0.0f; t < clip->duration; t += 0.071f)
    {
        CHECK(maniClip_Sample(clip, &s_skeleton, t, a) == mani_success, "samples");
        // b of the clip's kind, then marked.
        CHECK(maniClip_Sample(clip, &s_skeleton, 0.0f, b) == mani_success, "kind");
        for (uint32_t bone = 0; bone < bones; ++bone)
        {
            maniPose_SetLocal(b, bone, marker);
        }
        CHECK(maniClip_SampleBones(clip, &s_skeleton, t, list, count, b) == mani_success,
              "random subset");
        uint32_t next = 0;
        for (uint32_t bone = 0; bone < bones; ++bone)
        {
            bool listed = next < count && list[next] == bone;
            next += listed ? 1 : 0;
            maniTransform want = listed ? maniPose_GetLocal(a, bone) : marker;
            maniTransform got = maniPose_GetLocal(b, bone);
            right = right && memcmp(&want, &got, sizeof want) == 0;
        }
    }
    CHECK(right, "a random subset: listed bones as random access, others left");
}

// Random clips through a cursor: one group of bones and two, rests
// turned (not exactly unit in floats) with -0 in their translations,
// constant channels, and rotations turning past w = 0 so samples meet
// on the longer arc, constant rotations; every other clip additive.
static void TestCursorRandom(void)
{
    for (int round = 0; round < 8; ++round)
    {
        uint32_t bones = 2 + (uint32_t)(Random() * (RANDOM_DRAW - 2));
        for (uint32_t b = 0; b < bones; ++b)
        {
            float x = Random() - 0.5f;
            float y = Random() - 0.5f;
            float z = Random() - 0.5f;
            float length = sqrtf(x * x + y * y + z * z) + 1e-3f;
            StoreAxisAngle(s_randomR[b], x / length, y / length, z / length, 6.0f * Random());
        }
        RandomSkeleton(bones);
        for (uint32_t b = 0; b < bones; ++b)
        {
            const float* q = s_randomR[b];
            s_randomBones[b].rest.rotation = (maniQuat){q[0], q[1], q[2], q[3]};
            s_randomBones[b].rest.translation.z =
                b % 3 == 0 ? -0.0f : s_randomBones[b].rest.translation.z;
        }
        maniBuilder* builder = NewBuilder();
        maniSkeletonSource skeleton = {s_randomBones, bones};
        CHECK(maniBuildSkeleton(builder, &skeleton).result == mani_success, "turned skeleton");
        size_t size = 0;
        CHECK(maniBuilder_CopyBuilt(builder, s_skeletonFile, sizeof s_skeletonFile, &size) ==
                  mani_success,
              "copies");
        maniDestroyBuilder(builder);
        CHECK(maniOpenSkeleton(s_skeletonFile, size, &s_skeleton).result == mani_success, "opens");
        uint32_t tracks = 0;
        for (uint32_t b = 0; b < bones; ++b)
        {
            RandomKeys(b);
            float x = Random() - 0.5f;
            float y = Random() - 0.5f;
            float z = Random() - 0.5f;
            float length = sqrtf(x * x + y * y + z * z) + 1e-3f;
            bool still = Random() < 0.25f;
            // A quarter of the rotations held at one turn: constant, and
            // not the rest.
            bool held = Random() < 0.25f;
            for (int k = 0; k < KEYS; ++k)
            {
                StoreAxisAngle(&s_randomR[b][4 * k], x / length, y / length, z / length,
                               held ? 1.3f : 7.0f * sinf(3.0f * s_times[k]));
                for (int c = 0; c < 3 && still; ++c)
                {
                    s_randomT[b][3 * k + c] = s_randomT[b][c];
                }
            }
            bool any = s_randomTracks[b].translation.keyCount +
                           s_randomTracks[b].rotation.keyCount + s_randomTracks[b].scale.keyCount >
                       0;
            s_randomTracks[tracks] = s_randomTracks[b];
            tracks += any ? 1 : 0;
        }
        maniClipSource source = {.skeleton = &s_skeleton,
                                 .boneTracks = s_randomTracks,
                                 .boneTrackCount = tracks,
                                 .sampleRate = 30.0f,
                                 .duration = 0.5f + 1.5f * Random(),
                                 .additive = round % 2 == 0 ? maniAdditiveNone : maniAdditiveRest};
        BuildFullFrom(&source);
        maniCompressOptions options = maniDefaultCompressOptions();
        CHECK(Compress(&options, NULL) == mani_success, "random compresses");
        maniClip packed;
        CHECK(Open(&packed).result == mani_success, "opens");
        // Half the rounds through the smallest cursor, which walks its
        // samples where the full one holds them in groups too.
        maniClipCursor* cursor = NULL;
        size_t memory = round % 4 < 2 ? maniClip_GetCursorSize(&packed)
                                      : maniClip_GetCursorCompactSize(&packed);
        CHECK(memory <= sizeof s_cursorMemory, "cursor size");
        CHECK(maniInitClipCursor(s_cursorMemory, memory, &cursor) == mani_success, "cursor");
        CursorWalk(&packed, cursor);
        RandomSubset(&packed, bones);
    }
    OpenSkeleton();
}

// Constant rotations through both cursors, one leaving out each
// component when compressed: a turn of 2.5 about x, y or z leaves out
// that axis's component, the largest, and a turn of 0.3 leaves out w.
// Each is stored whole, rebuilt and normalized, and the cursor holds it
// as stored.
static float s_turns[4][4];
static const uint32_t kTurnTracks[4] = {1, 2, 3, 5};

static void CompressTurns(maniClip* packed)
{
    StoreAxisAngle(s_turns[0], 1.0f, 0.0f, 0.0f, 2.5f);
    StoreAxisAngle(s_turns[1], 0.0f, 1.0f, 0.0f, 2.5f);
    StoreAxisAngle(s_turns[2], 0.0f, 0.0f, 1.0f, 2.5f);
    StoreAxisAngle(s_turns[3], 0.0f, 1.0f, 0.0f, 0.3f);
    maniClipSource source = Source(1.0f);
    for (int k = 0; k < 4; ++k)
    {
        s_tracks[kTurnTracks[k]].rotation = Linear(s_turns[k], 1);
    }
    BuildFullFrom(&source);
    maniCompressOptions options = maniDefaultCompressOptions();
    CHECK(Compress(&options, NULL) == mani_success, "compresses");
    CHECK(Open(packed).result == mani_success, "opens");
}

static void TestCursorConstantRotations(void)
{
    maniClip packed;
    CompressTurns(&packed);
    // The constants in kind order: the four rotations, in track order.
    const uint8_t* constants = Section(&packed, maniClipTagConstants);
    for (uint32_t k = 0; k < 4; ++k)
    {
        bool near = FormOf(&packed, kTurnTracks[k], 1) == maniClipFormConstant;
        double squared = 0.0;
        for (uint32_t c = 0; c < 4; ++c)
        {
            float v;
            memcpy(&v, constants + 16 * k + 4 * c, sizeof v);
            near = near && fabs((double)v - (double)s_turns[k][c]) <= 1e-4;
            squared += (double)v * (double)v;
        }
        CHECK(near && fabs(squared - 1.0) <= 1e-6, "a constant rotation stored whole");
    }
    for (int compact = 0; compact < 2; ++compact)
    {
        maniClipCursor* cursor = NULL;
        size_t memory =
            compact ? maniClip_GetCursorCompactSize(&packed) : maniClip_GetCursorSize(&packed);
        CHECK(memory <= sizeof s_cursorMemory, "cursor size");
        CHECK(maniInitClipCursor(s_cursorMemory, memory, &cursor) == mani_success, "cursor");
        CursorWalk(&packed, cursor);
    }
}

// Random access's rotations pass the lanes in batches of eight (on a
// vector backend), the last one part full, its unused lanes never
// written: clips rotating every bone of 7, 9 and 15 bones leave a last
// batch of seven, one and seven, played against the cursor, whose held
// groups never batch.
static void TestBatchTails(void)
{
    static const uint32_t kTails[3] = {7, 9, 15};
    for (int i = 0; i < 3; ++i)
    {
        uint32_t bones = kTails[i];
        RandomSkeleton(bones);
        for (uint32_t b = 0; b < bones; ++b)
        {
            RandomKeys(b);
            s_randomTracks[b] = (maniBoneTrackSource){b, kNone, Linear(s_randomR[b], KEYS), kNone};
        }
        maniClipSource source = {.skeleton = &s_skeleton,
                                 .boneTracks = s_randomTracks,
                                 .boneTrackCount = bones,
                                 .sampleRate = 30.0f,
                                 .duration = 1.0f};
        BuildFullFrom(&source);
        maniCompressOptions options = maniDefaultCompressOptions();
        CHECK(Compress(&options, NULL) == mani_success, "rotations compress");
        maniClip packed;
        CHECK(Open(&packed).result == mani_success, "opens");
        maniClipCursor* cursor = NULL;
        CHECK(maniInitClipCursor(s_cursorMemory, maniClip_GetCursorSize(&packed), &cursor) ==
                  mani_success,
              "cursor");
        CursorWalk(&packed, cursor);
    }
    OpenSkeleton();
}

// A clip of no tracks: every bone its rest, bit for bit as the skeleton
// holds it (the identity for an additive clip), on 7, 9 and 12 bones: a
// group of eight turned whole and the bones past it one by one, a
// difference's bones one by one.
static void TestRestFill(void)
{
    static const uint32_t kCounts[3] = {7, 9, 12};
    const maniTransform identity = {
        {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}};
    bool right = true;
    for (int i = 0; i < 6; ++i)
    {
        uint32_t bones = kCounts[i % 3];
        bool additive = i >= 3;
        RandomSkeleton(bones);
        maniClipSource source = {.skeleton = &s_skeleton,
                                 .boneTracks = NULL,
                                 .boneTrackCount = 0,
                                 .sampleRate = 30.0f,
                                 .duration = 0.5f,
                                 .additive = additive ? maniAdditiveRest : maniAdditiveNone};
        BuildFullFrom(&source);
        maniCompressOptions options = maniDefaultCompressOptions();
        CHECK(Compress(&options, NULL) == mani_success, "a clip of rests compresses");
        maniClip packed;
        CHECK(Open(&packed).result == mani_success, "opens");
        maniPose* pose = NULL;
        CHECK(maniInitPose(&s_skeleton, s_poseA, sizeof s_poseA, &pose) == mani_success, "pose");
        CHECK(maniClip_Sample(&packed, &s_skeleton, 0.25f, pose) == mani_success, "samples");
        for (uint32_t bone = 0; bone < bones; ++bone)
        {
            maniTransform want = additive ? identity : maniSkeleton_GetRest(&s_skeleton, bone);
            maniTransform got = maniPose_GetLocal(pose, bone);
            right = right && memcmp(&want, &got, sizeof want) == 0;
        }
    }
    CHECK(right, "a clip of rests samples every bone's rest bits");
    OpenSkeleton();
}

// Some bones sampled: those as the whole clip samples them, every other
// one as it was.
static void SubsetOf(const maniClip* clip)
{
    maniPose* a = NULL;
    maniPose* b = NULL;
    CHECK(maniInitPose(&s_skeleton, s_poseA, sizeof s_poseA, &a) == mani_success, "pose a");
    CHECK(maniInitPose(&s_skeleton, s_poseB, sizeof s_poseB, &b) == mani_success, "pose b");
    // Listed: the spine, the chest (a constant channel and a default
    // one) and the leg.
    static const uint32_t kList[3] = {1, 2, 5};
    const maniTransform marker = {{9.0f, 9.0f, 9.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {2.0f, 2.0f, 2.0f}};
    bool right = true;
    for (float t = 0.0f; t < clip->duration; t += 0.137f)
    {
        CHECK(maniClip_Sample(clip, &s_skeleton, t, a) == mani_success, "samples");
        for (uint32_t bone = 0; bone < 6; ++bone)
        {
            maniPose_SetLocal(b, bone, marker);
        }
        CHECK(maniClip_SampleBones(clip, &s_skeleton, t, kList, 3, b) == mani_success, "subset");
        for (uint32_t bone = 0; bone < 6; ++bone)
        {
            bool listed = bone == 1 || bone == 2 || bone == 5;
            maniTransform want = listed ? maniPose_GetLocal(a, bone) : marker;
            maniTransform got = maniPose_GetLocal(b, bone);
            right = right && memcmp(&want, &got, sizeof want) == 0;
        }
    }
    CHECK(right, "listed bones sampled, others left");
    static const uint32_t kDown[2] = {2, 1};
    static const uint32_t kSame[2] = {2, 2};
    static const uint32_t kPast[1] = {6};
    CHECK(maniClip_SampleBones(clip, &s_skeleton, 0.5f, kDown, 2, b) == mani_errorInvalid,
          "decreasing");
    CHECK(maniClip_SampleBones(clip, &s_skeleton, 0.5f, kSame, 2, b) == mani_errorInvalid,
          "repeated");
    CHECK(maniClip_SampleBones(clip, &s_skeleton, 0.5f, kPast, 1, b) == mani_errorInvalid,
          "past the bones");
    CHECK(maniClip_SampleBones(clip, &s_skeleton, 0.5f, NULL, 1, b) == mani_errorInvalid,
          "no list");
    CHECK(maniClip_SampleBones(clip, &s_skeleton, 0.5f, NULL, 0, b) == mani_success, "none");
    CHECK(maniClip_SampleBones(NULL, &s_skeleton, 0.5f, kList, 3, b) == mani_errorInvalid,
          "no clip");
    // A subset keeps the other bones: never into a difference.
    maniPoseSetKind(b, true);
    CHECK(maniClip_SampleBones(clip, &s_skeleton, 0.5f, kList, 3, b) == mani_errorInvalid,
          "a difference");
    maniTransform got = maniPose_GetLocal(b, 0);
    CHECK(memcmp(&got, &marker, sizeof got) == 0, "refusals leave the pose");
    // A whole sample makes it a pose again.
    CHECK(maniClip_Sample(clip, &s_skeleton, 0.5f, b) == mani_success && !maniPose_IsDifference(b),
          "a whole sample: a pose");
}

static void TestSubsets(void)
{
    BuildFull(0.0f);
    SubsetOf(&s_full);
    maniCompressOptions options = maniDefaultCompressOptions();
    CHECK(Compress(&options, NULL) == mani_success, "compresses");
    maniClip packed;
    CHECK(Open(&packed).result == mani_success, "opens");
    SubsetOf(&packed);
    CHECK(maniClip_GetIdentity(&packed) == maniLoadU64(s_file + 40), "identity");
}

// The test's own shell metric, binary64: each bone's matrix through the
// hierarchy, three points at the shell distance on its axes.
typedef struct Matrix
{
    double m[12];
} Matrix;

static Matrix LocalMatrix(maniTransform t)
{
    double x = (double)t.rotation.x;
    double y = (double)t.rotation.y;
    double z = (double)t.rotation.z;
    double w = (double)t.rotation.w;
    double r[9] = {1 - 2 * (y * y + z * z), 2 * (x * y + w * z),     2 * (x * z - w * y),
                   2 * (x * y - w * z),     1 - 2 * (x * x + z * z), 2 * (y * z + w * x),
                   2 * (x * z + w * y),     2 * (y * z - w * x),     1 - 2 * (x * x + y * y)};
    double s[3] = {(double)t.scale.x, (double)t.scale.y, (double)t.scale.z};
    Matrix out;
    for (int c = 0; c < 9; ++c)
    {
        out.m[c] = r[c] * s[c / 3];
    }
    out.m[9] = (double)t.translation.x;
    out.m[10] = (double)t.translation.y;
    out.m[11] = (double)t.translation.z;
    return out;
}

static Matrix Product(const Matrix* a, const Matrix* b)
{
    Matrix out;
    for (int c = 0; c < 4; ++c)
    {
        for (int k = 0; k < 3; ++k)
        {
            double v = a->m[k] * b->m[3 * c] + a->m[3 + k] * b->m[3 * c + 1] +
                       a->m[6 + k] * b->m[3 * c + 2];
            out.m[3 * c + k] = c == 3 ? v + a->m[9 + k] : v;
        }
    }
    return out;
}

static void PoseMatrices(const maniPose* pose, Matrix* out)
{
    for (uint32_t b = 0; b < maniSkeleton_GetBoneCount(&s_skeleton); ++b)
    {
        Matrix local = LocalMatrix(maniPose_GetLocal(pose, b));
        uint32_t parent = maniSkeleton_GetParent(&s_skeleton, b);
        out[b] = parent == MANI_NO_BONE ? local : Product(&out[parent], &local);
    }
}

static double ShellApart(const Matrix* a, const Matrix* b, double distance)
{
    double worst = 0.0;
    for (int axis = 0; axis < 3; ++axis)
    {
        double squared = 0.0;
        for (int k = 0; k < 3; ++k)
        {
            double d =
                (a->m[3 * axis + k] - b->m[3 * axis + k]) * distance + a->m[9 + k] - b->m[9 + k];
            squared += d * d;
        }
        worst = sqrt(squared) > worst ? sqrt(squared) : worst;
    }
    return worst;
}

// The report's largest shell error, its bone and sample, are what the
// test measures itself at every sample.
static void TestReportMatches(void)
{
    BuildFull(0.0f);
    maniCompressOptions options = maniDefaultCompressOptions();
    maniCompressReport report;
    CHECK(Compress(&options, &report) == mani_success, "compresses");
    maniClip clip;
    CHECK(Open(&clip).result == mani_success, "opens");
    maniPose* a = NULL;
    maniPose* b = NULL;
    CHECK(maniInitPose(&s_skeleton, s_poseA, sizeof s_poseA, &a) == mani_success, "pose a");
    CHECK(maniInitPose(&s_skeleton, s_poseB, sizeof s_poseB, &b) == mani_success, "pose b");
    Matrix ma[6];
    Matrix mb[6];
    double worst = 0.0;
    uint32_t worstBone = 0;
    uint32_t worstSample = 0;
    for (uint32_t k = 0; k < maniClip_GetSampleCount(&clip); ++k)
    {
        maniSampleClipAt(&s_full, &s_skeleton, k, a, NULL);
        maniSampleClipAt(&clip, &s_skeleton, k, b, NULL);
        PoseMatrices(a, ma);
        PoseMatrices(b, mb);
        for (uint32_t bone = 0; bone < 6; ++bone)
        {
            double e = ShellApart(&ma[bone], &mb[bone], (double)options.shellDistance);
            if (e > worst)
            {
                worst = e;
                worstBone = bone;
                worstSample = k;
            }
        }
    }
    CHECK(fabs(worst - report.shellError) <= 1e-15, "the report's error is the test's");
    CHECK(worstBone == report.shellBone && worstSample == report.shellSample, "and where");
}

// The codec alone: packing at the top of 23 bits (v * max + 0.5 rounds
// past max in binary32), segment ranges around every k / 255 covering
// their values within [0, 1], rotations rebuilt from each dropped
// component, and normalization's guard.
static bool RangeCovers(float low, float high)
{
    uint8_t q = 0;
    uint8_t e = 0;
    maniCodecSegmentRange(low, high, &q, &e);
    float top = maniCodecRangeByte(q) + maniCodecRangeByte(e);
    return maniCodecRangeByte(q) <= low && (top >= high || q + e == 255) && q + e <= 255;
}

static void TestCodec(void)
{
    CHECK(maniCodecPack(1.0f, 23) == 8388607u, "1 on 23 bits");
    CHECK(maniCodecPack(1.0f, 8) == 255u && maniCodecPack(0.0f, 8) == 0u, "the ends");
    CHECK(maniCodecPack(2.0f, 4) == 15u && maniCodecPack(-1.0f, 4) == 0u, "clamped");
    bool covers = true;
    for (int k = 0; k <= 255; ++k)
    {
        float v = (float)k / 255.0f;
        const float near[5] = {nextafterf(nextafterf(v, 0.0f), 0.0f), nextafterf(v, 0.0f), v,
                               nextafterf(v, 1.0f), nextafterf(nextafterf(v, 1.0f), 1.0f)};
        for (int i = 0; i < 5; ++i)
        {
            float low = near[i] < 0.0f ? 0.0f : near[i];
            covers = covers && RangeCovers(low, low) && RangeCovers(low, 1.0f) &&
                     RangeCovers(0.0f, low > 1.0f ? 1.0f : low) &&
                     RangeCovers(low, low + 0.3f > 1.0f ? 1.0f : low + 0.3f);
        }
    }
    CHECK(covers, "segment ranges cover their values");
    // The extent is the smallest byte that covers: a ceiling of the
    // product gives a step more at 0x1.818184p-7 and 125 more values.
    const float tight[3] = {0x1.818184p-7f, 0x1.818184p-6f, 0x1.c1c1c4p-6f};
    bool least = true;
    for (int i = 0; i < 3; ++i)
    {
        uint8_t q = 0;
        uint8_t e = 0;
        maniCodecSegmentRange(0.0f, tight[i], &q, &e);
        least = least && maniCodecRangeByte(e) >= tight[i] &&
                maniCodecRangeByte((uint8_t)(e - 1)) < tight[i];
    }
    CHECK(least, "the smallest extent byte");
    const float kept[3] = {0.1f, 0.2f, 0.3f};
    float r = maniCodecRebuild(0.1f, 0.2f, 0.3f);
    const float want[4][4] = {
        {r, 0.1f, 0.2f, 0.3f}, {0.1f, r, 0.2f, 0.3f}, {0.1f, 0.2f, r, 0.3f}, {0.1f, 0.2f, 0.3f, r}};
    bool rebuilt = true;
    for (uint32_t d = 0; d < 4; ++d)
    {
        float q[4];
        maniCodecRotation(kept, d, q);
        rebuilt = rebuilt && memcmp(q, want[d], sizeof q) == 0;
    }
    CHECK(rebuilt, "each dropped component rebuilt in place");
    // Squared past binary32's range, and below its least value: scaled
    // first, each keeps its direction.
    const double half = sqrt(0.5);
    float huge[4] = {3e38f, 3e38f, 0.0f, 0.0f};
    maniCodecNormalize(huge);
    CHECK(fabs((double)huge[0] - half) <= 1e-7 && fabs((double)huge[1] - half) <= 1e-7 &&
              huge[2] == 0.0f && huge[3] == 0.0f,
          "past binary32's range: its direction");
    float tiny[4] = {0.0f, 0.0f, 0x1p-81f, -0x1p-81f};
    maniCodecNormalize(tiny);
    CHECK(tiny[0] == 0.0f && tiny[1] == 0.0f && fabs((double)tiny[2] - half) <= 1e-7 &&
              fabs((double)tiny[3] + half) <= 1e-7,
          "below binary32's least value: its direction");
    float nan[4] = {NAN, 1.0f, 0.0f, 0.0f};
    maniCodecNormalize(nan);
    CHECK(nan[0] == 0.0f && nan[1] == 0.0f && nan[3] == 1.0f, "not finite: the identity");
    float zero[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    maniCodecNormalize(zero);
    CHECK(zero[3] == 1.0f, "zero: the identity");
}

// An additive clip compressed: its report is the test's own measure of
// the rest plus each difference, within the precision; channels at the
// rest fold to the identity difference.

static void AdditiveCompressed(float precision)
{
    maniClipSource source = Source(0.0f);
    source.additive = maniAdditiveRest;
    BuildFullFrom(&source);
    maniCompressOptions options = maniDefaultCompressOptions();
    options.precision = precision;
    maniCompressReport report;
    CHECK(Compress(&options, &report) == mani_success, "compresses");
    maniClip clip;
    CHECK(Open(&clip).result == mani_success, "opens");
    CHECK(maniClip_GetAdditiveBasis(&clip) == maniAdditiveRest, "keeps the basis");
    static _Alignas(32) uint8_t restMemory[2][8192];
    maniPose* a = NULL;
    maniPose* b = NULL;
    maniPose* ra = NULL;
    maniPose* rb = NULL;
    CHECK(maniInitPose(&s_skeleton, s_poseA, sizeof s_poseA, &a) == mani_success, "pose a");
    CHECK(maniInitPose(&s_skeleton, s_poseB, sizeof s_poseB, &b) == mani_success, "pose b");
    CHECK(maniInitPose(&s_skeleton, restMemory[0], sizeof restMemory[0], &ra) == mani_success,
          "rest a");
    CHECK(maniInitPose(&s_skeleton, restMemory[1], sizeof restMemory[1], &rb) == mani_success,
          "rest b");
    Matrix ma[6];
    Matrix mb[6];
    double worst = 0.0;
    for (uint32_t k = 0; k < maniClip_GetSampleCount(&clip); ++k)
    {
        maniSampleClipAt(&s_full, &s_skeleton, k, a, NULL);
        maniSampleClipAt(&clip, &s_skeleton, k, b, NULL);
        CHECK(maniPose_SetRest(ra, &s_skeleton) == mani_success &&
                  maniPose_SetRest(rb, &s_skeleton) == mani_success,
              "rests");
        maniBlendLayer la = {a, 1.0f, NULL};
        maniBlendLayer lb = {b, 1.0f, NULL};
        CHECK(maniPose_AddLayers(ra, &s_skeleton, &la, 1) == mani_success &&
                  maniPose_AddLayers(rb, &s_skeleton, &lb, 1) == mani_success,
              "adds");
        PoseMatrices(ra, ma);
        PoseMatrices(rb, mb);
        for (uint32_t bone = 0; bone < 6; ++bone)
        {
            double e = ShellApart(&ma[bone], &mb[bone], (double)options.shellDistance);
            worst = e > worst ? e : worst;
        }
    }
    CHECK(worst <= (double)options.precision, "within the precision on the rest");
    CHECK(fabs(worst - report.shellError) <= 1e-12, "the report is the test's measure");
    // Channels without keys decode as the identity difference.
    maniTransform spine = maniPose_GetLocal(b, 1);
    maniTransform root = maniPose_GetLocal(b, 0);
    maniTransform hand = maniPose_GetLocal(b, 4);
    CHECK(spine.translation.x == 0.0f && spine.translation.y == 0.0f && root.scale.x == 1.0f &&
              root.scale.z == 1.0f && hand.rotation.w == 1.0f && hand.rotation.x == 0.0f,
          "no keys: the identity");
}

// At the default precision and a tight one (the dominant shells grow by
// the children's reach on the rest, not by their differences); and a
// channel at its rest folds to the identity difference, the default.
static const float kChestRestT[3] = {0.0f, 0.3f, 0.0f};

static void TestAdditiveCompressed(void)
{
    AdditiveCompressed(0.0001f);
    AdditiveCompressed(0.00001f);
    maniClipSource source = Source(0.0f);
    source.additive = maniAdditiveRest;
    s_tracks[2].translation = Linear(kChestRestT, 1);
    BuildFullFrom(&source);
    maniCompressOptions options = maniDefaultCompressOptions();
    CHECK(Compress(&options, NULL) == mani_success, "compresses");
    maniClip clip;
    CHECK(Open(&clip).result == mani_success, "opens");
    CHECK(FormOf(&clip, 2, 0) == maniClipFormDefault, "a translation at its rest: the default");
}

// Per-bone precisions, tight near the root and loose at the leaves: each
// bone within its own, though its dominant shell carries a leaf's.
static void TestBonePrecisions(void)
{
    BuildFull(0.0f);
    const float precisions[6] = {1e-5f, 1e-5f, 1e-5f, 1e-3f, 1e-3f, 1e-3f};
    maniCompressOptions options = maniDefaultCompressOptions();
    options.bonePrecisions = precisions;
    CHECK(Compress(&options, NULL) == mani_success, "compresses");
    maniClip clip;
    CHECK(Open(&clip).result == mani_success, "opens");
    maniPose* a = NULL;
    maniPose* b = NULL;
    CHECK(maniInitPose(&s_skeleton, s_poseA, sizeof s_poseA, &a) == mani_success, "pose a");
    CHECK(maniInitPose(&s_skeleton, s_poseB, sizeof s_poseB, &b) == mani_success, "pose b");
    Matrix ma[6];
    Matrix mb[6];
    bool within = true;
    for (uint32_t k = 0; k < maniClip_GetSampleCount(&clip); ++k)
    {
        maniSampleClipAt(&s_full, &s_skeleton, k, a, NULL);
        maniSampleClipAt(&clip, &s_skeleton, k, b, NULL);
        PoseMatrices(a, ma);
        PoseMatrices(b, mb);
        for (uint32_t bone = 0; bone < 6; ++bone)
        {
            double e = ShellApart(&ma[bone], &mb[bone], (double)options.shellDistance);
            within = within && e <= (double)precisions[bone];
        }
    }
    CHECK(within, "every bone within its own precision");
}

static void TestSameBytes(void)
{
    BuildFull(0.0f);
    maniCompressOptions options = maniDefaultCompressOptions();
    CHECK(Compress(&options, NULL) == mani_success, "compresses");
    static uint8_t first[65536];
    size_t firstSize = s_size;
    memcpy(first, s_file, s_size);
    CHECK(Compress(&options, NULL) == mani_success, "again");
    CHECK(s_size == firstSize && memcmp(first, s_file, s_size) == 0, "the same bytes");
    // A coarser precision makes a smaller file.
    options.precision = 0.01f;
    CHECK(Compress(&options, NULL) == mani_success, "coarse");
    CHECK(s_size < firstSize, "coarser is smaller");
}

static void TestMisuse(void)
{
    BuildFull(0.0f);
    maniBuilder* builder = NewBuilder();
    maniCompressOptions o = maniDefaultCompressOptions();
    CHECK(maniCompressClip(NULL, &s_full, &s_skeleton, &o, NULL) == mani_errorInvalid, "builder");
    maniCompressReport report;
    Fill(&report, sizeof report);
    CHECK(maniCompressClip(NULL, &s_full, &s_skeleton, &o, &report) == mani_errorInvalid &&
              Cleared(&report, sizeof report),
          "no builder: the report cleared");
    CHECK(maniCompressClip(builder, NULL, &s_skeleton, &o, NULL) == mani_errorInvalid, "clip");
    Fill(&report, sizeof report);
    CHECK(maniCompressClip(builder, &s_full, NULL, &o, &report) == mani_errorInvalid &&
              Cleared(&report, sizeof report),
          "skeleton: the report cleared");
    CHECK(maniCompressClip(builder, &s_full, &s_skeleton, NULL, NULL) == mani_errorInvalid,
          "options");
    const float bad[4] = {0.0f, -1.0f, NAN, INFINITY};
    for (int i = 0; i < 4; ++i)
    {
        maniCompressOptions b = o;
        b.precision = bad[i];
        CHECK(maniCompressClip(builder, &s_full, &s_skeleton, &b, NULL) == mani_errorInvalid,
              "precision");
        b = o;
        b.shellDistance = bad[i];
        CHECK(maniCompressClip(builder, &s_full, &s_skeleton, &b, NULL) == mani_errorInvalid,
              "shell distance");
        b = o;
        b.floatPrecision = bad[i];
        CHECK(maniCompressClip(builder, &s_full, &s_skeleton, &b, NULL) == mani_errorInvalid,
              "float precision");
    }
    float perBone[6] = {1e-4f, 1e-4f, 1e-4f, 1e-4f, 1e-4f, 0.0f};
    float perFloat[4] = {1e-5f, 1e-5f, 1e-5f, NAN};
    maniCompressOptions b = o;
    b.bonePrecisions = perBone;
    CHECK(maniCompressClip(builder, &s_full, &s_skeleton, &b, NULL) == mani_errorInvalid,
          "a bone's precision");
    b = o;
    b.boneShellDistances = perBone;
    CHECK(maniCompressClip(builder, &s_full, &s_skeleton, &b, NULL) == mani_errorInvalid,
          "a bone's shell distance");
    b = o;
    b.floatPrecisions = perFloat;
    CHECK(maniCompressClip(builder, &s_full, &s_skeleton, &b, NULL) == mani_errorInvalid,
          "a float track's precision");
    CHECK(maniBuilder_GetMisuse(builder) == 18, "a bad argument counts a misuse");
    CHECK(Compress(&o, NULL) == mani_success, "compresses");
    maniClip packed;
    CHECK(Open(&packed).result == mani_success, "opens");
    CHECK(maniCompressClip(builder, &packed, &s_skeleton, &o, NULL) == mani_errorInvalid,
          "a compressed clip");
    maniClip other = s_full;
    other.skeletonIdentity ^= 1;
    CHECK(maniCompressClip(builder, &other, &s_skeleton, &o, NULL) == mani_errorInvalid,
          "another skeleton's clip");
    CHECK(maniBuilder_GetMisuse(builder) == 18, "a clip's own state counts no misuse");
    maniDestroyBuilder(builder);
}

static void Rehash(void)
{
    maniStoreU64(s_file + 32, maniHashBytes(MANI_HASH_INIT, s_file + MANI_CONTAINER_HEADER_SIZE,
                                            s_size - MANI_CONTAINER_HEADER_SIZE));
}

// A section's table entry by tag (empty ones are left out), or 0.
static uint64_t EntryOf(uint32_t tag)
{
    for (uint32_t i = 0; i < maniLoadU32(s_file + 12); ++i)
    {
        if (maniLoadU32(s_file + MANI_CONTAINER_HEADER_SIZE + 24 * (uint64_t)i) == tag)
        {
            return MANI_CONTAINER_HEADER_SIZE + 24 * (uint64_t)i;
        }
    }
    return 0;
}

static uint64_t SectionAt(uint32_t tag)
{
    return maniLoadU64(s_file + EntryOf(tag) + 8);
}

// The clip's identity made right after an edit that should open.
static void Reidentify(void)
{
    const uint8_t* sections[MANI_CLIP_COMPRESSED_SECTIONS];
    uint64_t sizes[MANI_CLIP_COMPRESSED_SECTIONS];
    for (uint32_t i = 0; i < MANI_CLIP_COMPRESSED_SECTIONS; ++i)
    {
        uint64_t entry = EntryOf(i + 1);
        sections[i] = s_file + (entry != 0 ? SectionAt(i + 1) : 0);
        sizes[i] = entry != 0 ? maniLoadU64(s_file + entry + 16) : 0;
    }
    maniStoreU64(s_file + 40,
                 maniClipComputeIdentity(sections, sizes, MANI_CLIP_COMPRESSED_SECTIONS));
}

static void Reset(void)
{
    maniCompressOptions options = maniDefaultCompressOptions();
    CHECK(Compress(&options, NULL) == mani_success, "compresses");
}

static void ExpectFormat(uint64_t offset, const char* what)
{
    Rehash();
    maniClip clip;
    maniFileResult r = Open(&clip);
    CHECK(r.result == mani_errorFormat && r.offset == offset, what);
    if (r.offset != offset)
    {
        printf("  %s: %llu, expected %llu\n", what, (unsigned long long)r.offset,
               (unsigned long long)offset);
    }
    Reset();
}

static void StoreF32(uint64_t at, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof bits);
    maniStoreU32(s_file + at, bits);
}

static void TestOpenRefusals(void)
{
    BuildFull(0.0f);
    Reset();
    uint64_t forms = SectionAt(maniClipTagForms);
    uint64_t constants = SectionAt(maniClipTagConstants);
    uint64_t ranges = SectionAt(maniClipTagRanges);
    uint64_t table = SectionAt(maniClipTagSegments);
    uint64_t data = SectionAt(maniClipTagSegmentData);
    // The table: empty sections left out, so a compressed clip has no
    // samples sections; tags past 18 and compressed sections in a
    // full-precision clip refused.
    uint32_t count = maniLoadU32(s_file + 12);
    CHECK(EntryOf(maniClipTagSamples) == 0 && EntryOf(maniClipTagFloatSamples) == 0,
          "no empty sections");
    // A tag past 18 is a later writer's.
    uint64_t last = MANI_CONTAINER_HEADER_SIZE + 24 * (uint64_t)(count - 1);
    uint32_t lastTag = maniLoadU32(s_file + last);
    maniStoreU32(s_file + last, 19);
    Rehash();
    maniClip later;
    maniFileResult laterResult = Open(&later);
    CHECK(laterResult.result == mani_errorVersion && laterResult.offset == last, "a tag past 18");
    maniStoreU32(s_file + last, lastTag);
    // No segments: full precision.
    maniStoreU32(s_file + SectionAt(maniClipTagHeader) + 48, 0);
    ExpectFormat(EntryOf(maniClipTagForms) + 16, "compressed sections at full precision");
    // Six tracks: a byte a bitset, the rotation's (animated: root, spine,
    // arm, leg), the translation's (constant: chest; animated: root,
    // hand), the scale's; then four float forms.
    CHECK(s_file[forms + 1] == 0x2B && s_file[forms + 2] == 0x04 && s_file[forms + 3] == 0x11,
          "the bitsets");
    s_file[forms + 4] |= 0x04;
    ExpectFormat(forms + 4, "a form for an absent channel");
    s_file[forms + 0] |= 0x80;
    ExpectFormat(forms + 0, "a track past the last");
    s_file[forms + 0] |= 0x01;
    ExpectFormat(forms + 1, "a channel both constant and animated");
    // The lanes after the four float forms: the animated rotations' bones
    // (root, spine, arm, leg), the constant translation's (chest), the
    // animated translations' (root, hand); then one byte of dropped
    // components.
    CHECK(maniLoadU16(s_file + forms + 12) == 1 && maniLoadU16(s_file + forms + 18) == 2 &&
              maniLoadU16(s_file + forms + 22) == 4,
          "the lanes");
    maniStoreU16(s_file + forms + 12, 0);
    ExpectFormat(forms + 12, "an animated lane not its track's bone");
    maniStoreU16(s_file + forms + 18, 3);
    ExpectFormat(forms + 18, "a constant lane not its track's bone");
    maniStoreU16(s_file + forms + 22, 0x0104);
    ExpectFormat(forms + 22, "a lane past the bones");
    s_file[forms + FloatFormAt(6, 0)] = maniClipFormDefault;
    ExpectFormat(forms + FloatFormAt(6, 0), "a default float track");
    StoreF32(constants, NAN);
    ExpectFormat(constants, "a constant not finite");
    // The ranges in blocks: the four rotations' (96 bytes), the two
    // translations' (48), the three animated floats' (24).
    StoreF32(ranges, INFINITY);
    ExpectFormat(ranges, "a minimum not finite");
    StoreF32(ranges + maniClipRangeAt(4, 3, 0, 0, 1), -1.0f);
    ExpectFormat(ranges + 48, "a negative extent");
    StoreF32(ranges + 144 + maniClipRangeAt(3, 1, 0, 0, 1), -1.0f);
    ExpectFormat(ranges + 156, "a float track's negative extent");
    StoreF32(ranges + maniClipRangeAt(4, 3, 1, 0, 0), -1.5f);
    ExpectFormat(ranges + 4, "a rotation's minimum below -1");
    StoreF32(ranges + maniClipRangeAt(4, 3, 0, 1, 1), 2.5f);
    ExpectFormat(ranges + 64, "a rotation's extent past 2");
    StoreF32(ranges + 96 + maniClipRangeAt(2, 3, 0, 1, 0), 3e38f);
    StoreF32(ranges + 96 + maniClipRangeAt(2, 3, 0, 1, 1), 3e38f);
    ExpectFormat(ranges + 128, "a range's top not finite");
    // The root rotation's first segment range: minimum and extent bytes.
    s_file[data + 9] = 199;
    s_file[data + 12] = 56;
    Rehash();
    maniClip clip;
    Reidentify();
    Rehash();
    CHECK(Open(&clip).result == mani_success, "a range of 255 in all");
    s_file[data + 12] = 57;
    ExpectFormat(data + 12, "a segment range past 1");
    maniStoreU32(s_file + table, 1);
    ExpectFormat(table, "the first segment not at 0");
    maniStoreU32(s_file + table + 20 + 4, 0);
    ExpectFormat(table + 24, "an empty segment");
    maniStoreU32(s_file + table + 60 + 4, 16);
    ExpectFormat(table + 64, "past the samples");
    maniStoreU32(s_file + table + 40 + 8, 0);
    ExpectFormat(table + 48, "an offset not after the last");
    maniStoreU32(s_file + table + 12, 1);
    ExpectFormat(table + 12, "channel bits");
    maniStoreU32(s_file + table + 16, 1);
    ExpectFormat(table + 16, "float bits");
    s_file[data] = 25;
    ExpectFormat(table + 8, "a rate past the table");
}

// The compressed file rebuilt with one section grown by `extra` zero
// bytes, or with an empty section of an absent tag put in the table; the
// identity and the payload hash made right.
static _Alignas(16) uint8_t s_old[65536];
static uint8_t s_grown[65536];

static void Rebuild(uint32_t tag, uint32_t extra)
{
    memcpy(s_old, s_file, s_size);
    maniSectionSource table[MANI_CLIP_COMPRESSED_SECTIONS];
    const uint8_t* sections[MANI_CLIP_COMPRESSED_SECTIONS];
    uint64_t sizes[MANI_CLIP_COMPRESSED_SECTIONS];
    uint32_t count = 0;
    for (uint32_t t = 1; t <= MANI_CLIP_COMPRESSED_SECTIONS; ++t)
    {
        uint64_t entry = EntryOf(t);
        const uint8_t* data = entry != 0 ? s_old + maniLoadU64(s_old + entry + 8) : s_old;
        uint64_t size = entry != 0 ? maniLoadU64(s_old + entry + 16) : 0;
        if (t == tag && size > 0)
        {
            memset(s_grown, 0, sizeof s_grown);
            memcpy(s_grown, data, (size_t)size);
            data = s_grown;
            size += extra;
        }
        sections[t - 1] = data;
        sizes[t - 1] = size;
        if (size > 0 || t == tag)
        {
            table[count++] = (maniSectionSource){t, data, size};
        }
    }
    uint64_t fileSize = 0;
    CHECK(maniContainerSize(table, count, &fileSize) && fileSize <= sizeof s_file, "rebuilt");
    maniWriteContainer(s_file, maniKindClip, MANI_CLIP_FORMAT_VERSION,
                       maniClipComputeIdentity(sections, sizes, MANI_CLIP_COMPRESSED_SECTIONS),
                       table, count);
    s_size = (size_t)fileSize;
}

// Sections larger than their counts make them, a present empty section,
// the last segment a sample short, a raw value NaN.
static void TestTableRefusals(void)
{
    BuildFull(0.0f);
    Reset();
    const uint32_t grown[3] = {maniClipTagForms, maniClipTagRanges, maniClipTagSegmentData};
    for (uint32_t i = 0; i < 3; ++i)
    {
        Rebuild(grown[i], 16);
        ExpectFormat(EntryOf(grown[i]) + 16, "a section past its size");
    }
    Rebuild(maniClipTagSamples, 0);
    ExpectFormat(EntryOf(maniClipTagSamples) + 16, "an empty section in the table");
    uint64_t table = SectionAt(maniClipTagSegments);
    uint64_t last = table + 20 * 3;
    maniStoreU32(s_file + last + 4, maniLoadU32(s_file + last + 4) - 1);
    ExpectFormat(table, "the segments a sample short");
    // The first raw sub-track's first component at segment 0, sample 0.
    maniClip clip;
    CHECK(Open(&clip).result == mani_success, "opens");
    uint32_t n = clip.animatedChannels + clip.animatedFloats;
    uint64_t data = SectionAt(maniClipTagSegmentData);
    const uint8_t* rates = s_file + data + maniLoadU32(s_file + table + 8);
    uint64_t head = n + 6 * (uint64_t)clip.animatedChannels + 2 * (uint64_t)clip.animatedFloats;
    uint64_t bit = 0;
    uint32_t j = 0;
    while (j < n && rates[j] != 24)
    {
        bit += (j < clip.animatedChannels ? 3u : 1u) * (rates[j] == 0 ? 0u : rates[j]);
        ++j;
    }
    CHECK(j < n, "a raw sub-track");
    uint8_t* stream = s_file + data + maniLoadU32(s_file + table + 8) + head;
    for (uint32_t b = 0; b < 32; ++b)
    {
        uint64_t at = bit + b;
        uint8_t mask = (uint8_t)(1u << (at & 7u));
        bool one = ((0x7FC00000u >> b) & 1u) != 0;
        stream[at >> 3] =
            one ? (uint8_t)(stream[at >> 3] | mask) : (uint8_t)(stream[at >> 3] & ~mask);
    }
    ExpectFormat((uint64_t)(stream - s_file) + bit / 8, "a raw value NaN");
}

// A rotation constant over the clip, stored and bounded.
static void TestConstantRotation(void)
{
    static float turn[4];
    StoreAxisAngle(turn, 0.0f, 1.0f, 0.0f, 0.3f);
    maniClipSource source = Source(0.0f);
    s_tracks[2].rotation = Linear(turn, 1);
    BuildFullFrom(&source);
    maniCompressReport report;
    maniCompressOptions options = maniDefaultCompressOptions();
    CHECK(Compress(&options, &report) == mani_success && report.shellError <= 0.0001, "compresses");
    maniClip clip;
    CHECK(Open(&clip).result == mani_success, "opens");
    CHECK(FormOf(&clip, 2, 1) == maniClipFormConstant, "the chest's rotation constant");
    // The constants in kind order: the chest's rotation's four, then its
    // translation. A rotation not unit is refused at its first float.
    uint64_t constants = SectionAt(maniClipTagConstants);
    StoreF32(constants + 16, 1.5f);
    Reidentify();
    Rehash();
    CHECK(Open(&clip).result == mani_success, "a translation constant past 1");
    float y;
    memcpy(&y, s_file + constants + 4, sizeof y);
    StoreF32(constants + 4, y * 1.0001f);
    Rehash();
    maniFileResult r = Open(&clip);
    CHECK(r.result == mani_errorFormat && r.offset == constants, "a rotation constant not unit");
}

// With only the root's rotation animated, the dropped fields' one byte
// holds three fields of padding, refused unless clear.
static void TestDroppedPadding(void)
{
    maniClip packed;
    CompressTurns(&packed);
    CHECK(packed.animatedKinds[maniClipKindRotation] == 1, "the root's rotation animated alone");
    uint64_t dropped = SectionAt(maniClipTagForms) + DroppedAt(&packed);
    for (uint32_t field = 1; field < 4; ++field)
    {
        s_file[dropped] ^= (uint8_t)(1u << (2 * field));
        Rehash();
        maniFileResult r = Open(&packed);
        CHECK(r.result == mani_errorFormat && r.offset == dropped, "a padding field not clear");
        s_file[dropped] ^= (uint8_t)(1u << (2 * field));
    }
    Rehash();
    CHECK(Open(&packed).result == mani_success, "opens again");
}

static void TestRateZeroAlone(void)
{
    // One segment has no segment ranges, so rate 0 is refused there.
    BuildFull(0.5f);
    Reset();
    s_file[SectionAt(maniClipTagSegmentData)] = 0;
    ExpectFormat(SectionAt(maniClipTagSegments) + 8, "rate 0 in one segment");
}

// A clip of another format version, compressed or full precision, from
// before the compressed sub-tracks were grouped by kind (2) or from a
// newer library: refused with mani_errorVersion at the version, since a
// reader reads its own version alone. The file is data, not a call's
// mistake, so a builder at hand counts no misuse; recompressing from the
// full clip is what a host does.
static void TestOtherVersions(void)
{
    BuildFull(0.0f);
    Reset();
    static _Alignas(16) uint8_t full[65536];
    memcpy(full, s_fullFile, s_fullSize);
    maniBuilder* builder = NewBuilder();
    maniClip clip;
    const uint16_t versions[3] = {1, 2, MANI_CLIP_FORMAT_VERSION + 1};
    for (uint32_t i = 0; i < 3; ++i)
    {
        maniStoreU16(s_file + 6, versions[i]);
        maniFileResult r = Open(&clip);
        CHECK(r.result == mani_errorVersion && r.offset == 6,
              "a compressed clip of another version");
        maniStoreU16(full + 6, versions[i]);
        r = maniOpenClip(full, s_fullSize, &clip);
        CHECK(r.result == mani_errorVersion && r.offset == 6, "a full clip of another version");
    }
    maniStoreU16(s_file + 6, MANI_CLIP_FORMAT_VERSION);
    maniCompressOptions options = maniDefaultCompressOptions();
    CHECK(Open(&clip).result == mani_success &&
              maniCompressClip(builder, &s_full, &s_skeleton, &options, NULL) == mani_success &&
              maniBuilder_GetMisuse(builder) == 0,
          "recompressed, no misuse counted");
    maniDestroyBuilder(builder);
}

static void TestEveryByteFlip(void)
{
    BuildFull(0.5f);
    Reset();
    maniClip clip;
    for (size_t i = 0; i < s_size; ++i)
    {
        bool isFree = i >= 16 && i < 22;
        s_file[i] ^= 0x20;
        bool opened = Open(&clip).result == mani_success;
        s_file[i] ^= 0x20;
        CHECK(opened == isFree, "byte flip");
    }
}

static void TestPinnedBytes(void)
{
    BuildFull(0.0f);
    Reset();
    memset(s_file + 16, 0, 6);
    uint64_t hash = maniHash64(MANI_HASH_INIT, s_file, (int64_t)s_size);
    CHECK(hash == PINNED_COMPRESSED_HASH, "pinned file");
    if (hash != PINNED_COMPRESSED_HASH)
    {
        printf("compressed hash 0x%016llx\n", (unsigned long long)hash);
    }
}

static int WriteSeed(const char* path)
{
    BuildFull(0.0f);
    Reset();
    FILE* out = fopen(path, "wb");
    if (out == NULL)
    {
        return 1;
    }
    size_t written = fwrite(s_file, 1, s_size, out);
    return fclose(out) == 0 && written == s_size ? 0 : 1;
}

// The same compressed file whatever bytes pad the options.
static void TestPaddingIgnored(void)
{
    BuildFull(0.0f);
    uint8_t* built[2];
    size_t sizes[2];
    for (int k = 0; k < 2; ++k)
    {
        maniCompressOptions options = maniDefaultCompressOptions();
        TEST_PAD(&options, 1, kFieldsCompressOptions, kTestPadPatterns[k]);
        maniBuilder* builder = TestPatternBuilder(kTestPadPatterns[k]);
        CHECK(maniCompressClip(builder, &s_full, &s_skeleton, &options, NULL) == mani_success,
              "compresses padded");
        built[k] = TestCopyBuilt(builder, &sizes[k]);
        maniDestroyBuilder(builder);
    }
    CHECK(TestSameBuilt(built, sizes), "the same bytes under either padding");
}

int main(int argc, char** argv)
{
    FillKeys();
    OpenSkeleton();
    if (argc == 3 && strcmp(argv[1], "--seed") == 0)
    {
        return WriteSeed(argv[2]);
    }
    if (argc == 2 && strcmp(argv[1], "dense") == 0)
    {
        s_precisionRounds = 24;
    }
    TestSegments();
    TestChangedBytes();
    TestKindsTiedToTracks();
    TestOneSegment();
    TestOneSample();
    TestFoldWithinPrecision();
    TestNoRatePasses();
    TestRandomWithinPrecision();
    TestCodec();
    TestReportMatches();
    TestBonePrecisions();
    TestAdditiveCompressed();
    TestCursor();
    TestCursorPassing();
    TestCursorOfAnotherSplit();
    TestCursorRandom();
    TestCursorConstantRotations();
    TestBatchTails();
    TestRestFill();
    TestSubsets();
    TestSameBytes();
    TestMisuse();
    TestOpenRefusals();
    TestRateZeroAlone();
    TestTableRefusals();
    TestConstantRotation();
    TestDroppedPadding();
    TestOtherVersions();
    TestEveryByteFlip();
    TestPinnedBytes();
    TestPaddingIgnored();
    return s_failures == 0 ? 0 : 1;
}
