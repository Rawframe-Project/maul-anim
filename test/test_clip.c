// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Clips: building from glTF's interpolations, opening, sampling (key
// values at key times, Appendix C's formulas at sample times, the rest
// where nothing is animated, clamped times), every refusal of the builder
// and of opening, and the bytes pinned. Run as test_clip --seed <file> it
// writes the fuzz target's seed.

// The seed writer uses fopen, which the Microsoft C library deprecates;
// the request comes before any header that reaches the C library.
#define _CRT_SECURE_NO_WARNINGS

#include "bytes.h"
#include "cleared.h"
#include "clip_file.h"
#include "container.h"
#include "file_tag.h"
#include "negative_kinds.h"
#include "source_padding.h"
#include "test_harness.h"

#include "maul-anim/base.h"
#include "maul-anim/blend.h"
#include "maul-anim/build.h"
#include "maul-anim/clip.h"
#include "maul-anim/pose.h"
#include "maul-anim/rootmotion.h"
#include "maul-anim/skeleton.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

// The clip scene: the sample clip with root motion, sampled at times
// across its loop (local poses, float tracks, root motion), and its file;
// every platform and backend must give this value.
#define PINNED_SCENE_HASH 0xb95ea14a5b7a799eull

static _Alignas(16) uint8_t s_skeletonFile[4096];
static _Alignas(16) uint8_t s_file[65536];
static size_t s_size;
static _Alignas(32) uint8_t s_poseMemory[4096];
static maniSkeleton s_skeleton;

#define BONE(n, p)                                                                                 \
    {                                                                                              \
        n, sizeof(n) - 1, p,                                                                       \
        {                                                                                          \
            {0.5f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}                       \
        }                                                                                          \
    }

static const maniBoneSource kBones[4] = {BONE("root", -1), BONE("a", 0), BONE("b", 1),
                                         BONE("c", 0)};

// Bone 1: translation, linear, keys at 0, 0.5 and 1.
static const float kLinearTimes[3] = {0.0f, 0.5f, 1.0f};
static const float kLinearValues[9] = {0, 0, 0, 1, 2, 3, 3, 2, 1};
// Bone 2: rotation about z from 0 to 90 degrees, linear (a slerp).
static const float kTurnTimes[2] = {0.0f, 1.0f};
static const float kTurnValues[8] = {0, 0, 0, 1, 0, 0, 0.70710677f, 0.70710677f};
// Bone 2: scale, a cubic spline: in-tangent, value, out-tangent per key.
static const float kCubicTimes[2] = {0.0f, 1.0f};
static const float kCubicValues[18] = {0, 0, 0, 1, 1, 1, 2, 0, -1, 0, 1, 0, 2, 2, 2, 0, 0, 0};
// Bone 0: translation, step.
static const float kStepTimes[2] = {0.0f, 0.55f};
static const float kStepValues[6] = {0, 0, 0, 0, 5, 0};

static const maniChannelSource kNone = {NULL, NULL, 0, maniInterpolationLinear};

static maniBoneTrackSource s_tracks[3];

// Float tracks: a linear ramp, a step and a cubic spline.
static const float kRampTimes[2] = {0.0f, 1.0f};
static const float kRampValues[2] = {0.0f, 2.0f};
static const float kGateTimes[2] = {0.0f, 0.3f};
static const float kGateValues[2] = {1.0f, 0.0f};
static const float kWaveTimes[2] = {0.0f, 1.0f};
static const float kWaveValues[6] = {0, 0, 4, 0, 1, 0};
static const maniFloatTrackSource s_floats[3] = {
    {"ramp", 4, {kRampTimes, kRampValues, 2, maniInterpolationLinear}},
    {"gate", 4, {kGateTimes, kGateValues, 2, maniInterpolationStep}},
    {"wave", 4, {kWaveTimes, kWaveValues, 2, maniInterpolationCubicSpline}},
};
// Discrete tracks.
static const float kFootTimes[3] = {0.0f, 0.4f, 0.8f};
static const int32_t kFootValues[3] = {1, 2, 1};
static const float kStateTimes[1] = {0.25f};
static const int32_t kStateValues[1] = {7};
static const maniDiscreteTrackSource s_discrete[2] = {
    {"foot", 4, 3, kFootTimes, kFootValues},
    {"state", 5, 1, kStateTimes, kStateValues},
};
// Events out of time order, two at one time, one that lasts; markers,
// whose payload and duration are ignored.
static const maniEventSource s_events[4] = {
    {0.5f, 11, "step", 4, 0.0f},
    {0.2f, 12, "breath", 6, 0.5f},
    {0.5f, 13, "sound", 5, 0.0f},
    {1.0f, 14, "end", 3, 0.0f},
};
static const maniEventSource s_markers[2] = {
    {0.4f, 99, "right", 5, 0.25f},
    {0.0f, 0, "left", 4, 0.0f},
};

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
    maniSkeletonSource source = {kBones, 4};
    CHECK(maniBuildSkeleton(builder, &source).result == mani_success, "skeleton builds");
    size_t size = 0;
    CHECK(maniBuilder_CopyBuilt(builder, s_skeletonFile, sizeof s_skeletonFile, &size) ==
              mani_success,
          "copies");
    maniDestroyBuilder(builder);
    CHECK(maniOpenSkeleton(s_skeletonFile, size, &s_skeleton).result == mani_success, "opens");
}

static maniClipSource SampleSource(void)
{
    // Listed out of bone order: the build sorts them.
    s_tracks[0] = (maniBoneTrackSource){
        2, kNone, (maniChannelSource){kTurnTimes, kTurnValues, 2, maniInterpolationLinear},
        (maniChannelSource){kCubicTimes, kCubicValues, 2, maniInterpolationCubicSpline}};
    s_tracks[1] = (maniBoneTrackSource){
        1, (maniChannelSource){kLinearTimes, kLinearValues, 3, maniInterpolationLinear}, kNone,
        kNone};
    s_tracks[2] = (maniBoneTrackSource){
        0, (maniChannelSource){kStepTimes, kStepValues, 2, maniInterpolationStep}, kNone, kNone};
    return (maniClipSource){.skeleton = &s_skeleton,
                            .boneTracks = s_tracks,
                            .floatTracks = s_floats,
                            .discreteTracks = s_discrete,
                            .events = s_events,
                            .markers = s_markers,
                            .boneTrackCount = 3,
                            .floatTrackCount = 3,
                            .discreteTrackCount = 2,
                            .eventCount = 4,
                            .markerCount = 2,
                            .loop = maniLoopRepeat,
                            .sampleRate = 10.0f,
                            .duration = 0.0f};
}

static maniBuildResult BuildFrom(const maniClipSource* source)
{
    maniBuilder* builder = NewBuilder();
    maniBuildResult r = maniBuildClip(builder, source);
    if (r.result == mani_success)
    {
        CHECK(maniBuilder_CopyBuilt(builder, s_file, sizeof s_file, &s_size) == mani_success,
              "copies");
    }
    maniDestroyBuilder(builder);
    return r;
}

static void BuildSample(void)
{
    OpenSkeleton();
    maniClipSource source = SampleSource();
    CHECK(BuildFrom(&source).result == mani_success, "clip builds");
}

static maniFileResult Open(void)
{
    maniClip clip;
    return maniOpenClip(s_file, s_size, &clip);
}

static maniPose* SampleAt(const maniClip* clip, float time)
{
    maniPose* pose = NULL;
    CHECK(maniInitPose(&s_skeleton, s_poseMemory, sizeof s_poseMemory, &pose) == mani_success,
          "pose");
    CHECK(maniClip_Sample(clip, &s_skeleton, time, pose) == mani_success, "samples");
    return pose;
}

static bool Near(float a, double b, double tolerance)
{
    return fabs((double)a - b) <= tolerance;
}

static maniFileResult OpenFile(const void* bytes, size_t size)
{
    maniClip clip;
    return maniOpenClip(bytes, size, &clip);
}

static void TestHeader(void)
{
    BuildSample();
    maniClip clip;
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    CHECK(TestOtherVersionsRefused(s_file, s_size, OpenFile), "another format version refused");
    CHECK(TestPlacementRefused(s_file, s_size, OpenFile), "sections placed as written, or refused");
    maniRootMotionSource none;
    CHECK(TestSectionAbsent(s_file, maniClipTagRootMotion) &&
              !maniClip_GetRootMotionSource(&clip, &none),
          "no root motion: its section absent, read as none");
    // Tags 1 to 18 (file-formats.md).
    CHECK(TestLaterTagRefused(s_file, s_size, OpenFile, 18), "a later writer's tag refused");
    CHECK(maniClip_GetDuration(&clip) == 1.0f, "duration from the last key");
    CHECK(maniClip_GetSampleRate(&clip) == 10.0f, "rate");
    CHECK(maniClip_GetSampleCount(&clip) == 11, "samples");
    CHECK(maniClip_GetLoopPolicy(&clip) == maniLoopRepeat, "loop");
    CHECK(maniClip_GetSkeletonIdentity(&clip) == maniSkeleton_GetIdentity(&s_skeleton), "bound");
}

static void TestLinearAndRest(void)
{
    BuildSample();
    maniClip clip;
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    for (int k = 0; k <= 20; ++k)
    {
        float time = 0.05f * (float)k;
        maniPose* pose = SampleAt(&clip, time);
        maniTransform a = maniPose_GetLocal(pose, 1);
        // Piecewise linear source on a grid that contains its keys: exact
        // up to rounding everywhere.
        double t = (double)time;
        double x = t <= 0.5 ? 2.0 * t : 1.0 + 4.0 * (t - 0.5);
        double z = t <= 0.5 ? 6.0 * t : 3.0 - 4.0 * (t - 0.5);
        CHECK(Near(a.translation.x, x, 2e-6) && Near(a.translation.z, z, 2e-6), "linear");
        CHECK(a.rotation.w == 1.0f && a.scale.x == 1.0f, "rest channels");
        maniTransform c = maniPose_GetLocal(pose, 3);
        CHECK(c.translation.x == 0.5f && c.rotation.w == 1.0f, "an unanimated bone at rest");
    }
}

static void TestSlerpAtSamples(void)
{
    BuildSample();
    maniClip clip;
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    double worstMid = 0.0;
    for (int k = 0; k <= 10; ++k)
    {
        // At sample times, glTF's slerp: a turn of 90 t degrees about z.
        float time = (float)k / 10.0f;
        maniTransform r = maniPose_GetLocal(SampleAt(&clip, time), 2);
        double half = 0.25 * 3.14159265358979323846 * (double)time;
        CHECK(Near(r.rotation.z, sin(half), 2e-7) && Near(r.rotation.w, cos(half), 2e-7),
              "slerp at a sample");
        // Between samples, normalized lerp: close to the slerp.
        float mid = time + 0.05f;
        if (k < 10)
        {
            maniTransform m = maniPose_GetLocal(SampleAt(&clip, mid), 2);
            double h = 0.25 * 3.14159265358979323846 * (double)mid;
            worstMid = fmax(worstMid, fabs((double)m.rotation.z - sin(h)));
        }
    }
    CHECK(worstMid < 1e-4, "nlerp between samples near the slerp");
}

static void TestCubicAtSamples(void)
{
    BuildSample();
    maniClip clip;
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    for (int k = 0; k <= 10; ++k)
    {
        float time = (float)k / 10.0f;
        maniTransform r = maniPose_GetLocal(SampleAt(&clip, time), 2);
        double u = (double)time;
        double h00 = 2 * u * u * u - 3 * u * u + 1;
        double h10 = u * u * u - 2 * u * u + u;
        double h01 = -2 * u * u * u + 3 * u * u;
        double h11 = u * u * u - u * u;
        // v0 (1, 1, 1), out-tangent (2, 0, -1); v1 (2, 2, 2), in-tangent
        // (0, 1, 0); the span is 1.
        double x = h00 * 1 + h10 * 2 + h01 * 2 + h11 * 0;
        double y = h00 * 1 + h10 * 0 + h01 * 2 + h11 * 1;
        double z = h00 * 1 + h10 * -1 + h01 * 2 + h11 * 0;
        CHECK(Near(r.scale.x, x, 1e-6) && Near(r.scale.y, y, 1e-6) && Near(r.scale.z, z, 1e-6),
              "cubic at a sample");
    }
}

static void TestStepAndClamp(void)
{
    BuildSample();
    maniClip clip;
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    // The step key at 0.55 lands between the samples at 0.5 and 0.6:
    // sample 0.5 holds 0, sample 0.6 holds 5.
    CHECK(maniPose_GetLocal(SampleAt(&clip, 0.5f), 0).translation.y == 0.0f, "before the step");
    CHECK(maniPose_GetLocal(SampleAt(&clip, 0.6f), 0).translation.y == 5.0f, "after the step");
    maniTransform before = maniPose_GetLocal(SampleAt(&clip, 0.0f), 1);
    maniTransform early = maniPose_GetLocal(SampleAt(&clip, -3.0f), 1);
    maniTransform nan = maniPose_GetLocal(SampleAt(&clip, NAN), 1);
    CHECK(memcmp(&before, &early, sizeof before) == 0, "clamped below");
    CHECK(memcmp(&before, &nan, sizeof before) == 0, "NaN is 0");
    maniTransform end = maniPose_GetLocal(SampleAt(&clip, 1.0f), 1);
    maniTransform late = maniPose_GetLocal(SampleAt(&clip, 9.0f), 1);
    CHECK(memcmp(&end, &late, sizeof end) == 0, "clamped above");
    CHECK(end.translation.x == 3.0f && end.translation.z == 1.0f, "the last key");
}

// floor(t * rate) can round up past t: at 25 per second 3.87999988f
// lands on sample 97 at 3.88000011f, a factor just below 0 that must not
// extrapolate.
static void TestFactorClamped(void)
{
    OpenSkeleton();
    static const float times[2] = {0.0f, 4.0f};
    static const float values[6] = {0, 0, 0, 100, 0, 0};
    maniBoneTrackSource track = {1, (maniChannelSource){times, values, 2, maniInterpolationLinear},
                                 kNone, kNone};
    maniClipSource source = {
        .skeleton = &s_skeleton, .boneTracks = &track, .boneTrackCount = 1, .sampleRate = 25.0f};
    CHECK(BuildFrom(&source).result == mani_success, "builds");
    maniClip clip;
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    float at = maniPose_GetLocal(SampleAt(&clip, 3.88f), 1).translation.x;
    float before = maniPose_GetLocal(SampleAt(&clip, 3.87999988f), 1).translation.x;
    CHECK(before == at, "no extrapolation below a sample");
}

static void TestDurationAndRate(void)
{
    OpenSkeleton();
    maniClipSource source = SampleSource();
    // Only the bone tracks: the named items reach 1 s.
    source.floatTrackCount = 0;
    source.discreteTrackCount = 0;
    source.eventCount = 0;
    source.markerCount = 0;
    source.duration = 0.95f;
    source.sampleRate = 0.0f;
    CHECK(BuildFrom(&source).result == mani_success, "builds");
    maniClip clip;
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    // 30 per second over 0.95 s: 28.5 intervals, so 29, and 30 samples,
    // the last at 0.95.
    CHECK(maniClip_GetSampleRate(&clip) == 30.0f && maniClip_GetSampleCount(&clip) == 30,
          "default rate");
    maniTransform last = maniPose_GetLocal(SampleAt(&clip, 0.95f), 1);
    CHECK(Near(last.translation.x, 1.0 + 4.0 * 0.45, 2e-6), "the last sample at the duration");

    source.boneTrackCount = 0;
    source.duration = 0.0f;
    CHECK(BuildFrom(&source).result == mani_success, "no tracks");
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    CHECK(maniClip_GetSampleCount(&clip) == 1 && maniClip_GetDuration(&clip) == 0.0f, "one sample");
    maniTransform rest = maniPose_GetLocal(SampleAt(&clip, 0.3f), 1);
    CHECK(rest.translation.x == 0.5f, "every bone at rest");
}

static void TestFloatTracks(void)
{
    BuildSample();
    maniClip clip;
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    CHECK(maniClip_GetFloatTrackCount(&clip) == 3, "three float tracks");
    uint32_t ramp = maniClip_FindFloatTrack(&clip, "ramp", 4);
    uint32_t gate = maniClip_FindFloatTrack(&clip, "gate", 4);
    uint32_t wave = maniClip_FindFloatTrack(&clip, "wave", 4);
    CHECK(ramp != MANI_NO_TRACK && gate != MANI_NO_TRACK && wave != MANI_NO_TRACK, "found");
    CHECK(maniClip_FindFloatTrack(&clip, "foot", 4) == MANI_NO_TRACK, "not a float track");
    size_t length = 0;
    const char* name = maniClip_GetFloatTrackName(&clip, gate, &length);
    CHECK(length == 4 && memcmp(name, "gate", 4) == 0, "its name");
    CHECK(maniClip_GetFloatTrackName(&clip, 3, &length) == NULL && length == 0, "name past");
    float values[3];
    uint32_t count = 0;
    for (int k = 0; k <= 20; ++k)
    {
        float time = 0.05f * (float)k;
        CHECK(maniClip_SampleFloats(&clip, time, values, 3, &count) == mani_success && count == 3,
              "samples");
        CHECK(Near(values[ramp], 2.0 * (double)time, 2e-6), "linear");
        // The step key at 0.3f, a float just past 0.3, lands on the first
        // sample at or after it, 0.4: before it 1, then 0.
        CHECK(values[gate] == (time < 0.39f ? 1.0f : 0.0f), "step held");
    }
    // The spline at its samples: out-tangent 4 from 0, toward 1 with no
    // in-tangent.
    for (int k = 0; k <= 10; ++k)
    {
        float time = (float)k / 10.0f;
        CHECK(maniClip_SampleFloats(&clip, time, values, 3, NULL) == mani_success, "samples");
        double u = (double)time;
        double expected = (u * u * u - 2 * u * u + u) * 4 + (-2 * u * u * u + 3 * u * u);
        CHECK(Near(values[wave], expected, 1e-6), "cubic");
    }
    CHECK(maniClip_SampleFloats(&clip, 0.5f, values, 2, &count) == mani_errorCapacity && count == 3,
          "short array");
    CHECK(maniClip_SampleFloats(&clip, 0.5f, NULL, 1, NULL) == mani_errorInvalid, "null array");
}

static void TestDiscreteTracks(void)
{
    BuildSample();
    maniClip clip;
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    CHECK(maniClip_GetDiscreteTrackCount(&clip) == 2, "two discrete tracks");
    uint32_t foot = maniClip_FindDiscreteTrack(&clip, "foot", 4);
    uint32_t state = maniClip_FindDiscreteTrack(&clip, "state", 5);
    CHECK(foot != MANI_NO_TRACK && state != MANI_NO_TRACK, "found");
    CHECK(maniClip_GetDiscreteValue(&clip, foot, 0.0f) == 1, "first key");
    CHECK(maniClip_GetDiscreteValue(&clip, foot, 0.39f) == 1, "held");
    CHECK(maniClip_GetDiscreteValue(&clip, foot, 0.4f) == 2, "at a key");
    CHECK(maniClip_GetDiscreteValue(&clip, foot, 0.9f) == 1, "after the last");
    CHECK(maniClip_GetDiscreteValue(&clip, state, 0.1f) == 7, "before the first key, the first");
    CHECK(maniClip_GetDiscreteValue(&clip, foot, NAN) == 1, "NaN is 0");
    CHECK(maniClip_GetDiscreteValue(&clip, 2, 0.5f) == 0, "a track past the count");
    size_t length = 0;
    CHECK(maniClip_GetDiscreteTrackName(&clip, state, &length) != NULL && length == 5, "its name");
}

static void TestEventsAndMarkers(void)
{
    BuildSample();
    maniClip clip;
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    CHECK(maniClip_GetEventCount(&clip) == 4 && maniClip_GetMarkerCount(&clip) == 2, "counts");
    // By time, the tie at 0.5 in source order: breath, step, sound, end.
    static const int32_t payloads[4] = {12, 11, 13, 14};
    for (uint32_t i = 0; i < 4; ++i)
    {
        CHECK(maniClip_GetEvent(&clip, i).payload == payloads[i], "in time order");
    }
    maniClipEvent step = maniClip_GetEvent(&clip, 1);
    CHECK(step.time == 0.5f && step.nameLength == 4 && memcmp(step.name, "step", 4) == 0 &&
              step.duration == 0.0f,
          "an event's fields");
    CHECK(maniClip_GetEvent(&clip, 0).duration == 0.5f, "an event that lasts");
    CHECK(maniClip_GetEvent(&clip, 4).name == NULL, "an event past the count");
    uint32_t first = 0;
    uint32_t count = 0;
    maniClip_GetEventRange(&clip, 0.2f, 0.5f, &first, &count);
    CHECK(first == 0 && count == 1, "forward includes from, not to");
    maniClip_GetEventRange(&clip, 0.5f, 1.0f, &first, &count);
    CHECK(first == 1 && count == 2, "forward from the tie");
    maniClip_GetEventRange(&clip, 1.0f, 0.5f, &first, &count);
    CHECK(first == 3 && count == 1, "backward includes from, not to");
    maniClip_GetEventRange(&clip, 0.5f, 0.2f, &first, &count);
    CHECK(first == 1 && count == 2, "backward over the tie");
    maniClip_GetEventRange(&clip, 0.5f, 0.5f, &first, &count);
    CHECK(count == 0, "no move, no events");
    maniClip_GetEventRange(&clip, NAN, 0.5f, &first, &count);
    CHECK(count == 0, "NaN, no events");
    maniClipEvent left = maniClip_GetMarker(&clip, 0);
    maniClipEvent right = maniClip_GetMarker(&clip, 1);
    CHECK(left.time == 0.0f && memcmp(left.name, "left", 4) == 0, "markers by time");
    CHECK(right.time == 0.4f && right.payload == 0 && right.duration == 0.0f,
          "a marker's payload and duration are 0");
}

// Durations of whole frames written in decimal: no near-duplicate last
// sample at any common rate.
static void TestWholeFrameDurations(void)
{
    const float rates[] = {24.0f, 25.0f, 30.0f, 48.0f, 50.0f, 60.0f, 90.0f, 120.0f, 29.97f};
    uint32_t wrong = 0;
    for (size_t r = 0; r < sizeof rates / sizeof rates[0]; ++r)
    {
        for (uint32_t k = 1; k <= 20000; ++k)
        {
            float duration = (float)((double)k / (double)rates[r]);
            uint32_t count = 0;
            if (!maniClipSampleCountFor(duration, rates[r], &count) || count != k + 1)
            {
                ++wrong;
            }
        }
    }
    CHECK(wrong == 0, "whole frames, whole sample counts");
    uint32_t count = 0;
    CHECK(maniClipSampleCountFor(1.0f / 3.0f, 30.0f, &count) && count == 11, "1/3 s at 30");
    CHECK(maniClipSampleCountFor(0.1f, 60.0f, &count) && count == 7, "0.1 s at 60");
    CHECK(maniClipSampleCountFor(0.95f, 30.0f, &count) && count == 30, "a part frame rounds up");
    CHECK(maniClipSampleCountFor(16777215.0f, 1.0f, &count) && count == MANI_MAX_SAMPLES,
          "the most samples");
    CHECK(!maniClipSampleCountFor(16777216.0f, 1.0f, &count), "one past the most");
    // Long durations: a real part frame is never snapped away.
    CHECK(maniClipSampleCountFor(1000000.5f, 1.0f, &count) && count == 1000002,
          "half a frame at a million");
    CHECK(maniClipSampleCountFor(100000.0625f, 1.0f, &count) && count == 100002,
          "a sixteenth of a frame at a hundred thousand");
    // Built and sampled: the last interval is a whole one.
    OpenSkeleton();
    maniClipSource source = SampleSource();
    source.floatTrackCount = 0;
    source.discreteTrackCount = 0;
    source.eventCount = 0;
    source.markerCount = 0;
    source.duration = 0.6f;
    source.sampleRate = 25.0f;
    CHECK(BuildFrom(&source).result == mani_success, "builds");
    maniClip clip;
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    CHECK(maniClip_GetSampleCount(&clip) == 16, "0.6 s at 25: 16 samples, not 17");
}

// The scale channel's Hermite curve (v0 1 1 1, out-tangent 2 0 -1; v1
// 2 2 2, in-tangent 0 1 0) and the wave's (0, out-tangent 4; 1, 0).
static void Hermite(double u, double out[4])
{
    double h00 = 2 * u * u * u - 3 * u * u + 1;
    double h10 = u * u * u - 2 * u * u + u;
    double h01 = -2 * u * u * u + 3 * u * u;
    double h11 = u * u * u - u * u;
    out[0] = h00 + 2 * h10 + 2 * h01;
    out[1] = h00 + 2 * h01 + h11;
    out[2] = h00 - h10 + 2 * h01;
    out[3] = 4 * h10 + h01;
}

// The largest distance halfway between samples from a curve to its chord,
// which is largest there for a cubic.
static void ChordErrors(double rate, double* scaleOut, double* waveOut)
{
    uint32_t n = (uint32_t)rate;
    *scaleOut = 0.0;
    *waveOut = 0.0;
    for (uint32_t k = 0; k < n; ++k)
    {
        double a[4];
        double b[4];
        double m[4];
        Hermite((double)k / rate, a);
        Hermite((double)(k + 1) / rate, b);
        Hermite((double)(float)((k + 0.5) / rate), m);
        double d = 0.0;
        for (int c = 0; c < 3; ++c)
        {
            double e = m[c] - 0.5 * (a[c] + b[c]);
            d += e * e;
        }
        *scaleOut = fmax(*scaleOut, sqrt(d));
        *waveOut = fmax(*waveOut, fabs(m[3] - 0.5 * (a[3] + b[3])));
    }
}

static maniClipReport Report(const maniClipSource* source)
{
    maniClipReport report;
    memset(&report, 0xFF, sizeof report);
    CHECK(BuildFrom(source).result == mani_success, "builds");
    maniClip clip;
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    maniBuilder* builder = NewBuilder();
    CHECK(maniBuilder_MeasureClip(builder, source, &clip, &report) == mani_success, "measures");
    maniDestroyBuilder(builder);
    return report;
}

// One turn of 60 degrees between two samples: a normalized lerp meets the
// arc halfway and strays from it beside that, a quarter of the way by 15
// degrees less the angle it has there.
static void TestArcReport(void)
{
    OpenSkeleton();
    const float times[2] = {0.0f, 1.0f};
    const float turn[8] = {0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.5f, 0.8660254f};
    const maniBoneTrackSource track = {.bone = 0,
                                       .rotation = {times, turn, 2, maniInterpolationLinear}};
    maniClipSource wide = {.skeleton = &s_skeleton,
                           .boneTracks = &track,
                           .boneTrackCount = 1,
                           .sampleRate = 1.0f,
                           .duration = 1.0f};
    maniClipReport arc = Report(&wide);
    double quarter = 3.14159265358979323846 / 12.0 - 2.0 * atan2(0.125, 0.75 + 0.25 * 0.8660254);
    CHECK(fabs(arc.midRotation.error - quarter) < 1e-6, "the arc cut beside the middle");
}

static void TestReport(void)
{
    OpenSkeleton();
    maniClipSource source = SampleSource();
    maniClipReport r = Report(&source);
    // At the samples: binary32 rounding only.
    CHECK(r.sampleTranslation.error < 1e-6 && r.sampleScale.error < 1e-6, "samples stored");
    CHECK(r.sampleRotation.error < 1e-6 && r.sampleFloat.error < 1e-6, "samples stored");
    // Between: the linear translation's keys are on the grid.
    CHECK(r.midTranslation.error < 1e-6, "linear midpoints");
    double scale = 0.0;
    double wave = 0.0;
    ChordErrors(10.0, &scale, &wave);
    CHECK(fabs(r.midScale.error - scale) < 1e-6 && r.midScale.item == 2, "cubic midpoints");
    CHECK(fabs(r.midFloat.error - wave) < 1e-6 && r.midFloat.item == 2, "a float's midpoints");
    CHECK(r.midScale.time > 0.0f && r.midScale.time < 1.0f, "where");
    // Step keys: bone 0's key at 0.55 plays at 0.6; the gate's at 0.3f,
    // a float just past 0.3, at 0.4.
    CHECK(fabs(r.boneStepShift.error - (0.6 - (double)0.55f)) < 1e-12 &&
              r.boneStepShift.item == 0 && r.boneStepShift.time == 0.55f,
          "a bone's step");
    CHECK(fabs(r.floatStepShift.error - (0.4 - (double)0.3f)) < 1e-12 && r.floatStepShift.item == 1,
          "a float's step");
    // Four times the rate: the chord error falls sixteen times.
    source.sampleRate = 40.0f;
    maniClipReport fine = Report(&source);
    ChordErrors(40.0, &scale, &wave);
    CHECK(fabs(fine.midScale.error - scale) < 1e-6, "cubic midpoints at 40");
    CHECK(fine.midScale.error < r.midScale.error / 12.0, "a higher rate, a smaller error");
    CHECK(fine.boneStepShift.error < 0.025 + 1e-6, "steps land closer");

    // Refusals.
    maniClip clip;
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    maniBuilder* builder = NewBuilder();
    maniClipReport report;
    source = SampleSource();
    CHECK(maniBuilder_MeasureClip(builder, &source, &clip, &report) == mani_errorInvalid,
          "another rate");
    source.sampleRate = 40.0f;
    CHECK(maniBuilder_MeasureClip(builder, &source, &clip, &report) == mani_success,
          "the clip's rate");
    source.floatTrackCount = 0;
    CHECK(maniBuilder_MeasureClip(builder, &source, &clip, &report) == mani_success,
          "a source's float tracks may be fewer");
    source = SampleSource();
    source.sampleRate = 40.0f;
    source.loop = 5;
    Fill(&report, sizeof report);
    CHECK(maniBuilder_MeasureClip(builder, &source, &clip, &report) == mani_errorInvalid &&
              Cleared(&report, sizeof report),
          "a source the build refuses: the report cleared");
    Fill(&report, sizeof report);
    CHECK(maniBuilder_MeasureClip(builder, NULL, &clip, &report) == mani_errorInvalid &&
              Cleared(&report, sizeof report),
          "null source: the report cleared");
    Fill(&report, sizeof report);
    CHECK(maniBuilder_MeasureClip(NULL, &source, &clip, &report) == mani_errorInvalid &&
              Cleared(&report, sizeof report),
          "null builder: the report cleared");
    CHECK(maniBuilder_MeasureClip(builder, &source, NULL, &report) == mani_errorInvalid,
          "null clip");
    CHECK(maniBuilder_MeasureClip(builder, &source, &clip, NULL) == mani_errorInvalid,
          "null report");
    CHECK(maniBuilder_GetMisuse(builder) == 3, "misuses");
    CHECK(maniBuilder_MeasureClip(NULL, &source, &clip, &report) == mani_errorInvalid,
          "null builder");
    maniDestroyBuilder(builder);
    // A clip without the source's float tracks.
    source = SampleSource();
    maniClipSource bare = source;
    bare.floatTrackCount = 0;
    CHECK(BuildFrom(&bare).result == mani_success, "builds");
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    builder = NewBuilder();
    CHECK(maniBuilder_MeasureClip(builder, &source, &clip, &report) == mani_errorInvalid,
          "a float track the clip lacks");
    maniDestroyBuilder(builder);
}

// Keys on opposite hemispheres turn the short way; a step to a key
// written with w below 0 is stored on the previous sample's side, which
// the measure sees as no error.
static void TestHemispheres(void)
{
    OpenSkeleton();
    static const float times[2] = {0.0f, 1.0f};
    static const float negated[8] = {0, 0, 0, 1, 0, 0, -0.70710677f, -0.70710677f};
    maniBoneTrackSource track = {
        2, kNone, (maniChannelSource){times, negated, 2, maniInterpolationLinear}, kNone};
    maniClipSource source = {
        .skeleton = &s_skeleton, .boneTracks = &track, .boneTrackCount = 1, .sampleRate = 10.0f};
    CHECK(BuildFrom(&source).result == mani_success, "builds");
    maniClip clip;
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    maniTransform r = maniPose_GetLocal(SampleAt(&clip, 0.5f), 2);
    double half = 0.25 * 3.14159265358979323846 * 0.5;
    CHECK(Near(fabsf(r.rotation.z), sin(half), 2e-7) && Near(fabsf(r.rotation.w), cos(half), 2e-7),
          "the short way");

    static const float steps[8] = {0, 0, 0, 1, 0, 0, -0.38268343f, -0.92387953f};
    track.rotation = (maniChannelSource){times, steps, 2, maniInterpolationStep};
    CHECK(BuildFrom(&source).result == mani_success, "builds");
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    maniTransform last = maniPose_GetLocal(SampleAt(&clip, 1.0f), 2);
    CHECK(last.rotation.w > 0.0f, "kept on the previous sample's side");
    maniBuilder* builder = NewBuilder();
    maniClipReport report;
    CHECK(maniBuilder_MeasureClip(builder, &source, &clip, &report) == mani_success, "measures");
    CHECK(report.sampleRotation.error < 1e-6, "a flipped sign is no error");
    maniDestroyBuilder(builder);
}

// A cubic's tangents scale with the span between keys (Appendix C).
static void TestCubicSpan(void)
{
    OpenSkeleton();
    static const float times[2] = {0.0f, 0.5f};
    static const float values[6] = {0, 0, 0, 2, 1, 0};
    maniFloatTrackSource curve = {"curve", 5, {times, values, 2, maniInterpolationCubicSpline}};
    maniClipSource source = {
        .skeleton = &s_skeleton, .floatTracks = &curve, .floatTrackCount = 1, .sampleRate = 10.0f};
    CHECK(BuildFrom(&source).result == mani_success, "builds");
    maniClip clip;
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    for (int k = 0; k <= 5; ++k)
    {
        float value = 0.0f;
        float time = (float)k / 10.0f;
        CHECK(maniClip_SampleFloats(&clip, time, &value, 1, NULL) == mani_success, "samples");
        double u = (double)time / 0.5;
        double expected = (-2 * u * u * u + 3 * u * u) * 1 + 0.5 * (u * u * u - u * u) * 2;
        CHECK(Near(value, expected, 1e-6), "the in-tangent times the span");
    }
}

// A cubic Bezier's coordinate at s (binary64).
static double BezierRef(double p0, double p1, double p2, double p3, double s)
{
    double r = 1.0 - s;
    return r * r * r * p0 + 3.0 * r * r * s * p1 + 3.0 * r * s * s * p2 + s * s * s * p3;
}

// Bezier keys (in time, in value, value, out time, out value) at a time:
// the segment holding it, its curve's parameter where its time reaches
// the time (bisected, the time component rising), its value there.
static double BezierCurve(const float* times, const float* keys, uint32_t count, double time)
{
    if (time <= (double)times[0])
    {
        return (double)keys[2];
    }
    if (time >= (double)times[count - 1])
    {
        return (double)keys[(count - 1) * 5 + 2];
    }
    uint32_t k = 0;
    while ((double)times[k + 1] <= time)
    {
        ++k;
    }
    const float* a = keys + k * 5;
    const float* b = a + 5;
    double t0 = (double)times[k];
    double t1 = (double)times[k + 1];
    double lo = 0.0;
    double hi = 1.0;
    for (int i = 0; i < 200; ++i)
    {
        double s = 0.5 * (lo + hi);
        if (BezierRef(t0, t0 + (double)a[3], t1 + (double)b[0], t1, s) < time)
        {
            lo = s;
        }
        else
        {
            hi = s;
        }
    }
    double y0 = (double)a[2];
    double y1 = (double)b[2];
    return BezierRef(y0, y0 + (double)a[4], y1 + (double)b[1], y1, 0.5 * (lo + hi));
}

// A float track of Bezier keys: its samples on the curve, playback
// between them within the measured error; handles running backward or
// past a neighbouring key refused with the key, as is Bezier on a bone.
static void TestBezier(void)
{
    OpenSkeleton();
    static const float times[3] = {0.0f, 0.5f, 1.0f};
    // The first key's in handle and the last's out handle are not read;
    // the last key's in handle spans its whole segment.
    float keys[15] = {3.0f,  9.0f, 0.0f,  0.2f, 1.0f, -0.1f, -0.5f, 2.0f,
                      0.25f, 0.0f, -0.5f, 0.0f, 1.0f, -7.0f, 4.0f};
    maniFloatTrackSource curve = {"curve", 5, {times, keys, 3, maniInterpolationBezier}};
    maniClipSource source = {
        .skeleton = &s_skeleton, .floatTracks = &curve, .floatTrackCount = 1, .sampleRate = 10.0f};
    CHECK(BuildFrom(&source).result == mani_success, "builds");
    maniClip clip;
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    for (int k = 0; k <= 10; ++k)
    {
        float value = 0.0f;
        float time = (float)k / 10.0f;
        CHECK(maniClip_SampleFloats(&clip, time, &value, 1, NULL) == mani_success, "samples");
        CHECK(Near(value, BezierCurve(times, keys, 3, (double)time), 1e-6), "on the curve");
    }
    maniBuilder* builder = NewBuilder();
    maniClipReport report;
    CHECK(maniBuilder_MeasureClip(builder, &source, &clip, &report) == mani_success, "measures");
    maniDestroyBuilder(builder);
    CHECK(report.sampleFloat.error < 1e-6 && report.midFloat.error > 1e-4, "the error between");
    for (int k = 0; k < 10; ++k)
    {
        float value = 0.0f;
        float time = ((float)k + 0.5f) / 10.0f;
        CHECK(maniClip_SampleFloats(&clip, time, &value, 1, NULL) == mani_success, "samples");
        CHECK(Near(value, BezierCurve(times, keys, 3, (double)time), report.midFloat.error + 1e-6),
              "within the measured error");
    }
    // Each handle's time past its limit by a little, then back.
    static const struct
    {
        int at;
        float value;
        uint32_t key;
    } kBad[4] = {{3, 0.5001f, 0}, {5, 0.0001f, 1}, {8, 0.5001f, 1}, {10, -0.5001f, 2}};
    for (int i = 0; i < 4; ++i)
    {
        float kept = keys[kBad[i].at];
        keys[kBad[i].at] = kBad[i].value;
        maniBuildResult r = BuildFrom(&source);
        CHECK(r.result == mani_errorInvalid &&
                  r.reason == (maniBuildReasonFloatTrack | maniBuildReasonKeyTime) && r.item == 0 &&
                  r.other == kBad[i].key,
              "a handle past its span, with its key");
        keys[kBad[i].at] = kept;
    }
    keys[0] = INFINITY;
    CHECK(BuildFrom(&source).reason == (maniBuildReasonFloatTrack | maniBuildReasonNotFinite),
          "an unread handle still finite");
    keys[0] = 3.0f;
    static const float position[15] = {0};
    maniBoneTrackSource track = {0, {times, position, 1, maniInterpolationBezier}, kNone, kNone};
    maniClipSource bone = {
        .skeleton = &s_skeleton, .boneTracks = &track, .boneTrackCount = 1, .sampleRate = 10.0f};
    CHECK(BuildFrom(&bone).reason == maniBuildReasonKind, "Bezier keys on a bone");
    curve.keys.interpolation = maniInterpolationBezier + 1;
    CHECK(BuildFrom(&source).reason == (maniBuildReasonFloatTrack | maniBuildReasonKind),
          "an interpolation past Bezier");
}

static void TestNamedItemsAlone(void)
{
    OpenSkeleton();
    // An event past every key sets the default duration; -0 sorts as 0.
    static const maniEventSource events[2] = {{1.5f, 1, "late", 4, 0.0f},
                                              {-0.0f, 2, "start", 5, 0.0f}};
    maniBoneTrackSource empty = {3, kNone, kNone, kNone};
    maniClipSource source = {.skeleton = &s_skeleton,
                             .boneTracks = &empty,
                             .events = events,
                             .boneTrackCount = 1,
                             .eventCount = 2,
                             .sampleRate = 10.0f};
    CHECK(BuildFrom(&source).result == mani_success, "a track without channels builds");
    maniClip clip;
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    CHECK(maniClip_GetDuration(&clip) == 1.5f, "the duration from an event");
    maniClipEvent first = maniClip_GetEvent(&clip, 0);
    CHECK(first.payload == 2 && first.time == 0.0f && !signbit(first.time), "-0 first, as 0");
    CHECK(maniPose_GetLocal(SampleAt(&clip, 0.5f), 3).translation.x == 0.5f, "at rest");
    // The measure checks the rate, not only the count: 9.5 per second
    // over 1.5 s gives 16 samples, as 10 does.
    maniBuilder* builder = NewBuilder();
    maniClipReport report;
    source.sampleRate = 9.5f;
    uint32_t count = 0;
    CHECK(maniClipSampleCountFor(1.5f, 9.5f, &count) && count == maniClip_GetSampleCount(&clip),
          "the same count");
    CHECK(maniBuilder_MeasureClip(builder, &source, &clip, &report) == mani_errorInvalid,
          "another rate");
    maniDestroyBuilder(builder);
}

// A heap copy of the clip just built, of exactly its length, opened.
static uint8_t* OpenBuiltCopy(maniClip* out, uint8_t** blockOut)
{
    uint8_t* copy = TestAlignedCopy(s_size, blockOut);
    memcpy(copy, s_file, s_size);
    CHECK(maniOpenClip(copy, s_size, out).result == mani_success, "opens the copy");
    return copy;
}

static uint8_t* SectionOf(const maniClip* clip, uint8_t* bytes, uint32_t tag)
{
    return bytes + clip->offsets[tag - maniClipTagTracks];
}

// Whether every call refuses a view: the documented none from each
// getter, every sample refused.
static bool Refused(const maniClip* c)
{
    float values[4];
    uint32_t count = 7;
    size_t length = 7;
    uint32_t first = 7;
    maniRootMove move;
    maniClipEvent event = maniClip_GetEvent(c, 0);
    maniClip_GetEventRange(c, 0.0f, 1.0f, &first, &count);
    bool none = maniClip_GetSampleCount(c) == 0 && maniClip_GetDuration(c) == 0.0f &&
                maniClip_GetSampleRate(c) == 0.0f && !maniClip_IsCompressed(c) &&
                maniClip_GetIdentity(c) == 0 && maniClip_GetSkeletonIdentity(c) == 0 &&
                maniClip_GetLoopPolicy(c) == maniLoopClamp &&
                maniClip_GetAdditiveBasis(c) == maniAdditiveNone &&
                maniClip_GetFloatTrackCount(c) == 0 &&
                maniClip_GetFloatTrackName(c, 0, &length) == NULL && length == 0 &&
                maniClip_FindFloatTrack(c, "ramp", 4) == MANI_NO_TRACK &&
                maniClip_GetDiscreteTrackCount(c) == 0 &&
                maniClip_FindDiscreteTrack(c, "foot", 4) == MANI_NO_TRACK &&
                maniClip_GetDiscreteValue(c, 0, 0.0f) == 0 && maniClip_GetEventCount(c) == 0 &&
                maniClip_GetMarkerCount(c) == 0 && event.name == NULL && first == 0 && count == 0 &&
                maniClip_GetCursorSize(c) == 0 &&
                maniClip_GetRootMotion(c, 0.0f, 0.1f, &move) == mani_errorInvalid;
    maniPose* pose = NULL;
    CHECK(maniInitPose(&s_skeleton, s_poseMemory, sizeof s_poseMemory, &pose) == mani_success,
          "pose");
    uint32_t bone = 1;
    return none && maniClip_Sample(c, &s_skeleton, 0.3f, pose) == mani_errorInvalid &&
           maniClip_SampleBones(c, &s_skeleton, 0.3f, &bone, 1, pose) == mani_errorInvalid &&
           maniClip_SampleFloats(c, 0.3f, values, 4, &count) == mani_errorInvalid;
}

// The view is state a caller holds, checked by every call against the
// bytes and size the open was given: a count edited past the file, one
// view's counts and sections over another's bytes, a zeroed view and
// another kind's cookie are each refused, and what a call reads from
// bytes changed after the open is bounded where it is used.
static void TestViewChecked(void)
{
    uint8_t* blocks[2] = {NULL, NULL};
    BuildSample();
    maniClip big;
    uint8_t* bigBytes = OpenBuiltCopy(&big, &blocks[0]);
    // One translation track and nothing after it: the samples end the
    // file.
    maniClipSource source = SampleSource();
    source.boneTracks = s_tracks + 2;
    source.boneTrackCount = 1;
    source.loop = maniLoopClamp;
    source.floatTrackCount = 0;
    source.discreteTrackCount = 0;
    source.eventCount = 0;
    source.markerCount = 0;
    CHECK(BuildFrom(&source).result == mani_success, "a small clip builds");
    maniClip small;
    uint8_t* smallBytes = OpenBuiltCopy(&small, &blocks[1]);
    CHECK(small.offsets[maniClipTagSamples - maniClipTagTracks] +
                  small.sizes[maniClipTagSamples - maniClipTagTracks] ==
              s_size,
          "the samples end the small file");
    maniClip edited = big;
    edited.sampleCount = 60000;
    CHECK(Refused(&edited), "a count edited past the file");
    // The rate and duration locate a sample: a negative rate or a duration
    // not finite would give a sample index past the count.
    maniClip rate = big;
    rate.sampleRate = -10.0f;
    maniClip endless = big;
    endless.duration = NAN;
    CHECK(Refused(&rate) && Refused(&endless), "a rate or duration the open refuses");
    maniClip mixed = big;
    mixed.base = small.base;
    mixed.size = small.size;
    CHECK(Refused(&mixed), "counts and sections over another view's bytes");
    maniClip zeroed;
    memset(&zeroed, 0, sizeof zeroed);
    maniClip other = big;
    other.cookie ^= 1u;
    CHECK(Refused(&zeroed) && Refused(&other) && Refused(NULL), "zeroed, another cookie, NULL");
    CHECK(!Refused(&big) && maniClip_GetDiscreteValue(&big, 0, 0.0f) == 1, "the view as opened");
    // Bytes changed after the open: a float track's name span past the
    // names, a discrete track's keys past the keys, an event's name span.
    maniStoreU32(SectionOf(&big, bigBytes, maniClipTagFloatTracks), 0xFFFFFF00u);
    maniStoreU32(SectionOf(&big, bigBytes, maniClipTagDiscreteTracks) + 16, 0xFFFFFFF0u);
    maniStoreU32(SectionOf(&big, bigBytes, maniClipTagEvents) + 8, 0xFFFFFF00u);
    size_t length = 7;
    CHECK(maniClip_GetFloatTrackName(&big, 0, &length) == NULL && length == 0 &&
              maniClip_GetDiscreteValue(&big, 0, 0.0f) == 0 &&
              maniClip_GetEvent(&big, 0).name == NULL,
          "spans and key ranges in changed bytes bounded");
    // A track's mask grown to all three channels, more floats than a
    // sample holds, and a bone past the skeleton: the last sample, at the
    // small file's end, samples to some pose, read only within the file.
    SectionOf(&small, smallBytes, maniClipTagTracks)[2] = 7;
    maniStoreU16(SectionOf(&big, bigBytes, maniClipTagTracks) + 4, 0xFFFE);
    maniPose* pose = NULL;
    CHECK(maniInitPose(&s_skeleton, s_poseMemory, sizeof s_poseMemory, &pose) == mani_success,
          "pose");
    uint32_t bone = 1;
    float duration = maniClip_GetDuration(&small);
    CHECK(maniClip_Sample(&small, &s_skeleton, duration, pose) == mani_success &&
              maniClip_SampleBones(&small, &s_skeleton, duration, &bone, 1, pose) == mani_success &&
              maniClip_Sample(&big, &s_skeleton, 0.3f, pose) == mani_success,
          "changed masks and bones sample within the file");
    free(blocks[0]);
    free(blocks[1]);
}

static void TestWrongSkeleton(void)
{
    BuildSample();
    maniClip clip;
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    static _Alignas(16) uint8_t other[4096];
    maniBoneSource moved[4];
    memcpy(moved, kBones, sizeof moved);
    moved[3].rest.translation.y = 1.0f;
    maniBuilder* builder = NewBuilder();
    maniSkeletonSource source = {moved, 4};
    CHECK(maniBuildSkeleton(builder, &source).result == mani_success, "builds");
    size_t size = 0;
    CHECK(maniBuilder_CopyBuilt(builder, other, sizeof other, &size) == mani_success, "copies");
    maniDestroyBuilder(builder);
    maniSkeleton skeleton;
    CHECK(maniOpenSkeleton(other, size, &skeleton).result == mani_success, "opens");
    static _Alignas(32) uint8_t memory[4096];
    maniPose* pose = NULL;
    CHECK(maniInitPose(&skeleton, memory, sizeof memory, &pose) == mani_success, "pose");
    CHECK(maniClip_Sample(&clip, &skeleton, 0.5f, pose) == mani_errorInvalid, "another skeleton");
    CHECK(maniClip_Sample(NULL, &skeleton, 0.5f, pose) == mani_errorInvalid, "null clip");
}

static void ExpectResult(const maniClipSource* source, maniResult result, maniBuildReason reason,
                         uint32_t item, const char* what)
{
    maniBuildResult r = BuildFrom(source);
    CHECK(r.result == result && r.reason == reason && r.item == item, what);
}

static void ExpectRefusal(const maniClipSource* source, maniBuildReason reason, uint32_t item,
                          const char* what)
{
    ExpectResult(source, mani_errorInvalid, reason, item, what);
}

static void TestBuildRefusals(void)
{
    OpenSkeleton();
    maniClipSource source = SampleSource();
    source.loop = 2;
    ExpectRefusal(&source, maniBuildReasonKind, 0, "loop policy");
    for (int k = 0; k < NEGATIVE_KIND_COUNT; ++k)
    {
        source = SampleSource();
        source.loop = kNegativeKinds[k];
        ExpectRefusal(&source, maniBuildReasonKind, 0, "a negative loop policy");
        source = SampleSource();
        s_tracks[0].rotation.interpolation = kNegativeKinds[k];
        ExpectRefusal(&source, maniBuildReasonKind, 0, "a negative interpolation");
        source = SampleSource();
        source.additive = kNegativeKinds[k];
        ExpectRefusal(&source, maniBuildReasonKind, 0, "a negative basis");
    }
    source = SampleSource();
    source.sampleRate = -1.0f;
    ExpectRefusal(&source, maniBuildReasonTiming, 0, "rate");
    source = SampleSource();
    source.duration = INFINITY;
    ExpectRefusal(&source, maniBuildReasonTiming, 0, "duration");
    source = SampleSource();
    source.duration = 2e6f;
    ExpectResult(&source, mani_errorLimit, maniBuildReasonTiming, 0, "too many samples");
    source = SampleSource();
    s_tracks[1].bone = 9;
    ExpectRefusal(&source, maniBuildReasonTrack, 1, "a bone past the skeleton");
    source = SampleSource();
    s_tracks[1].bone = 2;
    maniBuildResult r = BuildFrom(&source);
    CHECK(r.reason == maniBuildReasonTrack && r.item == 1 && r.other == 0, "a bone twice");
    source = SampleSource();
    s_tracks[0].rotation.interpolation = 7;
    ExpectRefusal(&source, maniBuildReasonKind, 0, "interpolation");
    source = SampleSource();
    static const float backwards[3] = {0.0f, 0.5f, 0.5f};
    s_tracks[1].translation.times = backwards;
    ExpectRefusal(&source, maniBuildReasonKeyTime, 1, "times not increasing");
    source = SampleSource();
    static const float negative[2] = {-0.5f, 1.0f};
    s_tracks[0].rotation.times = negative;
    ExpectRefusal(&source, maniBuildReasonKeyTime, 0, "a time before 0");
    source = SampleSource();
    s_tracks[0].scale.keyCount = 1;
    ExpectRefusal(&source, maniBuildReasonKeyCount, 0, "one cubic key");
    source = SampleSource();
    static const float nanValues[9] = {0, 0, 0, NAN, 2, 3, 3, 2, 1};
    s_tracks[1].translation.values = nanValues;
    ExpectRefusal(&source, maniBuildReasonNotFinite, 1, "a value not finite");
    source = SampleSource();
    static const float zeroTurn[8] = {0, 0, 0, 1, 0, 0, 0, 0};
    s_tracks[0].rotation.values = zeroTurn;
    ExpectRefusal(&source, maniBuildReasonRotation, 0, "a zero rotation");
    source = SampleSource();
    s_tracks[1].translation.values = NULL;
    ExpectRefusal(&source, maniBuildReasonCount, 1, "keys without values");

    // Named items: each list's refusals carry the list in the reason.
    maniFloatTrackSource floats[3];
    memcpy(floats, s_floats, sizeof floats);
    source = SampleSource();
    source.floatTracks = floats;
    floats[1].nameLength = 0;
    ExpectRefusal(&source, maniBuildReasonFloatTrack | maniBuildReasonName, 1, "a float name");
    floats[1].nameLength = (size_t)MANI_MAX_NAME_BYTES + 1;
    ExpectResult(&source, mani_errorLimit, maniBuildReasonFloatTrack | maniBuildReasonName, 1,
                 "a float name past MANI_MAX_NAME_BYTES");
    memcpy(floats, s_floats, sizeof floats);
    floats[2].name = "ramp";
    r = BuildFrom(&source);
    CHECK(r.reason == (maniBuildReasonFloatTrack | maniBuildReasonTrack) && r.item == 2 &&
              r.other == 0,
          "a float name twice");
    memcpy(floats, s_floats, sizeof floats);
    floats[0].keys.keyCount = 0;
    ExpectRefusal(&source, maniBuildReasonFloatTrack | maniBuildReasonKeyCount, 0,
                  "a float track without keys");
    memcpy(floats, s_floats, sizeof floats);
    floats[0].keys.times = backwards;
    floats[0].keys.keyCount = 3;
    ExpectRefusal(&source, maniBuildReasonFloatTrack | maniBuildReasonKeyTime, 0,
                  "float keys not increasing");
    maniDiscreteTrackSource discrete[2];
    memcpy(discrete, s_discrete, sizeof discrete);
    source = SampleSource();
    source.discreteTracks = discrete;
    discrete[1].name = "foot";
    discrete[1].nameLength = 4;
    r = BuildFrom(&source);
    CHECK(r.reason == (maniBuildReasonDiscreteTrack | maniBuildReasonTrack) && r.item == 1,
          "a discrete name twice");
    memcpy(discrete, s_discrete, sizeof discrete);
    discrete[0].times = backwards;
    ExpectRefusal(&source, maniBuildReasonDiscreteTrack | maniBuildReasonKeyTime, 0,
                  "discrete keys not increasing");
    memcpy(discrete, s_discrete, sizeof discrete);
    discrete[1].keyCount = 0;
    ExpectRefusal(&source, maniBuildReasonDiscreteTrack | maniBuildReasonKeyCount, 1,
                  "a discrete track without keys");
    maniEventSource events[4];
    memcpy(events, s_events, sizeof events);
    source = SampleSource();
    source.events = events;
    events[2].time = -1.0f;
    ExpectRefusal(&source, maniBuildReasonEvent | maniBuildReasonKeyTime, 2, "an event before 0");
    static const float kWrong[4] = {-0.25f, NAN, INFINITY, 1.25f};
    for (uint32_t k = 0; k < 4; ++k)
    {
        // The last is longer than the clip, a second.
        memcpy(events, s_events, sizeof events);
        events[1].duration = kWrong[k];
        ExpectRefusal(&source, maniBuildReasonEvent | maniBuildReasonKeyTime, 1,
                      "how long an event lasts");
    }
    memcpy(events, s_events, sizeof events);
    events[3].name = "\xFF";
    events[3].nameLength = 1;
    ExpectRefusal(&source, maniBuildReasonEvent | maniBuildReasonName, 3, "an event's name");
    events[3].nameLength = (size_t)MANI_MAX_NAME_BYTES + 1;
    ExpectResult(&source, mani_errorLimit, maniBuildReasonEvent | maniBuildReasonName, 3,
                 "an event's name past MANI_MAX_NAME_BYTES");
    source = SampleSource();
    source.duration = 0.75f;
    ExpectRefusal(&source, maniBuildReasonDiscreteTrack | maniBuildReasonKeyTime, 0,
                  "a discrete key past the duration");
    source.discreteTrackCount = 0;
    ExpectRefusal(&source, maniBuildReasonEvent | maniBuildReasonKeyTime, 3,
                  "an event past the duration");
    source.eventCount = 3;
    source.markers = s_events;
    source.markerCount = 4;
    ExpectRefusal(&source, maniBuildReasonMarker | maniBuildReasonKeyTime, 3,
                  "a marker past the duration");
    source = SampleSource();
    source.markers = NULL;
    ExpectRefusal(&source, maniBuildReasonMarker | maniBuildReasonCount, 0, "markers missing");

    maniBuilder* builder = NewBuilder();
    CHECK(maniBuildClip(builder, NULL).result == mani_errorInvalid, "null source");
    CHECK(maniBuilder_GetMisuse(builder) == 1, "a misuse");
    maniDestroyBuilder(builder);
}

static void Rehash(void)
{
    maniStoreU64(s_file + 32, maniHashBytes(MANI_HASH_INIT, s_file + MANI_CONTAINER_HEADER_SIZE,
                                            s_size - MANI_CONTAINER_HEADER_SIZE));
}

static uint64_t SectionAt(uint32_t tag)
{
    return maniLoadU64(s_file + MANI_CONTAINER_HEADER_SIZE + (uint64_t)(tag - 1) * 24 + 8);
}

static void ExpectFormat(uint64_t offset, const char* what)
{
    Rehash();
    maniFileResult r = Open();
    CHECK(r.result == mani_errorFormat && r.offset == offset &&
              r.tag == TestTagAt(s_file, s_size, offset),
          what);
    BuildSample();
}

static void StoreF32(uint64_t at, float value)
{
    memcpy(s_file + at, &value, sizeof value);
}

// The order by ends of a clip's events, against one sorted here; and an
// event as long as its clip, whose end the rounding of the sum could put
// past its start in the next loop, made shorter by the least there is.
static void TestEventOrder(void)
{
    maniClipSource source = SampleSource();
    maniEventSource events[24];
    uint32_t shorter = 0;
    for (uint32_t k = 0; k < 24; ++k)
    {
        // Four at each of six times, one of them a moment; some ends equal,
        // some past the clip's, the first times too small for the sum.
        static const float kTimes[6] = {1.1e-9f, 1.7e-9f, 0.1f, 0.3f, 0.6f, 1.0f};
        static const float kLasts[4] = {1.0f, 0.0f, 0.7f, 0.4f};
        events[k] = (maniEventSource){kTimes[k / 4], (int32_t)k, "e", 1, kLasts[k % 4]};
    }
    source.events = events;
    source.eventCount = 24;
    maniBuilder* builder = NewBuilder();
    maniClip clip;
    CHECK(maniBuildClip(builder, &source).result == mani_success &&
              maniBuilder_CopyBuilt(builder, s_file, sizeof s_file, &s_size) == mani_success &&
              maniOpenClip(s_file, s_size, &clip).result == mani_success,
          "built and opened");
    maniDestroyBuilder(builder);
    uint64_t at = SectionAt(maniClipTagEvents);
    bool used[24] = {false};
    bool right = true;
    for (uint32_t k = 0; k < 24; ++k)
    {
        uint32_t best = 24;
        double least = 0.0;
        for (uint32_t i = 0; i < 24; ++i)
        {
            maniClipEvent e = maniClip_GetEvent(&clip, i);
            double end = e.duration > 0.0f ? (double)e.time + (double)e.duration : 1e30;
            if (!used[i] && (best == 24 || end < least))
            {
                best = i;
                least = end;
            }
        }
        used[best] = true;
        right = right && maniLoadU32(s_file + at + (uint64_t)k * MANI_CLIP_EVENT_SIZE + 28) == best;
    }
    CHECK(right, "the order by ends");
    for (uint32_t i = 0; i < 24; ++i)
    {
        maniClipEvent e = maniClip_GetEvent(&clip, i);
        float asked = events[e.payload].duration;
        CHECK(e.duration == asked || (asked == 1.0f && e.duration == nextafterf(1.0f, 0.0f)),
              "as long as asked, or a bit less");
        if (e.duration != asked)
        {
            ++shorter;
            uint64_t field = at + (uint64_t)i * MANI_CLIP_EVENT_SIZE + 24;
            float kept = e.duration;
            StoreF32(field, asked);
            Rehash();
            maniFileResult r = Open();
            CHECK(r.result == mani_errorFormat && r.offset == field, "an end past its own start");
            StoreF32(field, kept);
            Rehash();
        }
    }
    CHECK(shorter >= 1, "a sum that rounds up");
    BuildSample();
}

// Where an option's section starts, from the table; 0 when absent.
static uint64_t OptionAt(uint32_t tag)
{
    uint32_t count = maniLoadU32(s_file + 12);
    for (uint32_t i = 0; i < count; ++i)
    {
        const uint8_t* entry = s_file + MANI_CONTAINER_HEADER_SIZE + 24 * (uint64_t)i;
        if (maniLoadU32(entry) == tag)
        {
            return maniLoadU64(entry + 8);
        }
    }
    return 0;
}

// The payload hash and the identity made right after an edit that
// opening accepts.
static void Restamp(void)
{
    Rehash();
    maniContainer c;
    CHECK(maniOpenContainer(s_file, s_size, maniKindClip, MANI_CLIP_FORMAT_VERSION,
                            MANI_CLIP_ALL_SECTIONS, &c)
                  .result == mani_success,
          "container");
    const uint8_t* sections[MANI_CLIP_ALL_SECTIONS];
    uint64_t sizes[MANI_CLIP_ALL_SECTIONS];
    for (uint32_t t = 1; t <= MANI_CLIP_ALL_SECTIONS; ++t)
    {
        uint64_t at = 0;
        sections[t - 1] = s_file;
        sizes[t - 1] = 0;
        (void)maniContainerSection(&c, t, &sections[t - 1], &sizes[t - 1], &at);
    }
    maniStoreU64(s_file + 40, maniClipComputeIdentity(sections, sizes, MANI_CLIP_ALL_SECTIONS));
}

// Two unit samples a file may hold in opposite hemispheres, (1, 0, 0,
// 2^-80) and (-1, 0, 2^-80, 0): halfway, the lerp is (0, 0, 2^-81, 2^-81),
// whose squared length is below binary32's least value, yet it is a
// quarter turn about z.
static void TestTinyLerp(void)
{
    OpenSkeleton();
    static const float times[2] = {0.0f, 0.5f};
    static const float values[8] = {0, 0, 0, 1, 0, 0, 0, 1};
    maniBoneTrackSource track = {
        2, kNone, (maniChannelSource){times, values, 2, maniInterpolationLinear}, kNone};
    maniClipSource source = {
        .skeleton = &s_skeleton, .boneTracks = &track, .boneTrackCount = 1, .sampleRate = 2.0f};
    CHECK(BuildFrom(&source).result == mani_success, "builds");
    uint64_t samples = SectionAt(maniClipTagSamples);
    const float tiny = 0x1p-80f;
    const float written[8] = {1.0f, 0.0f, 0.0f, tiny, -1.0f, 0.0f, tiny, 0.0f};
    for (int k = 0; k < 8; ++k)
    {
        StoreF32(samples + 4 * (uint64_t)k, written[k]);
    }
    Restamp();
    maniClip clip;
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    maniTransform r = maniPose_GetLocal(SampleAt(&clip, 0.25f), 2);
    double half = sqrt(0.5);
    CHECK(Near(r.rotation.x, 0.0, 0.0) && Near(r.rotation.y, 0.0, 0.0) &&
              Near(r.rotation.z, half, 1e-7) && Near(r.rotation.w, half, 1e-7),
          "a quarter turn, not the identity");
}

static void TestOpenRefusals(void)
{
    BuildSample();
    uint64_t header = SectionAt(maniClipTagHeader);
    uint64_t tracks = SectionAt(maniClipTagTracks);
    uint64_t samples = SectionAt(maniClipTagSamples);
    maniStoreU32(s_file + header + 8, 0);
    ExpectFormat(header + 8, "no bones");
    StoreF32(header + 16, 0.0f);
    ExpectFormat(header + 16, "rate zero");
    StoreF32(header + 16, NAN);
    ExpectFormat(header + 16, "rate NaN");
    StoreF32(header + 20, -1.0f);
    ExpectFormat(header + 20, "duration below 0");
    maniStoreU32(s_file + header + 12, 12);
    ExpectFormat(header + 12, "sample count not the duration's");
    // The sample repeats: its loop policy is a section of its own.
    uint64_t loop = OptionAt(maniClipTagLoop);
    CHECK(loop != 0 && maniLoadU32(s_file + loop) == maniLoopRepeat, "the loop policy's section");
    maniStoreU32(s_file + loop, maniLoopClamp);
    ExpectFormat(loop, "a loop policy at its default, written");
    maniStoreU32(s_file + loop, 2);
    ExpectFormat(loop, "a loop policy past repeat");
    // The words a negative kind would leave.
    for (int k = 0; k < NEGATIVE_KIND_COUNT; ++k)
    {
        maniStoreU32(s_file + loop, (uint32_t)kNegativeKinds[k]);
        ExpectFormat(loop, "a negative loop policy's word");
    }
    s_file[loop + 3] = 1;
    ExpectFormat(loop, "the policy word's last byte");
    maniStoreU32(s_file + header + 48, 12);
    ExpectFormat(header + 48, "segments past the samples");
    // Segments say compressed, over full-precision samples: the samples
    // section's size is wrong.
    maniStoreU32(s_file + header + 48, 1);
    ExpectFormat(MANI_CONTAINER_HEADER_SIZE + 2 * 24 + 16, "segments at full precision");
    maniStoreU32(s_file + header + 28, 7);
    ExpectFormat(header + 28, "floats per sample");
    // Tracks are bones 0, 1, 2: make the second bone 0.
    maniStoreU16(s_file + tracks + 4, 0);
    ExpectFormat(tracks + 4, "tracks not increasing");
    maniStoreU16(s_file + tracks + 8, 4);
    ExpectFormat(tracks + 8, "a bone past the skeleton");
    s_file[tracks + 2] = 0;
    ExpectFormat(tracks + 2, "an empty mask");
    s_file[tracks + 6] = 8;
    ExpectFormat(tracks + 6, "a mask past the channels");
    s_file[tracks + 3] = 1;
    ExpectFormat(tracks + 3, "track padding");
    StoreF32(samples + 4, INFINITY);
    ExpectFormat(samples + 4, "a sample not finite");
    // Track 2 (bone 2) after 3 + 3 floats: its rotation's x.
    StoreF32(samples + 24, 0.5f);
    ExpectFormat(samples + 24, "a rotation not unit");
    // The named sections.
    uint64_t floatTracks = SectionAt(maniClipTagFloatTracks);
    uint64_t floatSamples = SectionAt(maniClipTagFloatSamples);
    uint64_t discrete = SectionAt(maniClipTagDiscreteTracks);
    uint64_t keys = SectionAt(maniClipTagDiscreteKeys);
    uint64_t events = SectionAt(maniClipTagEvents);
    uint64_t markers = SectionAt(maniClipTagMarkers);
    // Swapping two float track entries keeps each name right but breaks
    // the hash order.
    uint8_t entry[24];
    memcpy(entry, s_file + floatTracks, 24);
    memcpy(s_file + floatTracks, s_file + floatTracks + 24, 24);
    memcpy(s_file + floatTracks + 24, entry, 24);
    ExpectFormat(floatTracks + 24 + 8, "float tracks out of hash order");
    // foot keeps two keys, state one: a key left over in the section.
    maniStoreU32(s_file + discrete + 20, 2);
    maniStoreU32(s_file + discrete + 24 + 16, 2);
    ExpectFormat(MANI_CONTAINER_HEADER_SIZE + 6 * 24 + 16, "discrete keys left over");
    maniStoreU32(s_file + floatTracks + 4, 0);
    ExpectFormat(floatTracks, "an empty float name");
    s_file[floatTracks + 8] ^= 1;
    ExpectFormat(floatTracks + 8, "a float name's hash");
    maniStoreU32(s_file + floatTracks + 16, 2);
    ExpectFormat(floatTracks + 16, "an interpolation");
    maniStoreU32(s_file + floatTracks + 20, 1);
    ExpectFormat(floatTracks + 20, "float track padding");
    StoreF32(floatSamples + 8, NAN);
    ExpectFormat(floatSamples + 8, "a float sample not finite");
    // The second discrete track starts where the first ends.
    maniStoreU32(s_file + discrete + 24 + 16, 0);
    ExpectFormat(discrete + 24 + 16, "discrete keys not contiguous");
    maniStoreU32(s_file + discrete + 20, 0);
    ExpectFormat(discrete + 20, "a discrete track without keys");
    StoreF32(keys + 8, 0.0f);
    ExpectFormat(keys + 8, "discrete keys not increasing");
    StoreF32(keys, 2.0f);
    ExpectFormat(keys, "a discrete key past the duration");
    StoreF32(events + MANI_CLIP_EVENT_SIZE, 0.1f);
    ExpectFormat(events + MANI_CLIP_EVENT_SIZE, "events out of time order");
    static const float kDurations[4] = {-0.25f, NAN, INFINITY, 1.25f};
    for (uint32_t k = 0; k < 4; ++k)
    {
        StoreF32(events + 24, kDurations[k]);
        ExpectFormat(events + 24, "how long an event lasts");
    }
    // The order by ends: the breath first, then the moments by index.
    static const uint32_t kOrders[4][3] = {{0, 4, 0}, {0, 1, 1}, {2, 3, 3}, {3, 2, 3}};
    for (uint32_t k = 0; k < 4; ++k)
    {
        maniStoreU32(s_file + events + kOrders[k][0] * MANI_CLIP_EVENT_SIZE + 28, kOrders[k][1]);
        ExpectFormat(events + kOrders[k][2] * MANI_CLIP_EVENT_SIZE + 28, "the order by ends");
    }
    StoreF32(markers + 24, 0.25f);
    ExpectFormat(markers + 24, "a marker that lasts");
    maniStoreU32(s_file + markers + 28, 1);
    ExpectFormat(markers + 28, "a marker's padding");
    maniStoreU32(s_file + markers + 4, 5);
    ExpectFormat(markers + 4, "a marker's payload");
    maniStoreU32(s_file + markers + 8, 100000);
    ExpectFormat(markers + 8, "a marker's name past the names");
    s_file[43] ^= 1;
    maniFileResult r = Open();
    CHECK(r.result == mani_errorFormat && r.offset == 40, "identity");
    BuildSample();
    maniClip clip;
    CHECK(maniOpenClip(s_file, s_size, NULL).result == mani_errorInvalid, "null view");
    CHECK(maniOpenClip(s_skeletonFile, sizeof s_skeletonFile, &clip).result == mani_errorFormat,
          "a skeleton is not a clip");
}

static void TestEveryByteFlip(void)
{
    BuildSample();
    for (size_t i = 0; i < s_size; ++i)
    {
        bool isFree = i >= 16 && i < 22;
        s_file[i] ^= 0x20;
        bool opened = Open().result == mani_success;
        s_file[i] ^= 0x20;
        CHECK(opened == isFree, "byte flip");
    }
}

static void TestPinnedScene(void)
{
    OpenSkeleton();
    maniClipSource source = SampleSource();
    // Root motion from bone a's translation along x and z.
    const maniRootMotionSource root = {1, maniRootAxisX | maniRootAxisZ, maniRootRotationTwist,
                                       1, maniRootReferenceRest,         maniRootReferenceRest,
                                       0};
    source.rootMotion = &root;
    CHECK(BuildFrom(&source).result == mani_success, "builds with root motion");
    maniClip clip;
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens");
    uint64_t hash = MANI_HASH_INIT;
    for (int i = 0; i < 16; ++i)
    {
        float time = -0.35f + 0.173f * (float)i;
        maniTransform locals[4];
        CHECK(maniPose_ReadLocals(SampleAt(&clip, time), 0, 4, locals) == mani_success, "reads");
        hash = maniHash64(hash, locals, (int64_t)sizeof locals);
        float values[3];
        CHECK(maniClip_SampleFloats(&clip, time, values, 3, NULL) == mani_success, "floats");
        hash = maniHash64(hash, values, (int64_t)sizeof values);
        maniRootMove move;
        CHECK(maniClip_GetRootMotion(&clip, time, 0.1f, &move) == mani_success, "root motion");
        const float parts[7] = {move.translation.x, move.translation.y, move.translation.z,
                                move.rotation.x,    move.rotation.y,    move.rotation.z,
                                move.rotation.w};
        hash = maniHash64(hash, parts, (int64_t)sizeof parts);
    }
    // The writer's library version (bytes 16 to 21) changes with every release.
    memset(s_file + 16, 0, 6);
    hash = maniHash64(hash, s_file, (int64_t)s_size);
    CHECK(hash == PINNED_SCENE_HASH, "the scene's bits the same on every platform");
    if (hash != PINNED_SCENE_HASH)
    {
        printf("scene hash 0x%016llx\n", (unsigned long long)hash);
    }
}

static int WriteSeed(const char* path)
{
    BuildSample();
    FILE* out = fopen(path, "wb");
    if (out == NULL)
    {
        return 1;
    }
    size_t written = fwrite(s_file, 1, s_size, out);
    return fclose(out) == 0 && written == s_size ? 0 : 1;
}

// An additive clip, from either basis: its difference at a time applied
// to the basis gives the plain clip's pose there; channels without a
// track are the identity; subsets keep the clip's kind.
static _Alignas(16) uint8_t s_plain[65536];
static _Alignas(32) uint8_t s_posesMemory[3][4096];

static double PoseApart(const maniPose* a, const maniPose* b)
{
    double worst = 0.0;
    for (uint32_t bone = 0; bone < 4; ++bone)
    {
        maniTransform x = maniPose_GetLocal(a, bone);
        maniTransform y = maniPose_GetLocal(b, bone);
        float dot = x.rotation.x * y.rotation.x + x.rotation.y * y.rotation.y +
                    x.rotation.z * y.rotation.z + x.rotation.w * y.rotation.w;
        float s = dot < 0.0f ? -1.0f : 1.0f;
        const float d[10] = {x.translation.x - y.translation.x,
                             x.translation.y - y.translation.y,
                             x.translation.z - y.translation.z,
                             x.rotation.x - s * y.rotation.x,
                             x.rotation.y - s * y.rotation.y,
                             x.rotation.z - s * y.rotation.z,
                             x.rotation.w - s * y.rotation.w,
                             x.scale.x - y.scale.x,
                             x.scale.y - y.scale.y,
                             x.scale.z - y.scale.z};
        for (int c = 0; c < 10; ++c)
        {
            double e = fabs((double)d[c]);
            worst = e > worst ? e : worst;
        }
    }
    return worst;
}

static void TestAdditiveClip(void)
{
    maniClipSource source = SampleSource();
    CHECK(BuildFrom(&source).result == mani_success, "builds the plain clip");
    memcpy(s_plain, s_file, s_size);
    maniClip plain;
    CHECK(maniOpenClip(s_plain, s_size, &plain).result == mani_success, "opens the plain clip");
    CHECK(maniClip_GetAdditiveBasis(&plain) == maniAdditiveNone, "a clip of poses");
    maniPose* p[3];
    for (int i = 0; i < 3; ++i)
    {
        CHECK(maniInitPose(&s_skeleton, s_posesMemory[i], sizeof s_posesMemory[i], &p[i]) ==
                  mani_success,
              "pose");
    }
    const maniAdditiveBasis bases[2] = {maniAdditiveRest, maniAdditiveFirstFrame};
    const float times[6] = {0.0f, 0.13f, 0.5f, 0.55f, 0.77f, 1.0f};
    for (int i = 0; i < 2; ++i)
    {
        source.additive = bases[i];
        CHECK(BuildFrom(&source).result == mani_success, "builds an additive clip");
        maniClip clip;
        CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success, "opens it");
        CHECK(maniClip_GetAdditiveBasis(&clip) == bases[i], "its basis");
        double worst = 0.0;
        bool identity = true;
        for (int k = 0; k < 6; ++k)
        {
            CHECK(maniClip_Sample(&plain, &s_skeleton, times[k], p[0]) == mani_success, "plain");
            CHECK(maniClip_Sample(&clip, &s_skeleton, times[k], p[1]) == mani_success, "additive");
            CHECK(maniPose_IsDifference(p[1]), "samples a difference");
            maniTransform t = maniPose_GetLocal(p[1], 3);
            identity = identity && t.translation.x == 0.0f && t.rotation.w == 1.0f &&
                       t.scale.x == 1.0f && t.rotation.x == 0.0f;
            if (bases[i] == maniAdditiveRest)
            {
                CHECK(maniPose_SetRest(p[2], &s_skeleton) == mani_success, "the rest");
            }
            else
            {
                CHECK(maniClip_Sample(&plain, &s_skeleton, 0.0f, p[2]) == mani_success, "frame 0");
            }
            maniBlendLayer layer = {p[1], 1.0f, NULL};
            CHECK(maniPose_AddLayers(p[2], &s_skeleton, &layer, 1) == mani_success, "adds");
            double e = PoseApart(p[0], p[2]);
            worst = e > worst ? e : worst;
        }
        CHECK(worst < 2e-6, "the basis plus the difference: the plain clip");
        CHECK(identity, "a bone without a track: the identity");
        const uint32_t bone[1] = {2};
        CHECK(maniClip_SampleBones(&clip, &s_skeleton, 0.5f, bone, 1, p[0]) == mani_errorInvalid,
              "a subset into a pose");
        CHECK(maniClip_SampleBones(&clip, &s_skeleton, 0.5f, bone, 1, p[1]) == mani_success,
              "a subset into a difference");
        CHECK(maniClip_SampleBones(&plain, &s_skeleton, 0.5f, bone, 1, p[1]) == mani_errorInvalid,
              "a plain subset into a difference");
    }
    source.additive = 3;
    maniBuildResult r = BuildFrom(&source);
    CHECK(r.result == mani_errorInvalid && r.reason == maniBuildReasonKind, "a basis unknown");
    // A scale whose first value is 0: no first-frame basis.
    source.additive = maniAdditiveFirstFrame;
    s_tracks[1].scale =
        (maniChannelSource){kLinearTimes, kLinearValues, 3, maniInterpolationLinear};
    r = BuildFrom(&source);
    CHECK(r.result == mani_errorInvalid && r.reason == maniBuildReasonBasis && r.item == 1,
          "a basis scale 0");
    // Only z at 0: refused as well.
    static const float kFlatZ[6] = {1, 1, 0, 1, 1, 1};
    s_tracks[1].scale = (maniChannelSource){kTurnTimes, kFlatZ, 2, maniInterpolationLinear};
    r = BuildFrom(&source);
    CHECK(r.result == mani_errorInvalid && r.reason == maniBuildReasonBasis, "a basis z of 0");
    source.additive = maniAdditiveRest;
    CHECK(BuildFrom(&source).result == mani_success, "the rest's scale is 1");
    // The basis is a section of its own, present off its default.
    uint64_t basis = OptionAt(maniClipTagAdditive);
    CHECK(basis != 0 && maniLoadU32(s_file + basis) == maniAdditiveRest, "the basis's section");
    maniClip opened;
    CHECK(maniOpenClip(s_file, s_size, &opened).result == mani_success &&
              maniClip_GetAdditiveBasis(&opened) == maniAdditiveRest,
          "the basis read back");
    maniStoreU32(s_file + basis, maniAdditiveNone);
    ExpectFormat(basis, "a basis at its default, written");
    CHECK(BuildFrom(&source).result == mani_success, "built again");
    basis = OptionAt(maniClipTagAdditive);
    maniStoreU32(s_file + basis, maniAdditiveFirstFrame + 1);
    ExpectFormat(basis, "a basis past first frame");
}

// A source at its defaults (clamped, not additive) writes neither
// option, and the clip reads them as their defaults; each off its
// default is written as its own section.
static void TestOptionsAtDefaults(void)
{
    OpenSkeleton();
    maniClipSource source = SampleSource();
    source.loop = maniLoopClamp;
    CHECK(BuildFrom(&source).result == mani_success, "a clamped clip builds");
    CHECK(OptionAt(maniClipTagLoop) == 0 && OptionAt(maniClipTagAdditive) == 0,
          "no option written at its default");
    maniClip clip;
    CHECK(maniOpenClip(s_file, s_size, &clip).result == mani_success &&
              maniClip_GetLoopPolicy(&clip) == maniLoopClamp &&
              maniClip_GetAdditiveBasis(&clip) == maniAdditiveNone,
          "absent options read as their defaults");
    source.loop = maniLoopRepeat;
    CHECK(BuildFrom(&source).result == mani_success &&
              maniOpenClip(s_file, s_size, &clip).result == mani_success &&
              maniClip_GetLoopPolicy(&clip) == maniLoopRepeat &&
              maniLoadU32(s_file + OptionAt(maniClipTagLoop)) == maniLoopRepeat,
          "a repeating clip writes its policy");
}

// The same file whatever bytes pad the source, its tracks and events.
static void TestPaddingIgnored(void)
{
    OpenSkeleton();
    uint8_t* built[2];
    size_t sizes[2];
    for (int k = 0; k < 2; ++k)
    {
        uint8_t pattern = kTestPadPatterns[k];
        maniClipSource source = SampleSource();
        maniBoneTrackSource tracks[3];
        maniFloatTrackSource floats[3];
        maniDiscreteTrackSource discrete[2];
        maniEventSource events[4];
        maniEventSource markers[2];
        memcpy(tracks, s_tracks, sizeof tracks);
        memcpy(floats, s_floats, sizeof floats);
        memcpy(discrete, s_discrete, sizeof discrete);
        memcpy(events, s_events, sizeof events);
        memcpy(markers, s_markers, sizeof markers);
        TEST_PAD(tracks, 3, kFieldsBoneTrackSource, pattern);
        TEST_PAD(floats, 3, kFieldsFloatTrackSource, pattern);
        TEST_PAD(discrete, 2, kFieldsDiscreteTrackSource, pattern);
        TEST_PAD(events, 4, kFieldsEventSource, pattern);
        TEST_PAD(markers, 2, kFieldsEventSource, pattern);
        source.boneTracks = tracks;
        source.floatTracks = floats;
        source.discreteTracks = discrete;
        source.events = events;
        source.markers = markers;
        TEST_PAD(&source, 1, kFieldsClipSource, pattern);
        maniBuilder* builder = TestPatternBuilder(kTestPadPatterns[k]);
        CHECK(maniBuildClip(builder, &source).result == mani_success, "builds padded");
        built[k] = TestCopyBuilt(builder, &sizes[k]);
        maniDestroyBuilder(builder);
    }
    CHECK(TestSameBuilt(built, sizes), "the same bytes under either padding");
}

int main(int argc, char** argv)
{
    if (argc == 3 && strcmp(argv[1], "--seed") == 0)
    {
        return WriteSeed(argv[2]);
    }
    TestHeader();
    TestLinearAndRest();
    TestSlerpAtSamples();
    TestCubicAtSamples();
    TestStepAndClamp();
    TestFactorClamped();
    TestDurationAndRate();
    TestFloatTracks();
    TestDiscreteTracks();
    TestEventsAndMarkers();
    TestWholeFrameDurations();
    TestArcReport();
    TestReport();
    TestHemispheres();
    TestTinyLerp();
    TestCubicSpan();
    TestBezier();
    TestNamedItemsAlone();
    TestWrongSkeleton();
    TestBuildRefusals();
    TestAdditiveClip();
    TestOpenRefusals();
    TestOptionsAtDefaults();
    TestEveryByteFlip();
    TestPinnedScene();
    TestPaddingIgnored();
    TestViewChecked();
    TestEventOrder();
    return s_failures == 0 ? 0 : 1;
}
