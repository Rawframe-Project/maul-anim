// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The sample rate a glTF's keys show, and how far its clip strays from
// them: a thigh and a shin that turn about z, a foot without keys at the
// end, and a node above them. Every turn is about one axis, so the
// reference is plane geometry, written here in binary64.

#include "test_gltf_sweep.h"
#include "test_harness.h"

#include "maul-anim/base.h"
#include "maul-anim/build.h"
#include "maul-anim/clip.h"
#include "maul-anim/import.h"
#include "maul-anim/pose.h"
#include "maul-anim/skeleton.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum
{
    kMostKeys = 64,
    kJoints = 3,
    // Floats: the times, then a rotation a key for each joint.
    kFloats = kMostKeys * (1 + 4 * kJoints)
};

// The bones' lengths: the thigh's, the shin's.
static const double kThigh = 0.5;
static const double kShin = 0.45;

// The keys: the times, and the angles about z of the node above, the
// thigh and the shin.
typedef struct Keys
{
    float times[kMostKeys];
    double angles[kJoints][kMostKeys];
    uint32_t count;
} Keys;

static char s_json[1 << 18];
// The node above's scale: 0.01 for a leg in centimeters.
static double s_scale = 1.0;
static _Alignas(16) uint8_t s_skeletonFile[4096];
static _Alignas(16) uint8_t s_clipFile[1 << 19];
static size_t s_clipSize;

static void Base64(const uint8_t* bytes, size_t size, char* out)
{
    static const char kDigits[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t o = 0;
    for (size_t i = 0; i < size; i += 3)
    {
        uint32_t group = (uint32_t)bytes[i] << 16;
        group |= i + 1 < size ? (uint32_t)bytes[i + 1] << 8 : 0;
        group |= i + 2 < size ? bytes[i + 2] : 0;
        out[o++] = kDigits[group >> 18];
        out[o++] = kDigits[(group >> 12) & 63];
        out[o++] = i + 1 < size ? kDigits[(group >> 6) & 63] : '=';
        out[o++] = i + 2 < size ? kDigits[group & 63] : '=';
    }
    out[o] = '\0';
}

static void Document(const Keys* keys, const char* interpolation)
{
    static float floats[kFloats];
    static char digits[kFloats * 6];
    memset(floats, 0, sizeof floats);
    memcpy(floats, keys->times, keys->count * sizeof(float));
    for (uint32_t j = 0; j < kJoints; ++j)
    {
        float* q = floats + kMostKeys * (1 + 4 * (size_t)j);
        for (uint32_t k = 0; k < keys->count; ++k)
        {
            q[4 * k + 2] = (float)sin(0.5 * keys->angles[j][k]);
            q[4 * k + 3] = (float)cos(0.5 * keys->angles[j][k]);
        }
    }
    Base64((const uint8_t*)floats, sizeof floats, digits);
    int size = (int)sizeof floats;
    int rotations = (int)(kMostKeys * sizeof(float));
    int n = (int)keys->count;
    snprintf(s_json, sizeof s_json,
             "{\"asset\":{\"version\":\"2.0\"},\"nodes\":[{\"name\":\"above\",\"scale\":[%.9g,%.9g,"
             "%.9g],\"children\":[1]},"
             "{\"name\":\"thigh\",\"children\":[2]},"
             "{\"name\":\"shin\",\"translation\":[0,%.9g,0],\"children\":[3]},"
             "{\"name\":\"foot\",\"translation\":[0,%.9g,0]}],\"skins\":[{\"joints\":[1,2,3]}],"
             "\"buffers\":[{\"byteLength\":%d,\"uri\":\"data:application/octet-stream;base64,%s\"}]"
             ",\"bufferViews\":[{\"buffer\":0,\"byteLength\":%d}],\"accessors\":["
             "{\"bufferView\":0,\"componentType\":5126,\"count\":%d,\"type\":\"SCALAR\"},"
             "{\"bufferView\":0,\"byteOffset\":%d,\"componentType\":5126,\"count\":%d,\"type\":"
             "\"VEC4\"},"
             "{\"bufferView\":0,\"byteOffset\":%d,\"componentType\":5126,\"count\":%d,\"type\":"
             "\"VEC4\"},"
             "{\"bufferView\":0,\"byteOffset\":%d,\"componentType\":5126,\"count\":%d,\"type\":"
             "\"VEC4\"}],\"animations\":[{\"samplers\":["
             "{\"input\":0,\"output\":1,\"interpolation\":\"%s\"},"
             "{\"input\":0,\"output\":2,\"interpolation\":\"%s\"},"
             "{\"input\":0,\"output\":3,\"interpolation\":\"%s\"}],\"channels\":["
             "{\"sampler\":0,\"target\":{\"node\":0,\"path\":\"rotation\"}},"
             "{\"sampler\":1,\"target\":{\"node\":1,\"path\":\"rotation\"}},"
             "{\"sampler\":2,\"target\":{\"node\":2,\"path\":\"rotation\"}}]}]}",
             s_scale, s_scale, s_scale, kThigh / s_scale, kShin / s_scale, size, digits, size, n,
             rotations, n, 5 * rotations, n, 9 * rotations, n, interpolation, interpolation,
             interpolation);
}

// The document's clip at a rate (0 for the keys' own), the node above the
// thigh folded into it or not.
static maniGltfClipReport Import(float rate, bool fold)
{
    maniGltfClipReport report = {0};
    maniBuilderDef def = maniDefaultBuilderDef();
    maniBuilder* builder = NULL;
    maniGltf* gltf = NULL;
    maniSkeleton skeleton;
    size_t size = 0;
    maniGltfOptions options = maniDefaultGltfOptions();
    options.foldPlacement = fold ? 1 : 0;
    maniImportClipOptions clipOptions = maniDefaultImportClipOptions();
    clipOptions.sampleRate = rate;
    bool ready = maniCreateBuilder(&def, &builder) == mani_success &&
                 maniOpenGltf(builder, s_json, strlen(s_json), &gltf).result == mani_success &&
                 maniBuildGltfSkeleton(builder, gltf, 0, &options).result == mani_success &&
                 maniBuilder_CopyBuilt(builder, s_skeletonFile, sizeof s_skeletonFile, &size) ==
                     mani_success &&
                 maniOpenSkeleton(s_skeletonFile, size, &skeleton).result == mani_success;
    CHECK(ready, "the skeleton");
    if (ready)
    {
        static uint8_t before[sizeof s_clipFile];
        size_t length = 0;
        maniClip clip;
        CHECK(maniBuildGltfClip(builder, gltf, 0, &skeleton, &options, &clipOptions, NULL).result ==
                      mani_success &&
                  maniBuilder_CopyBuilt(builder, before, sizeof before, &length) == mani_success &&
                  maniBuildGltfClip(builder, gltf, 0, &skeleton, &options, &clipOptions, &report)
                          .result == mani_success &&
                  maniBuilder_CopyBuilt(builder, s_clipFile, sizeof s_clipFile, &s_clipSize) ==
                      mani_success &&
                  maniOpenClip(s_clipFile, s_clipSize, &clip).result == mani_success &&
                  maniClip_GetSampleRate(&clip) == report.sampleRate,
              "the clip, and its rate told");
        CHECK(length == s_clipSize && memcmp(before, s_clipFile, length) == 0,
              "the same clip without a report");
        CHECK(report.channelCount == (fold ? 3u : 2u), "its channels");
    }
    maniCloseGltf(gltf);
    maniDestroyBuilder(builder);
    return report;
}

// A leg in centimeters under a node of scale 0.01, and one in hundreds of
// meters, stray as far in the scene as one in meters, and get its rate.
static void CheckUnits(const Keys* keys)
{
    static const double kScales[2] = {0.01, 100.0};
    static const float kRates[2] = {0.0f, 30.0f};
    for (int c = 0; c < 4; ++c)
    {
        s_scale = 1.0;
        Document(keys, "LINEAR");
        maniGltfClipReport meters = Import(kRates[c / 2], c % 2 != 0);
        for (int i = 0; i < 2; ++i)
        {
            s_scale = kScales[i];
            Document(keys, "LINEAR");
            maniGltfClipReport other = Import(kRates[c / 2], c % 2 != 0);
            CHECK(other.sampleRate == meters.sampleRate, "the rate in any unit");
            CHECK(fabs((double)other.error - (double)meters.error) <
                      1e-6 + 1e-4 * (double)meters.error,
                  "the distance in meters in any unit");
        }
    }
    s_scale = 1.0;
}

// Small turns, a count of keys at a rate, the first at frame `first`.
static Keys Steady(double rate, uint32_t count, uint32_t first)
{
    Keys keys = {.count = count};
    for (uint32_t k = 0; k < count; ++k)
    {
        keys.times[k] = (float)((double)(first + k) / rate);
        for (uint32_t j = 0; j < kJoints; ++j)
        {
            keys.angles[j][k] = 0.02 * sin(1.3 * (double)k + (double)j);
        }
    }
    return keys;
}

static void TestRates(void)
{
    static const double kCases[][2] = {{30.0, 30.0},
                                       {24.0, 24.0},
                                       {25.0, 25.0},
                                       {48.0, 48.0},
                                       {50.0, 50.0},
                                       {60.0, 60.0},
                                       {72.0, 72.0},
                                       {90.0, 90.0},
                                       {120.0, 120.0},
                                       {144.0, 144.0},
                                       {240.0, 240.0},
                                       {29.0, 29.0},
                                       {239.0, 239.0},
                                       // Fewer keys a second than a clip has samples: a multiple.
                                       {1.0, 30.0},
                                       {15.0, 30.0},
                                       {12.0, 24.0},
                                       {8.0, 24.0},
                                       {12.5, 25.0},
                                       {20.0, 60.0},
                                       {24000.0 / 1001.0, 24000.0 / 1001.0},
                                       {30000.0 / 1001.0, 30000.0 / 1001.0},
                                       {60000.0 / 1001.0, 60000.0 / 1001.0},
                                       {120000.0 / 1001.0, 120000.0 / 1001.0}};
    for (size_t i = 0; i < sizeof kCases / sizeof kCases[0]; ++i)
    {
        // From the start, from frame 1 as Blender has it, and hours in.
        static const uint32_t kFirst[3] = {0, 1, 4000};
        for (int f = 0; f < 3; ++f)
        {
            Keys keys = Steady(kCases[i][0], 20, kFirst[f]);
            if (f == 2)
            {
                keys.times[0] = 0.0f;
            }
            if (f == 2 && kCases[i][0] < 20.0)
            {
                continue;
            }
            Document(&keys, "LINEAR");
            maniGltfClipReport report = Import(0.0f, false);
            CHECK(report.sampleRate == (float)kCases[i][1], "the keys' rate");
        }
    }
    // Times written in whole milliseconds.
    static const double kWritten[8] = {24.0, 25.0, 30.0, 48.0, 60.0, 90.0, 120.0, 144.0};
    for (int i = 0; i < 8; ++i)
    {
        Keys written = Steady(kWritten[i], 40, 1);
        for (uint32_t k = 0; k < written.count; ++k)
        {
            double milliseconds = floor(1000.0 * (double)written.times[k] + 0.5);
            written.times[k] = (float)(milliseconds / 1000.0);
        }
        Document(&written, "LINEAR");
        CHECK(Import(0.0f, false).sampleRate == (float)kWritten[i], "the rate behind milliseconds");
    }
    // Few keys: 1.37 s is a frame of 100, which so few do not show, and 30
    // holds the line between them. 0.875 s is one of 24.
    Keys few = {.times = {0.0f, 1.37f}, .angles = {{0.0, 0.02}, {0.0, 0.02}}, .count = 2};
    Document(&few, "LINEAR");
    CHECK(Import(0.0f, false).sampleRate == 30.0f, "no rate by chance");
    few.times[1] = 0.875f;
    Document(&few, "LINEAR");
    CHECK(Import(0.0f, false).sampleRate == 24.0f, "a usual rate from one key");
    // A rate asked for is taken as it is.
    Keys keys = Steady(24.0, 20, 0);
    Document(&keys, "LINEAR");
    CHECK(Import(30.0f, false).sampleRate == 30.0f, "the rate asked for");
}

// A joint's angle at a time by glTF's slerp: even in the angle.
static double AngleAt(const Keys* keys, uint32_t joint, double time)
{
    uint32_t k = 0;
    while (k + 1 < keys->count && (double)keys->times[k + 1] <= time)
    {
        ++k;
    }
    const double* a = keys->angles[joint];
    if (k + 1 == keys->count || time < (double)keys->times[0])
    {
        return a[k];
    }
    double t0 = (double)keys->times[k];
    double u = (time - t0) / ((double)keys->times[k + 1] - t0);
    return a[k] + u * (a[k + 1] - a[k]);
}

// Between two angles the straight way, normalized.
static double Straight(double a, double b, double u)
{
    double s = (1.0 - u) * sin(0.5 * a) + u * sin(0.5 * b);
    double c = (1.0 - u) * cos(0.5 * a) + u * cos(0.5 * b);
    return 2.0 * atan2(s, c);
}

static double Apart(const double a[2], const double b[2])
{
    return hypot(a[0] - b[0], a[1] - b[1]);
}

// A bone's point at (x, y) in it, the bone at `at`, turned by angle.
static void Point(const double at[2], double angle, double x, double y, double out[2])
{
    out[0] = at[0] + cos(angle) * x - sin(angle) * y;
    out[1] = at[1] + sin(angle) * x + cos(angle) * y;
}

// The farthest any point measured lies off in the two poses of a leg.
static double LegApart(const double a[2], const double b[2])
{
    const double origin[2] = {0.0, 0.0};
    double worst = 0.0;
    double knees[2][2];
    Point(origin, a[0], 0.0, kThigh, knees[0]);
    Point(origin, b[0], 0.0, kThigh, knees[1]);
    const double points[3][2] = {{0.03, 0.0}, {0.0, 0.03}, {0.0, kShin}};
    for (int p = 0; p < 3; ++p)
    {
        double at[2][2];
        if (p < 2)
        {
            Point(origin, a[0], points[p][0], points[p][1], at[0]);
            Point(origin, b[0], points[p][0], points[p][1], at[1]);
            worst = fmax(worst, Apart(at[0], at[1]));
        }
        Point(knees[0], a[0] + a[1], points[p][0], points[p][1], at[0]);
        Point(knees[1], b[0] + b[1], points[p][0], points[p][1], at[1]);
        worst = fmax(worst, Apart(at[0], at[1]));
    }
    return worst;
}

// How far the leg strays at a rate, at 64 times between any two samples.
static double Reference(const Keys* keys, double rate, bool fold)
{
    double worst = 0.0;
    double duration = (double)keys->times[keys->count - 1];
    for (uint32_t k = 0; (double)k / rate < duration - 1e-6; ++k)
    {
        double t0 = (double)k / rate;
        double t1 = fmin((double)(k + 1) / rate, duration);
        for (int i = 1; i < 64; ++i)
        {
            double u = (double)i / 64.0;
            double ends[3][2];
            const double times[3] = {t0, t1, t0 + u * (t1 - t0)};
            for (int e = 0; e < 3; ++e)
            {
                ends[e][0] = AngleAt(keys, 1, times[e]) + (fold ? AngleAt(keys, 0, times[e]) : 0.0);
                ends[e][1] = AngleAt(keys, 2, times[e]);
            }
            const double played[2] = {Straight(ends[0][0], ends[1][0], u),
                                      Straight(ends[0][1], ends[1][1], u)};
            worst = fmax(worst, LegApart(ends[2], played));
        }
    }
    return worst;
}

// A run's wide turns 24 times a second: at the keys' own rate only the arc
// is cut, which no measure halfway between samples would see.
static void TestError(void)
{
    Keys keys = {.count = 25};
    for (uint32_t k = 0; k < keys.count; ++k)
    {
        keys.times[k] = (float)((double)k / 24.0);
        keys.angles[0][k] = 0.1 * cos(0.9 * (double)k);
        keys.angles[1][k] = 0.5 * sin(0.8 * (double)k);
        keys.angles[2][k] = 0.6 * cos(1.1 * (double)k);
    }
    Document(&keys, "LINEAR");
    static const float kRates[5] = {0.0f, 30.0f, 48.0f, 72.0f, 17.5f};
    for (int fold = 0; fold < 2; ++fold)
    {
        for (int i = 0; i < 5; ++i)
        {
            maniGltfClipReport report = Import(kRates[i], fold != 0);
            CHECK(report.sampleRate == (i == 0 ? 24.0f : kRates[i]), "the rate");
            double want = Reference(&keys, (double)report.sampleRate, fold != 0);
            double got = (double)report.error;
            CHECK(got <= want + 1e-6 && got >= 0.9 * want - 1e-6, "the farthest a bone strays");
            CHECK(report.errorTime > 0.0f && report.errorTime < 1.0f && report.errorBone == 1,
                  "when, and the shin with its foot");
            if (i < 2)
            {
                CHECK(i == 0 ? got < 0.004 : got > 0.02,
                      "little at the keys' rate, much beside it");
            }
        }
    }
}

// Keys at no rate: the lowest of 30 and its doubles within a millimeter,
// or the highest.
static void TestNoRate(void)
{
    Keys last = {.count = 0};
    static const double kTurns[4] = {0.0005, 0.02, 0.08, 0.5};
    static const float kWant[4] = {30.0f, 0.0f, 0.0f, 240.0f};
    for (int fold = 0; fold < 2; ++fold)
    {
        for (int c = 0; c < 4; ++c)
        {
            Keys keys = {.count = 16};
            for (uint32_t k = 0; k < keys.count; ++k)
            {
                keys.times[k] = (float)(0.0713 * (double)k + 0.011 * sin(2.3 * (double)k));
                for (uint32_t j = 0; j < kJoints; ++j)
                {
                    keys.angles[j][k] = kTurns[c] * sin(1.9 * (double)k + 0.7 * (double)j);
                }
            }
            Document(&keys, "LINEAR");
            last = c == 2 ? keys : last;
            maniGltfClipReport report = Import(0.0f, fold != 0);
            float rate = report.sampleRate;
            CHECK(rate == 30.0f || rate == 60.0f || rate == 120.0f || rate == 240.0f, "a double");
            CHECK(kWant[c] == 0.0f || rate == kWant[c], "the lowest, and the highest");
            CHECK(rate == 240.0f || report.error <= 0.001f, "within a millimeter");
            CHECK(rate == 30.0f || Import(0.5f * rate, fold != 0).error > 0.001f,
                  "and not at half the rate");
            double want = Reference(&keys, (double)rate, fold != 0);
            CHECK((double)report.error <= want + 1e-6 && (double)report.error >= 0.9 * want - 1e-6,
                  "as far as it says");
        }
    }
    // The last of them, its clip measured at four rates, where memory runs
    // out at each block in turn.
    GltfSweep sweep = {s_json, 0, UINT32_MAX, false};
    CHECK(TestSweep(GltfSweepWork, &sweep, 8192), "allocation failures handled, nothing kept");
    CheckUnits(&last);
    // Turns small enough that the unit decides the rate.
    for (uint32_t k = 0; k < last.count; ++k)
    {
        for (uint32_t j = 0; j < kJoints; ++j)
        {
            last.angles[j][k] *= 0.02;
        }
    }
    CheckUnits(&last);
    // Steps play late, which is told by no distance.
    Document(&last, "STEP");
    maniGltfClipReport report = Import(0.0f, false);
    CHECK(report.sampleRate == 30.0f && report.error == 0.0f, "steps do not stray");
}

// One key: one sample, and nothing between.
static void TestOneKey(void)
{
    Keys keys = Steady(24.0, 1, 0);
    Document(&keys, "LINEAR");
    maniGltfClipReport report = Import(0.0f, true);
    CHECK(report.sampleRate == 30.0f && report.error == 0.0f, "a pose");
}

// Memory in blocks of 16 MiB at most.
static void* AllocateSome(size_t size, size_t alignment, void* context)
{
    (void)alignment;
    (void)context;
    return size <= (size_t)16 << 20 ? malloc(size) : NULL;
}

static void ReleaseSome(void* memory, size_t size, size_t alignment, void* context)
{
    (void)size;
    (void)alignment;
    (void)context;
    free(memory);
}

// Adds a number between two texts to the document, length bytes so far.
static void Append(size_t* length, const char* before, int number, const char* after)
{
    size_t left = sizeof s_json - *length;
    int added = snprintf(s_json + *length, left, "%s%d%s", before, number, after);
    bool fits = added > 0 && (size_t)added < left;
    CHECK(fits, "the document fits");
    *length += fits ? (size_t)added : 0;
}

// A small file that names a clip of days for a thousand bones that do not
// move, on no rate: refused for its size, and not measured first, which
// would take hours.
static void TestLongClip(void)
{
    enum
    {
        kBones = 1000
    };
    const float floats[15] = {0.0f, 0.0123f, 500000.0f, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1};
    char digits[100];
    Base64((const uint8_t*)floats, sizeof floats, digits);
    int start =
        snprintf(s_json, sizeof s_json,
                 "{\"asset\":{\"version\":\"2.0\"},\"buffers\":[{\"byteLength\":60,\"uri\":"
                 "\"data:application/octet-stream;base64,%s\"}],\"bufferViews\":[{\"buffer\":0,"
                 "\"byteLength\":60}],",
                 digits);
    CHECK(start > 0, "the document's start");
    size_t length = strlen(s_json);
    Append(&length,
           "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":"
           "\"SCALAR\"},{\"bufferView\":0,\"byteOffset\":",
           12, ",\"componentType\":5126,\"count\":3,\"type\":\"VEC4\"}],");
    Append(&length, "\"animations\":[{\"samplers\":[{\"input\":0,\"output\":", 1,
           "}],\"channels\":[");
    for (int b = 0; b < kBones; ++b)
    {
        Append(&length,
               b > 0 ? ",{\"sampler\":0,\"target\":{\"node\":"
                     : "{\"sampler\":0,\"target\":{\"node\":",
               b, ",\"path\":\"rotation\"}}");
    }
    for (int b = 1; b < kBones; ++b)
    {
        Append(&length, b > 1 ? "{\"children\":[" : "]}],\"nodes\":[{\"children\":[", b, "]},");
    }
    Append(&length, "{}],\"skins\":[{\"joints\":[0,", kBones - 1, "]}]}");
    static _Alignas(16) uint8_t skeletonFile[1 << 18];
    maniBuilderDef def = maniDefaultBuilderDef();
    def.allocator = (maniAllocator){AllocateSome, ReleaseSome, NULL};
    maniBuilder* builder = NULL;
    maniGltf* gltf = NULL;
    maniSkeleton skeleton;
    size_t size = 0;
    maniGltfOptions options = maniDefaultGltfOptions();
    maniImportClipOptions clipOptions = maniDefaultImportClipOptions();
    CHECK(maniCreateBuilder(&def, &builder) == mani_success &&
              maniOpenGltf(builder, s_json, strlen(s_json), &gltf).result == mani_success &&
              maniBuildGltfSkeleton(builder, gltf, 0, &options).result == mani_success &&
              maniBuilder_CopyBuilt(builder, skeletonFile, sizeof skeletonFile, &size) ==
                  mani_success &&
              maniOpenSkeleton(skeletonFile, size, &skeleton).result == mani_success &&
              maniSkeleton_GetBoneCount(&skeleton) == kBones,
          "the skeleton");
    maniImportResult r =
        maniBuildGltfClip(builder, gltf, 0, &skeleton, &options, &clipOptions, NULL);
    // Where 32 bits cannot hold the size it is no matter of memory.
    bool tooLong = sizeof(size_t) < 8 && r.result == mani_errorFormat &&
                   r.reason == maniImportReasonBuild && r.item == maniBuildReasonTiming;
    CHECK(r.result == mani_errorCapacity || tooLong, "refused for its size");
    maniCloseGltf(gltf);
    maniDestroyBuilder(builder);
}

// A chain of nodes above a bone that holds still, folded into it: each of
// the first stands one along y, each of the others moves one along z and
// back in `end` seconds. Gives where the clip has the root halfway.
static maniImportResult BuildChain(int chain, int first, float end, maniVec3* halfway)
{
    const float floats[12] = {0.0f, 0.5f * end, end, 0, 0, 0, 0, 0, 1.0f, 0, 0, 0};
    char digits[80];
    Base64((const uint8_t*)floats, sizeof floats, digits);
    int start = snprintf(s_json, sizeof s_json,
                         "{\"asset\":{\"version\":\"2.0\"},\"buffers\":[{\"byteLength\":48,"
                         "\"uri\":\"data:application/octet-stream;base64,%s\"}],\"bufferViews\":["
                         "{\"buffer\":0,\"byteLength\":48}],",
                         digits);
    CHECK(start > 0, "the document's start");
    size_t length = strlen(s_json);
    Append(&length,
           "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":"
           "\"SCALAR\"},{\"bufferView\":0,\"byteOffset\":",
           12, ",\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}],");
    Append(&length, "\"animations\":[{\"samplers\":[{\"input\":0,\"output\":", 1,
           "}],\"channels\":[");
    for (int n = first; n < chain; ++n)
    {
        Append(&length,
               n > first ? ",{\"sampler\":0,\"target\":{\"node\":"
                         : "{\"sampler\":0,\"target\":{\"node\":",
               n, ",\"path\":\"translation\"}}");
    }
    for (int n = 1; n <= chain; ++n)
    {
        Append(&length,
               n > 1 ? "{\"translation\":[0,1,0],\"children\":["
                     : "]}],\"nodes\":[{\"translation\":[0,1,0],\"children\":[",
               n, "]},");
    }
    Append(&length, "{}],\"skins\":[{\"joints\":[", chain, "]}]}");
    maniBuilderDef def = maniDefaultBuilderDef();
    maniBuilder* builder = NULL;
    maniGltf* gltf = NULL;
    maniSkeleton skeleton;
    size_t size = 0;
    maniGltfOptions options = maniDefaultGltfOptions();
    options.foldPlacement = 1;
    maniImportClipOptions clipOptions = maniDefaultImportClipOptions();
    CHECK(maniCreateBuilder(&def, &builder) == mani_success &&
              maniOpenGltf(builder, s_json, strlen(s_json), &gltf).result == mani_success &&
              maniBuildGltfSkeleton(builder, gltf, 0, &options).result == mani_success &&
              maniBuilder_CopyBuilt(builder, s_skeletonFile, sizeof s_skeletonFile, &size) ==
                  mani_success &&
              maniOpenSkeleton(s_skeletonFile, size, &skeleton).result == mani_success,
          "the bone below the chain");
    maniImportResult r =
        maniBuildGltfClip(builder, gltf, 0, &skeleton, &options, &clipOptions, NULL);
    if (r.result == mani_success && end <= 2.0f)
    {
        static _Alignas(MANI_POSE_ALIGNMENT) uint8_t memory[4096];
        maniClip clip;
        maniPose* pose = NULL;
        maniTransform root = {0};
        CHECK(maniBuilder_CopyBuilt(builder, s_clipFile, sizeof s_clipFile, &size) ==
                      mani_success &&
                  maniOpenClip(s_clipFile, size, &clip).result == mani_success &&
                  maniInitPose(&skeleton, memory, sizeof memory, &pose) == mani_success &&
                  maniClip_Sample(&clip, &skeleton, 0.5f * end, pose) == mani_success &&
                  maniPose_ReadLocals(pose, 0, 1, &root) == mani_success,
              "the clip halfway");
        *halfway = root.translation;
    }
    maniCloseGltf(gltf);
    maniDestroyBuilder(builder);
    return r;
}

// The way to the root is read once and not at every sample, and a chain
// that moves for too long is refused before it is followed, which would take
// minutes.
static void TestChain(void)
{
    enum
    {
        kChain = 1000
    };
    static const int kFirst[3] = {0, 400, kChain - 1};
    for (int c = 0; c < 3; ++c)
    {
        maniVec3 root = {0.0f, 0.0f, 0.0f};
        maniImportResult r = BuildChain(kChain, kFirst[c], 2.0f, &root);
        CHECK(r.result == mani_success && root.x == 0.0f && root.y == (float)kFirst[c] &&
                  root.z == (float)(kChain - kFirst[c]),
              "the chain in the root, halfway");
        // One that moves alone may, and would fill the memory with its clip.
        if (c < 2)
        {
            r = BuildChain(kChain, kFirst[c], 100000.0f, &root);
            CHECK(r.result == mani_errorFormat && r.reason == maniImportReasonBuild &&
                      r.item == maniBuildReasonTiming,
                  "refused for its length");
        }
    }
}

int main(void)
{
    TestRates();
    TestError();
    TestNoRate();
    TestOneKey();
    TestLongClip();
    TestChain();
    return s_failures == 0 ? 0 : 1;
}
