// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// FBX files that are small and ask for hours: many models above a bone, or
// many layers on it or on a blend shape, over a clip of any length. Clips of
// them are refused before they are sampled, and a skeleton that may not look
// at its clips to the end still plays them right. What reading a stack takes
// from the bound is asked of the reader itself.

#include "fbx_anim.h"
#include "fbx_document.h"
#include "fbx_take.h"
#include "fbx_work.h"
#include "test_harness.h"

#include "maul-anim/base.h"
#include "maul-anim/build.h"
#include "maul-anim/clip.h"
#include "maul-anim/import.h"
#include "maul-anim/pose.h"
#include "maul-anim/skeleton.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// An FBX second, and the scene's 30 samples in it.
static const long long kSecond = 46186158000;

// Nulls above the hips, layers that turn them, and the clip's length. The
// spine hangs from the hips at 1 along x and ignores their scale. A second
// clip of one second scales the hips along x from 1 to 3 where asked. The
// hips' mesh has a shape, and so many layers drive its weight; a layer's
// other names, the first curve node's properties and the keys of the turning
// curves are as many as asked, and stacks past the first share its layers.
typedef struct Scene
{
    int nulls;
    int layers;
    int shapeLayers;
    int names;
    int properties;
    int keys;
    int stacks;
    int seconds;
    bool scaled;
} Scene;

static char s_objects[1 << 19];
static char s_links[1 << 18];
static char s_text[1 << 20];
static _Alignas(16) uint8_t s_skeletonFile[4096];
static _Alignas(16) uint8_t s_clipFile[1 << 16];

static size_t s_objectsLength;
static size_t s_linksLength;
// Properties written ahead of a curve node's own.
static int s_properties;

static void Grow(size_t* length, size_t size, int added)
{
    bool fits = added > 0 && (size_t)added < size - *length;
    CHECK(fits, "the document fits");
    *length += fits ? (size_t)added : 0;
}

#define OBJECT(...)                                                                                \
    Grow(&s_objectsLength, sizeof s_objects,                                                       \
         snprintf(s_objects + s_objectsLength, sizeof s_objects - s_objectsLength, __VA_ARGS__))
#define LINK(...)                                                                                  \
    Grow(&s_linksLength, sizeof s_links,                                                           \
         snprintf(s_links + s_linksLength, sizeof s_links - s_linksLength, __VA_ARGS__))

static void Stack(int id, long long ticks)
{
    OBJECT(" AnimationStack: %d, \"AnimStack::S%d\", \"\" {\n  Properties70: {\n"
           "   P: \"LocalStart\", \"KTime\", \"\", \"A\",0\n"
           "   P: \"LocalStop\", \"KTime\", \"\", \"A\",%lld\n  }\n }\n",
           id, id, ticks);
    LINK(" C: \"OO\",%d,0\n", id);
}

// A curve whose first component goes from one value to another, over more
// keys at the first's time where asked.
static void Curve(int id, long long ticks, int keys, int from, int to)
{
    int more = keys > 2 ? keys - 2 : 0;
    OBJECT(" AnimationCurve: %d, \"AnimCurve::\", \"\" {\n  KeyTime: *%d {\n   a: ", id, more + 2);
    for (int k = 0; k < more; ++k)
    {
        OBJECT("%s", "0,");
    }
    OBJECT("0,%lld\n  }\n  KeyValueFloat: *%d {\n   a: ", ticks, more + 2);
    for (int k = 0; k < more; ++k)
    {
        OBJECT("%d,", from);
    }
    OBJECT("%d,%d\n  }\n  KeyAttrFlags: *1 {\n   a: 4\n  }\n"
           "  KeyAttrDataFloat: *4 {\n   a: 0,0,0,0\n  }\n  KeyAttrRefCount: *1 {\n   a: %d\n  }\n"
           " }\n",
           from, to, more + 2);
}

// A layer of a stack, and on it a curve for the first component of an
// object's property.
static void Layer(int stack, int id, long long ticks, int keys, int object, const char* property,
                  int from, int to)
{
    OBJECT(" AnimationLayer: %d, \"AnimLayer::L\", \"\" {\n  Properties70: {\n"
           "   P: \"Weight\", \"Number\", \"\", \"A\",100\n  }\n }\n",
           id);
    OBJECT(" AnimationCurveNode: %d, \"AnimCurveNode::N\", \"\" {\n  Properties70: {\n", id + 1);
    for (int k = 0; k < s_properties; ++k)
    {
        OBJECT("   P: \"J%d\", \"Number\", \"\", \"A\",0\n", k);
    }
    OBJECT("   P: \"d|X\", \"Number\", \"\", \"A\",%d\n"
           "   P: \"d|Y\", \"Number\", \"\", \"A\",%d\n"
           "   P: \"d|Z\", \"Number\", \"\", \"A\",%d\n  }\n }\n",
           from, from, from);
    Curve(id + 2, ticks, keys, from, to);
    LINK(" C: \"OO\",%d,%d\n C: \"OO\",%d,%d\n", id, stack, id + 1, id);
    LINK(" C: \"OP\",%d,%d, \"%s\"\n C: \"OP\",%d,%d, \"d|X\"\n", id + 1, object, property, id + 2,
         id + 1);
}

static void Write(const Scene* scene)
{
    s_objectsLength = 0;
    s_linksLength = 0;
    for (int k = 0; k < scene->nulls; ++k)
    {
        OBJECT(" Model: %d, \"Model::N%d\", \"Null\" {\n }\n", 1000 + k, k);
        LINK(" C: \"OO\",%d,%d\n", 1000 + k, k > 0 ? 999 + k : 0);
    }
    OBJECT("%s", " Model: 1, \"Model::Hips\", \"LimbNode\" {\n }\n"
                 " Model: 2, \"Model::Spine\", \"LimbNode\" {\n  Properties70: {\n"
                 "   P: \"InheritType\", \"enum\", \"\", \"A\",2\n"
                 "   P: \"Lcl Translation\", \"Lcl Translation\", \"\", \"A\",1,0,0\n"
                 "   P: \"Lcl Rotation\", \"Lcl Rotation\", \"\", \"A\",0,0,45\n  }\n }\n");
    LINK(" C: \"OO\",1,%d\n C: \"OO\",2,1\n", scene->nulls > 0 ? 999 + scene->nulls : 0);
    if (scene->shapeLayers > 0)
    {
        OBJECT("%s", " Geometry: 3, \"Geometry::Face\", \"Mesh\" {\n  Properties70: {\n"
                     "   P: \"Smile\", \"Number\", \"\", \"A\",0\n  }\n"
                     "  Shape: \"Smile\" {\n   Indexes: *1 {\n    a: 0\n   }\n"
                     "   Vertices: *3 {\n    a: 0,0,0\n   }\n  }\n }\n");
        LINK("%s", " C: \"OO\",3,1\n");
    }
    // A scale on one axis that stays 1: the spine has to be looked at.
    long long ticks = kSecond * scene->seconds;
    Stack(100000, ticks);
    s_properties = scene->properties;
    Layer(100000, 100001, ticks, 2, 1, "Lcl Scaling", 1, 1);
    s_properties = 0;
    for (int k = 0; k < scene->layers; ++k)
    {
        Layer(100000, 100010 + 10 * k, ticks, scene->keys, 1, "Lcl Rotation", 0, 0);
    }
    for (int k = 0; k < scene->shapeLayers; ++k)
    {
        // One curve node under all of them.
        if (k == 0)
        {
            Layer(100000, 500000, ticks, 2, 3, "Smile", 0, 100);
            continue;
        }
        OBJECT(" AnimationLayer: %d, \"AnimLayer::L\", \"\" {\n }\n", 500002 + k);
        LINK(" C: \"OO\",%d,100000\n C: \"OO\",500001,%d\n", 500002 + k, 500002 + k);
    }
    for (int k = 0; k < scene->names; ++k)
    {
        LINK(" C: \"OP\",100002,100001, \"W%d\"\n", k);
    }
    for (int k = 1; k < scene->stacks; ++k)
    {
        Stack(800000 + k, ticks);
        LINK(" C: \"OO\",100001,%d\n", 800000 + k);
    }
    if (scene->scaled)
    {
        Stack(900000, kSecond);
        Layer(900000, 900001, kSecond, 2, 1, "Lcl Scaling", 1, 3);
    }
    int length = snprintf(s_text, sizeof s_text,
                          "; FBX 7.%d.0 project file\nObjects: {\n%s}\nConnections: {\n%s}\n",
                          scene->shapeLayers > 0 ? 1 : 4, s_objects, s_links);
    CHECK(length > 0 && (size_t)length < sizeof s_text, "the document written");
}

// Builds the scene's skeleton and one of its clips: the count of bones, and
// the clip's result.
static uint32_t Import(const Scene* scene, uint32_t index, maniSkeleton* skeleton, maniClip* clip,
                       maniImportResult* out)
{
    Write(scene);
    maniBuilderDef def = maniDefaultBuilderDef();
    maniBuilder* builder = NULL;
    maniFbx* fbx = NULL;
    maniFbxOptions options = maniDefaultFbxOptions();
    maniImportClipOptions settings = maniDefaultImportClipOptions();
    size_t size = 0;
    bool ready = maniCreateBuilder(&def, &builder) == mani_success &&
                 maniOpenFbx(builder, s_text, strlen(s_text), &fbx).result == mani_success &&
                 maniBuildFbxSkeleton(builder, fbx, 0, &options).result == mani_success &&
                 maniBuilder_CopyBuilt(builder, s_skeletonFile, sizeof s_skeletonFile, &size) ==
                     mani_success &&
                 maniOpenSkeleton(s_skeletonFile, size, skeleton).result == mani_success;
    CHECK(ready, "the skeleton");
    *out = (maniImportResult){mani_errorInvalid, 0, 0, 0};
    if (ready)
    {
        *out = maniBuildFbxClip(builder, fbx, index, skeleton, &options, &settings, NULL);
    }
    if (out->result == mani_success)
    {
        CHECK(maniBuilder_CopyBuilt(builder, s_clipFile, sizeof s_clipFile, &size) ==
                      mani_success &&
                  maniOpenClip(s_clipFile, size, clip).result == mani_success,
              "the clip opens");
    }
    maniCloseFbx(fbx);
    maniDestroyBuilder(builder);
    return ready ? maniSkeleton_GetBoneCount(skeleton) : 0;
}

static bool TooLong(maniImportResult r)
{
    return r.result == mani_errorFormat && r.reason == maniImportReasonBuild &&
           r.item == maniBuildReasonTiming;
}

static void TestClips(void)
{
    maniSkeleton skeleton;
    maniClip clip;
    maniImportResult r;
    Import(&(Scene){.nulls = 1000, .seconds = 10}, 0, &skeleton, &clip, &r);
    CHECK(r.result == mani_success, "a thousand models above for ten seconds");
    Import(&(Scene){.nulls = 1000, .seconds = 3000}, 0, &skeleton, &clip, &r);
    CHECK(TooLong(r), "and not for three thousand");
    Import(&(Scene){.layers = 400, .seconds = 10}, 0, &skeleton, &clip, &r);
    CHECK(r.result == mani_success, "four hundred layers for ten seconds");
    Import(&(Scene){.layers = 400, .seconds = 7000}, 0, &skeleton, &clip, &r);
    CHECK(TooLong(r), "and not for seven thousand");
}

// Before 7.2 a shape's weight is a property of its mesh: the layers on it
// are counted as a bone's are.
static void TestShapes(void)
{
    maniSkeleton skeleton;
    maniClip clip;
    maniImportResult r;
    Import(&(Scene){.shapeLayers = 400, .seconds = 10}, 0, &skeleton, &clip, &r);
    float smile = 0.0f;
    uint32_t count = 0;
    CHECK(r.result == mani_success && maniClip_GetFloatTrackCount(&clip) == 1 &&
              maniClip_SampleFloats(&clip, 10.0f, &smile, 1, &count) == mani_success &&
              fabsf(smile - 400.0f) < 1e-3f,
          "four hundred layers add to a shape's weight");
    Import(&(Scene){.shapeLayers = 3000, .seconds = 900}, 0, &skeleton, &clip, &r);
    CHECK(TooLong(r), "and three thousand layers not for fifteen minutes");
}

// The steps reading the scene's first stacks takes, all of them or the one
// property's, and whether a bound of one less refuses it.
static uint64_t ReadSteps(const Scene* scene, const char* property, uint32_t* weights)
{
    static const uint64_t kMany = 1u << 30;
    Write(scene);
    maniBuilderDef def = maniDefaultBuilderDef();
    maniBuilder* builder = NULL;
    maniFbx* fbx = NULL;
    bool open = maniCreateBuilder(&def, &builder) == mani_success &&
                maniOpenFbx(builder, s_text, strlen(s_text), &fbx).result == mani_success;
    CHECK(open, "opens");
    maniFbxWork work = {kMany};
    size_t length = property != NULL ? strlen(property) : 0;
    for (uint32_t k = 0; open && k < maniFbxStackCount(fbx); ++k)
    {
        maniFbxAnimation a;
        bool read = maniFbxReadStackOf(fbx, k, property, length, &work, &a).result == mani_success;
        CHECK(read, "a stack");
        *weights = read && a.layerCount > 0 ? a.layers[0].weightChannel : MANI_FBX_NONE;
        if (read)
        {
            maniFbxReleaseAnimation(fbx, &a);
        }
    }
    uint64_t steps = kMany - work.left;
    if (open && maniFbxStackCount(fbx) == 1)
    {
        maniFbxAnimation a;
        maniFbxWork enough = {steps + 1};
        maniFbxWork less = {steps};
        bool fits =
            maniFbxReadStackOf(fbx, 0, property, length, &enough, &a).result == mani_success;
        if (fits)
        {
            maniFbxReleaseAnimation(fbx, &a);
        }
        CHECK(fits && TooLong(maniFbxReadStackOf(fbx, 0, property, length, &less, &a)) &&
                  less.left == 0,
              "refused where the steps run out");
    }
    maniCloseFbx(fbx);
    maniDestroyBuilder(builder);
    return steps;
}

// What is read of a stack counts: its keys, the channels on a layer itself,
// and a layer again for each stack that has it.
static void TestReading(void)
{
    uint32_t weight = 0;
    uint64_t least = ReadSteps(&(Scene){.layers = 1, .seconds = 10}, NULL, &weight);
    CHECK(least < 200 && weight == MANI_FBX_NONE, "a small stack takes few steps");
    uint64_t keys = ReadSteps(&(Scene){.layers = 1, .keys = 5002, .seconds = 10}, NULL, &weight);
    CHECK(keys == least + 5000, "a step a key");
    uint64_t names = ReadSteps(&(Scene){.layers = 1, .names = 1000, .seconds = 10}, NULL, &weight);
    CHECK(names >= least + 2000 && weight == MANI_FBX_NONE, "the channels on a layer");
    uint64_t properties =
        ReadSteps(&(Scene){.layers = 1, .properties = 1000, .seconds = 10}, NULL, &weight);
    CHECK(properties >= least + 2000, "the properties searched for each curve");
    uint64_t one = ReadSteps(&(Scene){.seconds = 10}, NULL, &weight);
    uint64_t many = ReadSteps(&(Scene){.stacks = 100, .seconds = 10}, NULL, &weight);
    CHECK(many >= 100 * one, "a layer under a hundred stacks");
    uint64_t scales =
        ReadSteps(&(Scene){.layers = 1, .keys = 5002, .seconds = 10}, "Lcl Scaling", &weight);
    CHECK(scales < least, "and nothing for the keys of a property not read");
}

// Where the look at the clips may not be finished, the hips get the helper
// the spine may need, and a clip that needs it plays as with one that was
// seen to be needed.
static void TestSkeletons(void)
{
    maniSkeleton skeleton;
    maniClip clip;
    maniImportResult r;
    CHECK(Import(&(Scene){.nulls = 1000, .seconds = 10}, 0, &skeleton, &clip, &r) == 2,
          "no helper where none is needed");
    CHECK(Import(&(Scene){.nulls = 1000, .seconds = 3000}, 0, &skeleton, &clip, &r) == 3 &&
              maniSkeleton_FindBone(&skeleton, "Hips#unscaled", 13) != MANI_NO_BONE,
          "one unseen past the bound");
    const Scene kScenes[2] = {{.nulls = 1000, .seconds = 10, .scaled = true},
                              {.nulls = 1000, .seconds = 3000, .scaled = true}};
    for (int k = 0; k < 2; ++k)
    {
        static _Alignas(MANI_POSE_ALIGNMENT) uint8_t memory[4096];
        maniPose* pose = NULL;
        bool played = Import(&kScenes[k], 1, &skeleton, &clip, &r) == 3 &&
                      r.result == mani_success &&
                      maniInitPose(&skeleton, memory, sizeof memory, &pose) == mani_success &&
                      maniClip_Sample(&clip, &skeleton, 1.0f, pose) == mani_success &&
                      maniPose_ComputeModel(pose, &skeleton) == mani_success;
        CHECK(played, "the clip that scales");
        if (!played)
        {
            continue;
        }
        maniAffine spine = maniPose_GetModel(pose, maniSkeleton_FindBone(&skeleton, "Spine", 5));
        float half = sqrtf(0.5f);
        CHECK(fabsf(spine.m[9] - 3.0f) < 1e-4f && fabsf(spine.m[10]) < 1e-4f &&
                  fabsf(spine.m[0] - half) < 1e-4f && fabsf(spine.m[1] - half) < 1e-4f,
              "the spine carried by the hips' scale and not scaled by it");
    }
}

int main(void)
{
    TestClips();
    TestShapes();
    TestReading();
    TestSkeletons();
    return s_failures == 0 ? 0 : 1;
}
