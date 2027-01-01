// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The foot lock node, over a pose input node holding a leg: a planted
// foot's ankle kept where it was planted in the world as the
// character's placement moves and turns, carried back into the model
// (references in binary64 from the placement), beneath a
// mirror as it is drawn; a lifted foot fading
// over the release to its input, and planted again mid-fade held where
// the fade had it; the reset trigger dropping the hold; a saved state
// restored stepping as the saved one, its holds checked; a subset of
// the ankle bringing its leg and not the other bone; the JSON form
// written and read back to the same file; refused at build (a foot by
// its index, the release as scalar 0) and at open at the first wrong
// word; a file changed after the open to a bone past the skeleton
// passing its input. Run as test_graph_foot_lock --seed <graph file>
// <json file> it writes the graph's file and text, seeds of the fuzz
// targets.

// The seed writer uses fopen, which the Microsoft C library deprecates;
// the request comes before any header that reaches the C library.
#define _CRT_SECURE_NO_WARNINGS

#include "bytes.h"
#include "container.h"
#include "graph_file.h"
#include "graph_instance.h"
#include "graph_lock.h"
#include "graph_padding.h"
#include "graph_scratch.h"
#include "test_harness.h"

#include "maul-anim/base.h"
#include "maul-anim/build.h"
#include "maul-anim/graph.h"
#include "maul-anim/graphbuild.h"
#include "maul-anim/ik.h"
#include "maul-anim/mirror.h"
#include "maul-anim/mirrorbuild.h"
#include "maul-anim/pose.h"
#include "maul-anim/skeleton.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

enum
{
    kRoot,
    kHip,
    kKnee,
    kAnkle,
    kToe,
    kOther,
    kBones,
};

// Parameters: the pose input, the planted float, the placement, the
// reset trigger, a bool.
enum
{
    kBody,
    kPlanted,
    kPosition,
    kRotation,
    kReset,
    kLean,
    kParameters,
};

static _Alignas(16) uint8_t s_skeletonFile[4096];
static _Alignas(16) uint8_t s_file[16384];
static _Alignas(16) uint8_t s_crafted[16384];
static _Alignas(8) uint8_t s_bindingMemory[1024];
static _Alignas(8) uint8_t s_instanceMemory[2][16384];
static _Alignas(8) uint8_t s_saved[2][16384];
static _Alignas(32) uint8_t s_scratch[65536];
static _Alignas(MANI_GRAPH_SUBSET_ALIGNMENT) uint8_t s_plan[1024];
static _Alignas(MANI_POSE_ALIGNMENT) uint8_t s_poseMemory[3][4096];
static maniSkeleton s_skeleton;
static maniPose* s_input;
static maniPose* s_out;
static maniPose* s_other;
static maniGraphParameterSource s_parameters[kParameters];
static maniGraphLockedFootSource s_feet[MANI_MAX_FEET + 1];
static maniGraphBinding* s_binding;
// The mirror map a graph is bound with, or NULL.
static const maniMirrorMap* s_mirror = NULL;

static const uint32_t kFirst[1] = {0};

#define LITERAL(x) ((maniGraphScalar){MANI_NO_PARAMETER, (x)})

static maniQuat Turn(float x, float y, float z, float angle)
{
    float s = sinf(0.5f * angle);
    return (maniQuat){x * s, y * s, z * s, cosf(0.5f * angle)};
}

static maniBuilder* NewBuilder(void)
{
    maniBuilderDef def = maniDefaultBuilderDef();
    maniBuilder* builder = NULL;
    CHECK(maniCreateBuilder(&def, &builder) == mani_success, "a builder");
    return builder;
}

// A bent leg under a hip off the root's axis, the ankle turned.
static void Setup(void)
{
    const maniTransform one = {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}};
    maniBoneSource bones[kBones] = {
        {"root", 4, -1, one}, {"hip", 3, 0, one}, {"knee", 4, 1, one},
        {"ankle", 5, 2, one}, {"toe", 3, 3, one}, {"other", 5, 0, one},
    };
    bones[kHip].rest.translation = (maniVec3){0.2f, 1.0f, 0.0f};
    bones[kKnee].rest.translation = (maniVec3){0.0f, -0.5f, 0.15f};
    bones[kAnkle].rest.translation = (maniVec3){0.0f, -0.5f, -0.15f};
    bones[kAnkle].rest.rotation = Turn(1.0f, 0.0f, 0.0f, 0.3f);
    bones[kToe].rest.translation = (maniVec3){0.0f, 0.0f, 0.1f};
    bones[kOther].rest.translation = (maniVec3){0.0f, 1.5f, 0.0f};
    maniBuilder* builder = NewBuilder();
    maniSkeletonSource source = {bones, kBones};
    size_t size = 0;
    CHECK(maniBuildSkeleton(builder, &source).result == mani_success &&
              maniBuilder_CopyBuilt(builder, s_skeletonFile, sizeof s_skeletonFile, &size) ==
                  mani_success &&
              maniOpenSkeleton(s_skeletonFile, size, &s_skeleton).result == mani_success,
          "the skeleton");
    maniDestroyBuilder(builder);
    for (uint32_t b = 0; b < kBones; ++b)
    {
        CHECK(maniSkeleton_FindBone(&s_skeleton, bones[b].name, bones[b].nameLength) == b,
              "the bones in order");
    }
    bool posed = true;
    for (int k = 0; k < 3; ++k)
    {
        maniPose** pose = k == 0 ? &s_input : k == 1 ? &s_out : &s_other;
        posed = posed && maniInitPose(&s_skeleton, s_poseMemory[k], sizeof s_poseMemory[k], pose) ==
                             mani_success;
    }
    CHECK(posed && maniPose_SetRest(s_input, &s_skeleton) == mani_success, "poses");
}

static maniGraphParameterSource Parameter(const char* name, maniGraphParameterType type,
                                          maniGraphValue value)
{
    return (maniGraphParameterSource){
        .name = name, .nameLength = strlen(name), .type = type, .defaultValue = value};
}

// The node: the leg's foot planted by the planted parameter, released
// over half a second, reset by the trigger, placed by the placement.
static maniGraphFootLockNodeSource Lock(void)
{
    memset(s_feet, 0, sizeof s_feet);
    s_feet[0] = (maniGraphLockedFootSource){
        kHip, kKnee, kAnkle, kPlanted, MANI_NO_PARAMETER, (maniVec3){0.0f, 0.0f, 0.0f}};
    s_feet[1] = s_feet[0];
    return (maniGraphFootLockNodeSource){s_feet, 1, LITERAL(0.5f), kReset, kPosition, kRotation};
}

static maniGraphSource Source(maniGraphNodeSource* nodes, maniGraphFootLockNodeSource lock)
{
    s_parameters[kBody] = Parameter("body", maniGraphParameterPose, (maniGraphValue){.i = 0});
    s_parameters[kPlanted] =
        Parameter("planted", maniGraphParameterFloat, (maniGraphValue){.f = {1.0f}});
    s_parameters[kPosition] =
        Parameter("position", maniGraphParameterVec3, (maniGraphValue){.f = {0.0f}});
    s_parameters[kRotation] = Parameter("rotation", maniGraphParameterQuat,
                                        (maniGraphValue){.f = {0.0f, 0.0f, 0.0f, 1.0f}});
    s_parameters[kReset] = Parameter("reset", maniGraphParameterTrigger, (maniGraphValue){.b = 0});
    s_parameters[kLean] = Parameter("lean", maniGraphParameterBool, (maniGraphValue){.b = 0});
    nodes[0] = (maniGraphNodeSource){maniGraphNodePose, 0, NULL, .pose = {kBody}};
    nodes[1] = (maniGraphNodeSource){maniGraphNodeFootLock, 1, kFirst, .footLock = lock};
    return (maniGraphSource){.skeleton = &s_skeleton,
                             .parameters = s_parameters,
                             .nodes = nodes,
                             .parameterCount = kParameters,
                             .nodeCount = 2,
                             .output = 1};
}

// The source built into s_file; its size, 0 when refused.
static size_t BuildFile(const maniGraphSource* source)
{
    maniBuilder* builder = NewBuilder();
    size_t size = 0;
    if (maniBuildGraph(builder, source).result != mani_success ||
        maniBuilder_CopyBuilt(builder, s_file, sizeof s_file, &size) != mani_success)
    {
        size = 0;
    }
    maniDestroyBuilder(builder);
    return size;
}

// An instance in memory k of the bound graph, the input set.
static maniGraphInstance* Another(int k)
{
    maniGraphInstance* instance = NULL;
    CHECK(maniInitGraphInstance(s_binding, s_instanceMemory[k], sizeof s_instanceMemory[k],
                                &instance) == mani_success &&
              maniGraphInstance_SetPose(instance, kBody, s_input) == mani_success,
          "instanced");
    return instance;
}

// The file in s_file opened, bound and instanced.
static maniGraphInstance* Instance(size_t size, maniGraph* g)
{
    maniGraphAssets assets = {.skeleton = &s_skeleton, .mirrorMap = s_mirror};
    CHECK(maniOpenGraph(s_file, size, g).result == mani_success &&
              maniBindGraph(g, &assets, s_bindingMemory, sizeof s_bindingMemory, &s_binding,
                            NULL) == mani_success,
          "opened and bound");
    TestScratchApart(g, s_binding, &s_skeleton);
    return Another(0);
}

static maniGraphInstance* Make(maniGraph* g)
{
    maniGraphNodeSource nodes[2];
    maniGraphSource source = Source(nodes, Lock());
    CHECK(GraphPaddingIgnored(&source), "the same graph under either padding");
    size_t size = BuildFile(&source);
    CHECK(size > 0, "built");
    return Instance(size, g);
}

static void Set(maniGraphInstance* instance, uint32_t parameter, maniGraphParameterType type,
                maniGraphValue value)
{
    CHECK(maniGraphInstance_SetParameter(instance, parameter, type, value) == mani_success, "set");
}

static void Place(maniGraphInstance* instance, float z, float turn)
{
    maniQuat q = Turn(0.0f, 1.0f, 0.0f, turn);
    Set(instance, kPosition, maniGraphParameterVec3, (maniGraphValue){.f = {0.0f, 0.0f, z}});
    Set(instance, kRotation, maniGraphParameterQuat, (maniGraphValue){.f = {q.x, q.y, q.z, q.w}});
}

static void Plant(maniGraphInstance* instance, float planted)
{
    Set(instance, kPlanted, maniGraphParameterFloat, (maniGraphValue){.f = {planted}});
}

// An update by delta seconds, then an evaluation into out.
static void Step(maniGraphInstance* instance, float delta, maniPose* out)
{
    CHECK(maniGraphInstance_Update(instance, delta, NULL, 0, NULL, NULL) == mani_success &&
              maniGraphInstance_Evaluate(instance, s_scratch, sizeof s_scratch, out) ==
                  mani_success,
          "stepped");
}

// A bone's model transform in a pose.
static maniTransform Model(maniPose* pose, uint32_t bone)
{
    CHECK(maniPose_ComputeModel(pose, &s_skeleton) == mani_success, "the model");
    return maniPose_GetModelTransform(pose, bone);
}

// The point p of the world in a model placed at z, turned by turn about
// y: conj(turn) (p - position), in binary64.
static void InModel(const double p[3], double z, double turn, double out[3])
{
    double d[3] = {p[0], p[1], p[2] - z};
    double c = cos(turn);
    double s = sin(turn);
    // The inverse of a turn about y by turn.
    out[0] = c * d[0] - s * d[2];
    out[1] = d[1];
    out[2] = s * d[0] + c * d[2];
}

static bool Near(maniVec3 v, const double want[3], double tolerance)
{
    return fabs((double)v.x - want[0]) <= tolerance && fabs((double)v.y - want[1]) <= tolerance &&
           fabs((double)v.z - want[2]) <= tolerance;
}

// Whether two rotations are one within a tolerance, either sign.
static bool SameTurn(maniQuat a, maniQuat b, double tolerance)
{
    double dot = (double)a.x * (double)b.x + (double)a.y * (double)b.y + (double)a.z * (double)b.z +
                 (double)a.w * (double)b.w;
    return 1.0 - fabs(dot) <= tolerance;
}

// Whether a pose's locals are bit for bit those of another.
static bool Matches(const maniPose* a, const maniPose* b)
{
    bool same = true;
    for (uint32_t bone = 0; bone < kBones; ++bone)
    {
        maniTransform x = maniPose_GetLocal(a, bone);
        maniTransform y = maniPose_GetLocal(b, bone);
        same = same && memcmp(&x, &y, sizeof x) == 0;
    }
    return same;
}

// The input's ankle origin in the model, in binary64.
static void InputAnkle(double out[3])
{
    maniVec3 a = Model(s_input, kAnkle).translation;
    out[0] = (double)a.x;
    out[1] = (double)a.y;
    out[2] = (double)a.z;
}

// Planted at the origin the ankle stays where the input has it; as the
// placement moves forward and turns, the ankle stays where it was in the
// world, its rotation too; the other bone as its input.
static void TestHold(void)
{
    maniGraph g;
    maniGraphInstance* instance = Make(&g);
    double world[3];
    InputAnkle(world);
    maniQuat rotation = Model(s_input, kAnkle).rotation;
    Step(instance, 0.1f, s_out);
    CHECK(Near(Model(s_out, kAnkle).translation, world, 1e-5) &&
              SameTurn(Model(s_out, kAnkle).rotation, rotation, 1e-9),
          "planted where the input has it");
    Place(instance, 0.1f, 0.0f);
    Step(instance, 0.1f, s_out);
    double want[3];
    InModel(world, 0.1, 0.0, want);
    CHECK(Near(Model(s_out, kAnkle).translation, want, 1e-4) &&
              SameTurn(Model(s_out, kAnkle).rotation, rotation, 1e-7),
          "held in the world as the character moves");
    Place(instance, 0.1f, 0.2f);
    Step(instance, 0.1f, s_out);
    InModel(world, 0.1, 0.2, want);
    maniQuat back = Turn(0.0f, 1.0f, 0.0f, -0.2f);
    maniQuat turned = {
        back.w * rotation.x + back.x * rotation.w + back.y * rotation.z - back.z * rotation.y,
        back.w * rotation.y - back.x * rotation.z + back.y * rotation.w + back.z * rotation.x,
        back.w * rotation.z + back.x * rotation.y - back.y * rotation.x + back.z * rotation.w,
        back.w * rotation.w - back.x * rotation.x - back.y * rotation.y - back.z * rotation.z};
    CHECK(Near(Model(s_out, kAnkle).translation, want, 1e-4) &&
              SameTurn(Model(s_out, kAnkle).rotation, turned, 1e-7),
          "held in the world as the character turns");
    maniTransform before = maniPose_GetLocal(s_input, kOther);
    maniTransform after = maniPose_GetLocal(s_out, kOther);
    CHECK(memcmp(&before, &after, sizeof before) == 0, "a bone off the leg kept");
}

// Beneath a mirror the foot that is drawn stays where it was planted, as
// the character moves across the mirror's plane.
static void TestMirrored(void)
{
    static _Alignas(16) uint8_t s_mapFile[4096];
    static const uint32_t kLocked[1] = {1};
    maniBuilder* builder = NewBuilder();
    const maniMirrorMapSource mapSource = {.skeleton = &s_skeleton, .axis = maniMirrorAxisX};
    maniMirrorMap map;
    size_t size = 0;
    CHECK(maniBuildMirrorMap(builder, &mapSource).result == mani_success &&
              maniBuilder_CopyBuilt(builder, s_mapFile, sizeof s_mapFile, &size) == mani_success &&
              maniOpenMirrorMap(s_mapFile, size, &map).result == mani_success,
          "a map");
    maniDestroyBuilder(builder);
    maniGraphNodeSource nodes[3];
    maniGraphSource source = Source(nodes, Lock());
    nodes[2] = (maniGraphNodeSource){maniGraphNodeMirror, 1, kLocked, .clip = {0}};
    source.nodeCount = 3;
    source.output = 2;
    source.mirrorMap = &map;
    size = BuildFile(&source);
    CHECK(size > 0, "built with a mirror");
    s_mirror = &map;
    maniGraph g;
    maniGraphInstance* instance = Instance(size, &g);
    Step(instance, 0.1f, s_out);
    maniVec3 planted = Model(s_out, kAnkle).translation;
    for (int k = 1; k <= 4; ++k)
    {
        float x = 0.03f * (float)k;
        Set(instance, kPosition, maniGraphParameterVec3, (maniGraphValue){.f = {x, 0.0f, 0.0f}});
        Step(instance, 0.1f, s_out);
        const double want[3] = {(double)planted.x - (double)x, (double)planted.y,
                                (double)planted.z};
        CHECK(Near(Model(s_out, kAnkle).translation, want, 1e-4), "held in the world as drawn");
    }
    s_mirror = NULL;
}

// Lifted, the hold fades over the release: half way after a quarter
// second, the input's bits after another; planted again half way, held
// half way between the input's ankle and the hold.
static void TestRelease(void)
{
    maniGraph g;
    maniGraphInstance* instance = Make(&g);
    double world[3];
    InputAnkle(world);
    Step(instance, 0.1f, s_out);
    Place(instance, 0.1f, 0.0f);
    Step(instance, 0.1f, s_out);
    Plant(instance, 0.0f);
    Step(instance, 0.25f, s_out);
    maniVec3 a = Model(s_out, kAnkle).translation;
    double moved = fabs((double)a.z - world[2]);
    CHECK(moved > 1e-3 && moved < 0.1 - 1e-3, "half faded");
    Step(instance, 0.25f, s_out);
    CHECK(Matches(s_out, s_input), "faded out: the input");
    Plant(instance, 1.0f);
    Step(instance, 0.1f, s_out);
    Place(instance, 0.2f, 0.0f);
    Step(instance, 0.1f, s_out);
    Plant(instance, 0.0f);
    Step(instance, 0.25f, s_out);
    Plant(instance, 1.0f);
    Step(instance, 0.0f, s_out);
    // Held at the input's ankle at 0.2 in the world, faded half way:
    // the input's ankle less 0.05 in the model.
    double want[3] = {world[0], world[1], world[2] - 0.05};
    CHECK(Near(Model(s_out, kAnkle).translation, want, 1e-4), "planted again mid-fade");
    Place(instance, 0.3f, 0.0f);
    Step(instance, 0.1f, s_out);
    want[2] -= 0.1;
    CHECK(Near(Model(s_out, kAnkle).translation, want, 1e-4), "and held there");
}

// The reset trigger drops the hold: taken again where the input has the
// ankle.
static void TestReset(void)
{
    maniGraph g;
    maniGraphInstance* instance = Make(&g);
    double world[3];
    InputAnkle(world);
    Step(instance, 0.1f, s_out);
    Place(instance, 0.1f, 0.0f);
    Step(instance, 0.1f, s_out);
    Set(instance, kReset, maniGraphParameterTrigger, (maniGraphValue){.b = 1});
    Step(instance, 0.1f, s_out);
    CHECK(Near(Model(s_out, kAnkle).translation, world, 1e-5), "reset: held anew");
}

// A saved state restored into another instance steps as the saved one;
// a pending time below 0, a hold planted 2, a planted hold's weight not
// 1 and a fading one's rotation of length 2 refused at their words.
static void TestSaved(void)
{
    maniGraph g;
    maniGraphInstance* a = Make(&g);
    maniGraphInstance* b = Another(1);
    Step(a, 0.1f, s_out);
    Place(a, 0.1f, 0.0f);
    Step(a, 0.1f, s_out);
    CHECK(maniGraphInstance_Update(a, 0.05f, NULL, 0, NULL, NULL) == mani_success,
          "a pending time");
    size_t size = 0;
    CHECK(maniGraphInstance_Save(a, NULL, 0, &size) == mani_errorCapacity &&
              size <= sizeof s_saved[0] &&
              maniGraphInstance_Save(a, s_saved[0], size, NULL) == mani_success &&
              maniGraphInstance_Restore(b, s_saved[0], size).result == mani_success,
          "saved and restored");
    Place(a, 0.15f, 0.1f);
    Place(b, 0.15f, 0.1f);
    Step(a, 0.1f, s_out);
    Step(b, 0.1f, s_other);
    CHECK(Matches(s_out, s_other), "a restored instance steps as the saved one");
    uint32_t data = maniLoadU32(g.nodes + MANI_GRAPH_NODE_SIZE + 12);
    uint32_t first = maniLoadU32(g.data + 4 * (size_t)(data + maniGraphLockBlock));
    size_t block = MANI_GRAPH_STATE_HEADER_SIZE +
                   (size_t)(g.parameterCount + g.nodeCount) * MANI_GRAPH_VALUE_SIZE +
                   4 * (size_t)first;
    size_t hold = block + 4 * (size_t)maniGraphLockHolds;
    const size_t at[4] = {block + 4, hold, hold + 4 * maniGraphHoldWeight,
                          hold + 4 * maniGraphHoldRotation};
    const size_t wrong[4] = {block, hold, hold + 4 * maniGraphHoldWeight,
                             hold + 4 * maniGraphHoldRotation};
    const uint32_t words[4] = {0xBFF00000u, 2u, 0x3F000000u, 0x3FB504F3u};
    for (int k = 0; k < 4; ++k)
    {
        memcpy(s_saved[1], s_saved[0], size);
        maniStoreU32(s_saved[1] + at[k], words[k]);
        if (k == 3)
        {
            // A fading hold, its rotation of length 2.
            maniStoreU32(s_saved[1] + hold, 0);
            maniStoreU32(s_saved[1] + hold + 4 * maniGraphHoldWeight, 0x3F000000u);
            for (int c = 0; c < 4; ++c)
            {
                maniStoreU32(s_saved[1] + at[k] + 4 * (size_t)c, 0x3FB504F3u);
            }
        }
        maniFileResult r = maniGraphInstance_Restore(b, s_saved[1], size);
        CHECK(r.result == mani_errorFormat && r.offset == wrong[k], "a hold checked");
    }
}

// A subset of the ankle brings its leg, not the other bone; one of the
// other bone not the leg.
static void TestSubset(void)
{
    maniGraph g;
    (void)Make(&g);
    const uint32_t ankle[1] = {kAnkle};
    maniGraphSubset* plan = NULL;
    uint32_t count = 0;
    CHECK(maniGraphBinding_GetSubsetSize(s_binding) <= sizeof s_plan &&
              maniPlanGraphSubset(s_binding, ankle, 1, s_plan, sizeof s_plan, &plan) ==
                  mani_success,
          "a plan of the ankle");
    const uint32_t* bones = maniGraphSubset_GetBones(plan, &count);
    static const uint32_t kLeg[4] = {kRoot, kHip, kKnee, kAnkle};
    CHECK(count == 4 && memcmp(bones, kLeg, sizeof kLeg) == 0, "the ankle and its leg");
    const uint32_t other[1] = {kOther};
    CHECK(maniPlanGraphSubset(s_binding, other, 1, s_plan, sizeof s_plan, &plan) == mani_success,
          "a plan of the other bone");
    bones = maniGraphSubset_GetBones(plan, &count);
    static const uint32_t kAlone[2] = {kRoot, kOther};
    CHECK(count == 2 && memcmp(bones, kAlone, sizeof kAlone) == 0, "the other bone alone");
}

// The JSON form written and read back builds the same file.
static void TestJson(void)
{
    static char text[16384];
    static _Alignas(16) uint8_t again[16384];
    maniGraphNodeSource nodes[2];
    maniGraphFootLockNodeSource lock = Lock();
    s_feet[0].pole = kPosition;
    s_feet[0].hinge = (maniVec3){1.0f, 0.0f, 0.0f};
    s_feet[1].planted = kPlanted;
    lock.count = 2;
    lock.release = (maniGraphScalar){kPlanted, 0.0f};
    lock.reset = MANI_NO_PARAMETER;
    maniGraphSource source = Source(nodes, lock);
    size_t size = BuildFile(&source);
    maniBuilder* builder = NewBuilder();
    size_t length = 0;
    size_t againSize = 0;
    maniGraphNamedAssets assets = {.skeleton = &s_skeleton};
    CHECK(size > 0 && maniWriteGraphJson(builder, &source).result == mani_success &&
              maniBuilder_CopyBuilt(builder, text, sizeof text, &length) == mani_success &&
              maniBuildGraphJson(builder, text, length, &assets).result == mani_success &&
              maniBuilder_CopyBuilt(builder, again, sizeof again, &againSize) == mani_success,
          "written and read back");
    CHECK(againSize == size && memcmp(again, s_file, size) == 0, "the same file");
    CHECK(strstr(text, "\"footLock\"") != NULL && strstr(text, "\"ankle\": \"ankle\"") != NULL &&
              strstr(text, "\"release\": {\"parameter\": \"planted\"}") != NULL &&
              strstr(text, "\"reset\":") == NULL,
          "the kind, a bone, the release's parameter, no reset");
    maniDestroyBuilder(builder);
}

static maniBuildResult Built(maniGraphFootLockNodeSource lock)
{
    maniGraphNodeSource nodes[2];
    maniGraphSource source = Source(nodes, lock);
    maniBuilder* builder = NewBuilder();
    maniBuildResult r = maniBuildGraph(builder, &source);
    maniDestroyBuilder(builder);
    return r;
}

static bool Refused(maniGraphFootLockNodeSource lock, maniResult result, maniBuildReason reason,
                    uint32_t other)
{
    maniBuildResult r = Built(lock);
    return r.result == result && r.reason == reason && r.item == 1 && r.other == other;
}

// Refused at build: no feet, nine (past the limit), NULL ones; a reset
// not a trigger, a position not a vec3, a rotation not a quat; a foot by
// its index: a knee not under its hip, a planted bool, a pole a float, a
// hinge not finite; the release below 0 or reading a bool as scalar 0.
static void TestRefusals(void)
{
    maniGraphFootLockNodeSource l = Lock();
    l.count = 2;
    CHECK(Built(l).result == mani_success, "two feet on one leg build");
    l.count = 0;
    CHECK(Refused(l, mani_errorInvalid, maniBuildReasonNode, 0), "no feet");
    l.count = MANI_MAX_FEET + 1;
    CHECK(Refused(l, mani_errorLimit, maniBuildReasonNode, 0), "nine feet");
    l = Lock();
    l.feet = NULL;
    CHECK(Refused(l, mani_errorInvalid, maniBuildReasonNode, 0), "NULL feet");
    const uint32_t wrongs[3] = {kPlanted, kRotation, kPosition};
    for (int k = 0; k < 3; ++k)
    {
        l = Lock();
        uint32_t* field = k == 0 ? &l.reset : k == 1 ? &l.position : &l.rotation;
        *field = wrongs[k];
        CHECK(Refused(l, mani_errorInvalid, maniBuildReasonNode, 0), "a placement's type");
    }
    l = Lock();
    l.count = 2;
    s_feet[1].knee = kOther;
    CHECK(Refused(l, mani_errorInvalid, maniBuildReasonNode, 1), "a knee not under its hip");
    l = Lock();
    l.count = 2;
    s_feet[1].planted = kLean;
    CHECK(Refused(l, mani_errorInvalid, maniBuildReasonNode, 1), "a planted bool");
    l = Lock();
    s_feet[0].pole = kPlanted;
    CHECK(Refused(l, mani_errorInvalid, maniBuildReasonNode, 0), "a pole a float");
    l = Lock();
    s_feet[0].hinge.y = NAN;
    CHECK(Refused(l, mani_errorInvalid, maniBuildReasonNode, 0), "a hinge not finite");
    l = Lock();
    l.release = LITERAL(-0.5f);
    CHECK(Refused(l, mani_errorInvalid, maniBuildReasonScalar, 0), "a release below 0");
    l.release = (maniGraphScalar){kLean, 0.0f};
    CHECK(Refused(l, mani_errorInvalid, maniBuildReasonScalar, 0), "a release reading a bool");
}

// The payload hash and identity made right after an edit.
static void Rehash(uint8_t* file, size_t size)
{
    maniStoreU64(file + 32, maniHashBytes(MANI_HASH_INIT, file + MANI_CONTAINER_HEADER_SIZE,
                                          size - MANI_CONTAINER_HEADER_SIZE));
    maniContainer c;
    CHECK(maniOpenContainer(file, size, maniKindGraph, MANI_GRAPH_FORMAT_VERSION,
                            MANI_GRAPH_SECTIONS, &c)
                  .result == mani_success,
          "container");
    const uint8_t* sections[MANI_GRAPH_SECTIONS];
    uint64_t sizes[MANI_GRAPH_SECTIONS];
    for (uint32_t t = 1; t <= MANI_GRAPH_SECTIONS; ++t)
    {
        uint64_t at = 0;
        sections[t - 1] = file;
        sizes[t - 1] = 0;
        (void)maniContainerSection(&c, t, &sections[t - 1], &sizes[t - 1], &at);
    }
    maniStoreU64(file + 40, maniGraphComputeIdentity(sections, sizes));
}

static uint32_t Bits(float f)
{
    uint32_t bits = 0;
    memcpy(&bits, &f, sizeof bits);
    return bits;
}

// The node's file built; the byte offset of its first data word.
static size_t BuiltFile(size_t* sizeOut)
{
    maniGraphNodeSource nodes[2];
    maniGraphSource source = Source(nodes, Lock());
    *sizeOut = BuildFile(&source);
    maniGraph g;
    CHECK(*sizeOut > 0 && maniOpenGraph(s_file, *sizeOut, &g).result == mani_success,
          "a graph of a foot lock node");
    uint32_t data = maniLoadU32(g.nodes + MANI_GRAPH_NODE_SIZE + 12);
    return (size_t)(g.data - s_file) + 4 * (size_t)data;
}

// Whether the file with word w of the node's data (from at) set to value
// is refused at word wrong.
static bool WordRefused(size_t size, size_t at, uint32_t w, uint32_t value, uint32_t wrong)
{
    memcpy(s_crafted, s_file, size);
    maniStoreU32(s_crafted + at + 4 * (size_t)w, value);
    Rehash(s_crafted, size);
    maniGraph crafted;
    maniFileResult r = maniOpenGraph(s_crafted, size, &crafted);
    return r.result == mani_errorFormat && r.offset == at + 4 * (size_t)wrong;
}

// The node's file refused at open at the first wrong word: no feet or
// nine; the release below 0, or a parameter with literal bits; a
// placement's parameter of another type; the block's word; a foot's bone
// past the skeleton, its planted none or a bool, its pole a float, its
// hinge not finite; a word of a foot past the count not 0.
static void TestFile(void)
{
    size_t size = 0;
    size_t at = BuiltFile(&size);
    const uint32_t f = maniGraphLockFeet;
    CHECK(maniLoadU32(s_file + at) == 1 &&
              maniLoadU32(s_file + at + 4 * (size_t)(f + 2)) == kAnkle &&
              maniLoadU32(s_file + at + 4 * (size_t)(f + maniGraphLockedPlanted)) == kPlanted,
          "count first, then the feet");
    CHECK(WordRefused(size, at, 0, 0, 0) && WordRefused(size, at, 0, 9, 0), "none or nine");
    const uint32_t release = maniGraphLockRelease;
    CHECK(WordRefused(size, at, release + 1, Bits(-1.0f), release) &&
              WordRefused(size, at, release, kPlanted, release),
          "a release below 0 or a parameter with literal bits");
    CHECK(WordRefused(size, at, maniGraphLockReset, kPlanted, maniGraphLockReset) &&
              WordRefused(size, at, maniGraphLockPosition, kRotation, maniGraphLockPosition) &&
              WordRefused(size, at, maniGraphLockRotation, kPosition, maniGraphLockRotation),
          "a placement's type");
    uint32_t block = maniLoadU32(s_file + at + 4 * (size_t)maniGraphLockBlock);
    CHECK(WordRefused(size, at, maniGraphLockBlock, block + 1, maniGraphLockBlock), "the block");
    CHECK(WordRefused(size, at, f + 1, kBones, f + 1), "a knee past the skeleton");
    const uint32_t planted = f + maniGraphLockedPlanted;
    CHECK(WordRefused(size, at, planted, MANI_NO_PARAMETER, planted) &&
              WordRefused(size, at, planted, kLean, planted),
          "planted none or a bool");
    CHECK(WordRefused(size, at, f + maniGraphLockedPole, kPlanted, f + maniGraphLockedPole),
          "a pole a float");
    CHECK(WordRefused(size, at, f + maniGraphLockedHinge + 2, Bits(NAN),
                      f + maniGraphLockedHinge + 2),
          "a hinge not finite");
    uint32_t past = f + MANI_GRAPH_LOCKED_FOOT_WORDS;
    CHECK(WordRefused(size, at, past + 2, 1, past + 2) &&
              WordRefused(size, at, MANI_GRAPH_FOOT_LOCK_WORDS - 1, 1,
                          MANI_GRAPH_FOOT_LOCK_WORDS - 1),
          "a word past the count");
    CHECK(MANI_GRAPH_FOOT_LOCK_WORDS ==
              maniGraphLockFeet + MANI_GRAPH_LOCKED_FOOT_WORDS * MANI_MAX_FEET,
          "the words of every foot");
}

// A file changed after the open to a hip past the skeleton passes its
// input.
static void TestChanged(void)
{
    size_t size = 0;
    size_t at = BuiltFile(&size);
    maniGraph g;
    maniGraphInstance* instance = Instance(size, &g);
    Step(instance, 0.1f, s_out);
    Place(instance, 0.1f, 0.0f);
    maniStoreU32(s_file + at + 4 * (size_t)maniGraphLockFeet, kBones + 3);
    Step(instance, 0.1f, s_out);
    CHECK(Matches(s_out, s_input), "the input passed");
}

static bool WriteFile(const char* path, const void* data, size_t size)
{
    FILE* out = fopen(path, "wb");
    if (out == NULL)
    {
        return false;
    }
    size_t written = fwrite(data, 1, size, out);
    return fclose(out) == 0 && written == size;
}

// The pose input under the foot lock node, as a file and as JSON text.
static bool Seed(const char* graphPath, const char* textPath)
{
    static char text[16384];
    maniGraphNodeSource nodes[2];
    maniGraphSource source = Source(nodes, Lock());
    size_t size = 0;
    size_t length = 0;
    maniBuilder* builder = NewBuilder();
    bool ok = maniBuildGraph(builder, &source).result == mani_success &&
              maniBuilder_CopyBuilt(builder, s_file, sizeof s_file, &size) == mani_success &&
              maniWriteGraphJson(builder, &source).result == mani_success &&
              maniBuilder_CopyBuilt(builder, text, sizeof text, &length) == mani_success &&
              WriteFile(graphPath, s_file, size) && WriteFile(textPath, text, length);
    maniDestroyBuilder(builder);
    return ok;
}

int main(int argc, char** argv)
{
    Setup();
    if (argc == 4 && strcmp(argv[1], "--seed") == 0)
    {
        return Seed(argv[2], argv[3]) && s_failures == 0 ? 0 : 1;
    }
    TestHold();
    TestMirrored();
    TestRelease();
    TestReset();
    TestSaved();
    TestSubset();
    TestJson();
    TestRefusals();
    TestFile();
    TestChanged();
    return s_failures == 0 ? 0 : 1;
}
