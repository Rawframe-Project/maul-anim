// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The foot placement node, over a pose input node holding a pelvis on
// two legs: its output is its input placed as maniPose_PlaceFeet places
// it, bit for bit, its grounds and normals read from vec3 parameters
// (a normal of length 0 read as flat), its drop, tilt, soften and
// weights numbers or float parameters, clamped; a foot on a step, a foot
// in a hole with the pelvis lowered, a foot on a slope turned toward it,
// against the method's description in binary64; inside a subgraph
// through its parameter mapping; the JSON form written and read back to
// the same file; refused at build (each field, each scalar by place)
// and at open at the first wrong word; a crafted file whose bones are
// out of order passing its input. Run as test_graph_feet --seed <graph
// file> <json file> it writes the graph's file and text, seeds of the
// fuzz targets.

// The seed writer uses fopen, which the Microsoft C library deprecates;
// the request comes before any header that reaches the C library.
#define _CRT_SECURE_NO_WARNINGS

#include "bytes.h"
#include "container.h"
#include "graph_file.h"
#include "graph_padding.h"
#include "test_harness.h"

#include "maul-anim/base.h"
#include "maul-anim/build.h"
#include "maul-anim/graph.h"
#include "maul-anim/graphbuild.h"
#include "maul-anim/ik.h"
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
    kPelvis,
    kHipL,
    kKneeL,
    kAnkleL,
    kHipR,
    kKneeR,
    kAnkleR,
    kBones,
};

// Parameters: the pose input, the grounds and the left normal (vec3),
// the drop and the left weight (float), a bool.
enum
{
    kBody,
    kGroundL,
    kGroundR,
    kNormalL,
    kDrop,
    kWeightL,
    kLean,
    kParameters,
};

static _Alignas(16) uint8_t s_skeletonFile[4096];
static _Alignas(16) uint8_t s_file[16384];
static _Alignas(16) uint8_t s_crafted[16384];
static _Alignas(8) uint8_t s_bindingMemory[1024];
static _Alignas(8) uint8_t s_instanceMemory[8192];
static _Alignas(32) uint8_t s_scratch[65536];
static _Alignas(MANI_POSE_ALIGNMENT) uint8_t s_poseMemory[2][4096];
static maniSkeleton s_skeleton;
static maniPose* s_pose;
static maniPose* s_out;
static maniGraphParameterSource s_parameters[kParameters];
static maniGraphFootSource s_feet[2];

static const uint32_t kFirst[1] = {0};

#define LITERAL(x) ((maniGraphScalar){MANI_NO_PARAMETER, (x)})

static maniBuilder* NewBuilder(void)
{
    maniBuilderDef def = maniDefaultBuilderDef();
    maniBuilder* builder = NULL;
    CHECK(maniCreateBuilder(&def, &builder) == mani_success, "a builder");
    return builder;
}

static void Setup(void)
{
    static const maniBoneSource kSource[kBones] = {
        {"pelvis", 6, -1, {{0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
        {"hipL", 4, 0, {{-0.1f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
        {"kneeL", 5, 1, {{0.0f, -0.45f, 0.02f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
        {"ankleL", 6, 2, {{0.0f, -0.45f, -0.02f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
        {"hipR", 4, 0, {{0.1f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
        {"kneeR", 5, 4, {{0.0f, -0.45f, 0.02f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
        {"ankleR", 6, 5, {{0.0f, -0.45f, -0.02f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}}};
    maniBuilder* builder = NewBuilder();
    maniSkeletonSource source = {kSource, kBones};
    size_t size = 0;
    CHECK(maniBuildSkeleton(builder, &source).result == mani_success &&
              maniBuilder_CopyBuilt(builder, s_skeletonFile, sizeof s_skeletonFile, &size) ==
                  mani_success &&
              maniOpenSkeleton(s_skeletonFile, size, &s_skeleton).result == mani_success,
          "the skeleton");
    maniDestroyBuilder(builder);
    // The source lists its bones parents first, so the skeleton keeps
    // their order.
    for (uint32_t b = 0; b < kBones; ++b)
    {
        CHECK(maniSkeleton_FindBone(&s_skeleton, kSource[b].name, kSource[b].nameLength) == b,
              "the bones in order");
    }
    CHECK(maniInitPose(&s_skeleton, s_poseMemory[0], sizeof s_poseMemory[0], &s_pose) ==
                  mani_success &&
              maniInitPose(&s_skeleton, s_poseMemory[1], sizeof s_poseMemory[1], &s_out) ==
                  mani_success,
          "poses");
}

static maniGraphValue Vec(float x, float y, float z)
{
    return (maniGraphValue){.f = {x, y, z, 0.0f}};
}

static maniGraphParameterSource Parameter(const char* name, maniGraphParameterType type,
                                          maniGraphValue value)
{
    return (maniGraphParameterSource){.name = name,
                                      .nameLength = strlen(name),
                                      .type = type,
                                      .defaultValue = value};
}

// The feet: the left on its ground, normal and weight parameters, the
// right on its ground with flat ground and weight 1; the pelvis drops by
// the drop parameter, the feet tilt by 0.5 at most, soften 1.
static maniGraphFeetNodeSource Feet(void)
{
    s_feet[0] = (maniGraphFootSource){kHipL,    kKneeL,
                                      kAnkleL,  kGroundL,
                                      kNormalL, MANI_NO_PARAMETER,
                                      {0.0f, 0.0f, 0.0f}, {kWeightL, 0.0f}};
    s_feet[1] = (maniGraphFootSource){kHipR,
                                      kKneeR,
                                      kAnkleR,
                                      kGroundR,
                                      MANI_NO_PARAMETER,
                                      MANI_NO_PARAMETER,
                                      {0.0f, 0.0f, 0.0f},
                                      LITERAL(1.0f)};
    return (maniGraphFeetNodeSource){
        kPelvis, {0.0f, 1.0f, 0.0f}, s_feet, 2, {kDrop, 0.0f}, LITERAL(0.5f), LITERAL(1.0f)};
}

static maniGraphSource Source(maniGraphNodeSource* nodes, maniGraphFeetNodeSource feet)
{
    s_parameters[kBody] = Parameter("body", maniGraphParameterPose, (maniGraphValue){.i = 0});
    s_parameters[kGroundL] = Parameter("groundL", maniGraphParameterVec3, Vec(-0.1f, 0.0f, 0.0f));
    s_parameters[kGroundR] = Parameter("groundR", maniGraphParameterVec3, Vec(0.1f, 0.0f, 0.0f));
    s_parameters[kNormalL] = Parameter("normalL", maniGraphParameterVec3, Vec(0.0f, 0.0f, 0.0f));
    s_parameters[kDrop] = Parameter("drop", maniGraphParameterFloat, (maniGraphValue){.f = {0.3f}});
    s_parameters[kWeightL] =
        Parameter("weightL", maniGraphParameterFloat, (maniGraphValue){.f = {1.0f}});
    s_parameters[kLean] = Parameter("lean", maniGraphParameterBool, (maniGraphValue){.b = 0});
    nodes[0] = (maniGraphNodeSource){maniGraphNodePose, 0, NULL, .pose = {kBody}};
    nodes[1] = (maniGraphNodeSource){maniGraphNodeFeet, 1, kFirst, .feet = feet};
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

// The file in s_file opened, bound and instanced.
static maniGraphInstance* Instance(size_t size, maniGraph* g)
{
    maniGraphBinding* binding = NULL;
    maniGraphInstance* instance = NULL;
    maniGraphAssets assets = {.skeleton = &s_skeleton};
    CHECK(maniOpenGraph(s_file, size, g).result == mani_success &&
              maniBindGraph(g, &assets, s_bindingMemory, sizeof s_bindingMemory, &binding, NULL) ==
                  mani_success &&
              maniInitGraphInstance(binding, s_instanceMemory, sizeof s_instanceMemory,
                                    &instance) == mani_success,
          "opened, bound and instanced");
    return instance;
}

static maniGraphInstance* Make(const maniGraphSource* source, maniGraph* g)
{
    CHECK(GraphPaddingIgnored(source), "the same graph under either padding");
    size_t size = BuildFile(source);
    CHECK(size > 0, "built");
    return Instance(size, g);
}

static void Set(maniGraphInstance* instance, uint32_t parameter, maniGraphParameterType type,
                maniGraphValue value)
{
    CHECK(maniGraphInstance_SetParameter(instance, parameter, type, value) == mani_success, "set");
}

static void Evaluate(maniGraphInstance* instance)
{
    CHECK(maniGraphInstance_Update(instance, 0.0f, NULL, 0, NULL, NULL) == mani_success &&
              maniGraphInstance_Evaluate(instance, s_scratch, sizeof s_scratch, s_out) ==
                  mani_success,
          "evaluated");
}

// The rest pose placed by solve, into s_pose.
static void Place(const maniFeetSolve* solve)
{
    CHECK(maniPose_SetRest(s_pose, &s_skeleton) == mani_success &&
              maniPose_PlaceFeet(s_pose, &s_skeleton, solve, NULL, NULL) == mani_success,
          "the reference placement");
}

// Both feet as the node's defaults give them: on flat ground at the
// grounds' defaults, weight 1; drop 0.3, tilt 0.5, soften 1.
static maniFootSolve s_solveFeet[2];

static maniFeetSolve Solve(void)
{
    static const uint32_t kLegs[2][3] = {{kHipL, kKneeL, kAnkleL}, {kHipR, kKneeR, kAnkleR}};
    for (int i = 0; i < 2; ++i)
    {
        s_solveFeet[i] = (maniFootSolve){kLegs[i][0],
                                         kLegs[i][1],
                                         kLegs[i][2],
                                         {i == 0 ? -0.1f : 0.1f, 0.0f, 0.0f},
                                         {0.0f, 1.0f, 0.0f},
                                         {0.0f, 0.0f, 0.0f},
                                         {0.0f, 0.0f, 0.0f},
                                         1.0f};
    }
    return (maniFeetSolve){kPelvis, {0.0f, 1.0f, 0.0f}, s_solveFeet, 2, 0.3f, 0.5f, 1.0f};
}

// Whether the output's bones are bit for bit those of s_pose.
static bool Matches(void)
{
    bool same = true;
    for (uint32_t b = 0; b < kBones; ++b)
    {
        maniTransform a = maniPose_GetLocal(s_out, b);
        maniTransform r = maniPose_GetLocal(s_pose, b);
        same = same && memcmp(&a, &r, sizeof a) == 0;
    }
    return same;
}

static maniTransform Model(uint32_t bone)
{
    CHECK(maniPose_ComputeModel(s_out, &s_skeleton) == mani_success, "the model");
    return maniPose_GetModelTransform(s_out, bone);
}

static bool Near(double a, double b, double tolerance)
{
    return fabs(a - b) <= tolerance;
}

static bool At(uint32_t bone, double x, double y, double z)
{
    maniTransform t = Model(bone);
    return Near((double)t.translation.x, x, 1e-5) && Near((double)t.translation.y, y, 1e-5) &&
           Near((double)t.translation.z, z, 1e-5);
}

// The model rotation a turn about z by angle, w positive.
static bool TurnedAboutZ(uint32_t bone, double angle)
{
    maniQuat q = Model(bone).rotation;
    double sign = q.w < 0.0f ? -1.0 : 1.0;
    return Near(sign * (double)q.x, 0.0, 1e-6) && Near(sign * (double)q.y, 0.0, 1e-6) &&
           Near(sign * (double)q.z, sin(0.5 * angle), 1e-6) &&
           Near(sign * (double)q.w, cos(0.5 * angle), 1e-6);
}

// A step under the left foot: raised by it, the pelvis kept. A hole
// under the right foot and a slope under the left: the pelvis lowered by
// the hole, both feet placed, the left turned toward the slope.
static void TestPlacement(void)
{
    maniGraphNodeSource nodes[2];
    maniGraphSource source = Source(nodes, Feet());
    maniGraph g;
    maniGraphInstance* instance = Make(&source, &g);
    Evaluate(instance);
    maniFeetSolve solve = Solve();
    Place(&solve);
    CHECK(Matches(), "flat ground: the placement's bits");
    CHECK(At(kPelvis, 0.0, 1.0, 0.0) && At(kAnkleL, -0.1, 0.1, 0.0) && At(kAnkleR, 0.1, 0.1, 0.0),
          "flat ground: the pose kept");

    Set(instance, kGroundL, maniGraphParameterVec3, Vec(-0.1f, 0.2f, 0.0f));
    Evaluate(instance);
    solve = Solve();
    s_solveFeet[0].ground.y = 0.2f;
    Place(&solve);
    CHECK(Matches(), "a step: the placement's bits");
    CHECK(At(kPelvis, 0.0, 1.0, 0.0) && At(kAnkleL, -0.1, 0.3, 0.0) && At(kAnkleR, 0.1, 0.1, 0.0),
          "a step: the foot raised, the pelvis kept");

    float c = cosf(0.3f);
    float s = sinf(0.3f);
    Set(instance, kGroundL, maniGraphParameterVec3, Vec(-0.1f, 0.0f, 0.0f));
    Set(instance, kGroundR, maniGraphParameterVec3, Vec(0.1f, -0.1f, 0.0f));
    Set(instance, kNormalL, maniGraphParameterVec3, Vec(-s, c, 0.0f));
    Evaluate(instance);
    solve = Solve();
    s_solveFeet[1].ground.y = -0.1f;
    s_solveFeet[0].normal = (maniVec3){-s, c, 0.0f};
    Place(&solve);
    CHECK(Matches(), "a hole and a slope: the placement's bits");
    CHECK(At(kPelvis, 0.0, 0.9, 0.0) && At(kAnkleL, -0.1, 0.1, 0.0) && At(kAnkleR, 0.1, 0.0, 0.0),
          "a hole: the pelvis lowered, both feet placed");
    CHECK(TurnedAboutZ(kAnkleL, (double)0.3f) && TurnedAboutZ(kAnkleR, 0.0),
          "a slope: the foot turned toward it");
}

// A drop below 0 clamped to 0: the foot over the hole short of it; a
// weight past 1 clamped to 1; a weight of 0 keeping the foot.
static void TestClamped(void)
{
    maniGraphNodeSource nodes[2];
    maniGraphSource source = Source(nodes, Feet());
    maniGraph g;
    maniGraphInstance* instance = Make(&source, &g);
    Set(instance, kGroundR, maniGraphParameterVec3, Vec(0.1f, -0.1f, 0.0f));
    Set(instance, kGroundL, maniGraphParameterVec3, Vec(-0.1f, 0.1f, 0.0f));
    Set(instance, kDrop, maniGraphParameterFloat, (maniGraphValue){.f = {-1.0f}});
    Set(instance, kWeightL, maniGraphParameterFloat, (maniGraphValue){.f = {3.0f}});
    Evaluate(instance);
    maniFeetSolve solve = Solve();
    solve.drop = 0.0f;
    s_solveFeet[0].ground.y = 0.1f;
    s_solveFeet[1].ground.y = -0.1f;
    Place(&solve);
    CHECK(Matches() && At(kPelvis, 0.0, 1.0, 0.0) && At(kAnkleL, -0.1, 0.2, 0.0),
          "the drop and the weight clamped");
    Set(instance, kWeightL, maniGraphParameterFloat, (maniGraphValue){.f = {0.0f}});
    Evaluate(instance);
    s_solveFeet[0].weight = 0.0f;
    Place(&solve);
    CHECK(Matches() && At(kAnkleL, -0.1, 0.1, 0.0), "a weight of 0 keeps the foot");
}

// The node inside a subgraph, its grounds, drop and weight the outer
// graph's through the mapping.
static void TestSubgraph(void)
{
    static maniGraphNodeSource inner[2];
    static maniGraphSource sub;
    static uint32_t map[kParameters];
    sub = Source(inner, Feet());
    for (uint32_t p = 0; p < kParameters; ++p)
    {
        map[p] = p;
    }
    // The outer graph's own parameters, the same as the inner's.
    static maniGraphParameterSource outer[kParameters];
    memcpy(outer, s_parameters, sizeof outer);
    maniGraphNodeSource nodes[1] = {(maniGraphNodeSource){(maniGraphNodeKind)maniGraphNodeSubgraph,
                                                          0, NULL, .subgraph = {&sub, map}}};
    maniGraphSource source = {.skeleton = &s_skeleton,
                              .parameters = outer,
                              .nodes = nodes,
                              .parameterCount = kParameters,
                              .nodeCount = 1,
                              .output = 0};
    maniGraph g;
    maniGraphInstance* instance = Make(&source, &g);
    Set(instance, kGroundR, maniGraphParameterVec3, Vec(0.1f, -0.1f, 0.0f));
    Set(instance, kWeightL, maniGraphParameterFloat, (maniGraphValue){.f = {0.5f}});
    Set(instance, kGroundL, maniGraphParameterVec3, Vec(-0.1f, 0.2f, 0.0f));
    Evaluate(instance);
    maniFeetSolve solve = Solve();
    s_solveFeet[0].ground.y = 0.2f;
    s_solveFeet[0].weight = 0.5f;
    s_solveFeet[1].ground.y = -0.1f;
    Place(&solve);
    CHECK(Matches(), "the outer parameters through the mapping");
}

// The JSON form written and read back builds the same file.
static void TestJson(void)
{
    static char text[16384];
    static _Alignas(16) uint8_t again[16384];
    maniGraphNodeSource nodes[2];
    maniGraphFeetNodeSource feet = Feet();
    s_feet[1].pole = kGroundL;
    s_feet[1].hinge = (maniVec3){1.0f, 0.0f, 0.0f};
    feet.tilt = (maniGraphScalar){kDrop, 0.0f};
    maniGraphSource source = Source(nodes, feet);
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
    CHECK(strstr(text, "\"footPlacement\"") != NULL && strstr(text, "\"pole\": \"groundL\"") != NULL &&
              strstr(text, "\"normal\": \"normalL\"") != NULL,
          "the kind, a pole and a normal by name");
    maniDestroyBuilder(builder);
}

static maniBuildResult Built(maniGraphFeetNodeSource feet)
{
    maniGraphNodeSource nodes[2];
    maniGraphSource source = Source(nodes, feet);
    maniBuilder* builder = NewBuilder();
    maniBuildResult r = maniBuildGraph(builder, &source);
    maniDestroyBuilder(builder);
    return r;
}

static bool Refused(maniGraphFeetNodeSource feet, maniBuildReason reason, uint32_t other)
{
    maniBuildResult r = Built(feet);
    return r.result == mani_errorInvalid && r.reason == reason && r.item == 1 && r.other == other;
}

// Refused at build: no feet, nine (past the limit), NULL feet; a bone
// past the skeleton, out of order, a pelvis not above a hip, a foot on
// another; a ground not a vec3 or none, a normal or pole not a vec3, a
// hinge not finite, an up of length 0 or not finite; a weight, drop,
// tilt or soften out of range or reading a bool, each by its place.
static void TestRefusals(void)
{
    maniGraphFeetNodeSource f = Feet();
    CHECK(Built(f).result == mani_success, "the node builds");
    f.count = 0;
    CHECK(Refused(f, maniBuildReasonNode, 0), "no feet");
    f.count = MANI_MAX_FEET + 1;
    maniBuildResult r = Built(f);
    CHECK(r.result == mani_errorLimit && r.reason == maniBuildReasonNode && r.item == 1,
          "nine feet");
    f = Feet();
    f.feet = NULL;
    CHECK(Refused(f, maniBuildReasonNode, 0), "NULL feet");
    const struct
    {
        int foot;
        int field;
        uint32_t value;
        const char* what;
    } kWords[] = {{0, 0, kBones, "a hip past the skeleton"},
                  {1, 2, kBones, "an ankle past the skeleton"},
                  {0, 1, kHipL, "a knee above its hip"},
                  {1, 0, kKneeL, "a leg out of order"},
                  {0, 3, kDrop, "a ground reading a float"},
                  {0, 3, MANI_NO_PARAMETER, "no ground"},
                  {1, 4, kLean, "a normal reading a bool"},
                  {1, 5, kBody, "a pole reading a pose"}};
    for (size_t k = 0; k < sizeof kWords / sizeof kWords[0]; ++k)
    {
        f = Feet();
        maniGraphFootSource* foot = &s_feet[kWords[k].foot];
        uint32_t* words[6] = {&foot->hip,    &foot->knee,   &foot->ankle,
                              &foot->ground, &foot->normal, &foot->pole};
        *words[kWords[k].field] = kWords[k].value;
        CHECK(Refused(f, maniBuildReasonNode, 0), kWords[k].what);
    }
    f = Feet();
    s_feet[1].hip = kHipL;
    s_feet[1].knee = kKneeL;
    s_feet[1].ankle = kAnkleL;
    CHECK(Refused(f, maniBuildReasonNode, 0), "a foot on another's leg");
    f = Feet();
    f.pelvis = kKneeL;
    CHECK(Refused(f, maniBuildReasonNode, 0), "a pelvis not above a hip");
    f = Feet();
    s_feet[0].hinge.y = NAN;
    CHECK(Refused(f, maniBuildReasonNode, 0), "a hinge not finite");
    f = Feet();
    f.up = (maniVec3){0.0f, 0.0f, 0.0f};
    CHECK(Refused(f, maniBuildReasonNode, 0), "an up of length 0");
    f.up = (maniVec3){0.0f, INFINITY, 0.0f};
    CHECK(Refused(f, maniBuildReasonNode, 0), "an up not finite");
    f = Feet();
    s_feet[1].weight = LITERAL(1.5f);
    CHECK(Refused(f, maniBuildReasonScalar, 1), "a weight past 1");
    f = Feet();
    s_feet[0].weight = (maniGraphScalar){kLean, 0.0f};
    CHECK(Refused(f, maniBuildReasonScalar, 0), "a weight reading a bool");
    f = Feet();
    f.drop = LITERAL(-0.1f);
    CHECK(Refused(f, maniBuildReasonScalar, 2), "a drop below 0");
    f.drop = LITERAL(INFINITY);
    CHECK(Refused(f, maniBuildReasonScalar, 2), "an endless drop");
    f = Feet();
    f.tilt = LITERAL(3.2f);
    CHECK(Refused(f, maniBuildReasonScalar, 3), "a tilt past pi");
    f = Feet();
    f.soften = LITERAL(-0.5f);
    CHECK(Refused(f, maniBuildReasonScalar, 4), "a soften below 0");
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
    maniGraphSource source = Source(nodes, Feet());
    *sizeOut = BuildFile(&source);
    maniGraph g;
    CHECK(*sizeOut > 0 && maniOpenGraph(s_file, *sizeOut, &g).result == mani_success,
          "a graph of a foot placement node");
    uint32_t data = maniLoadU32(g.nodes + MANI_GRAPH_NODE_SIZE + 12);
    return (size_t)(g.data - s_file) + 4 * (size_t)data;
}

// Whether the file with word w of the node's data (from at) set to value
// is refused at word wrong (a scalar's first).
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
// nine, a pelvis past the skeleton, an up not finite, a drop below 0, a
// tilt past pi, a soften past 1; a foot's bone past the skeleton, a
// ground reading a float or none, a normal reading a bool, a pole
// reading a pose, a hinge not finite, a weight's parameter with literal
// bits; a word of a foot past the count not 0.
static void TestFile(void)
{
    size_t size = 0;
    size_t at = BuiltFile(&size);
    uint32_t foot = maniGraphFeetFeet;
    uint32_t right = foot + MANI_GRAPH_FOOT_WORDS;
    CHECK(maniLoadU32(s_file + at) == 2 && maniLoadU32(s_file + at + 4) == kPelvis &&
              maniLoadU32(s_file + at + 4 * (size_t)(foot + 3)) == kGroundL &&
              maniLoadU32(s_file + at + 4 * (size_t)(right + 4)) == MANI_NO_PARAMETER,
          "count and pelvis first, then the feet");
    CHECK(WordRefused(size, at, 0, 0, 0) && WordRefused(size, at, 0, 9, 0), "no feet or nine");
    CHECK(WordRefused(size, at, 1, kBones, 1), "a pelvis past the skeleton");
    CHECK(WordRefused(size, at, 3, Bits(NAN), 3), "an up not finite");
    CHECK(WordRefused(size, at, 6, 1, 5), "a drop's parameter with literal bits");
    CHECK(WordRefused(size, at, 8, Bits(3.2f), 7), "a tilt past pi");
    CHECK(WordRefused(size, at, 10, Bits(1.5f), 9), "a soften past 1");
    CHECK(WordRefused(size, at, foot + 1, kBones, foot + 1), "a knee past the skeleton");
    CHECK(WordRefused(size, at, foot + 3, kDrop, foot + 3) &&
              WordRefused(size, at, foot + 3, MANI_NO_PARAMETER, foot + 3),
          "a ground reading a float or none");
    CHECK(WordRefused(size, at, foot + 4, kLean, foot + 4), "a normal reading a bool");
    CHECK(WordRefused(size, at, right + 5, kBody, right + 5), "a pole reading a pose");
    CHECK(WordRefused(size, at, right + 7, Bits(INFINITY), right + 7), "a hinge not finite");
    CHECK(WordRefused(size, at, foot + 10, 1, foot + 9), "a weight's parameter with literal bits");
    uint32_t past = foot + 2 * MANI_GRAPH_FOOT_WORDS;
    CHECK(WordRefused(size, at, past + 4, 1, past + 4) &&
              WordRefused(size, at, MANI_GRAPH_FEET_WORDS - 1, 1, MANI_GRAPH_FEET_WORDS - 1),
          "a word past the count");
    CHECK(MANI_GRAPH_FEET_WORDS == 11u + MANI_GRAPH_FOOT_WORDS * MANI_MAX_FEET,
          "the words of every foot");
}

// A crafted node whose left knee and ankle are swapped opens (the file
// holds no parents) and passes its input.
static void TestCrafted(void)
{
    size_t size = 0;
    size_t at = BuiltFile(&size);
    maniStoreU32(s_file + at + 4 * (size_t)(maniGraphFeetFeet + 1), kAnkleL);
    maniStoreU32(s_file + at + 4 * (size_t)(maniGraphFeetFeet + 2), kKneeL);
    Rehash(s_file, size);
    maniGraph g;
    maniGraphInstance* instance = Instance(size, &g);
    Set(instance, kGroundL, maniGraphParameterVec3, Vec(-0.1f, 0.2f, 0.0f));
    Evaluate(instance);
    CHECK(maniPose_SetRest(s_pose, &s_skeleton) == mani_success && Matches(), "the input passed");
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

// The pose input under the foot placement node, as a file and as JSON
// text.
static bool Seed(const char* graphPath, const char* textPath)
{
    static char text[16384];
    maniGraphNodeSource nodes[2];
    maniGraphSource source = Source(nodes, Feet());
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
    TestPlacement();
    TestClamped();
    TestSubgraph();
    TestJson();
    TestRefusals();
    TestFile();
    TestCrafted();
    return s_failures == 0 ? 0 : 1;
}
