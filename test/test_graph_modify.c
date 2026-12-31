// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The modify node, over a pose input node holding an arm and a prop: a
// model copy from the hand onto the prop by a float parameter's weight,
// a forearm's twist spread onto its twist bone and taken out of it, and
// a hinge holding the forearm by half; its output is its input with the
// modifiers applied as maniPose_ApplyModifiers applies them, bit for
// bit, a weight's parameter clamped to [0, 1]; inside a subgraph through
// its parameter mapping; a subset of the prop bringing the hand's arm
// and not the other bone; the JSON form written and read back to the
// same file; refused at build (a modifier by its index, a weight by its
// place) and at open at the first wrong word; a file changed after the
// open to a copy onto its own source passing its input. Run as
// test_graph_modify --seed <graph file> <json file> it writes the
// graph's file and text, seeds of the fuzz targets.

// The seed writer uses fopen, which the Microsoft C library deprecates;
// the request comes before any header that reaches the C library.
#define _CRT_SECURE_NO_WARNINGS

#include "bytes.h"
#include "container.h"
#include "graph_file.h"
#include "graph_padding.h"
#include "graph_scratch.h"
#include "test_harness.h"

#include "maul-anim/base.h"
#include "maul-anim/build.h"
#include "maul-anim/graph.h"
#include "maul-anim/graphbuild.h"
#include "maul-anim/ik.h"
#include "maul-anim/modify.h"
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
    kUpper,
    kLower,
    kTwistA,
    kHand,
    kProp,
    kOther,
    kBones,
};

// Parameters: the pose input, the copy's weight (float), a bool.
enum
{
    kBody,
    kWeight,
    kLean,
    kParameters,
};

static _Alignas(16) uint8_t s_skeletonFile[4096];
static _Alignas(16) uint8_t s_file[16384];
static _Alignas(16) uint8_t s_crafted[16384];
static _Alignas(8) uint8_t s_bindingMemory[1024];
static _Alignas(8) uint8_t s_instanceMemory[16384];
static _Alignas(32) uint8_t s_scratch[65536];
static _Alignas(MANI_GRAPH_SUBSET_ALIGNMENT) uint8_t s_plan[1024];
static _Alignas(MANI_POSE_ALIGNMENT) uint8_t s_poseMemory[3][4096];
static maniSkeleton s_skeleton;
static maniPose* s_input;
static maniPose* s_pose;
static maniPose* s_out;
static maniGraphParameterSource s_parameters[kParameters];
static maniGraphModifierSource s_modifiers[MANI_MAX_GRAPH_MODIFIERS + 1];

static const uint32_t kFirst[1] = {0};

#define LITERAL(x) ((maniGraphScalar){MANI_NO_PARAMETER, (x)})

static maniQuat Turn(float x, float y, float z, float angle)
{
    float s = sinf(0.5f * angle);
    return (maniQuat){x * s, y * s, z * s, cosf(0.5f * angle)};
}

static maniQuat Mul(maniQuat a, maniQuat b)
{
    return (maniQuat){a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                      a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                      a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
                      a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}

// A pose's locals copied into another.
static void CopyPose(maniPose* to, const maniPose* from)
{
    for (uint32_t b = 0; b < kBones; ++b)
    {
        maniPose_SetLocal(to, b, maniPose_GetLocal(from, b));
    }
}

static maniBuilder* NewBuilder(void)
{
    maniBuilderDef def = maniDefaultBuilderDef();
    maniBuilder* builder = NULL;
    CHECK(maniCreateBuilder(&def, &builder) == mani_success, "a builder");
    return builder;
}

static void Setup(void)
{
    const maniTransform one = {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}};
    maniBoneSource bones[kBones] = {
        {"root", 4, -1, one}, {"upper", 5, 0, one}, {"lower", 5, 1, one}, {"twistA", 6, 2, one},
        {"hand", 4, 2, one},  {"prop", 4, 0, one},  {"other", 5, 0, one},
    };
    bones[kUpper].rest.translation = (maniVec3){0.0f, 1.0f, 0.0f};
    bones[kUpper].rest.rotation = Turn(0.0f, 1.0f, 0.0f, 0.3f);
    bones[kLower].rest.translation = (maniVec3){0.3f, 0.0f, 0.0f};
    bones[kTwistA].rest.translation = (maniVec3){0.1f, 0.0f, 0.0f};
    bones[kHand].rest.translation = (maniVec3){0.3f, 0.0f, 0.0f};
    bones[kProp].rest.translation = (maniVec3){1.0f, 0.0f, 0.0f};
    bones[kOther].rest.translation = (maniVec3){0.0f, 0.0f, 1.0f};
    maniBuilder* builder = NewBuilder();
    maniSkeletonSource source = {bones, kBones};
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
        CHECK(maniSkeleton_FindBone(&s_skeleton, bones[b].name, bones[b].nameLength) == b,
              "the bones in order");
    }
    bool posed = true;
    for (int k = 0; k < 3; ++k)
    {
        maniPose** pose = k == 0 ? &s_input : k == 1 ? &s_pose : &s_out;
        posed = posed && maniInitPose(&s_skeleton, s_poseMemory[k], sizeof s_poseMemory[k], pose) ==
                             mani_success;
    }
    CHECK(posed, "poses");
    // The input: the upper arm and the forearm turned, the forearm
    // twisted.
    CHECK(maniPose_SetRest(s_input, &s_skeleton) == mani_success, "rest");
    maniTransform t = maniPose_GetLocal(s_input, kUpper);
    t.rotation = Mul(Turn(0.0f, 1.0f, 0.0f, 0.3f), Turn(0.0f, 0.0f, 1.0f, 0.4f));
    maniPose_SetLocal(s_input, kUpper, t);
    t = maniPose_GetLocal(s_input, kLower);
    t.rotation = Mul(Turn(0.0f, 0.0f, 1.0f, 0.9f), Turn(1.0f, 0.0f, 0.0f, 0.6f));
    maniPose_SetLocal(s_input, kLower, t);
}

static maniGraphParameterSource Parameter(const char* name, maniGraphParameterType type,
                                          maniGraphValue value)
{
    return (maniGraphParameterSource){
        .name = name, .nameLength = strlen(name), .type = type, .defaultValue = value};
}

static const maniJointLimit kHinge = {
    maniJointLimitHinge, {0.0f, 0.0f, 1.0f}, 0.0f, -0.5f, 0.5f, 0.0f, 0.0f};

// The modifiers: the hand's model rotation and origin copied onto the
// prop, by the weight parameter; the forearm's twist spread onto its
// twist bone at half and taken out of it at half; the forearm held by a
// hinge at half weight.
static maniGraphModifyNodeSource Modify(void)
{
    memset(s_modifiers, 0, sizeof s_modifiers);
    s_modifiers[0] = (maniGraphModifierSource){.kind = maniModifierCopy, .weight = {kWeight, 0.0f}};
    s_modifiers[0].copy =
        (maniCopyModifier){kHand,
                           kProp,
                           MANI_COPY_ROTATION | MANI_COPY_TRANSLATION,
                           true,
                           {{0.0f, 0.1f, 0.0f}, Turn(0.0f, 1.0f, 0.0f, 0.2f), {1.0f, 1.0f, 1.0f}}};
    s_modifiers[1] = (maniGraphModifierSource){.kind = maniModifierTwist, .weight = LITERAL(1.0f)};
    s_modifiers[1].twist =
        (maniGraphTwistSource){kLower, {1.0f, 0.0f, 0.0f}, {kTwistA, kLower}, {0.5f, -0.5f}, 2};
    s_modifiers[2] = (maniGraphModifierSource){.kind = maniModifierLimit, .weight = LITERAL(0.5f)};
    s_modifiers[2].limit = (maniLimitModifier){kLower, {1.0f, 0.0f, 0.0f}, kHinge,
                                               false,  {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}};
    return (maniGraphModifyNodeSource){s_modifiers, 3};
}

static maniGraphSource Source(maniGraphNodeSource* nodes, maniGraphModifyNodeSource modify)
{
    s_parameters[kBody] = Parameter("body", maniGraphParameterPose, (maniGraphValue){.i = 0});
    s_parameters[kWeight] =
        Parameter("weight", maniGraphParameterFloat, (maniGraphValue){.f = {0.75f}});
    s_parameters[kLean] = Parameter("lean", maniGraphParameterBool, (maniGraphValue){.b = 0});
    nodes[0] = (maniGraphNodeSource){maniGraphNodePose, 0, NULL, .pose = {kBody}};
    nodes[1] = (maniGraphNodeSource){maniGraphNodeModify, 1, kFirst, .modify = modify};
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

static maniGraphBinding* s_binding;

// The file in s_file opened, bound and instanced, the input set.
static maniGraphInstance* Instance(size_t size, maniGraph* g)
{
    maniGraphInstance* instance = NULL;
    maniGraphAssets assets = {.skeleton = &s_skeleton};
    CHECK(maniOpenGraph(s_file, size, g).result == mani_success &&
              maniBindGraph(g, &assets, s_bindingMemory, sizeof s_bindingMemory, &s_binding,
                            NULL) == mani_success &&
              maniInitGraphInstance(s_binding, s_instanceMemory, sizeof s_instanceMemory,
                                    &instance) == mani_success &&
              maniGraphInstance_SetPose(instance, kBody, s_input) == mani_success,
          "opened, bound and instanced");
    TestScratchApart(g, s_binding, &s_skeleton);
    return instance;
}

static maniGraphInstance* Make(const maniGraphSource* source, maniGraph* g)
{
    CHECK(GraphPaddingIgnored(source), "the same graph under either padding");
    size_t size = BuildFile(source);
    CHECK(size > 0, "built");
    return Instance(size, g);
}

static void SetWeight(maniGraphInstance* instance, float weight)
{
    CHECK(maniGraphInstance_SetParameter(instance, kWeight, maniGraphParameterFloat,
                                         (maniGraphValue){.f = {weight}}) == mani_success,
          "set");
}

static void Evaluate(maniGraphInstance* instance)
{
    CHECK(maniGraphInstance_Update(instance, 0.0f, NULL, 0, NULL, NULL) == mani_success &&
              maniGraphInstance_Evaluate(instance, s_scratch, sizeof s_scratch, s_out) ==
                  mani_success,
          "evaluated");
}

// The input with the node's modifiers applied by the pose function at
// the copy's weight, into s_pose.
static void Reference(float weight)
{
    const uint32_t bones[2] = {kTwistA, kLower};
    const float shares[2] = {0.5f, -0.5f};
    maniModifier m[3] = {{.kind = maniModifierCopy, .weight = weight},
                         {.kind = maniModifierTwist, .weight = 1.0f},
                         {.kind = maniModifierLimit, .weight = 0.5f}};
    m[0].copy = s_modifiers[0].copy;
    m[1].twist = (maniTwistModifier){kLower, {1.0f, 0.0f, 0.0f}, bones, shares, 2};
    m[2].limit = s_modifiers[2].limit;
    CopyPose(s_pose, s_input);
    CHECK(maniPose_ApplyModifiers(s_pose, &s_skeleton, m, 3) == mani_success, "the reference");
}

// Whether the output's bones are bit for bit those of the pose.
static bool Matches(const maniPose* pose)
{
    bool same = true;
    for (uint32_t b = 0; b < kBones; ++b)
    {
        maniTransform a = maniPose_GetLocal(s_out, b);
        maniTransform r = maniPose_GetLocal(pose, b);
        same = same && memcmp(&a, &r, sizeof a) == 0;
    }
    return same;
}

// The modifiers applied in order by their weights; the twist bone turned
// by half the forearm's twist of 0.6 about x.
static void TestApply(void)
{
    maniGraphNodeSource nodes[2];
    maniGraphSource source = Source(nodes, Modify());
    maniGraph g;
    maniGraphInstance* instance = Make(&source, &g);
    Evaluate(instance);
    Reference(0.75f);
    CHECK(Matches(s_pose), "the pose function's bits");
    maniQuat twist = maniPose_GetLocal(s_out, kTwistA).rotation;
    CHECK(fabsf(twist.x - sinf(0.15f)) <= 1e-6f && fabsf(twist.w - cosf(0.15f)) <= 1e-6f,
          "the twist bone turned by half the forearm's twist");
    maniTransform before = maniPose_GetLocal(s_input, kOther);
    maniTransform after = maniPose_GetLocal(s_out, kOther);
    CHECK(memcmp(&before, &after, sizeof before) == 0, "a bone no modifier names kept");
}

// A weight past 1 clamped to 1, below 0 to 0; one not a number refused
// as the parameter is set.
static void TestClamped(void)
{
    maniGraphNodeSource nodes[2];
    maniGraphSource source = Source(nodes, Modify());
    maniGraph g;
    maniGraphInstance* instance = Make(&source, &g);
    SetWeight(instance, 3.0f);
    Evaluate(instance);
    Reference(1.0f);
    CHECK(Matches(s_pose), "a weight past 1 clamped");
    SetWeight(instance, -1.0f);
    Evaluate(instance);
    Reference(0.0f);
    CHECK(Matches(s_pose), "a weight below 0 clamped");
    CHECK(maniGraphInstance_SetParameter(instance, kWeight, maniGraphParameterFloat,
                                         (maniGraphValue){.f = {NAN}}) == mani_errorInvalid,
          "a weight not a number refused");
}

// The node inside a subgraph, its weight the outer graph's through the
// mapping.
static void TestSubgraph(void)
{
    static maniGraphNodeSource inner[2];
    static maniGraphSource sub;
    static uint32_t map[kParameters];
    sub = Source(inner, Modify());
    for (uint32_t p = 0; p < kParameters; ++p)
    {
        map[p] = p;
    }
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
    SetWeight(instance, 0.25f);
    Evaluate(instance);
    Reference(0.25f);
    CHECK(Matches(s_pose), "the outer weight through the mapping");
}

// A subset of the prop brings the hand its copy reads and the hand's
// arm, and with the forearm every bone the node writes: the twist bone;
// not the other bone, which no modifier names, and whose subset is it
// and the root alone.
static void TestSubset(void)
{
    maniGraphNodeSource nodes[2];
    maniGraphSource source = Source(nodes, Modify());
    maniGraph g;
    (void)Make(&source, &g);
    const uint32_t prop[1] = {kProp};
    maniGraphSubset* plan = NULL;
    uint32_t count = 0;
    CHECK(maniGraphBinding_GetSubsetSize(s_binding) <= sizeof s_plan &&
              maniPlanGraphSubset(s_binding, prop, 1, s_plan, sizeof s_plan, &plan) == mani_success,
          "a plan of the prop");
    const uint32_t* bones = maniGraphSubset_GetBones(plan, &count);
    static const uint32_t kWant[6] = {kRoot, kUpper, kLower, kTwistA, kHand, kProp};
    CHECK(count == 6 && memcmp(bones, kWant, sizeof kWant) == 0,
          "the prop, the hand, its arm and the twist bone");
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
    maniGraphModifyNodeSource modify = Modify();
    s_modifiers[2].limit.box = true;
    s_modifiers[2].limit.low = (maniVec3){-1.0f, -2.0f, -3.0f};
    s_modifiers[2].limit.high = (maniVec3){1.0f, 2.0f, 3.0f};
    s_modifiers[3] = (maniGraphModifierSource){.kind = maniModifierCopy, .weight = LITERAL(1.0f)};
    s_modifiers[3].copy =
        (maniCopyModifier){kUpper,
                           kOther,
                           MANI_COPY_SCALE | MANI_COPY_ROTATION,
                           false,
                           {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {2.0f, 1.0f, 1.0f}}};
    modify.count = 4;
    maniGraphSource source = Source(nodes, modify);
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
    CHECK(strstr(text, "\"modify\"") != NULL && strstr(text, "\"modifier\": \"twist\"") != NULL &&
              strstr(text, "\"weight\": {\"parameter\": \"weight\"}") != NULL &&
              strstr(text, "\"channels\": [\"rotation\", \"scale\"]") != NULL,
          "the kind, a modifier, a weight's parameter and channels by name");
    maniDestroyBuilder(builder);
}

static maniBuildResult Built(maniGraphModifyNodeSource modify)
{
    maniGraphNodeSource nodes[2];
    maniGraphSource source = Source(nodes, modify);
    maniBuilder* builder = NewBuilder();
    maniBuildResult r = maniBuildGraph(builder, &source);
    maniDestroyBuilder(builder);
    return r;
}

static bool Refused(maniGraphModifyNodeSource modify, maniResult result, maniBuildReason reason,
                    uint32_t other)
{
    maniBuildResult r = Built(modify);
    return r.result == result && r.reason == reason && r.item == 1 && r.other == other;
}

// Refused at build: no modifiers, nine (past the limit), NULL ones; a
// modifier by its index: an unknown kind, a copy onto its source, a
// twist past MANI_MAX_TWIST_BONES (at the limit) or with a share past 1,
// a hinge along the bone's axis; a weight past 1 or reading a bool by
// its place.
static void TestRefusals(void)
{
    maniGraphModifyNodeSource m = Modify();
    CHECK(Built(m).result == mani_success, "the node builds");
    m.count = 0;
    CHECK(Refused(m, mani_errorInvalid, maniBuildReasonNode, 0), "no modifiers");
    m.count = MANI_MAX_GRAPH_MODIFIERS + 1;
    CHECK(Refused(m, mani_errorLimit, maniBuildReasonNode, 0), "nine modifiers");
    m = Modify();
    m.modifiers = NULL;
    CHECK(Refused(m, mani_errorInvalid, maniBuildReasonNode, 0), "NULL modifiers");
    m = Modify();
    s_modifiers[0].kind = 5;
    CHECK(Refused(m, mani_errorInvalid, maniBuildReasonNode, 0), "an unknown kind");
    m = Modify();
    s_modifiers[0].copy.target = kHand;
    CHECK(Refused(m, mani_errorInvalid, maniBuildReasonNode, 0), "a copy onto its source");
    m = Modify();
    s_modifiers[1].twist.count = MANI_MAX_TWIST_BONES + 1;
    CHECK(Refused(m, mani_errorLimit, maniBuildReasonNode, 1), "nine twist bones");
    m = Modify();
    s_modifiers[1].twist.shares[0] = 2.0f;
    CHECK(Refused(m, mani_errorInvalid, maniBuildReasonNode, 1), "a share past 1");
    m = Modify();
    s_modifiers[2].limit.rotation.axis = (maniVec3){1.0f, 0.0f, 0.0f};
    CHECK(Refused(m, mani_errorInvalid, maniBuildReasonNode, 2), "a hinge along the bone");
    m = Modify();
    s_modifiers[2].weight = LITERAL(1.5f);
    CHECK(Refused(m, mani_errorInvalid, maniBuildReasonScalar, 2), "a weight past 1");
    m = Modify();
    s_modifiers[1].weight = (maniGraphScalar){kLean, 0.0f};
    CHECK(Refused(m, mani_errorInvalid, maniBuildReasonScalar, 1), "a weight reading a bool");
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
    maniGraphSource source = Source(nodes, Modify());
    *sizeOut = BuildFile(&source);
    maniGraph g;
    CHECK(*sizeOut > 0 && maniOpenGraph(s_file, *sizeOut, &g).result == mani_success,
          "a graph of a modify node");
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

// The node's file refused at open at the first wrong word: no modifiers
// or nine; an unknown kind; a weight's parameter with literal bits; a
// copy's target past the skeleton or its model flag 2, a twist's share
// past 1 (each at the modifier's first word); a copy's word past its
// members, a twist bone past its count, a hinge's cone word and a word
// of a modifier past the count not 0.
static void TestFile(void)
{
    size_t size = 0;
    size_t at = BuiltFile(&size);
    const uint32_t m0 = 1;
    const uint32_t m1 = m0 + MANI_GRAPH_MODIFIER_WORDS;
    const uint32_t m2 = m1 + MANI_GRAPH_MODIFIER_WORDS;
    const uint32_t a0 = m0 + maniGraphModifierMembers;
    const uint32_t a1 = m1 + maniGraphModifierMembers;
    const uint32_t a2 = m2 + maniGraphModifierMembers;
    CHECK(maniLoadU32(s_file + at) == 3 && maniLoadU32(s_file + at + 4 * (size_t)a0) == kHand &&
              maniLoadU32(s_file + at + 4 * (size_t)(a1 + 4)) == 2,
          "count first, then the modifiers");
    CHECK(WordRefused(size, at, 0, 0, 0) && WordRefused(size, at, 0, 9, 0), "none or nine");
    CHECK(WordRefused(size, at, m1, 7, m1), "an unknown kind");
    CHECK(WordRefused(size, at, m0 + 2, 1, m0 + 1), "a weight's parameter with literal bits");
    CHECK(WordRefused(size, at, a0 + 1, kBones, m0), "a target past the skeleton");
    CHECK(WordRefused(size, at, a0 + 3, 2, m0), "a model flag of 2");
    CHECK(WordRefused(size, at, a1 + 13, Bits(1.5f), m1), "a share past 1");
    CHECK(WordRefused(size, at, a0 + 14, 1, a0 + 14), "a word past a copy's members");
    CHECK(WordRefused(size, at, a1 + 7, kRoot + 1, a1 + 7), "a twist bone past its count");
    CHECK(WordRefused(size, at, a2 + 8, Bits(0.5f), a2 + 8), "a hinge's cone");
    uint32_t past = m2 + MANI_GRAPH_MODIFIER_WORDS;
    CHECK(WordRefused(size, at, past + 5, 1, past + 5) &&
              WordRefused(size, at, MANI_GRAPH_MODIFY_WORDS - 1, 1, MANI_GRAPH_MODIFY_WORDS - 1),
          "a word past the count");
    CHECK(MANI_GRAPH_MODIFY_WORDS == 1u + MANI_GRAPH_MODIFIER_WORDS * MANI_MAX_GRAPH_MODIFIERS &&
              MANI_GRAPH_MODIFIER_WORDS == maniGraphModifierMembers + maniGraphTwistWords,
          "the words of every modifier");
}

// A file changed after the open to a copy onto its own source passes
// its input.
static void TestChanged(void)
{
    size_t size = 0;
    size_t at = BuiltFile(&size);
    maniGraph g;
    maniGraphInstance* instance = Instance(size, &g);
    maniStoreU32(s_file + at + 4 * (size_t)(1 + maniGraphModifierMembers + 1), kHand);
    Evaluate(instance);
    CHECK(Matches(s_input), "the input passed");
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

// The pose input under the modify node, as a file and as JSON text.
static bool Seed(const char* graphPath, const char* textPath)
{
    static char text[16384];
    maniGraphNodeSource nodes[2];
    maniGraphSource source = Source(nodes, Modify());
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
    TestApply();
    TestClamped();
    TestSubgraph();
    TestSubset();
    TestJson();
    TestRefusals();
    TestFile();
    TestChanged();
    return s_failures == 0 ? 0 : 1;
}
