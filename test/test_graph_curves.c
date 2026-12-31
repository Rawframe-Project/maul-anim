// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Curves through a graph: float tracks of its clips, by name, blended as
// the graph blends their poses. Each scene's values are compared with a
// binary64 reference written from maniGraphInstance_EvaluateCurves's
// description, from the playheads and weights the instance reports
// (maniGraphInstance_InspectNode): a blend by parameters, an additive
// layer, a mask, a selector under a time scale, a one-shot fading in, a
// state machine's cross-fade; a curve a clip lacks and one no clip has;
// the instance left as it was; every refusal.

#include "graph_padding.h"
#include "test_harness.h"

#include "maul-anim/base.h"
#include "maul-anim/blend.h"
#include "maul-anim/build.h"
#include "maul-anim/clip.h"
#include "maul-anim/graph.h"
#include "maul-anim/graphbuild.h"
#include "maul-anim/pose.h"
#include "maul-anim/skeleton.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CLIPS  3
#define CURVES 4

static _Alignas(16) uint8_t s_skeletonFile[4096];
static _Alignas(16) uint8_t s_clipFiles[CLIPS][8192];
static _Alignas(16) uint8_t s_file[16384];
static _Alignas(8) uint8_t s_bindingMemory[1024];
static _Alignas(8) uint8_t s_instanceMemory[8192];
static _Alignas(8) uint8_t s_planMemory[512];
static _Alignas(8) uint8_t s_scratch[1024];
static maniSkeleton s_skeleton;
static maniClip s_clips[CLIPS];
static maniGraph s_graph;
static maniGraphBinding* s_binding;

static const maniBoneSource kBones[2] = {
    {"hips", 4, -1, {{0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
    {"head", 4, 0, {{0.0f, 0.5f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
};

// The curves asked for: smile in every clip, blink in calm only, brow in
// grin only, and one no clip has.
static const char* const kNames[CURVES] = {"smile", "blink", "brow", "absent"};
static const size_t kLengths[CURVES] = {5, 5, 4, 6};

// Each clip's tracks, linear over its second: calm (smile 0 to 1, blink 2
// to 4), grin (smile 10 to 20, brow 5 throughout) and nod, a clip of
// differences (smile 1 to 3).
static const double kFrom[CLIPS][CURVES] = {{0, 2, 0, 0}, {10, 0, 5, 0}, {1, 0, 0, 0}};
static const double kTo[CLIPS][CURVES] = {{1, 4, 0, 0}, {20, 0, 5, 0}, {3, 0, 0, 0}};

static maniBuilder* NewBuilder(void)
{
    maniBuilderDef def = maniDefaultBuilderDef();
    maniBuilder* builder = NULL;
    CHECK(maniCreateBuilder(&def, &builder) == mani_success, "builder");
    return builder;
}

static void Open(void)
{
    static const float kTimes[2] = {0.0f, 1.0f};
    static const float kHips[6] = {0, 1, 0, 1, 1, 0};
    static const float kSmile[CLIPS][2] = {{0, 1}, {10, 20}, {1, 3}};
    static const float kBlink[2] = {2, 4};
    static const float kBrow[2] = {5, 5};
    static const maniChannelSource kNone = {NULL, NULL, 0, maniInterpolationLinear};
    maniBuilder* builder = NewBuilder();
    maniSkeletonSource skeleton = {kBones, 2};
    size_t size = 0;
    CHECK(maniBuildSkeleton(builder, &skeleton).result == mani_success &&
              maniBuilder_CopyBuilt(builder, s_skeletonFile, sizeof s_skeletonFile, &size) ==
                  mani_success &&
              maniOpenSkeleton(s_skeletonFile, size, &s_skeleton).result == mani_success,
          "skeleton");
    const maniBoneTrackSource hips = {0, {kTimes, kHips, 2, maniInterpolationLinear}, kNone, kNone};
    for (int i = 0; i < CLIPS; ++i)
    {
        maniFloatTrackSource tracks[2] = {
            {"smile", 5, {kTimes, kSmile[i], 2, maniInterpolationLinear}},
            {i == 0 ? "blink" : "brow",
             4u + (i == 0),
             {kTimes, i == 0 ? kBlink : kBrow, 2, maniInterpolationLinear}},
        };
        maniClipSource source = {.skeleton = &s_skeleton,
                                 .boneTracks = &hips,
                                 .boneTrackCount = 1,
                                 .floatTracks = tracks,
                                 .floatTrackCount = i == 2 ? 1u : 2u,
                                 .loop = maniLoopRepeat,
                                 .sampleRate = 10.0f,
                                 .additive = i == 2 ? maniAdditiveRest : maniAdditiveNone};
        CHECK(maniBuildClip(builder, &source).result == mani_success &&
                  maniBuilder_CopyBuilt(builder, s_clipFiles[i], sizeof s_clipFiles[i], &size) ==
                      mani_success &&
                  maniOpenClip(s_clipFiles[i], size, &s_clips[i]).result == mani_success,
              "a clip");
    }
    maniDestroyBuilder(builder);
}

static maniGraphValue Value(float f, int32_t i)
{
    maniGraphValue v = {{f, 0.0f, 0.0f, 0.0f}};
    if (f == 0.0f)
    {
        v.i = i;
    }
    return v;
}

static maniGraphParameterSource Parameter(const char* name, maniGraphParameterType type,
                                          maniGraphValue value)
{
    return (maniGraphParameterSource){
        name, (uint32_t)strlen(name), type, value, Value(0, 0), Value(0, 0), 0};
}

#define LITERAL(x) ((maniGraphScalar){MANI_NO_PARAMETER, (x)})

static maniGraphNodeSource ClipNode(uint32_t clip)
{
    return (maniGraphNodeSource){
        maniGraphNodeClip, 0, NULL,
        .clip = {clip, MANI_NO_SYNC_GROUP, LITERAL(1.0f), maniGraphLoopRepeat, 0}};
}

// Parameters: a and b (floats, 1), pick (an int, 0), fire (a trigger).
static maniGraphParameterSource s_parameters[4];

// The source built with the three clips and its parameters, opened,
// bound and instanced.
static maniGraphInstance* Make(const maniGraphNodeSource* nodes, uint32_t count, uint32_t output)
{
    static const maniGraphClipSource kSlots[CLIPS] = {{&s_clips[0], "calm", 4, NULL},
                                                      {&s_clips[1], "grin", 4, NULL},
                                                      {&s_clips[2], "nod", 3, NULL}};
    s_parameters[0] = Parameter("a", maniGraphParameterFloat, Value(1.0f, 0));
    s_parameters[1] = Parameter("b", maniGraphParameterFloat, Value(1.0f, 0));
    s_parameters[2] = Parameter("pick", maniGraphParameterInt, Value(0.0f, 0));
    s_parameters[2].bounded = 1;
    s_parameters[2].maximum = Value(0.0f, 1);
    s_parameters[3] = Parameter("fire", maniGraphParameterTrigger, Value(0.0f, 0));
    maniGraphSource source = {.skeleton = &s_skeleton,
                              .parameters = s_parameters,
                              .clips = kSlots,
                              .nodes = nodes,
                              .parameterCount = 4,
                              .clipCount = CLIPS,
                              .nodeCount = count,
                              .output = output};
    const maniClip* clips[CLIPS] = {&s_clips[0], &s_clips[1], &s_clips[2]};
    maniBuilder* builder = NewBuilder();
    size_t size = 0;
    maniGraphInstance* instance = NULL;
    CHECK(GraphPaddingIgnored(&source), "the same graph under either padding");
    CHECK(maniBuildGraph(builder, &source).result == mani_success &&
              maniBuilder_CopyBuilt(builder, s_file, sizeof s_file, &size) == mani_success &&
              maniOpenGraph(s_file, size, &s_graph).result == mani_success &&
              maniBindGraph(&s_graph,
                            &(maniGraphAssets){&s_skeleton, clips, NULL, NULL, NULL, CLIPS, 0, 0, 0,
                                               NULL, NULL, 0, 0, NULL},
                            s_bindingMemory, sizeof s_bindingMemory, &s_binding,
                            NULL) == mani_success &&
              maniInitGraphInstance(s_binding, s_instanceMemory, sizeof s_instanceMemory,
                                    &instance) == mani_success,
          "a graph");
    maniDestroyBuilder(builder);
    return instance;
}

static void Update(maniGraphInstance* instance, float delta)
{
    CHECK(maniGraphInstance_Update(instance, delta, NULL, 0, NULL, NULL) == mani_success,
          "updates");
}

// The node built from the source's node place.
static uint32_t NodeOf(uint32_t place)
{
    for (uint32_t p = 0; p < maniGraph_GetNodeCount(&s_graph); ++p)
    {
        if (maniGraph_GetNodeSourcePlace(&s_graph, p) == place)
        {
            return p;
        }
    }
    CHECK(false, "a node of the source");
    return 0;
}

static maniGraphNodeView View(const maniGraphInstance* instance, uint32_t place)
{
    maniGraphNodeView view;
    memset(&view, 0, sizeof view);
    CHECK(maniGraphInstance_InspectNode(instance, NodeOf(place), &view) == mani_success,
          "inspects");
    return view;
}

// Clip c's curve i at a clip node's playhead: the time as the curves'
// evaluation samples it (a float), the keys interpolated.
static double Curve(const maniGraphInstance* instance, uint32_t place, int c, int i)
{
    double t = (double)(float)View(instance, place).time;
    return kFrom[c][i] + (kTo[c][i] - kFrom[c][i]) * t;
}

static void Plan(maniGraphCurves** curves)
{
    size_t size = maniGraphBinding_GetCurvesSize(s_binding, CURVES);
    CHECK(size > 0 && size <= sizeof s_planMemory, "a plan's size");
    CHECK(maniPlanGraphCurves(s_binding, kNames, kLengths, CURVES, s_planMemory, size, curves) ==
                  mani_success &&
              maniGraphCurves_GetCount(*curves) == CURVES,
          "plans");
    CHECK(maniGraphCurves_GetScratchSize(*curves) <= sizeof s_scratch, "a scratch's size");
}

// The curves now, each within 1e-5 of its reference (relative to 1 or
// its size); the instance's bytes unchanged.
static bool Gives(maniGraphInstance* instance, const double* expected)
{
    static uint8_t before[sizeof s_instanceMemory];
    maniGraphCurves* curves = NULL;
    Plan(&curves);
    memcpy(before, s_instanceMemory, sizeof before);
    float values[CURVES];
    if (maniGraphInstance_EvaluateCurves(instance, curves, s_scratch, sizeof s_scratch, values) !=
            mani_success ||
        memcmp(before, s_instanceMemory, sizeof before) != 0)
    {
        return false;
    }
    for (int i = 0; i < CURVES; ++i)
    {
        double e = expected[i];
        if (!(fabs((double)values[i] - e) <= 1e-5 * (fabs(e) > 1.0 ? fabs(e) : 1.0)))
        {
            return false;
        }
    }
    return true;
}

// Inputs at weights: each weight above 0 of the total (of the blend
// threshold when it is under it).
static void Mix(const double (*values)[CURVES], const double* weights, int n, double* out)
{
    double total = 0.0;
    for (int k = 0; k < n; ++k)
    {
        total += weights[k] > 0.0 ? weights[k] : 0.0;
    }
    double inverse =
        1.0 / (total < (double)MANI_BLEND_THRESHOLD ? (double)MANI_BLEND_THRESHOLD : total);
    for (int i = 0; i < CURVES; ++i)
    {
        out[i] = 0.0;
        for (int k = 0; k < n; ++k)
        {
            out[i] += weights[k] > 0.0 ? values[k][i] * weights[k] * inverse : 0.0;
        }
    }
}

static void Curves(const maniGraphInstance* instance, uint32_t place, int c, double* out)
{
    for (int i = 0; i < CURVES; ++i)
    {
        out[i] = Curve(instance, place, c, i);
    }
}

// A blend of calm and grin by a and b: their weights of their total,
// clamped; blink only from calm, brow only from grin, absent 0.
static void TestBlend(void)
{
    static const uint32_t kInputs[2] = {1, 2};
    maniGraphScalar weights[2] = {{0, 0.0f}, {1, 0.0f}};
    maniGraphNodeSource nodes[3] = {
        {maniGraphNodeBlend, 2, kInputs, .blend = {weights, 0}}, ClipNode(0), ClipNode(1)};
    maniGraphInstance* instance = Make(nodes, 3, 0);
    static const float kA[3] = {1.0f, 0.0f, 3.0f};
    static const float kB[3] = {3.0f, 2.0f, 0.5f};
    for (int s = 0; s < 3; ++s)
    {
        CHECK(maniGraphInstance_SetParameter(instance, 0, maniGraphParameterFloat,
                                             Value(kA[s], 0)) == mani_success &&
                  maniGraphInstance_SetParameter(instance, 1, maniGraphParameterFloat,
                                                 Value(kB[s], 0)) == mani_success,
              "sets");
        Update(instance, 0.3f);
        double values[2][CURVES];
        Curves(instance, 1, 0, values[0]);
        Curves(instance, 2, 1, values[1]);
        double total = (double)kA[s] + (double)kB[s];
        double w[2] = {(double)kA[s] / total, (double)kB[s] / total};
        double expected[CURVES];
        Mix((const double (*)[CURVES])values, w, 2, expected);
        CHECK(Gives(instance, expected), "a blend's curves");
    }
}

// Calm plus half of nod's differences: smile is calm's and half nod's.
static void TestAdditive(void)
{
    static const uint32_t kInputs[2] = {1, 2};
    static const maniGraphScalar kHalf[1] = {{MANI_NO_PARAMETER, 0.5f}};
    maniGraphNodeSource nodes[3] = {
        {maniGraphNodeAdditive, 2, kInputs, .additive = {kHalf}}, ClipNode(0), ClipNode(2)};
    maniGraphInstance* instance = Make(nodes, 3, 0);
    Update(instance, 0.4f);
    double base[CURVES];
    double layer[CURVES];
    Curves(instance, 1, 0, base);
    Curves(instance, 2, 2, layer);
    double expected[CURVES];
    for (int i = 0; i < CURVES; ++i)
    {
        expected[i] = base[i] + layer[i] * 0.5;
    }
    CHECK(Gives(instance, expected), "an additive layer's curves");
}

// A mask: grin inside, calm outside, grin's curves.
static void TestMask(void)
{
    static const uint32_t kInputs[2] = {1, 2};
    static const maniMaskChain kHead[1] = {{1, 1.0f, true}};
    maniGraphNodeSource nodes[3] = {
        {maniGraphNodeMask, 2, kInputs, .mask = {kHead, 1, 0.0f}}, ClipNode(1), ClipNode(0)};
    maniGraphInstance* instance = Make(nodes, 3, 0);
    Update(instance, 0.6f);
    double expected[CURVES];
    Curves(instance, 1, 1, expected);
    CHECK(Gives(instance, expected), "a mask's inside curves");
}

// A selector by pick under a time scale of 2: calm, then grin.
static void TestSelect(void)
{
    static const uint32_t kScaled[1] = {1};
    static const uint32_t kInputs[2] = {2, 3};
    maniGraphNodeSource nodes[4] = {
        {maniGraphNodeTimeScale, 1, kScaled, .timeScale = {LITERAL(2.0f)}},
        {maniGraphNodeSelect, 2, kInputs, .select = {2}},
        ClipNode(0),
        ClipNode(1)};
    maniGraphInstance* instance = Make(nodes, 4, 0);
    Update(instance, 0.2f);
    double expected[CURVES];
    Curves(instance, 2, 0, expected);
    CHECK(Gives(instance, expected), "the selected calm");
    CHECK(maniGraphInstance_SetParameter(instance, 2, maniGraphParameterInt, Value(0.0f, 1)) ==
              mani_success,
          "picks");
    Update(instance, 0.1f);
    Curves(instance, 3, 1, expected);
    CHECK(Gives(instance, expected), "the selected grin");
}

// A one-shot of grin over calm, fading in over a second: grin at the
// shot's weight, calm at the rest; calm alone before the fire.
static void TestOneShot(void)
{
    static const uint32_t kInputs[2] = {1, 2};
    maniGraphNodeSource nodes[3] = {{maniGraphNodeOneShot, 2, kInputs,
                                     .oneShot = {3, MANI_NO_PARAMETER, MANI_NO_PARAMETER,
                                                 maniGraphFadeLinear, 1.0f, 0.25f, NULL}},
                                    ClipNode(0),
                                    ClipNode(1)};
    maniGraphInstance* instance = Make(nodes, 3, 0);
    Update(instance, 0.1f);
    double expected[CURVES];
    Curves(instance, 1, 0, expected);
    CHECK(Gives(instance, expected), "the base before the fire");
    CHECK(maniGraphInstance_SetParameter(instance, 3, maniGraphParameterTrigger, Value(0.0f, 1)) ==
              mani_success,
          "fires");
    Update(instance, 0.25f);
    Update(instance, 0.25f);
    double w = (double)View(instance, 0).progress;
    CHECK(w > 0.0 && w < 1.0, "fading in");
    double values[2][CURVES];
    Curves(instance, 2, 1, values[0]);
    Curves(instance, 1, 0, values[1]);
    double weights[2] = {w, 1.0 - w};
    Mix((const double (*)[CURVES])values, weights, 2, expected);
    CHECK(Gives(instance, expected), "the shot over the base");
}

// A machine fading from calm to grin over a second: each state at the
// weight it reports.
static void TestMachine(void)
{
    static const uint32_t kStates[2] = {1, 2};
    static const maniGraphTransitionSource kGo[1] = {{0, 1, 0, maniGraphInterruptionNone,
                                                      maniGraphEntryRestart, maniGraphFadeLinear,
                                                      1.0f, 0.0f, NULL, 0}};
    maniGraphNodeSource nodes[3] = {
        {maniGraphNodeMachine, 2, kStates, .machine = {kGo, 1, 0, 0, 0, NULL, NULL}},
        ClipNode(0),
        ClipNode(1)};
    maniGraphInstance* instance = Make(nodes, 3, 0);
    Update(instance, 0.3f);
    Update(instance, 0.3f);
    double values[2][CURVES];
    Curves(instance, 1, 0, values[0]);
    Curves(instance, 2, 1, values[1]);
    double weights[2] = {(double)View(instance, 1).weight, (double)View(instance, 2).weight};
    CHECK(weights[0] > 0.0 && weights[1] > 0.0, "a cross-fade under way");
    double expected[CURVES];
    Mix((const double (*)[CURVES])values, weights, 2, expected);
    CHECK(Gives(instance, expected), "a cross-fade's curves");
}

// The curves the same before and after the pose's evaluation, bit for
// bit, and from a plan made again.
static void TestOrder(void)
{
    static const uint32_t kInputs[2] = {1, 2};
    static const maniGraphScalar kWeights[2] = {{MANI_NO_PARAMETER, 0.25f},
                                                {MANI_NO_PARAMETER, 0.75f}};
    maniGraphNodeSource nodes[3] = {
        {maniGraphNodeBlend, 2, kInputs, .blend = {kWeights, 0}}, ClipNode(0), ClipNode(1)};
    maniGraphInstance* instance = Make(nodes, 3, 0);
    Update(instance, 0.7f);
    maniGraphCurves* curves = NULL;
    Plan(&curves);
    float first[CURVES];
    float second[CURVES];
    static _Alignas(32) uint8_t scratch[16384];
    static _Alignas(MANI_POSE_ALIGNMENT) uint8_t pose[4096];
    maniPose* out = NULL;
    size_t size = maniGraphBinding_GetScratchSize(s_binding);
    CHECK(size <= sizeof scratch &&
              maniInitPose(&s_skeleton, pose, sizeof pose, &out) == mani_success,
          "a pose");
    CHECK(maniGraphInstance_EvaluateCurves(instance, curves, s_scratch, sizeof s_scratch, first) ==
                  mani_success &&
              maniGraphInstance_Evaluate(instance, scratch, size, out) == mani_success &&
              maniGraphInstance_EvaluateCurves(instance, curves, s_scratch, sizeof s_scratch,
                                               second) == mani_success &&
              memcmp(first, second, sizeof first) == 0,
          "curves and the pose in either order");
}

static void TestRefusals(void)
{
    static const uint32_t kInputs[2] = {1, 2};
    maniGraphScalar weights[2] = {{0, 0.0f}, {1, 0.0f}};
    maniGraphNodeSource nodes[3] = {
        {maniGraphNodeBlend, 2, kInputs, .blend = {weights, 0}}, ClipNode(0), ClipNode(1)};
    maniGraphInstance* instance = Make(nodes, 3, 0);
    Update(instance, 0.1f);
    size_t size = maniGraphBinding_GetCurvesSize(s_binding, CURVES);
    maniGraphCurves* curves = (maniGraphCurves*)(uintptr_t)1;
    // Three clips' tracks for every count fit a 64-bit size, not a 32-bit
    // one.
    size_t most = maniGraphBinding_GetCurvesSize(s_binding, UINT32_MAX);
    CHECK(maniGraphBinding_GetCurvesSize(NULL, CURVES) == 0 &&
              maniGraphBinding_GetCurvesSize(s_binding, 0) > 0 &&
              (SIZE_MAX > UINT32_MAX ? most > size : most == 0),
          "sizes");
    CHECK(maniPlanGraphCurves(NULL, kNames, kLengths, CURVES, s_planMemory, size, &curves) ==
                  mani_errorInvalid &&
              curves == NULL,
          "a NULL binding, the plan cleared");
    CHECK(maniPlanGraphCurves(s_binding, NULL, kLengths, CURVES, s_planMemory, size, &curves) ==
                  mani_errorInvalid &&
              maniPlanGraphCurves(s_binding, kNames, NULL, CURVES, s_planMemory, size, &curves) ==
                  mani_errorInvalid &&
              maniPlanGraphCurves(s_binding, kNames, kLengths, CURVES, NULL, size, &curves) ==
                  mani_errorInvalid &&
              maniPlanGraphCurves(s_binding, kNames, kLengths, CURVES, s_planMemory + 4, size,
                                  &curves) == mani_errorInvalid &&
              maniPlanGraphCurves(s_binding, kNames, kLengths, CURVES, s_planMemory, size, NULL) ==
                  mani_errorInvalid,
          "NULL and misaligned arguments");
    const char* const unnamed[1] = {NULL};
    const size_t length[1] = {3};
    CHECK(maniPlanGraphCurves(s_binding, unnamed, length, 1, s_planMemory, size, &curves) ==
              mani_errorInvalid,
          "a NULL name of a length");
    CHECK(maniPlanGraphCurves(s_binding, kNames, kLengths, CURVES, s_planMemory, size - 1,
                              &curves) == mani_errorCapacity,
          "too small a plan");
    CHECK(maniPlanGraphCurves(s_binding, NULL, NULL, 0, s_planMemory,
                              maniGraphBinding_GetCurvesSize(s_binding, 0),
                              &curves) == mani_success &&
              maniGraphCurves_GetCount(curves) == 0 &&
              maniGraphCurves_GetScratchSize(curves) == 0 &&
              maniGraphInstance_EvaluateCurves(instance, curves, NULL, 0, NULL) == mani_success,
          "no curves");
    Plan(&curves);
    size_t scratch = maniGraphCurves_GetScratchSize(curves);
    float values[CURVES];
    CHECK(maniGraphCurves_GetCount(NULL) == 0 && maniGraphCurves_GetScratchSize(NULL) == 0,
          "a NULL plan's counts");
    CHECK(maniGraphInstance_EvaluateCurves(NULL, curves, s_scratch, scratch, values) ==
                  mani_errorInvalid &&
              maniGraphInstance_EvaluateCurves(instance, NULL, s_scratch, scratch, values) ==
                  mani_errorInvalid &&
              maniGraphInstance_EvaluateCurves(instance, curves, NULL, scratch, values) ==
                  mani_errorInvalid &&
              maniGraphInstance_EvaluateCurves(instance, curves, s_scratch + 2, scratch, values) ==
                  mani_errorInvalid &&
              maniGraphInstance_EvaluateCurves(instance, curves, s_scratch, scratch, NULL) ==
                  mani_errorInvalid,
          "NULL and misaligned arguments");
    CHECK(maniGraphInstance_EvaluateCurves(instance, curves, s_scratch, scratch - 1, values) ==
              mani_errorCapacity,
          "too small a scratch");
    // A plan of another binding of the same graph.
    static _Alignas(8) uint8_t other[1024];
    static _Alignas(8) uint8_t otherInstance[8192];
    const maniClip* clips[CLIPS] = {&s_clips[0], &s_clips[1], &s_clips[2]};
    maniGraphBinding* binding = NULL;
    maniGraphInstance* second = NULL;
    CHECK(maniBindGraph(&s_graph,
                        &(maniGraphAssets){&s_skeleton, clips, NULL, NULL, NULL, CLIPS, 0, 0, 0,
                                           NULL, NULL, 0, 0, NULL},
                        other, sizeof other, &binding, NULL) == mani_success &&
              maniInitGraphInstance(binding, otherInstance, sizeof otherInstance, &second) ==
                  mani_success,
          "another binding");
    CHECK(maniGraphInstance_EvaluateCurves(second, curves, s_scratch, scratch, values) ==
              mani_errorInvalid,
          "a plan of another binding");
}

int main(void)
{
    Open();
    TestBlend();
    TestAdditive();
    TestMask();
    TestSelect();
    TestOneShot();
    TestMachine();
    TestOrder();
    TestRefusals();
    return s_failures == 0 ? 0 : 1;
}
