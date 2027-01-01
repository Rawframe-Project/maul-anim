// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Playing a graph of the node kinds fuzz_graph_state's has not: a state
// machine with a target, a phase, a finish, an event and a cooldown, one
// inside it, a one-shot over a mask, dead blending, a foot lock, a sync
// group, the blend spaces, additive, seek, IK, modifier, mirror and pose
// nodes, and a clip of another skeleton through a retargeting map.
// The input starts from one of a few states saved on a real play, changes
// some of its words, and then does what a program does: sets parameters,
// updates by any step, evaluates whole or for some bones, reads poses,
// curves and events, saves, restores and goes on with a second instance.
//
// A state that Restore takes saves back to the same bytes, and Restore
// takes what an instance saved after any play; from there the two go on
// alike, bit for bit. An event tells a time in its clip. While every word
// and value is one a program would give, the pose is finite. In the other
// mode words of the graph's file are changed after the bind, and no call
// may read or write past anything. Run as fuzz_graph_play <corpus dir>.

#include "bytes.h"
#include "graph_file.h"
#include "graph_instance.h"

#include "maul-anim/base.h"
#include "maul-anim/build.h"
#include "maul-anim/clip.h"
#include "maul-anim/graph.h"
#include "maul-anim/graphbuild.h"
#include "maul-anim/mirror.h"
#include "maul-anim/mirrorbuild.h"
#include "maul-anim/pose.h"
#include "maul-anim/retarget.h"
#include "maul-anim/retargetbuild.h"
#include "maul-anim/skeleton.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size);

enum
{
    kBases = 16,
    kBones = 5,
    kClips = 6,
    kStateRoom = 16384
};

// Node 0, the output, is a foot lock; 4 the machine that "place" sends.
// clang-format off
static const char kText[] =
    "{\"format\": \"maul-anim graph\", \"version\": 1,"
    " \"parameters\": ["
    "  {\"name\": \"go\", \"type\": \"trigger\"},"
    "  {\"name\": \"fire\", \"type\": \"trigger\"},"
    "  {\"name\": \"out\", \"type\": \"trigger\"},"
    "  {\"name\": \"jump\", \"type\": \"trigger\"},"
    "  {\"name\": \"place\", \"type\": \"int\", \"default\": -1},"
    "  {\"name\": \"planted\", \"type\": \"float\"},"
    "  {\"name\": \"mix\", \"type\": \"float\", \"default\": 0.5, \"minimum\": 0, \"maximum\": 2},"
    "  {\"name\": \"goal\", \"type\": \"vec3\", \"default\": [0.4, 1.2, 0.3]},"
    "  {\"name\": \"turn\", \"type\": \"quat\"},"
    "  {\"name\": \"at\", \"type\": \"vec2\"},"
    "  {\"name\": \"armed\", \"type\": \"bool\"},"
    "  {\"name\": \"body\", \"type\": \"pose\"}],"
    " \"clips\": [\"walk\", \"run\", \"wave\", \"short\", \"double\", \"long\"],"
    " \"syncGroups\": ["
    "  {\"name\": \"feet\", \"allEvents\": true}],"
    " \"nodes\": ["
    "  {\"kind\": \"footLock\", \"inputs\": [1], \"feet\": [{\"hip\": \"hip\", \"knee\": \"knee\", \"ankle\": \"ankle\", \"planted\": \"planted\"}], \"release\": 0.3, \"reset\": \"jump\", \"position\": \"goal\", \"rotation\": \"turn\"},"
    "  {\"kind\": \"modify\", \"inputs\": [2], \"modifiers\": [{\"modifier\": \"copy\", \"weight\": {\"parameter\": \"mix\"}, \"source\": \"knee\", \"target\": \"ankle\", \"channels\": [\"rotation\"]}, {\"modifier\": \"limit\", \"bone\": \"knee\", \"axis\": [0, 1, 0], \"limit\": {\"kind\": \"cone\", \"cone\": 0.6}}]},"
    "  {\"kind\": \"inertialize\", \"inputs\": [3], \"trigger\": \"out\", \"method\": \"deadBlending\", \"duration\": 0.3, \"maxSpeed\": 15},"
    "  {\"kind\": \"oneShot\", \"inputs\": [4, 5], \"fire\": \"fire\", \"fadeOutTrigger\": \"out\", \"abort\": \"jump\", \"curve\": \"smoothstep\", \"fadeIn\": 0.1, \"fadeOut\": 0.2, \"mask\": {\"chains\": [{\"bone\": \"hip\", \"weight\": 1, \"subtree\": true}], \"defaultWeight\": 0.25}},"
    "  {\"kind\": \"machine\", \"inputs\": [6, 7, 8, 5], \"target\": \"place\", \"chainLimit\": 3, \"transitions\": [{\"from\": 0, \"to\": 1, \"priority\": 1, \"interruption\": \"any\", \"duration\": 0.3, \"conditions\": [{\"trigger\": \"go\"}]}, {\"from\": 1, \"to\": 2, \"priority\": 2, \"entry\": \"match\", \"fade\": \"inertial\", \"duration\": 0.2, \"conditions\": [{\"finished\": true}]}, {\"from\": 2, \"to\": 0, \"priority\": 3, \"interruption\": \"higher\", \"entry\": \"keep\", \"fade\": \"smoothstep\", \"duration\": 0.5, \"cooldown\": 1, \"conditions\": [{\"phase\": 0.5}]}, {\"from\": 2, \"to\": 3, \"priority\": 4, \"conditions\": [{\"timeInState\": 0.75}]}, {\"from\": 0, \"to\": 3, \"priority\": 5, \"duration\": 0.1, \"conditions\": [{\"event\": \"left\"}, {\"parameter\": \"armed\", \"compare\": \"==\", \"value\": true}]}, {\"from\": \"any\", \"to\": 0, \"priority\": 9, \"duration\": 0.2, \"cooldown\": 0.5, \"conditions\": [{\"parameter\": \"mix\", \"compare\": \">\", \"value\": 1.5}]}]},"
    "  {\"kind\": \"clip\", \"clip\": \"long\", \"loop\": \"clamp\"},"
    "  {\"kind\": \"blendSpace1D\", \"inputs\": [9, 10], \"position\": {\"x\": {\"parameter\": \"mix\"}}, \"points\": [0, 1]},"
    "  {\"kind\": \"machine\", \"inputs\": [11, 12], \"finals\": [1], \"transitions\": [{\"from\": 0, \"to\": 1, \"duration\": 0.25, \"conditions\": [{\"event\": \"trail\"}]}]},"
    "  {\"kind\": \"timeScale\", \"inputs\": [13], \"scale\": {\"parameter\": \"mix\"}},"
    "  {\"kind\": \"clip\", \"clip\": \"short\", \"syncGroup\": \"feet\", \"loop\": \"repeat\"},"
    "  {\"kind\": \"clip\", \"clip\": \"double\", \"syncGroup\": \"feet\", \"loop\": \"repeat\", \"speed\": 1.1},"
    "  {\"kind\": \"clip\", \"clip\": \"run\", \"loop\": \"repeat\"},"
    "  {\"kind\": \"turnLimit\", \"inputs\": [14], \"speed\": {\"parameter\": \"mix\"}, \"reset\": \"jump\"},"
    "  {\"kind\": \"seek\", \"inputs\": [15], \"trigger\": \"jump\", \"time\": 0.25},"
    "  {\"kind\": \"twoBone\", \"inputs\": [16], \"start\": \"hip\", \"middle\": \"knee\", \"end\": \"ankle\", \"goal\": \"goal\", \"weight\": {\"parameter\": \"mix\"}},"
    "  {\"kind\": \"mask\", \"inputs\": [17, 18], \"chains\": [{\"bone\": \"hip\", \"weight\": 0.5, \"subtree\": true}]},"
    "  {\"kind\": \"aim\", \"inputs\": [19], \"bones\": [\"pelvis\", \"hip\"], \"goal\": \"goal\", \"forward\": [1, 0, 0], \"weight\": 0.7},"
    "  {\"kind\": \"additive\", \"inputs\": [20, 21], \"weights\": [{\"parameter\": \"mix\"}]},"
    "  {\"kind\": \"bodySdls\", \"inputs\": [22], \"top\": \"pelvis\", \"effectors\": [{\"bone\": \"ankle\", \"position\": \"goal\"}], \"iterations\": 4},"
    "  {\"kind\": \"ccd\", \"inputs\": [23], \"root\": \"hip\", \"end\": \"ankle\", \"goal\": \"goal\", \"iterations\": 4},"
    "  {\"kind\": \"blendSpaceTriangles\", \"inputs\": [24, 25, 26], \"position\": {\"vector\": \"at\"}, \"points\": [[0, 0], [1, 0], [0.25, -1]]},"
    "  {\"kind\": \"clip\", \"clip\": \"wave\", \"loop\": \"repeat\"},"
    "  {\"kind\": \"fabrik\", \"inputs\": [25], \"root\": \"hip\", \"end\": \"ankle\", \"goal\": \"goal\", \"iterations\": 4},"
    "  {\"kind\": \"bodyXpbd\", \"inputs\": [26], \"top\": \"pelvis\", \"effectors\": [{\"bone\": \"ankle\", \"position\": \"goal\", \"rotation\": \"turn\"}], \"iterations\": 4},"
    "  {\"kind\": \"mirror\", \"inputs\": [27]},"
    "  {\"kind\": \"blendSpaceBands\", \"inputs\": [29, 11, 9], \"position\": {\"vector\": \"at\"}, \"points\": [[0, 0], [1, 0.25], [-0.5, 1]], \"polar\": true},"
    "  {\"kind\": \"footPlacement\", \"inputs\": [28], \"pelvis\": \"pelvis\", \"feet\": [{\"hip\": \"hip\", \"knee\": \"knee\", \"ankle\": \"ankle\", \"ground\": \"goal\"}], \"drop\": 0.5},"
    "  {\"kind\": \"clip\", \"clip\": \"walk\", \"loop\": \"repeat\", \"speed\": -0.5},"
    "  {\"kind\": \"clip\", \"clip\": \"long\"},"
    "  {\"kind\": \"pose\", \"parameter\": \"body\"}],"
    " \"output\": 0}";
// clang-format on

typedef struct Input
{
    const uint8_t* data;
    size_t size;
} Input;

static _Alignas(16) uint8_t s_skeletonFile[1024];
static _Alignas(16) uint8_t s_clipFiles[kClips][4096];
static _Alignas(16) uint8_t s_graphFile[kStateRoom];
static _Alignas(16) uint8_t s_mapFile[1024];
static _Alignas(16) uint8_t s_tallFile[1024];
static _Alignas(16) uint8_t s_retargetFile[4096];
static _Alignas(8) uint8_t s_subsetMemory[4096];
static _Alignas(8) uint8_t s_curvesMemory[4096];
static _Alignas(32) uint8_t s_binding[1024];
static _Alignas(32) uint8_t s_memory[2][kStateRoom];
static _Alignas(32) uint8_t s_scratch[1 << 17];
static _Alignas(32) uint8_t s_poseMemory[2][1024];
static uint8_t s_bases[kBases][kStateRoom];
static uint8_t s_saved[2][kStateRoom];
static size_t s_graphSize;
static size_t s_stateSize;
static maniSkeleton s_skeleton;
static maniClip s_clips[kClips];
static maniGraph s_graph;
static maniMirrorMap s_map;
static maniSkeleton s_tall;
static maniRetargetMap s_retarget;
static maniGraphSubset* s_subset;
static maniGraphCurves* s_curves;
static maniGraphInstance* s_two[2];
static maniPose* s_poses[2];

static void Must(bool held)
{
    if (!held)
    {
        abort();
    }
}

static uint32_t Byte(Input* in)
{
    if (in->size == 0)
    {
        return 0;
    }
    --in->size;
    return *in->data++;
}

static uint32_t Word(Input* in)
{
    uint32_t w = Byte(in);
    w |= Byte(in) << 8;
    w |= Byte(in) << 16;
    return w | (Byte(in) << 24);
}

// A word to put in a file or a state: most often 0, 1 or 2, which flags and
// phases are, else small, one bit, all, or any.
static uint32_t Change(Input* in)
{
    uint32_t b = Byte(in);
    if (b < 128)
    {
        return b < 96 ? b % 3 : b - 93;
    }
    return b < 160 ? 1u << (b - 128) : (b == 160 ? UINT32_MAX : Word(in));
}

static float Bits(uint32_t w)
{
    float f = 0.0f;
    memcpy(&f, &w, sizeof f);
    return f;
}

// A leg bent at the knee under a pelvis that may be lowered, as large as
// large says.
static bool MakeSkeleton(maniBuilder* builder, float large, uint8_t* file, size_t capacity,
                         maniSkeleton* out)
{
    static const maniBoneSource kSource[kBones] = {
        {"root", 4, -1, {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
        {"pelvis", 6, 0, {{0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
        {"hip", 3, 1, {{0.1f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
        {"knee", 4, 2, {{0.0f, -0.45f, 0.1f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
        {"ankle", 5, 3, {{0.0f, -0.45f, -0.1f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
    };
    maniBoneSource bones[kBones];
    for (uint32_t b = 0; b < kBones; ++b)
    {
        bones[b] = kSource[b];
        bones[b].rest.translation.x *= large;
        bones[b].rest.translation.y *= large;
        bones[b].rest.translation.z *= large;
    }
    const maniSkeletonSource source = {bones, kBones};
    size_t size = 0;
    return maniBuildSkeleton(builder, &source).result == mani_success &&
           maniBuilder_CopyBuilt(builder, file, capacity, &size) == mani_success &&
           maniOpenSkeleton(file, size, out).result == mani_success;
}

// The clips: a walk with steps as events, a run with an event that lasts,
// a wave of differences, two of one and two seconds with the feet's
// markers, and a long one of a skeleton twice as large, played once in
// places. Two hold a float track.
static bool MakeClips(maniBuilder* builder)
{
    static const float kTimes[2][2] = {{0.0f, 1.0f}, {0.0f, 2.0f}};
    static const float kMove[6] = {0, 1, 0, 0.5f, 0.9f, 1};
    static const float kTurn[8] = {0, 0, 0, 1, 0.38268343f, 0, 0, 0.92387953f};
    static const maniChannelSource kNone = {NULL, NULL, 0, maniInterpolationLinear};
    static const maniEventSource kSteps[2] = {{0.0f, 7, "left", 4, 0.0f},
                                              {0.5f, 8, "right", 5, 0.0f}};
    static const maniEventSource kTrail = {0.25f, 1, "trail", 5, 0.5f};
    static const maniEventSource kDouble[4] = {{0.0f, 0, "left", 4, 0.0f},
                                               {0.5f, 0, "right", 5, 0.0f},
                                               {1.0f, 0, "left", 4, 0.0f},
                                               {1.5f, 0, "right", 5, 0.0f}};
    bool ok = true;
    for (uint32_t c = 0; c < kClips && ok; ++c)
    {
        const float* times = kTimes[c >= 4 ? 1 : 0];
        const maniChannelSource move = {times, kMove, 2, maniInterpolationLinear};
        const maniChannelSource turn = {times, kTurn, 2, maniInterpolationLinear};
        const maniBoneTrackSource tracks[2] = {{1, c == 2 ? kNone : move, kNone, kNone},
                                               {2 + c % 3, kNone, turn, kNone}};
        const maniFloatTrackSource smile = {"smile", 5, {times, kTurn, 2, maniInterpolationLinear}};
        maniClipSource source = {.skeleton = c == 5 ? &s_tall : &s_skeleton,
                                 .floatTracks = &smile,
                                 .floatTrackCount = c == 0 || c == 5 ? 1 : 0,
                                 .boneTracks = c == 2 ? &tracks[1] : tracks,
                                 .boneTrackCount = c == 2 ? 1 : 2,
                                 .loop = maniLoopRepeat,
                                 .sampleRate = 10.0f,
                                 .additive = c == 2 ? maniAdditiveRest : maniAdditiveNone};
        source.events = c == 0 || c == 3 ? kSteps : &kTrail;
        source.eventCount = c == 0 || c == 3 ? 2 : (c == 1 || c == 5 ? 1 : 0);
        source.markers = c == 3 ? kSteps : kDouble;
        source.markerCount = c == 3 ? 2 : (c == 4 ? 4 : 0);
        size_t size = 0;
        ok = maniBuildClip(builder, &source).result == mani_success &&
             maniBuilder_CopyBuilt(builder, s_clipFiles[c], sizeof s_clipFiles[c], &size) ==
                 mani_success &&
             maniOpenClip(s_clipFiles[c], size, &s_clips[c]).result == mani_success;
    }
    return ok;
}

static bool MakeMaps(maniBuilder* builder)
{
    const maniRetargetMapSource onto = {
        .source = &s_tall, .target = &s_skeleton, .matchNames = true};
    size_t length = 0;
    if (maniBuildRetargetMap(builder, &onto).result != mani_success ||
        maniBuilder_CopyBuilt(builder, s_retargetFile, sizeof s_retargetFile, &length) !=
            mani_success ||
        maniOpenRetargetMap(s_retargetFile, length, &s_retarget).result != mani_success)
    {
        return false;
    }
    const maniMirrorMapSource map = {.skeleton = &s_skeleton, .axis = maniMirrorAxisX};
    size_t size = 0;
    return maniBuildMirrorMap(builder, &map).result == mani_success &&
           maniBuilder_CopyBuilt(builder, s_mapFile, sizeof s_mapFile, &size) == mani_success &&
           maniOpenMirrorMap(s_mapFile, size, &s_map).result == mani_success;
}

static void Say(uint32_t parameter, maniGraphParameterType type, maniGraphValue value)
{
    Must(maniGraphInstance_SetParameter(s_two[0], parameter, type, value) == mani_success);
}

// The states the inputs start from: a play of some seconds that goes through
// every state of both machines and fires the shot, saved on its way, in
// transitions and between them.
static void Play(void)
{
    maniGraphInstance* a = s_two[0];
    uint32_t visited = 0;
    uint32_t moving = 0;
    for (uint32_t k = 0; k < 9 * kBases; ++k)
    {
        if (k % 9 == 2)
        {
            Must(maniGraphInstance_Save(a, s_bases[k / 9], kStateRoom, &s_stateSize) ==
                 mani_success);
        }
        if (k % 40 == 0 || k % 23 == 20)
        {
            Say(k % 40 == 0 ? 0 : 1, maniGraphParameterTrigger, (maniGraphValue){.b = 1});
        }
        Say(5, maniGraphParameterFloat, (maniGraphValue){{k % 10 > 4 ? 1.0f : 0.0f}});
        Say(6, maniGraphParameterFloat, (maniGraphValue){{(float)(k % 7) / 5.0f}});
        Say(9, maniGraphParameterVec2, (maniGraphValue){{0.3f, k % 2 == 0 ? 0.2f : -0.3f}});
        Say(4, maniGraphParameterInt, (maniGraphValue){.i = k < 90 ? -1 : (int32_t)(k / 9 % 4)});
        Must(maniGraphInstance_Update(a, 0.07f, NULL, 0, NULL, NULL) == mani_success &&
             maniGraphInstance_Evaluate(a, s_scratch, sizeof s_scratch, s_poses[0]) ==
                 mani_success);
        for (uint32_t p = 0; p < maniGraph_GetNodeCount(&s_graph); ++p)
        {
            maniGraphNodeView view;
            Must(maniGraphInstance_InspectNode(a, p, &view) == mani_success);
            if (maniGraph_GetNodeSourcePlace(&s_graph, p) == 4)
            {
                visited |= 1u << view.current;
                moving += k % 9 == 1 && view.transition != MANI_GRAPH_NONE ? 1u : 0u;
            }
        }
    }
    uint32_t gaps = 1;
    Must(visited == 15 && moving >= 3 &&
         maniGraphBinding_GetGaps(a->binding, NULL, 0, &gaps) == mani_success && gaps == 0);
}

static void Setup(void)
{
    maniBuilderDef def = maniDefaultBuilderDef();
    maniBuilder* builder = NULL;
    Must(maniCreateBuilder(&def, &builder) == mani_success &&
         MakeSkeleton(builder, 1.0f, s_skeletonFile, sizeof s_skeletonFile, &s_skeleton) &&
         MakeSkeleton(builder, 2.0f, s_tallFile, sizeof s_tallFile, &s_tall) &&
         MakeClips(builder) && MakeMaps(builder));
    static const char* const kNames[kClips] = {"walk", "run", "wave", "short", "double", "long"};
    maniGraphClipSource slots[kClips];
    const maniGraphNamedAssets named = {
        .skeleton = &s_skeleton, .clips = slots, .clipCount = kClips, .mirrorMap = &s_map};
    const maniClip* clips[kClips];
    for (uint32_t c = 0; c < kClips; ++c)
    {
        clips[c] = &s_clips[c];
        slots[c] = (maniGraphClipSource){&s_clips[c], kNames[c], (uint32_t)strlen(kNames[c]),
                                         c == 5 ? &s_retarget : NULL};
    }
    const maniRetargetMap* maps[1] = {&s_retarget};
    const maniSkeleton* sources[1] = {&s_tall};
    const maniGraphAssets assets = {.skeleton = &s_skeleton,
                                    .clips = clips,
                                    .clipCount = kClips,
                                    .retargetMaps = maps,
                                    .sourceSkeletons = sources,
                                    .retargetMapCount = 1,
                                    .sourceSkeletonCount = 1,
                                    .mirrorMap = &s_map};
    maniGraphBinding* binding = NULL;
    maniBuildResult built = maniBuildGraphJson(builder, kText, sizeof kText - 1, &named);
    if (built.result != mani_success)
    {
        fprintf(stderr, "the graph: result %d, reason %d, item %u, other %u\n", (int)built.result,
                (int)built.reason, (unsigned)built.item, (unsigned)built.other);
    }
    Must(built.result == mani_success &&
         maniBuilder_CopyBuilt(builder, s_graphFile, sizeof s_graphFile, &s_graphSize) ==
             mani_success &&
         maniOpenGraph(s_graphFile, s_graphSize, &s_graph).result == mani_success &&
         maniBindGraph(&s_graph, &assets, s_binding, sizeof s_binding, &binding, NULL) ==
             mani_success &&
         maniGraphBinding_GetScratchSize(binding) <= sizeof s_scratch);
    maniDestroyBuilder(builder);
    static const uint32_t kKnee[1] = {3};
    static const char* const kTracks[2] = {"smile", "none"};
    static const size_t kLengths[2] = {5, 4};
    Must(maniPlanGraphSubset(binding, kKnee, 1, s_subsetMemory, sizeof s_subsetMemory, &s_subset) ==
             mani_success &&
         maniPlanGraphCurves(binding, kTracks, kLengths, 2, s_curvesMemory, sizeof s_curvesMemory,
                             &s_curves) == mani_success);
    for (uint32_t k = 0; k < 2; ++k)
    {
        Must(maniInitGraphInstance(binding, s_memory[k], kStateRoom, &s_two[k]) == mani_success &&
             maniInitPose(&s_skeleton, s_poseMemory[k], sizeof s_poseMemory[k], &s_poses[k]) ==
                 mani_success);
    }
    Play();
}

// What a play is held to: plain (only values a program would give), kept
// (the graph's file as it was), and whether a second instance goes along.
typedef struct Run
{
    bool plain;
    bool kept;
    bool both;
} Run;

// One of a program's values, or with the high bit any.
static float Number(Input* in, Run* run)
{
    static const float kNumbers[8] = {0.0f, 0.5f, 1.0f, 2.0f, -1.0f, 0.1f, 1.7f, -0.25f};
    uint32_t b = Byte(in);
    if (b < 128)
    {
        return kNumbers[b % 8];
    }
    run->plain = false;
    return Bits(Word(in));
}

static void SetOne(Input* in, Run* run)
{
    uint32_t p = Byte(in) % maniGraph_GetParameterCount(&s_graph);
    maniGraphParameterType type = maniGraphParameterTrigger;
    (void)maniGraph_GetParameterType(&s_graph, p, &type);
    maniGraphValue value = {{0}};
    switch (type)
    {
    case maniGraphParameterTrigger:
    case maniGraphParameterBool:
        value.b = Byte(in) % 2;
        break;
    case maniGraphParameterInt:
        value.i = (int32_t)(Byte(in) % 8) - 2;
        break;
    case maniGraphParameterQuat:
        // A turn about y, by a half's sine and cosine.
        value.f[1] = Byte(in) % 2 == 0 ? 0.6f : -0.28f;
        value.f[3] = value.f[1] > 0.0f ? 0.8f : 0.96f;
        break;
    default:
        value.f[0] = Number(in, run);
        value.f[1] = type == maniGraphParameterFloat ? 0.0f : Number(in, run);
        value.f[2] = type == maniGraphParameterVec3 ? Number(in, run) : 0.0f;
        break;
    }
    maniResult first = maniGraphInstance_SetParameter(s_two[0], p, type, value);
    if (run->both)
    {
        Must(maniGraphInstance_SetParameter(s_two[1], p, type, value) == first || !run->kept);
    }
}

static void Look(const maniGraphEvent* events, uint32_t count, const Run* run)
{
    for (uint32_t i = 0; run->kept && i < count && i < 8; ++i)
    {
        const maniGraphEvent* e = &events[i];
        Must(e->clip < kClips && e->time >= 0.0f &&
             e->time <= maniClip_GetDuration(&s_clips[e->clip]) && isfinite(e->weight));
    }
}

static void UpdateBoth(float delta, const Run* run)
{
    maniGraphEvent events[2][8] = {{{0}}};
    uint32_t counts[2] = {0, 0};
    maniRootMove moves[2];
    memset(moves, 0, sizeof moves);
    maniResult results[2] = {mani_success, mani_success};
    for (uint32_t k = 0; k < (run->both ? 2u : 1u); ++k)
    {
        results[k] = maniGraphInstance_Update(s_two[k], delta, events[k], 8, &counts[k], &moves[k]);
    }
    Must(results[0] == mani_success || !run->kept || !isfinite(delta));
    Look(events[0], counts[0], run);
    Must(!run->both || !run->kept ||
         (results[0] == results[1] && counts[0] == counts[1] &&
          memcmp(events[0], events[1], sizeof events[0]) == 0 &&
          memcmp(&moves[0], &moves[1], sizeof moves[0]) == 0));
}

// Bone by bone the same in both, and while all is plain finite.
static void Compare(const Run* run, uint32_t first, uint32_t end)
{
    for (uint32_t bone = first; bone < end && run->kept; ++bone)
    {
        maniTransform x = maniPose_GetLocal(s_poses[0], bone);
        maniTransform y = maniPose_GetLocal(s_poses[1], bone);
        Must(!run->both || memcmp(&x, &y, sizeof x) == 0);
        Must(!run->plain ||
             (isfinite(x.translation.x) && isfinite(x.translation.y) && isfinite(x.translation.z) &&
              isfinite(x.rotation.x) && isfinite(x.rotation.y) && isfinite(x.rotation.z) &&
              isfinite(x.rotation.w) && isfinite(x.scale.x)));
    }
}

// Every bone, or the knee and those above it alone.
static void EvaluateBoth(const Run* run, bool subset)
{
    for (uint32_t k = 0; k < (run->both ? 2u : 1u); ++k)
    {
        maniResult r =
            subset ? maniGraphInstance_EvaluateSubset(s_two[k], s_subset, s_scratch,
                                                      sizeof s_scratch, s_poses[k])
                   : maniGraphInstance_Evaluate(s_two[k], s_scratch, sizeof s_scratch, s_poses[k]);
        Must(r == mani_success || !run->kept);
    }
    Compare(run, 0, subset ? 4 : kBones);
}

// The pose parameter set to the pose last written, and the curves.
static void PoseAndCurves(const Run* run)
{
    uint32_t body = maniGraph_GetParameterCount(&s_graph) - 1;
    float curves[2][2] = {{0}};
    for (uint32_t k = 0; k < (run->both ? 2u : 1u); ++k)
    {
        maniResult r = maniGraphInstance_SetPose(s_two[k], body, s_poses[0]);
        Must(r == mani_success || !run->kept || !run->plain);
        r = maniGraphInstance_EvaluateCurves(s_two[k], s_curves, s_scratch, sizeof s_scratch,
                                             curves[k]);
        Must(r == mani_success || !run->kept);
    }
    Must(!run->kept || ((!run->both || memcmp(curves[0], curves[1], sizeof curves[0]) == 0) &&
                        curves[0][1] == 0.0f && (!run->plain || isfinite(curves[0][0]))));
}

static void ReadAll(const Run* run)
{
    maniGraphEvent events[8] = {{0}};
    uint32_t count = 0;
    maniResult r = maniGraphInstance_GetLastingEvents(s_two[0], events, 8, &count);
    Must(r == mani_success || !run->kept);
    Look(events, count, run);
    for (uint32_t p = 0; p < maniGraph_GetNodeCount(&s_graph); ++p)
    {
        maniGraphNodeView view;
        r = maniGraphInstance_InspectNode(s_two[0], p, &view);
        Must(!run->kept || (r == mani_success && isfinite(view.time) && isfinite(view.weight) &&
                            view.weight >= 0.0f));
    }
}

// The first saved and restored into the second, which goes along from
// here; with the two together already, the same bytes from both.
static void SaveBoth(Run* run)
{
    size_t size = 0;
    maniResult r = maniGraphInstance_Save(s_two[0], s_saved[0], kStateRoom, &size);
    Must(!run->kept || (r == mani_success && size == s_stateSize));
    if (r != mani_success)
    {
        return;
    }
    if (run->both && run->kept)
    {
        Must(maniGraphInstance_Save(s_two[1], s_saved[1], kStateRoom, NULL) == mani_success &&
             memcmp(s_saved[0], s_saved[1], size) == 0);
    }
    r = maniGraphInstance_Restore(s_two[1], s_saved[0], size).result;
    Must(r == mani_success || !run->kept);
    run->both = r == mani_success;
}

// The second takes over from the first (their clips are the same, so
// nothing ends and they stand alike), or with the file changed does as it
// may; and what the graph asks of its clips.
static void Go(Run* run)
{
    maniGraphEvent events[2] = {{0}};
    maniGraphGap gaps[2];
    uint32_t count = 0;
    maniResult r = maniGraphInstance_Continue(s_two[1], s_two[0], 0.0f, events, 2, &count);
    Must(!run->kept || (r == mani_success && count == 0));
    run->both = r == mani_success;
    r = maniGraphBinding_GetGaps(s_two[0]->binding, gaps, 2, &count);
    Must(!run->kept || r == mani_success);
}

static void Act(Input* in, Run* run)
{
    uint32_t op = Byte(in);
    static const float kSteps[8] = {0.0f, 0.016f, 0.1f, 0.37f, 1.5f, -0.05f, -0.8f, 1e-9f};
    switch (op % 9)
    {
    case 0:
        SetOne(in, run);
        break;
    case 1:
        UpdateBoth(kSteps[op / 9 % 8], run);
        break;
    case 2:
        UpdateBoth(Bits(Word(in)), run);
        break;
    case 3:
        EvaluateBoth(run, false);
        break;
    case 7:
        EvaluateBoth(run, true);
        break;
    case 8:
        PoseAndCurves(run);
        break;
    case 4:
        ReadAll(run);
        break;
    case 5:
        Go(run);
        break;
    default:
        SaveBoth(run);
        break;
    }
}

int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size)
{
    if (s_two[0] == NULL)
    {
        Setup();
    }
    // Nothing of the input before: the poses are set as parameters too.
    Must(maniPose_SetRest(s_poses[0], &s_skeleton) == mani_success &&
         maniPose_SetRest(s_poses[1], &s_skeleton) == mani_success);
    Input in = {data, size};
    uint32_t mode = Byte(&in);
    uint32_t n = Byte(&in) % 9;
    Run run = {n == 0, mode < 128 || n == 0, false};
    static uint8_t state[kStateRoom];
    memcpy(state, s_bases[mode % kBases], s_stateSize);
    uint32_t places[8];
    uint32_t kept[8];
    uint8_t* bytes = run.kept ? state : s_graphFile;
    // A state's words after its header, which its own target breaks.
    uint32_t first = run.kept ? MANI_GRAPH_STATE_HEADER_SIZE / 4 : 0;
    uint32_t words = (uint32_t)((run.kept ? s_stateSize : s_graphSize) / 4) - first;
    Must(maniGraphInstance_Restore(s_two[0], state, s_stateSize).result == mani_success);
    for (uint32_t k = 0; k < n; ++k)
    {
        uint32_t place = Byte(&in);
        place |= Byte(&in) << 8;
        places[k] = 4 * (first + place % words);
        kept[k] = maniLoadU32(bytes + places[k]);
        maniStoreU32(bytes + places[k], Change(&in));
    }
    if (!run.kept || maniGraphInstance_Restore(s_two[0], state, s_stateSize).result == mani_success)
    {
        size_t length = 0;
        Must(!run.kept ||
             (maniGraphInstance_Save(s_two[0], s_saved[0], kStateRoom, &length) == mani_success &&
              length == s_stateSize && memcmp(s_saved[0], state, length) == 0));
        for (uint32_t k = 0; k < 64 && in.size > 0; ++k)
        {
            Act(&in, &run);
        }
        SaveBoth(&run);
    }
    for (uint32_t k = n; k-- > 0;)
    {
        maniStoreU32(bytes + places[k], kept[k]);
    }
    return 0;
}
