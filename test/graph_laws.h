// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Laws that hold for any graph, tried on graphs and plays made from bytes.
// The bytes choose a graph of up to kLawMost nodes over a small character: a
// pelvis, two legs whose right side has other axes, and a tail on a
// spring. They then choose what a program does: parameters set, updates by
// any step, evaluations. Three graphs play it side by side:
//
// - the graph itself;
// - the same beneath a mirror node, in the world mirrored: the character's
//   place, the wind, the force, the path asked for and what the left ankle
//   is to reach, which is then the right one. It gives the
//   graph's pose and root motion mirrored, number for number, and its
//   events renamed;
// - the same as a select's chosen input, beside a part made from more
//   bytes that may share its nodes and that no update reaches. It gives
//   the graph's pose, root motion and events bit for bit.
//
// Now and then the graph itself goes on in a new instance, made in memory
// that held other bytes and given the state saved, so the bits of the third
// also hold what a save leaves out.
//
// A graph the builder refuses is no case. Included by the suite, which
// takes its bytes from a generator, and by the fuzz target.

#ifndef MAUL_ANIM_TEST_GRAPH_LAWS_H
#define MAUL_ANIM_TEST_GRAPH_LAWS_H

#include "maul-anim/base.h"
#include "maul-anim/build.h"
#include "maul-anim/clip.h"
#include "maul-anim/graph.h"
#include "maul-anim/graphbuild.h"
#include "maul-anim/learned.h"
#include "maul-anim/learnedbuild.h"
#include "maul-anim/match.h"
#include "maul-anim/matchbuild.h"
#include "maul-anim/mirror.h"
#include "maul-anim/mirrorbuild.h"
#include "maul-anim/pose.h"
#include "maul-anim/rootmotion.h"
#include "maul-anim/skeleton.h"
#include "maul-anim/spring.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

enum
{
    kLawMost = 24,
    kLawClips = 5,
    kLawEvents = 32,
    kLawRoom = 1 << 16,
};

enum
{
    kLawRoot,
    kLawPelvis,
    kLawHipL,
    kLawKneeL,
    kLawAnkleL,
    kLawHipR,
    kLawKneeR,
    kLawAnkleR,
    kLawTail,
    kLawTip,
    kLawBones
};

// The parameters. Those of the world come first: a mirrored world has them
// mirrored.
enum
{
    kLawPlace,
    kLawFacing,
    kLawWind,
    kLawPush,
    kLawAhead,
    kLawGoal,
    kLawPole,
    kLawNormal,
    kLawHold,
    kLawWorld,
    kLawMix = kLawWorld,
    kLawAt,
    kLawRate,
    kLawPlanted,
    kLawPick,
    kLawState,
    kLawFirst,
    kLawGo,
    kLawJump,
    kLawBody,
    kLawParameters
};

typedef struct LawBytes
{
    const uint8_t* data;
    size_t size;
} LawBytes;

// A graph's nodes as they are made, with what their sources point to.
typedef struct LawGraph
{
    maniGraphNodeSource nodes[kLawMost + 2];
    uint32_t inputs[kLawMost + 2][3];
    maniGraphScalar weights[kLawMost][3];
    float points[kLawMost][6];
    maniGraphTransitionSource transitions[kLawMost][2];
    maniGraphConditionSource conditions[kLawMost][2];
    maniGraphModifierSource modifiers[kLawMost][2];
    uint32_t count;
    // Whether a clip may join the group of clips with markers and without.
    bool mixes;
} LawGraph;

// One of the three graphs at play.
typedef struct LawPlay
{
    _Alignas(16) uint8_t file[kLawRoom];
    _Alignas(MANI_GRAPH_BINDING_ALIGNMENT) uint8_t binding[1024];
    _Alignas(MANI_GRAPH_INSTANCE_ALIGNMENT) uint8_t memory[kLawRoom];
    _Alignas(MANI_POSE_ALIGNMENT) uint8_t poseMemory[2048];
    maniGraph graph;
    maniGraphBinding* bound;
    maniGraphInstance* instance;
    // Where the graph holds each node of the source.
    uint32_t places[kLawMost + 2];
    maniPose* pose;
    maniGraphEvent events[kLawEvents];
    uint32_t eventCount;
    maniRootMove move;
} LawPlay;

enum
{
    kLawPlain,
    kLawMirrored,
    kLawBeside,
    kLawPlays
};

typedef struct LawWorld
{
    _Alignas(16) uint8_t skeletonFile[4096];
    _Alignas(16) uint8_t mapFile[4096];
    _Alignas(16) uint8_t clipFiles[kLawClips][16384];
    _Alignas(16) uint8_t databaseFile[1 << 15];
    _Alignas(16) uint8_t setFiles[2][4096];
    _Alignas(16) uint8_t modelFile[1 << 14];
    _Alignas(MANI_GRAPH_SCRATCH_ALIGNMENT) uint8_t scratch[1 << 17];
    _Alignas(MANI_POSE_ALIGNMENT) uint8_t poseMemory[2048];
    maniBuilder* builder;
    maniSkeleton skeleton;
    maniMirrorMap map;
    maniClip clips[kLawClips];
    maniMotionDatabase database;
    // The tail's springs at the rate they were tuned at, and at another.
    maniSpringSet sets[2];
    maniLearnedModel model;
    // The plain graph's pose mirrored.
    maniPose* expected;
    LawPlay plays[kLawPlays];
    LawGraph graph;
    // The graphs played, the graph's nodes that had a weight so far, a bit
    // each, and how many of each kind had one in all plays.
    uint32_t played;
    uint32_t weighed;
    uint32_t kinds[32];
} LawWorld;

static LawWorld s_law;

static inline uint32_t LawByte(LawBytes* in)
{
    if (in->size == 0)
    {
        return 0;
    }
    --in->size;
    return *in->data++;
}

static inline bool LawCopy(uint8_t* file, size_t capacity, maniBuildResult built, size_t* size)
{
    return built.result == mani_success &&
           maniBuilder_CopyBuilt(s_law.builder, file, capacity, size) == mani_success;
}

// The left leg's axes are the model's. The right hip is turned half about
// y, so a mirrored bone is no plain copy of its partner.
static inline bool LawSkeleton(void)
{
#define LAW_REST {0.0f, 0.0f, 0.0f, 1.0f}
#define LAW_ONE  {1.0f, 1.0f, 1.0f}
    static const maniBoneSource kSource[kLawBones] = {
        {"root", 4, -1, {{0.0f, 0.0f, 0.0f}, LAW_REST, LAW_ONE}},
        {"pelvis", 6, kLawRoot, {{0.0f, 1.0f, 0.0f}, LAW_REST, LAW_ONE}},
        {"hipL", 4, kLawPelvis, {{0.1f, 0.0f, 0.0f}, LAW_REST, LAW_ONE}},
        {"kneeL", 5, kLawHipL, {{0.0f, -0.45f, 0.1f}, LAW_REST, LAW_ONE}},
        {"ankleL", 6, kLawKneeL, {{0.0f, -0.45f, -0.1f}, LAW_REST, LAW_ONE}},
        {"hipR", 4, kLawPelvis, {{-0.1f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f, 0.0f}, LAW_ONE}},
        {"kneeR", 5, kLawHipR, {{0.0f, -0.45f, -0.1f}, LAW_REST, LAW_ONE}},
        {"ankleR", 6, kLawKneeR, {{0.0f, -0.45f, 0.1f}, LAW_REST, LAW_ONE}},
        {"tail", 4, kLawPelvis, {{0.0f, 0.1f, -0.1f}, LAW_REST, LAW_ONE}},
        {"tip", 3, kLawTail, {{0.0f, 0.0f, -0.4f}, LAW_REST, LAW_ONE}},
    };
#undef LAW_REST
#undef LAW_ONE
    const maniSkeletonSource source = {kSource, kLawBones};
    size_t size = 0;
    return LawCopy(s_law.skeletonFile, sizeof s_law.skeletonFile,
                   maniBuildSkeleton(s_law.builder, &source), &size) &&
           maniOpenSkeleton(s_law.skeletonFile, size, &s_law.skeleton).result == mani_success;
}

static inline bool LawMap(void)
{
    static const maniMirrorRuleSource kRules[2] = {{"L", 1, maniMirrorSuffix, "R", 1},
                                                   {"R", 1, maniMirrorSuffix, "L", 1}};
    static const maniMirrorNameSource kNames[4] = {{"stepL", 5}, {"stepR", 5}, {"L", 1}, {"R", 1}};
    const maniMirrorMapSource source = {.skeleton = &s_law.skeleton,
                                        .rules = kRules,
                                        .names = kNames,
                                        .ruleCount = 2,
                                        .nameCount = 4,
                                        .axis = maniMirrorAxisX};
    size_t size = 0;
    return LawCopy(s_law.mapFile, sizeof s_law.mapFile, maniBuildMirrorMap(s_law.builder, &source),
                   &size) &&
           maniOpenMirrorMap(s_law.mapFile, size, &s_law.map).result == mani_success;
}

// Clip 0 walks ahead and aside with its feet's markers and an event for a
// step; 1 is as long again with twice the steps; 2 turns as it goes, with
// an event that lasts; 3 is short and played once; 4 is a difference.
static inline bool LawClips(void)
{
    static const float kTimes[2][3] = {{0.0f, 0.4f, 1.0f}, {0.0f, 0.9f, 2.0f}};
    static const float kMove[9] = {0.0f, 0.0f, 0.0f, 0.3f, 0.0f, 0.5f, 0.4f, 0.0f, 1.2f};
    static const float kYaw[12] = {0.0f, 0.0f,        0.0f, 1.0f,        0.0f, 0.17364818f,
                                   0.0f, 0.98480775f, 0.0f, 0.38268343f, 0.0f, 0.92387953f};
    static const float kBend[12] = {0.0f, 0.0f,        0.25881904f, 0.96592583f, 0.1f, 0.2f,
                                    0.3f, 0.92736185f, 0.0f,        0.5f,        0.0f, 0.8660254f};
    static const maniChannelSource kNone = {NULL, NULL, 0, maniInterpolationLinear};
    static const maniEventSource kSteps[2] = {{0.25f, 7, "stepL", 5, 0.0f},
                                              {0.75f, 9, "stepR", 5, 0.0f}};
    static const maniEventSource kTrail = {0.25f, 1, "trail", 5, 0.5f};
    static const maniEventSource kFeet[4] = {{0.0f, 0, "L", 1, 0.0f},
                                             {0.5f, 0, "R", 1, 0.0f},
                                             {1.0f, 0, "L", 1, 0.0f},
                                             {1.5f, 0, "R", 1, 0.0f}};
    static const uint32_t kBent[kLawClips] = {kLawHipL, kLawKneeR, kLawPelvis, kLawHipR, kLawHipL};
    static const maniRootMotionSource kRoot = {
        kLawRoot, maniRootAxisX | maniRootAxisZ, maniRootRotationTwist,
        1,        maniRootReferenceRest,         maniRootReferenceRest,
        0};
    bool ok = true;
    for (uint32_t c = 0; c < kLawClips && ok; ++c)
    {
        const float* times = kTimes[c == 1 ? 1 : 0];
        const maniChannelSource move = {times, kMove, 3, maniInterpolationLinear};
        const maniChannelSource yaw = {times, kYaw, 3, maniInterpolationLinear};
        const maniChannelSource bend = {times, kBend, 3, maniInterpolationLinear};
        const maniBoneTrackSource tracks[2] = {{kLawRoot, move, c == 2 ? yaw : kNone, kNone},
                                               {kBent[c], kNone, bend, kNone}};
        const maniClipSource source = {.skeleton = &s_law.skeleton,
                                       .boneTracks = c == 4 ? &tracks[1] : tracks,
                                       .boneTrackCount = c == 4 ? 1 : 2,
                                       .events = c == 2 ? &kTrail : kSteps,
                                       .eventCount = c == 4 ? 0 : (c == 2 ? 1 : 2),
                                       .markers = kFeet,
                                       .markerCount = c == 0 ? 2 : (c == 1 ? 4 : 0),
                                       .loop = c == 3 ? maniLoopClamp : maniLoopRepeat,
                                       .sampleRate = 20.0f,
                                       .additive = c == 4 ? maniAdditiveRest : maniAdditiveNone,
                                       .rootMotion = c == 4 ? NULL : &kRoot};
        size_t size = 0;
        ok = LawCopy(s_law.clipFiles[c], sizeof s_law.clipFiles[c],
                     maniBuildClip(s_law.builder, &source), &size) &&
             maniOpenClip(s_law.clipFiles[c], size, &s_law.clips[c]).result == mani_success;
    }
    return ok;
}

// Frames of the walk, looping, and of the turning clip, clamped, found by
// where the root is half a second ahead.
static inline bool LawDatabase(void)
{
    static const float kAhead[1] = {0.5f};
    static const maniMatchChannelSource kChannel = {
        maniMatchTrajectoryPosition, kLawRoot, 0, 1, kAhead, NULL, 0, 1.0f};
    static const maniMatchEntrySource kEntries[2] = {{0, maniMatchEntryLoop, 0.0f, 1.0f, 0.0f, 1u},
                                                     {1, 0, 0.0f, 1.0f, 0.0f, 2u}};
    const maniClip* clips[2] = {&s_law.clips[0], &s_law.clips[2]};
    const maniMotionDatabaseSource source = {.skeleton = &s_law.skeleton,
                                             .clips = clips,
                                             .channels = &kChannel,
                                             .entries = kEntries,
                                             .clipCount = 2,
                                             .channelCount = 1,
                                             .entryCount = 2,
                                             .sampleRate = 10.0f,
                                             .up = maniMatchAxisY,
                                             .forward = maniMatchAxisZ};
    size_t size = 0;
    return LawCopy(s_law.databaseFile, sizeof s_law.databaseFile,
                   maniBuildMotionDatabase(s_law.builder, &source), &size) &&
           maniOpenMotionDatabase(s_law.databaseFile, size, &s_law.database).result == mani_success;
}

// A layer of numbers that are neither equal nor regular, from a place in a
// fixed sequence.
static inline maniLearnedLayerSource LawLayer(float* numbers, uint32_t inputs, uint32_t outputs)
{
    uint32_t state = 7 * inputs + outputs;
    for (uint32_t k = 0; k < (inputs + 1) * outputs; ++k)
    {
        state = state * 1664525u + 1013904223u;
        numbers[k] = (float)(state >> 20) / 4096.0f - 0.5f;
    }
    return (maniLearnedLayerSource){numbers, numbers + (size_t)inputs * outputs, inputs, outputs};
}

// A learned model of the database: a step's event and two latent values.
static inline bool LawModel(void)
{
    enum
    {
        kFeatures = 2,
        kState = 4,
        kOutputs = 9 * kLawBones + 6 + 1
    };
    static float numbers[3][(kState + 1) * kOutputs];
    static float zeros[kOutputs];
    static float ones[kOutputs];
    for (uint32_t k = 0; k < kOutputs; ++k)
    {
        // The event's value moves about a half.
        zeros[k] = k + 1 == kOutputs ? 0.5f : 0.0f;
        ones[k] = 1.0f;
    }
    const maniLearnedLayerSource layers[3] = {LawLayer(numbers[0], kState, kOutputs),
                                              LawLayer(numbers[1], kState, kState),
                                              LawLayer(numbers[2], kFeatures, kState)};
    const maniLearnedNetworkSource decompressor = {&layers[0], zeros, ones, zeros, ones, 1};
    const maniLearnedNetworkSource stepper = {&layers[1], zeros, ones, zeros, ones, 1};
    const maniLearnedProjectorSource projector = {{&layers[2], zeros, ones, zeros, ones, 1}, 0, 0};
    static const maniLearnedNameSource kEvent = {"stepL", 5};
    const maniLearnedModelSource source = {.skeleton = &s_law.skeleton,
                                           .database = &s_law.database,
                                           .decompressor = &decompressor,
                                           .stepper = &stepper,
                                           .projectors = &projector,
                                           .events = &kEvent,
                                           .projectorCount = 1,
                                           .eventCount = 1,
                                           .latentCount = kState - kFeatures,
                                           .stepRate = 30.0f,
                                           .weightFormat = maniLearnedWeightsFloat32};
    size_t size = 0;
    return LawCopy(s_law.modelFile, sizeof s_law.modelFile,
                   maniBuildLearnedModel(s_law.builder, &source), &size) &&
           maniOpenLearnedModel(s_law.modelFile, size, &s_law.model).result == mani_success;
}

// The tail on a spring. Its gravity lies in the mirror's plane, since a set
// is an asset and is not mirrored with the world.
static inline bool LawSet(uint32_t k, float stepRate)
{
    maniSpringJointSource joints[2];
    for (uint32_t j = 0; j < 2; ++j)
    {
        joints[j] = (maniSpringJointSource){.bone = kLawTail + j,
                                            .hitRadius = 0.02f,
                                            .stiffness = 0.4f,
                                            .gravityPower = 0.5f,
                                            .gravityDirection = {0.0f, -0.8f, 0.6f},
                                            .drag = 0.2f,
                                            .limitRotation = {0.0f, 0.0f, 0.0f, 1.0f},
                                            .dragGrowth = 0.05f};
    }
    const maniSpringSource spring = {"tail", 4, 2, joints, NULL, 0, MANI_NO_BONE};
    const maniSpringSetSource source = {
        .skeleton = &s_law.skeleton, .springs = &spring, .springCount = 1, .stepRate = stepRate};
    size_t size = 0;
    return LawCopy(s_law.setFiles[k], sizeof s_law.setFiles[k],
                   maniBuildSpringSet(s_law.builder, &source), &size) &&
           maniOpenSpringSet(s_law.setFiles[k], size, &s_law.sets[k]).result == mani_success;
}

// Makes what the graphs play. False when a part of it fails.
static inline bool LawSetup(void)
{
    maniBuilderDef def = maniDefaultBuilderDef();
    bool ok =
        maniCreateBuilder(&def, &s_law.builder) == mani_success && LawSkeleton() && LawMap() &&
        LawClips() && LawDatabase() && LawModel() && LawSet(0, 0.0f) && LawSet(1, 45.0f) &&
        maniInitPose(&s_law.skeleton, s_law.poseMemory, sizeof s_law.poseMemory, &s_law.expected) ==
            mani_success;
    for (uint32_t k = 0; k < kLawPlays && ok; ++k)
    {
        LawPlay* play = &s_law.plays[k];
        ok = maniInitPose(&s_law.skeleton, play->poseMemory, sizeof play->poseMemory,
                          &play->pose) == mani_success;
    }
    return ok;
}

static inline maniGraphScalar LawScalar(uint32_t byte, float value)
{
    return (maniGraphScalar){byte % 2 == 0 ? (uint32_t)kLawMix : MANI_NO_PARAMETER, value};
}

// A node after those there are, its inputs the count given.
static inline maniGraphNodeSource* LawNode(LawGraph* g, maniGraphNodeKind kind, uint32_t count,
                                           uint32_t a, uint32_t b)
{
    uint32_t n = g->count++;
    g->inputs[n][0] = a;
    g->inputs[n][1] = b;
    g->nodes[n] = (maniGraphNodeSource){.kind = kind, .inputCount = count, .clip = {0}};
    g->nodes[n].inputs = count > 0 ? g->inputs[n] : NULL;
    return &g->nodes[n];
}

static const maniMaskChain kLawLeg = {kLawHipL, 1.0f, 1};
static const maniGraphMaskNodeSource kLawMask = {&kLawLeg, 1, 0.25f};
static const uint32_t kLawQuery[1] = {kLawAhead};
static const maniGraphLockedFootSource kLawFoot = {kLawHipL,    kLawKneeL, kLawAnkleL,
                                                   kLawPlanted, kLawPole,  {1.0f, 0.0f, 0.0f}};

// An inertialize node over the last node, as the jumps of a search need.
static inline void LawEase(LawGraph* g)
{
    const maniGraphInertializeNodeSource ease = {.trigger = MANI_NO_PARAMETER,
                                                 .duration = {MANI_NO_PARAMETER, 0.2f}};
    LawNode(g, maniGraphNodeInertialize, 1, g->count - 1, 0)->inertialize = ease;
}

// A clip that plays, the program's pose, or motion matching or a learned
// model beneath an inertialize node.
static inline void LawLeaf(LawGraph* g, uint32_t b)
{
    if (b % 8 == 7)
    {
        const maniGraphMatchNodeSource match = {.trigger = b / 8 % 2 == 0 ? (uint32_t)kLawJump
                                                                          : MANI_NO_PARAMETER,
                                                .query = kLawQuery,
                                                .queryCount = 1,
                                                .period = 0.2f,
                                                .endExclusion = 0.1f,
                                                .requiredTags = {MANI_NO_PARAMETER, 0},
                                                .excludedTags = {MANI_NO_PARAMETER, 0},
                                                .duration = {MANI_NO_PARAMETER, 0.2f}};
        LawNode(g, maniGraphNodeMatch, 0, 0, 0)->match = match;
        LawEase(g);
        return;
    }
    if (b % 16 == 14)
    {
        const maniGraphLearnedNodeSource learned = {.trigger = b / 16 % 2 == 0 ? (uint32_t)kLawJump
                                                                               : MANI_NO_PARAMETER,
                                                    .query = kLawQuery,
                                                    .queryCount = 1,
                                                    .period = 0.2f,
                                                    .transitionCost = b / 32 % 2 == 0 ? 0.0f : 0.5f,
                                                    .requiredTags = {MANI_NO_PARAMETER, 0},
                                                    .excludedTags = {MANI_NO_PARAMETER, 0},
                                                    .duration = {MANI_NO_PARAMETER, 0.2f}};
        LawNode(g, maniGraphNodeLearned, 0, 0, 0)->learned = learned;
        LawEase(g);
        return;
    }
    if (b % 16 == 6)
    {
        LawNode(g, maniGraphNodePose, 0, 0, 0)->pose = (maniGraphPoseNodeSource){kLawBody};
        return;
    }
    static const float kSpeeds[4] = {1.0f, 1.0f, 0.6f, -0.5f};
    // A group of the clips with markers, one of those without, and one of
    // any. A part that is not reached stays out of the last: a group keeps
    // step by markers only while every member has them, reached or not.
    uint32_t place = b / 64;
    uint32_t group = place < 2 ? b % 4 / 2 : (place == 2 && g->mixes ? 2u : MANI_NO_SYNC_GROUP);
    bool grouped = group != MANI_NO_SYNC_GROUP;
    const maniGraphClipNodeSource clip = {.clip = b % 4,
                                          .syncGroup = group,
                                          .speed = {MANI_NO_PARAMETER, kSpeeds[b / 8 % 4]},
                                          .flags =
                                              grouped && b % 8 >= 4 ? maniGraphClipLeader : 0u};
    LawNode(g, maniGraphNodeClip, 0, 0, 0)->clip = clip;
}

// A machine of two states that goes to and fro.
static inline void LawMachine(LawGraph* g, uint32_t b, uint32_t from, uint32_t to)
{
    uint32_t n = g->count;
    static const char* const kNames[2] = {"stepL", "trail"};
    for (uint32_t k = 0; k < 2; ++k)
    {
        uint32_t c = k == 0 ? b : b / 6;
        maniGraphConditionSource* condition = &g->conditions[n][k];
        *condition = (maniGraphConditionSource){.kind = (maniGraphConditionKind)(c % 6)};
        switch (condition->kind)
        {
        case maniGraphConditionParameter:
            condition->parameter = kLawMix;
            condition->compare = k == 0 ? maniGraphCompareGreater : maniGraphCompareLess;
            condition->value.f[0] = 0.5f;
            break;
        case maniGraphConditionTrigger:
            condition->parameter = kLawGo;
            break;
        case maniGraphConditionEvent:
            condition->event = kNames[b / 36 % 2];
            condition->eventLength = 5;
            break;
        case maniGraphConditionPhase:
            // On the way in a loop, or after a loop and a half.
            condition->value.f[0] = b % 4 < 2 ? 0.4f : 1.5f;
            break;
        default:
            condition->value.f[0] = condition->kind == maniGraphConditionFinished ? 0.0f : 0.4f;
            break;
        }
        g->transitions[n][k] = (maniGraphTransitionSource){.from = k,
                                                           .to = 1 - k,
                                                           .interruption = (int32_t)(b / 72 % 3),
                                                           .entry = (int32_t)((b + k) % 3),
                                                           .fade = (int32_t)(b % 2),
                                                           .duration = 0.3f,
                                                           .cooldown = b % 8 < 3 ? 0.5f : 0.0f,
                                                           .conditions = condition,
                                                           .conditionCount = 1};
    }
    static const uint32_t kTarget = kLawState;
    const maniGraphMachineNodeSource machine = {.transitions = g->transitions[n],
                                                .transitionCount = 2,
                                                .target = b % 16 >= 12 ? &kTarget : NULL};
    LawNode(g, maniGraphNodeMachine, 2, from, to)->machine = machine;
}

// An IK node that takes the left ankle to the goal. kind counts from the
// two-bone node on.
static inline void LawReach(LawGraph* g, uint32_t kind, uint32_t b, uint32_t one)
{
    const maniGraphScalar none = {MANI_NO_PARAMETER, 0.0f};
    const maniGraphScalar weight = LawScalar(b, 0.8f);
    uint32_t pole = b / 2 % 2 == 0 ? (uint32_t)kLawPole : MANI_NO_PARAMETER;
    uint32_t hold = b / 4 % 2 == 0 ? (uint32_t)kLawHold : MANI_NO_PARAMETER;
    switch (kind)
    {
    case 0:
    {
        const maniGraphTwoBoneNodeSource reach = {kLawHipL,
                                                  kLawKneeL,
                                                  kLawAnkleL,
                                                  kLawGoal,
                                                  pole,
                                                  {1.0f, 0.0f, 0.0f},
                                                  {MANI_NO_PARAMETER, 0.2f},
                                                  {MANI_NO_PARAMETER, 0.1f},
                                                  weight};
        LawNode(g, maniGraphNodeTwoBone, 1, one, 0)->twoBone = reach;
        break;
    }
    case 1:
    {
        static const uint32_t kBones[2] = {kLawPelvis, kLawHipL};
        static const float kShares[2] = {0.5f, 1.0f};
        const maniGraphAimNodeSource aim = {.bones = kBones,
                                            .shares = kShares,
                                            .count = 2,
                                            .goal = kLawGoal,
                                            .pole = pole,
                                            .forward = {0.0f, 0.0f, 1.0f},
                                            .up = {0.0f, 1.0f, 0.0f},
                                            .twist = none,
                                            .cone = {MANI_NO_PARAMETER, 1.0f},
                                            .weight = weight};
        LawNode(g, maniGraphNodeAim, 1, one, 0)->aim = aim;
        break;
    }
    case 2:
    case 3:
    {
        const maniGraphChainNodeSource chain = {.root = kLawHipL,
                                                .end = kLawAnkleL,
                                                .goal = kLawGoal,
                                                .pole = kind == 2 ? MANI_NO_PARAMETER : pole,
                                                .rotation = hold,
                                                .iterations = 6,
                                                .tolerance = 0.001f,
                                                .step = kind == 2 ? 1.0f : 0.0f,
                                                .rotationWeight = {MANI_NO_PARAMETER, 1.0f},
                                                .weight = weight};
        LawNode(g, kind == 2 ? maniGraphNodeCcd : maniGraphNodeFabrik, 1, one, 0)->chain = chain;
        break;
    }
    case 4:
    case 5:
    {
        static const maniGraphEffectorSource kEffectors[2] = {{kLawAnkleL,
                                                               kLawGoal,
                                                               MANI_NO_PARAMETER,
                                                               {MANI_NO_PARAMETER, 1.0f},
                                                               {MANI_NO_PARAMETER, 0.0f},
                                                               1.0f,
                                                               0.0f},
                                                              {kLawAnkleL,
                                                               kLawGoal,
                                                               kLawHold,
                                                               {MANI_NO_PARAMETER, 1.0f},
                                                               {MANI_NO_PARAMETER, 1.0f},
                                                               1.0f,
                                                               0.0f}};
        const maniGraphBodyNodeSource body = {.top = kLawPelvis,
                                              .topMode = maniBodyTopFree,
                                              .effectors = &kEffectors[b / 4 % 2],
                                              .effectorCount = 1,
                                              .iterations = 4,
                                              .tolerance = 0.001f,
                                              .weight = weight};
        LawNode(g, kind == 4 ? maniGraphNodeBodyXpbd : maniGraphNodeBodySdls, 1, one, 0)->body =
            body;
        break;
    }
    default:
    {
        static const maniGraphFootSource kFeet[2] = {{kLawHipL,
                                                      kLawKneeL,
                                                      kLawAnkleL,
                                                      kLawGoal,
                                                      MANI_NO_PARAMETER,
                                                      MANI_NO_PARAMETER,
                                                      {1.0f, 0.0f, 0.0f},
                                                      {MANI_NO_PARAMETER, 1.0f}},
                                                     {kLawHipL,
                                                      kLawKneeL,
                                                      kLawAnkleL,
                                                      kLawGoal,
                                                      kLawNormal,
                                                      kLawPole,
                                                      {1.0f, 0.0f, 0.0f},
                                                      {MANI_NO_PARAMETER, 1.0f}}};
        const maniGraphFeetNodeSource feet = {.pelvis = kLawPelvis,
                                              .up = {0.0f, 1.0f, 0.0f},
                                              .feet = &kFeet[b / 2 % 2],
                                              .count = 1,
                                              .drop = {MANI_NO_PARAMETER, 0.5f},
                                              .tilt = {MANI_NO_PARAMETER, 0.8f},
                                              .soften = none};
        LawNode(g, maniGraphNodeFeet, 1, one, 0)->feet = feet;
        break;
    }
    }
}

// Two modifiers over a node: a bone's local or model rotation and place
// copied onto another with an offset, a twist spread over the left leg, or
// a cone and a box that hold the left knee.
static inline void LawModify(LawGraph* g, uint32_t b, uint32_t one)
{
    uint32_t n = g->count;
    for (uint32_t k = 0; k < 2; ++k)
    {
        uint32_t c = k == 0 ? b % 4 : b / 4 % 4;
        maniGraphModifierSource* m = &g->modifiers[n][k];
        *m = (maniGraphModifierSource){.kind = maniModifierCopy, .weight = LawScalar(b >> k, 0.7f)};
        if (c < 2)
        {
            m->copy = (maniCopyModifier){
                .source = kLawHipL,
                .target = k == 0 ? kLawTail : kLawKneeR,
                .channels = MANI_COPY_ROTATION | MANI_COPY_TRANSLATION,
                .model = c == 1,
                .offset = {{0.05f, 0.0f, 0.1f}, {0.0f, 0.6f, 0.0f, 0.8f}, {1.0f, 1.0f, 1.0f}}};
        }
        else if (c == 2)
        {
            m->kind = maniModifierTwist;
            m->twist = (maniGraphTwistSource){.source = kLawHipL,
                                              .axis = {0.0f, 1.0f, 0.0f},
                                              .bones = {kLawHipL, kLawKneeL},
                                              .shares = {-0.5f, 0.5f},
                                              .count = 2};
        }
        else
        {
            m->kind = maniModifierLimit;
            m->limit = (maniLimitModifier){.bone = kLawHipL,
                                           .axis = {0.0f, 1.0f, 0.0f},
                                           .rotation = {.kind = maniJointLimitCone, .cone = 0.3f},
                                           .box = true,
                                           .low = {0.0f, -0.1f, -0.1f},
                                           .high = {0.05f, 0.1f, 0.1f}};
        }
    }
    const maniGraphModifyNodeSource modify = {g->modifiers[n], 2};
    LawNode(g, maniGraphNodeModify, 1, one, 0)->modify = modify;
}

// A blend space on the plane over two nodes and a third, the first that is
// neither from the one b names on.
static inline void LawPlane(LawGraph* g, bool bands, uint32_t b, uint32_t one, uint32_t two)
{
    uint32_t n = g->count;
    uint32_t third = b % n;
    for (uint32_t k = 0; k < 2 && (third == one || third == two); ++k)
    {
        third = (third + 1) % n;
    }
    // Once as wide as high, once askew, once two hundred times as high.
    static const float kPoints[3][6] = {{0.0f, 0.0f, 1.0f, 0.25f, -0.5f, 1.0f},
                                        {0.2f, -1.0f, 1.0f, 1.0f, -1.0f, 0.5f},
                                        {0.0f, 0.0f, 0.1f, 20.0f, -0.1f, 15.0f}};
    const maniGraphPosition at = {
        b % 2 == 0 ? (uint32_t)kLawAt : MANI_NO_PARAMETER, {kLawMix, 0.0f}, {kLawRate, 0.0f}};
    memcpy(g->points[n], kPoints[b / 2 % 3], sizeof g->points[n]);
    maniGraphNodeSource* node = LawNode(
        g, bands ? maniGraphNodeBlendSpaceBands : maniGraphNodeBlendSpaceTriangles, 3, one, two);
    g->inputs[n][2] = third;
    if (bands)
    {
        node->bands = (maniGraphBandsNodeSource){at, g->points[n], b / 4 % 2};
    }
    else
    {
        node->triangulated = (maniGraphTrianglesNodeSource){.position = at, .points = g->points[n]};
    }
}

// A node over two others.
static inline void LawOverTwo(LawGraph* g, uint32_t kind, uint32_t b, uint32_t one, uint32_t two)
{
    uint32_t n = g->count;
    maniGraphScalar* weights = g->weights[n];
    weights[0] = LawScalar(b, b % 3 == 1 ? 0.0f : 0.7f);
    weights[1] = LawScalar(b / 2, b % 5 == 1 ? 0.0f : 0.4f);
    switch (kind)
    {
    case 0:
    {
        const maniGraphBlendNodeSource blend = {weights, 0};
        LawNode(g, maniGraphNodeBlend, 2, one, two)->blend = blend;
        break;
    }
    case 1:
        LawNode(g, maniGraphNodeMask, 2, one, two)->mask = kLawMask;
        break;
    case 2:
    {
        const maniGraphSelectNodeSource select = {kLawPick};
        LawNode(g, maniGraphNodeSelect, 2, one, two)->select = select;
        break;
    }
    case 3:
    {
        g->points[n][0] = 0.0f;
        g->points[n][1] = 1.0f;
        const maniGraphBlendSpace1DNodeSource space = {
            {MANI_NO_PARAMETER, {kLawMix, 0.0f}, {MANI_NO_PARAMETER, 0.0f}}, g->points[n], 0.0f};
        LawNode(g, maniGraphNodeBlendSpace1D, 2, one, two)->blendSpace1D = space;
        break;
    }
    case 4:
    {
        const maniGraphOneShotNodeSource shot = {.fire = kLawGo,
                                                 .fadeOutTrigger = MANI_NO_PARAMETER,
                                                 .abort = b % 2 == 0 ? (uint32_t)kLawJump
                                                                     : MANI_NO_PARAMETER,
                                                 .curve = (int32_t)(b / 2 % 2),
                                                 .fadeIn = 0.1f,
                                                 .fadeOut = 0.2f,
                                                 .mask = b / 4 % 2 == 0 ? NULL : &kLawMask};
        LawNode(g, maniGraphNodeOneShot, 2, one, two)->oneShot = shot;
        break;
    }
    case 5:
        LawMachine(g, b, one, two);
        break;
    default:
        LawPlane(g, kind == 6, b, one, two);
        break;
    }
}

// A node over one other.
static inline void LawOverOne(LawGraph* g, uint32_t kind, uint32_t b, uint32_t one)
{
    switch (kind)
    {
    case 0:
    {
        const maniGraphTimeScaleNodeSource scale = {
            {b % 2 == 0 ? (uint32_t)kLawRate : MANI_NO_PARAMETER, 0.5f}};
        LawNode(g, maniGraphNodeTimeScale, 1, one, 0)->timeScale = scale;
        break;
    }
    case 1:
    {
        const maniGraphSeekNodeSource seek = {kLawJump, {MANI_NO_PARAMETER, 0.3f}};
        LawNode(g, maniGraphNodeSeek, 1, one, 0)->seek = seek;
        break;
    }
    case 2:
    {
        maniGraphInertializeNodeSource ease = {
            .trigger = kLawJump, .method = (int32_t)(b % 2), .duration = {MANI_NO_PARAMETER, 0.3f}};
        if (b % 2 == 1)
        {
            ease.stopTime = 0.1f;
            ease.glideTime = 0.3f;
            ease.maxSpeed = b / 2 % 2 == 0 ? 0.0f : 15.0f;
        }
        LawNode(g, maniGraphNodeInertialize, 1, one, 0)->inertialize = ease;
        break;
    }
    case 3:
    {
        const maniGraphSpringNodeSource spring = {.springSet = b / 2 % 2,
                                                  .position = kLawPlace,
                                                  .rotation = kLawFacing,
                                                  .reset = kLawJump,
                                                  .force = b % 2 == 0 ? (uint32_t)kLawPush
                                                                      : MANI_NO_PARAMETER,
                                                  .air = kLawWind};
        LawNode(g, maniGraphNodeSpring, 1, one, 0)->spring = spring;
        break;
    }
    case 4:
    {
        const maniGraphFootLockNodeSource lock = {.feet = &kLawFoot,
                                                  .count = 1,
                                                  .release = {MANI_NO_PARAMETER, 0.2f},
                                                  .reset = kLawJump,
                                                  .position = kLawPlace,
                                                  .rotation = kLawFacing};
        LawNode(g, maniGraphNodeFootLock, 1, one, 0)->footLock = lock;
        break;
    }
    case 5:
    {
        const maniGraphTurnLimitNodeSource limit = {
            {MANI_NO_PARAMETER, 2.0f}, kLawJump, b % 2 == 0 ? NULL : &kLawMask};
        LawNode(g, maniGraphNodeTurnLimit, 1, one, 0)->turnLimit = limit;
        break;
    }
    case 6:
    {
        // A difference over it.
        const maniGraphClipNodeSource lean = {
            .clip = 4, .syncGroup = MANI_NO_SYNC_GROUP, .speed = {MANI_NO_PARAMETER, 1.0f}};
        LawNode(g, maniGraphNodeClip, 0, 0, 0)->clip = lean;
        uint32_t n = g->count;
        g->weights[n][0] = LawScalar(b, 0.6f);
        const maniGraphAdditiveNodeSource additive = {g->weights[n]};
        LawNode(g, maniGraphNodeAdditive, 2, one, n - 1)->additive = additive;
        break;
    }
    case 7:
        (void)LawNode(g, maniGraphNodeMirror, 1, one, 0);
        break;
    case 8:
        LawModify(g, b, one);
        break;
    default:
        LawReach(g, kind - 9, b, one);
        break;
    }
}

// Adds nodes the bytes choose until they stop or the graph holds as many
// as may be, and gives the one over them all. A node may take one that
// another takes already, from the whole graph.
static inline uint32_t LawGrow(LawGraph* g, LawBytes* in, uint32_t most)
{
    uint32_t open[kLawMost];
    uint32_t top = 0;
    while (g->count + 5 < most && (top == 0 || in->size > 0))
    {
        uint32_t op = LawByte(in);
        uint32_t b = LawByte(in);
        if (top > 0 && op == 255)
        {
            break;
        }
        if (top > 0 && op % 4 == 0)
        {
            LawOverOne(g, op / 4 % 16, b, open[top - 1]);
            open[top - 1] = g->count - 1;
        }
        else if (top > 0 && op % 4 == 1)
        {
            // With the one before it, or with any there is.
            uint32_t last = open[top - 1];
            uint32_t other = b % g->count;
            if (top > 1 && op < 192)
            {
                other = open[--top - 1];
            }
            LawOverTwo(g, op / 4 % 8, b, other, last);
            open[top - 1] = g->count - 1;
        }
        else
        {
            LawLeaf(g, b);
            open[top++] = g->count - 1;
        }
    }
    // Those left over become one.
    while (top > 1 && g->count < most)
    {
        LawOverTwo(g, 0, 0, open[top - 2], open[top - 1]);
        open[top-- - 2] = g->count - 1;
    }
    return top == 1 ? open[0] : MANI_GRAPH_NONE;
}

static inline maniGraphParameterSource LawParameter(const char* name, maniGraphParameterType type,
                                                    float value)
{
    maniGraphParameterSource p = {.name = name, .nameLength = strlen(name), .type = type};
    p.defaultValue.f[type == maniGraphParameterQuat ? 3 : 0] = value;
    return p;
}

// Builds and binds the nodes from 0 to count as one of the plays.
static inline bool LawBuild(LawPlay* play, const LawGraph* g, uint32_t count, uint32_t output)
{
    maniGraphParameterSource parameters[kLawParameters] = {
        LawParameter("place", maniGraphParameterVec3, 0.0f),
        LawParameter("facing", maniGraphParameterQuat, 1.0f),
        LawParameter("wind", maniGraphParameterVec3, 0.0f),
        LawParameter("push", maniGraphParameterVec3, 0.0f),
        LawParameter("ahead", maniGraphParameterVec2, 0.0f),
        LawParameter("goal", maniGraphParameterVec3, 0.3f),
        LawParameter("pole", maniGraphParameterVec3, 0.5f),
        LawParameter("normal", maniGraphParameterVec3, 0.0f),
        LawParameter("hold", maniGraphParameterQuat, 1.0f),
        LawParameter("mix", maniGraphParameterFloat, 0.5f),
        LawParameter("at", maniGraphParameterVec2, 0.3f),
        LawParameter("rate", maniGraphParameterFloat, 1.0f),
        LawParameter("planted", maniGraphParameterFloat, 0.0f),
        LawParameter("pick", maniGraphParameterInt, 0.0f),
        LawParameter("state", maniGraphParameterInt, 0.0f),
        LawParameter("first", maniGraphParameterInt, 0.0f),
        LawParameter("go", maniGraphParameterTrigger, 0.0f),
        LawParameter("jump", maniGraphParameterTrigger, 0.0f),
        {.name = "body", .nameLength = 4, .type = maniGraphParameterPose}};
    parameters[kLawMix].bounded = 1;
    parameters[kLawMix].maximum.f[0] = 1.0f;
    parameters[kLawRate].bounded = 1;
    parameters[kLawRate].minimum.f[0] = -1.0f;
    parameters[kLawRate].maximum.f[0] = 2.0f;
    static const char* const kNames[kLawClips] = {"walk", "long", "turn", "once", "lean"};
    maniGraphClipSource slots[kLawClips];
    const maniClip* clips[kLawClips];
    for (uint32_t c = 0; c < kLawClips; ++c)
    {
        slots[c] = (maniGraphClipSource){&s_law.clips[c], kNames[c], 4, NULL};
        clips[c] = &s_law.clips[c];
    }
    static const maniGraphSyncGroupSource kGroups[3] = {
        {"feet", 4, 0}, {"all", 3, maniGraphSyncAllEvents}, {"any", 3, 0}};
    const maniGraphDatabaseSource database = {&s_law.database, "database", 8};
    const maniGraphSpringSetSource set[2] = {{&s_law.sets[0], "set", 3},
                                             {&s_law.sets[1], "other", 5}};
    const maniGraphModelSource model = {&s_law.model, "model", 5};
    const maniGraphSource source = {.skeleton = &s_law.skeleton,
                                    .parameters = parameters,
                                    .clips = slots,
                                    .syncGroups = kGroups,
                                    .nodes = g->nodes,
                                    .parameterCount = kLawParameters,
                                    .clipCount = kLawClips,
                                    .syncGroupCount = 3,
                                    .nodeCount = count,
                                    .output = output,
                                    .databaseCount = 1,
                                    .databases = &database,
                                    .modelCount = 1,
                                    .springSetCount = 2,
                                    .models = &model,
                                    .springSets = set,
                                    .mirrorMap = &s_law.map};
    const maniMotionDatabase* databases[1] = {&s_law.database};
    const maniSpringSet* sets[2] = {&s_law.sets[0], &s_law.sets[1]};
    const maniLearnedModel* models[1] = {&s_law.model};
    const maniGraphAssets assets = {.skeleton = &s_law.skeleton,
                                    .clips = clips,
                                    .databases = databases,
                                    .models = models,
                                    .springSets = sets,
                                    .clipCount = kLawClips,
                                    .databaseCount = 1,
                                    .modelCount = 1,
                                    .springSetCount = 2,
                                    .mirrorMap = &s_law.map};
    size_t size = 0;
    bool ok =
        LawCopy(play->file, sizeof play->file, maniBuildGraph(s_law.builder, &source), &size) &&
        maniOpenGraph(play->file, size, &play->graph).result == mani_success &&
        maniBindGraph(&play->graph, &assets, play->binding, sizeof play->binding, &play->bound,
                      NULL) == mani_success &&
        maniGraphBinding_GetScratchSize(play->bound) <= sizeof s_law.scratch &&
        maniInitGraphInstance(play->bound, play->memory, sizeof play->memory, &play->instance) ==
            mani_success;
    for (uint32_t p = 0; ok && p < count; ++p)
    {
        play->places[maniGraph_GetNodeSourcePlace(&play->graph, p)] = p;
    }
    return ok;
}

// The world's values mirrored across x. The rotation held is that of the
// ankle drawn, which in the mirrored world is the other one: its reference
// is turned half about y.
static inline maniGraphValue LawMirrorValue(uint32_t parameter, maniGraphValue v)
{
    if (parameter == kLawFacing)
    {
        v.f[1] = -v.f[1];
        v.f[2] = -v.f[2];
    }
    else if (parameter == kLawHold)
    {
        const maniGraphValue q = v;
        v.f[0] = q.f[2];
        v.f[1] = q.f[3];
        v.f[2] = q.f[0];
        v.f[3] = q.f[1];
    }
    else if (parameter < kLawWorld)
    {
        v.f[0] = -v.f[0];
    }
    return v;
}

// The mirrored world's values from the start: the defaults mirrored.
static inline bool LawBegin(void)
{
    bool ok = true;
    for (uint32_t p = 0; p < kLawWorld; ++p)
    {
        maniGraphParameterType type = maniGraphParameterTrigger;
        maniGraphValue value = {{0}};
        ok = ok && maniGraph_GetParameterType(&s_law.plays[0].graph, p, &type) == mani_success &&
             maniGraphInstance_GetParameter(s_law.plays[kLawPlain].instance, p, &value) ==
                 mani_success &&
             maniGraphInstance_SetParameter(s_law.plays[kLawMirrored].instance, p, type,
                                            LawMirrorValue(p, value)) == mani_success;
    }
    return ok;
}

// The three graphs from the bytes, or false for one the builder refuses.
static inline bool LawMake(LawBytes* in)
{
    LawGraph* g = &s_law.graph;
    g->count = 0;
    g->mixes = true;
    uint32_t output = LawGrow(g, in, kLawMost - 8);
    uint32_t count = g->count;
    if (output == MANI_GRAPH_NONE || !LawBuild(&s_law.plays[kLawPlain], g, count, output))
    {
        return false;
    }
    (void)LawNode(g, maniGraphNodeMirror, 1, output, 0);
    if (!LawBuild(&s_law.plays[kLawMirrored], g, count + 1, count))
    {
        return false;
    }
    // The part no update reaches stands over nodes of its own and any of
    // the graph's.
    g->count = count;
    g->mixes = false;
    uint32_t other = LawGrow(g, in, kLawMost);
    if (other == MANI_GRAPH_NONE)
    {
        return false;
    }
    const maniGraphSelectNodeSource first = {kLawFirst};
    LawNode(g, maniGraphNodeSelect, 2, output, other)->select = first;
    if (!LawBuild(&s_law.plays[kLawBeside], g, g->count, g->count - 1))
    {
        return false;
    }
    ++s_law.played;
    s_law.weighed = 0;
    return LawBegin();
}

// What InspectNode tells of every node of the graph, which has to be the
// same in all three. Counts the kind of a node that has a weight for the
// first time.
static inline const char* LawInspect(void)
{
    const LawPlay* plain = &s_law.plays[kLawPlain];
    for (uint32_t n = 0; n < maniGraph_GetNodeCount(&plain->graph); ++n)
    {
        maniGraphNodeView views[kLawPlays];
        for (uint32_t k = 0; k < kLawPlays; ++k)
        {
            const LawPlay* p = &s_law.plays[k];
            if (maniGraphInstance_InspectNode(p->instance, p->places[n], &views[k]) != mani_success)
            {
                return "a node not inspected";
            }
            const maniGraphNodeView* a = &views[0];
            const maniGraphNodeView* b = &views[k];
            if (a->kind != b->kind || a->weight != b->weight || a->time != b->time ||
                a->current != b->current || a->transition != b->transition ||
                a->progress != b->progress || a->failed != b->failed)
            {
                return k == kLawMirrored ? "a node in a mirrored world is told of otherwise"
                                         : "a part not reached changes what is told of a node";
            }
        }
        if ((s_law.weighed >> n & 1u) == 0 && views[0].weight > 0.0f)
        {
            s_law.weighed |= 1u << n;
            ++s_law.kinds[views[0].kind];
        }
    }
    return NULL;
}

// The graph itself goes on in a new instance from its state saved.
static inline const char* LawReload(uint32_t filling)
{
    static uint8_t saved[kLawRoom];
    LawPlay* play = &s_law.plays[kLawPlain];
    size_t size = 0;
    if (maniGraphInstance_Save(play->instance, saved, sizeof saved, &size) != mani_success)
    {
        return "a state not saved";
    }
    memset(play->memory, (int)filling, sizeof play->memory);
    return maniInitGraphInstance(play->bound, play->memory, sizeof play->memory, &play->instance) ==
                       mani_success &&
                   maniGraphInstance_Restore(play->instance, saved, size).result == mani_success
               ? LawInspect()
               : "a saved state refused";
}

// The pose last evaluated, or the rest, set as the pose the program gives,
// in the mirrored world mirrored.
static inline const char* LawSetBody(bool rest)
{
    LawPlay* plain = &s_law.plays[kLawPlain];
    if ((rest && maniPose_SetRest(plain->pose, &s_law.skeleton) != mani_success) ||
        maniMirrorMap_MirrorPose(&s_law.map, &s_law.skeleton, plain->pose, s_law.expected) !=
            mani_success)
    {
        return "a pose not mirrored";
    }
    for (uint32_t k = 0; k < kLawPlays; ++k)
    {
        if (maniGraphInstance_SetPose(s_law.plays[k].instance, kLawBody,
                                      k == kLawMirrored ? s_law.expected : plain->pose) !=
            mani_success)
        {
            return "a pose refused";
        }
    }
    return NULL;
}

static inline const char* LawChoose(LawBytes* in)
{
    static const float kNumbers[8] = {0.0f, 0.5f, 1.0f, 2.0f, -1.0f, 0.1f, 1.7f, -0.25f};
    uint32_t p = LawByte(in) % kLawParameters;
    uint32_t b = LawByte(in);
    maniGraphParameterType type = maniGraphParameterTrigger;
    if (p == kLawBody)
    {
        return LawSetBody(b % 4 == 0);
    }
    if (p == kLawFirst ||
        maniGraph_GetParameterType(&s_law.plays[0].graph, p, &type) != mani_success)
    {
        return NULL;
    }
    maniGraphValue value = {{0}};
    switch (type)
    {
    case maniGraphParameterTrigger:
        value.b = b % 4 != 0;
        break;
    case maniGraphParameterInt:
        value.i = p == kLawState ? (int32_t)(b % 3) - 1 : (int32_t)(b % 2);
        break;
    case maniGraphParameterQuat:
        // A turn about y and a lean.
        value.f[0] = b % 3 == 0 ? 0.48f : 0.0f;
        value.f[1] = b % 2 == 0 ? 0.6f : -0.6f;
        value.f[3] = b % 3 == 0 ? 0.64f : 0.8f;
        break;
    default:
        value.f[0] = kNumbers[b % 8];
        value.f[1] = type == maniGraphParameterFloat ? 0.0f : kNumbers[b / 8 % 8];
        value.f[2] = type == maniGraphParameterVec3 ? kNumbers[(b / 16 + 3) % 8] : 0.0f;
        break;
    }
    if (p == kLawAt)
    {
        // At times far outside the points.
        float far = b >= 192 ? 1000.0f : (b >= 128 ? 10.0f : 1.0f);
        value.f[0] *= far;
        value.f[1] *= far;
    }
    for (uint32_t k = 0; k < kLawPlays; ++k)
    {
        maniGraphValue v = k == kLawMirrored ? LawMirrorValue(p, value) : value;
        if (maniGraphInstance_SetParameter(s_law.plays[k].instance, p, type, v) != mani_success)
        {
            return "a parameter refused";
        }
    }
    return NULL;
}

// Equal numbers; 0 and -0 are, which a reflection makes of each other.
static inline bool LawEqual(maniVec3 a, maniVec3 b)
{
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

// The same turn, by either sign.
static inline bool LawSameTurn(maniQuat a, maniQuat b)
{
    return (a.x == b.x && a.y == b.y && a.z == b.z && a.w == b.w) ||
           (a.x == -b.x && a.y == -b.y && a.z == -b.z && a.w == -b.w);
}

// The same events but for the node and, mirrored, the name.
static inline bool LawSameEvents(const LawPlay* a, const LawPlay* b, bool mirrored)
{
    bool same = a->eventCount == b->eventCount;
    for (uint32_t i = 0; same && i < a->eventCount && i < kLawEvents; ++i)
    {
        const maniGraphEvent* x = &a->events[i];
        const maniGraphEvent* y = &b->events[i];
        uint64_t name =
            mirrored ? maniMirrorMap_MirrorNameHash(&s_law.map, x->nameHash) : x->nameHash;
        same = x->clip == y->clip && x->event == y->event && x->payload == y->payload &&
               x->direction == y->direction && x->kind == y->kind && x->weight == y->weight &&
               x->time == y->time && y->nameHash == name;
    }
    return same;
}

static inline const char* LawUpdate(float delta)
{
    for (uint32_t k = 0; k < kLawPlays; ++k)
    {
        LawPlay* p = &s_law.plays[k];
        if (maniGraphInstance_Update(p->instance, delta, p->events, kLawEvents, &p->eventCount,
                                     &p->move) != mani_success)
        {
            return "an update refused";
        }
    }
    const LawPlay* plain = &s_law.plays[kLawPlain];
    const LawPlay* mirrored = &s_law.plays[kLawMirrored];
    const LawPlay* beside = &s_law.plays[kLawBeside];
    if (!LawSameEvents(plain, beside, false) ||
        memcmp(&plain->move, &beside->move, sizeof plain->move) != 0)
    {
        return "a part not reached changes the events or the root motion";
    }
    maniRootMove move = maniMirrorMap_MirrorRootMotion(&s_law.map, plain->move);
    if (!LawEqual(move.translation, mirrored->move.translation) ||
        !LawSameTurn(move.rotation, mirrored->move.rotation))
    {
        return "the root motion in a mirrored world is not the mirror image";
    }
    return LawSameEvents(plain, mirrored, true)
               ? LawInspect()
               : "the events in a mirrored world are not the same renamed";
}

static inline const char* LawEvaluate(void)
{
    for (uint32_t k = 0; k < kLawPlays; ++k)
    {
        LawPlay* p = &s_law.plays[k];
        if (maniGraphInstance_Evaluate(p->instance, s_law.scratch, sizeof s_law.scratch, p->pose) !=
            mani_success)
        {
            return "an evaluation refused";
        }
    }
    if (maniMirrorMap_MirrorPose(&s_law.map, &s_law.skeleton, s_law.plays[kLawPlain].pose,
                                 s_law.expected) != mani_success)
    {
        return "a pose not mirrored";
    }
    for (uint32_t bone = 0; bone < kLawBones; ++bone)
    {
        maniTransform a = maniPose_GetLocal(s_law.plays[kLawPlain].pose, bone);
        maniTransform b = maniPose_GetLocal(s_law.plays[kLawBeside].pose, bone);
        if (memcmp(&a, &b, sizeof a) != 0)
        {
            return "a part not reached changes the pose";
        }
        a = maniPose_GetLocal(s_law.expected, bone);
        b = maniPose_GetLocal(s_law.plays[kLawMirrored].pose, bone);
        if (!LawEqual(a.translation, b.translation) || !LawSameTurn(a.rotation, b.rotation) ||
            !LawEqual(a.scale, b.scale))
        {
            return "the pose in a mirrored world is not the mirror image";
        }
    }
    return NULL;
}

// A graph and a play from the bytes: NULL when the laws hold or the bytes
// make no graph, else the law broken.
static inline const char* LawTry(const uint8_t* data, size_t size)
{
    LawBytes in = {data, size};
    // The play's bytes stand behind the graph's, half and half.
    LawBytes graph = {data, size / 2};
    in.data += size / 2;
    in.size -= size / 2;
    if (!LawMake(&graph))
    {
        return NULL;
    }
    static const float kSteps[8] = {0.016f, 0.0f, 0.1f, 0.37f, 1.5f, -0.05f, 0.05f, 0.016f};
    // Nothing of the case before.
    const char* broken = LawSetBody(true);
    for (uint32_t k = 0; k < 64 && in.size > 0 && broken == NULL; ++k)
    {
        uint32_t op = LawByte(&in);
        if (op >= 240)
        {
            broken = LawReload(op);
            continue;
        }
        if (op % 2 == 0)
        {
            broken = LawChoose(&in);
            continue;
        }
        broken = LawUpdate(kSteps[op / 2 % 8]);
        if (broken == NULL && op / 16 % 4 != 0)
        {
            // At times a save stands between the two.
            broken = op / 16 % 4 == 1 ? LawReload(op) : NULL;
            broken = broken == NULL ? LawEvaluate() : broken;
        }
    }
    return broken;
}

#endif // MAUL_ANIM_TEST_GRAPH_LAWS_H
