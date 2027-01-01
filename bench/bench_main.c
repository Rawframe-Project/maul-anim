// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Timings of the calls a host makes every frame, on the fixed scenes of
// scenes.h: sampling full and compressed clips (random times across the
// clips, and forward through a cursor), blending two poses, the model
// pass, a graph's update and evaluation, a motion database search, a
// spring step and apply, the IK solvers, the skin's palette and its
// linear and dual quaternion jobs over the whole mesh, and the morph
// targets over it, a frame of the graph and its work done by hand, building a mask, and opening the
// skeleton, a full clip, a compressed clip and the motion database again. Prints the build's
// backend, then each case's best of five runs in nanoseconds a call. Given case names, runs only
// those;
// --list prints the names; --count with a case and a number of calls
// runs only those calls, for an instruction counter (the scenes' build
// is the same for any number, so two counts' difference over the
// calls' difference is a call's).

#ifdef _WIN32
#define _CRT_SECURE_NO_WARNINGS
#endif

#include "bench_clock.h"
#include "scenes.h"

#include "maul-anim/base.h"
#include "maul-anim/blend.h"
#include "maul-anim/rootmotion.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum
{
    RUNS = 5
};

#define STEP (1.0f / 60.0f)

static BenchScenes s_scenes;

static void Stop(const char* what)
{
    fprintf(stderr, "bench: %s failed\n", what);
    exit(1);
}

static void Must(maniResult result, const char* what)
{
    if (result != mani_success)
    {
        Stop(what);
    }
}

// Call i's clip and time: the clips in turn, times spread over the
// duration by the golden ratio.
static float RandomTime(uint32_t i)
{
    double t = fmod((double)i * 0.6180339887498949, 1.0);
    return (float)t * BENCH_DURATION;
}

static void SampleFull(BenchScenes* s, uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i)
    {
        Must(maniClip_Sample(&s->full[i % BENCH_CLIPS], &s->skeleton, RandomTime(i), s->pose),
             "a full sample");
    }
}

static void SampleCompressed(BenchScenes* s, uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i)
    {
        Must(maniClip_Sample(&s->compressed[i % BENCH_CLIPS], &s->skeleton, RandomTime(i), s->pose),
             "a compressed sample");
    }
}

// Forward through a compressed clip at 60 frames a second, around its
// loop.
static void SampleCursor(BenchScenes* s, uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i)
    {
        float t = (float)(i % 600u) * STEP;
        Must(maniClipCursor_Sample(s->cursor, &s->compressed[2], &s->skeleton, t, s->pose),
             "a cursor sample");
    }
}

static void BlendTwo(BenchScenes* s, uint32_t n)
{
    const maniBlendLayer layers[2] = {{s->layers[0], 0.5f, NULL}, {s->layers[1], 0.5f, NULL}};
    for (uint32_t i = 0; i < n; ++i)
    {
        Must(maniSkeleton_BlendPoses(&s->skeleton, layers, 2, MANI_BLEND_THRESHOLD, s->pose),
             "a blend");
    }
}

// Two additive layers onto a pose restored each time: one at a weight,
// one at a weight a bone.
static void BlendAdditive(BenchScenes* s, uint32_t n)
{
    const maniBlendLayer layers[2] = {{s->difference, 0.5f, NULL},
                                      {s->difference, 0.75f, s->boneWeights}};
    for (uint32_t i = 0; i < n; ++i)
    {
        BenchRestore(s);
        Must(maniPose_AddLayers(s->pose, &s->skeleton, layers, 2), "additive layers");
    }
}

static void Model(BenchScenes* s, uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i)
    {
        Must(maniPose_ComputeModel(s->pose, &s->skeleton), "a model pass");
    }
}

static void GraphUpdate(BenchScenes* s, uint32_t n)
{
    maniGraphEvent events[8];
    uint32_t count = 0;
    maniRootMove move;
    for (uint32_t i = 0; i < n; ++i)
    {
        Must(maniGraphInstance_Update(s->instance, STEP, events, 8, &count, &move),
             "a graph update");
    }
}

// An update of a state machine that stays where it is.
static void GraphMachine(BenchScenes* s, uint32_t n)
{
    maniGraphEvent events[8];
    uint32_t count = 0;
    maniRootMove move;
    for (uint32_t i = 0; i < n; ++i)
    {
        Must(maniGraphInstance_Update(s->machine, STEP, events, 8, &count, &move),
             "a machine's update");
    }
}

static void GraphEvaluate(BenchScenes* s, uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i)
    {
        Must(maniGraphInstance_Evaluate(s->instance, s->scratch, s->scratchSize, s->pose),
             "a graph evaluation");
    }
}

// A frame of the graph: an update a step further, then its evaluation.
static void GraphFrame(BenchScenes* s, uint32_t n)
{
    maniGraphEvent events[8];
    uint32_t count = 0;
    maniRootMove move;
    for (uint32_t i = 0; i < n; ++i)
    {
        Must(maniGraphInstance_Update(s->instance, STEP, events, 8, &count, &move),
             "a graph update");
        Must(maniGraphInstance_Evaluate(s->instance, s->scratch, s->scratchSize, s->pose),
             "a graph evaluation");
    }
}

// The graph's frame without the graph: its two compressed clips sampled
// through their cursors at a time a step further each call, their root
// motion over the step,
// and the blend of the poses and the moves, weighted as the graph's
// blend weighs them (its parameter at a half, then 1).
static void GraphByHand(BenchScenes* s, uint32_t n)
{
    static const float kWeights[2] = {0.5f, 1.0f};
    for (uint32_t i = 0; i < n; ++i)
    {
        maniRootMove moves[2];
        for (uint32_t c = 0; c < 2; ++c)
        {
            Must(maniClip_GetRootMotion(&s->compressed[c], s->handTime, STEP, &moves[c]), "a move");
            Must(maniClipCursor_Sample(s->handCursors[c], &s->compressed[c], &s->skeleton,
                                       s->handTime + STEP, s->handLayers[c]),
                 "a sample");
        }
        maniRootMove move;
        Must(maniBlendRootMotion(moves, kWeights, 2, &move), "a blended move");
        maniBlendLayer layers[2] = {{s->handLayers[0], kWeights[0], NULL},
                                    {s->handLayers[1], kWeights[1], NULL}};
        Must(maniSkeleton_BlendPoses(&s->skeleton, layers, 2, MANI_BLEND_THRESHOLD, s->pose),
             "a blend");
        s->handTime = fmodf(s->handTime + STEP, BENCH_DURATION);
    }
}

static void MatchSearch(BenchScenes* s, uint32_t n)
{
    maniMatchResult result;
    for (uint32_t i = 0; i < n; ++i)
    {
        Must(maniMotionDatabase_Search(&s->database, &s->queries[i % BENCH_QUERIES], &result),
             "a search");
    }
}

// From the first pose each time: the hair and the tail stepped a frame
// on and applied.
static void Springs(BenchScenes* s, uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i)
    {
        BenchRestore(s);
        Must(maniSpringState_Step(s->springs, s->pose, NULL, NULL, NULL, STEP), "a spring step");
        Must(maniSpringState_Apply(s->springs, s->pose), "a spring apply");
    }
}

// Each solve from the first pose.
static void TwoBone(BenchScenes* s, uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i)
    {
        BenchRestore(s);
        Must(maniPose_SolveTwoBone(s->pose, &s->skeleton, &s->leg, NULL), "a two-bone solve");
    }
}

static void Aim(BenchScenes* s, uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i)
    {
        BenchRestore(s);
        Must(maniPose_SolveAim(s->pose, &s->skeleton, &s->look, NULL), "an aim");
    }
}

static void Ccd(BenchScenes* s, uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i)
    {
        BenchRestore(s);
        Must(maniPose_SolveCcd(s->pose, &s->skeleton, &s->tail, NULL), "a CCD solve");
    }
}

static void Fabrik(BenchScenes* s, uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i)
    {
        BenchRestore(s);
        Must(maniPose_SolveFabrik(s->pose, &s->skeleton, &s->tail, NULL), "a FABRIK solve");
    }
}

static void Palette(BenchScenes* s, uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i)
    {
        Must(maniPose_ComputePalette(s->layers[0], &s->skeleton, &s->skin, s->palette, BENCH_BONES,
                                     NULL),
             "a palette");
    }
}

// The whole mesh's positions and normals.
static maniSkinJob SkinJob(const BenchScenes* s, maniSkinStream* streams)
{
    streams[0] = (maniSkinStream){s->positions, s->movedPositions, 12, 12, maniStreamPoint};
    streams[1] = (maniSkinStream){s->normals, s->movedNormals, 12, 12, maniStreamNormal};
    return (maniSkinJob){
        &s->influences, s->palette, s->dualQuaternions, BENCH_BONES, 0, BENCH_VERTICES, 2, streams};
}

static void SkinLinear(BenchScenes* s, uint32_t n)
{
    maniSkinStream streams[2];
    maniSkinJob job = SkinJob(s, streams);
    for (uint32_t i = 0; i < n; ++i)
    {
        Must(maniSkinLinear(&job), "a linear skin");
    }
}

static void SkinDual(BenchScenes* s, uint32_t n)
{
    maniSkinStream streams[2];
    maniSkinJob job = SkinJob(s, streams);
    for (uint32_t i = 0; i < n; ++i)
    {
        Must(maniSkinDualQuaternion(&job), "a dual quaternion skin");
    }
}

// The targets' weights from the channels', then the whole mesh's
// positions and normals.
static void Morph(BenchScenes* s, uint32_t n)
{
    const maniMorphStream streams[2] = {
        {s->positions, s->movedPositions, 12, 12, maniMorphPosition, 0, 3},
        {s->normals, s->movedNormals, 12, 12, maniMorphNormal, 0, 3}};
    const maniMorphJob job = {&s->morphs, s->targetWeights, 0, BENCH_VERTICES, 2, streams};
    for (uint32_t i = 0; i < n; ++i)
    {
        Must(maniMorphTargets_ComputeTargetWeights(&s->morphs, s->channelWeights, s->targetWeights,
                                                   maniMorphTargets_GetTargetCount(&s->morphs),
                                                   NULL),
             "the target weights");
        Must(maniApplyMorphTargets(&job), "a morph");
    }
}

// Opening the scenes' files again: the skeleton, a full clip, a
// compressed clip and the motion database, each checked whole as every
// open is.
static void OpenSkeleton(BenchScenes* s, uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i)
    {
        maniSkeleton skeleton;
        Must(maniOpenSkeleton(s->skeletonFile, s->skeletonFileSize, &skeleton).result, "an open");
    }
}

static void OpenFull(BenchScenes* s, uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i)
    {
        maniClip clip;
        Must(maniOpenClip(s->clipFile, s->clipFileSize, &clip).result, "an open");
    }
}

static void OpenCompressed(BenchScenes* s, uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i)
    {
        maniClip clip;
        Must(maniOpenClip(s->compressedFile, s->compressedFileSize, &clip).result, "an open");
    }
}

static void OpenDatabase(BenchScenes* s, uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i)
    {
        maniMotionDatabase database;
        Must(maniOpenMotionDatabase(s->databaseFile, s->databaseFileSize, &database).result,
             "an open");
    }
}

// A mask of the rig (bones 2, 5 and 55 of scenes.c): the spine's subtree
// at a half, the head alone at a quarter, the tail's subtree off, every
// other bone whole.
static void BuildMask(BenchScenes* s, uint32_t n)
{
    static const maniMaskChain kChains[3] = {{2, 0.5f, true}, {5, 0.25f, false}, {55, 0.0f, true}};
    float weights[BENCH_BONES];
    for (uint32_t i = 0; i < n; ++i)
    {
        Must(maniSkeleton_BuildMask(&s->skeleton, kChains, 3, 1.0f, weights, BENCH_BONES, NULL),
             "a mask");
    }
}

typedef struct Case
{
    const char* name;
    void (*run)(BenchScenes* s, uint32_t n);
    // Calls a run: a few milliseconds' worth.
    uint32_t calls;
} Case;

static const Case kCases[] = {
    {"sample.full.random", SampleFull, 4000},
    {"sample.compressed.random", SampleCompressed, 2000},
    {"sample.compressed.cursor", SampleCursor, 4000},
    {"blend.two", BlendTwo, 8000},
    {"blend.additive", BlendAdditive, 8000},
    {"model", Model, 8000},
    {"graph.update", GraphUpdate, 8000},
    {"graph.machine", GraphMachine, 8000},
    {"graph.evaluate", GraphEvaluate, 2000},
    {"graph.frame", GraphFrame, 2000},
    {"graph.byhand", GraphByHand, 2000},
    {"match.search", MatchSearch, 400},
    {"spring.step", Springs, 2000},
    {"ik.twobone", TwoBone, 8000},
    {"ik.aim", Aim, 8000},
    {"ik.ccd", Ccd, 2000},
    {"ik.fabrik", Fabrik, 2000},
    {"skin.palette", Palette, 8000},
    {"skin.linear", SkinLinear, 40},
    {"skin.dualquat", SkinDual, 40},
    {"morph.apply", Morph, 40},
    {"mask.build", BuildMask, 8000},
    {"open.skeleton", OpenSkeleton, 4000},
    {"open.clip", OpenFull, 400},
    {"open.clip.compressed", OpenCompressed, 400},
    {"open.database", OpenDatabase, 100},
};

#define CASE_COUNT (sizeof kCases / sizeof kCases[0])

static const Case* Find(const char* name)
{
    for (size_t k = 0; k < CASE_COUNT; ++k)
    {
        if (strcmp(kCases[k].name, name) == 0)
        {
            return &kCases[k];
        }
    }
    fprintf(stderr, "bench: no case %s (--list names them)\n", name);
    exit(2);
}

// The best of five runs, after one to warm up, in nanoseconds a call.
static double Time(const Case* c)
{
    c->run(&s_scenes, c->calls);
    double best = HUGE_VAL;
    for (int r = 0; r < RUNS; ++r)
    {
        double start = BenchSeconds();
        c->run(&s_scenes, c->calls);
        best = fmin(best, BenchSeconds() - start);
    }
    return best * 1e9 / (double)c->calls;
}

int main(int argc, char** argv)
{
    const char* backend = NULL;
    if (!maniCheckCpu(&backend))
    {
        fprintf(stderr, "bench: this CPU cannot run the %s backend\n", backend);
        return 1;
    }
    if (argc == 2 && strcmp(argv[1], "--list") == 0)
    {
        for (size_t k = 0; k < CASE_COUNT; ++k)
        {
            printf("%s\n", kCases[k].name);
        }
        return 0;
    }
    if (argc > 1 && strcmp(argv[1], "--count") == 0)
    {
        char* end = NULL;
        unsigned long n = argc == 4 ? strtoul(argv[3], &end, 10) : 0;
        if (argc != 4 || end == argv[3] || *end != '\0' || n == 0 || n > UINT32_MAX)
        {
            fprintf(stderr, "usage: %s --count <case> <calls>\n", argv[0]);
            return 2;
        }
        const Case* c = Find(argv[2]);
        if (!BenchBuild(&s_scenes))
        {
            return 1;
        }
        c->run(&s_scenes, (uint32_t)n);
        return 0;
    }
    for (int a = 1; a < argc; ++a)
    {
        (void)Find(argv[a]);
    }
    if (!BenchBuild(&s_scenes))
    {
        return 1;
    }
    printf("# maul-anim %d.%d.%d, backend %s; nanoseconds a call, the best of %d runs\n",
           MANI_VERSION_MAJOR, MANI_VERSION_MINOR, MANI_VERSION_PATCH, maniGetSimdBackend(), RUNS);
    printf("# %u bones, %u clips of %.0f s, %u vertices, %u morph targets\n", BENCH_BONES,
           BENCH_CLIPS, (double)BENCH_DURATION, BENCH_VERTICES, BENCH_TARGETS);
    for (size_t k = 0; k < CASE_COUNT; ++k)
    {
        bool chosen = argc == 1;
        for (int a = 1; a < argc && !chosen; ++a)
        {
            chosen = strcmp(argv[a], kCases[k].name) == 0;
        }
        if (chosen)
        {
            printf("%-28s %12.1f\n", kCases[k].name, Time(&kCases[k]));
        }
    }
    return 0;
}
