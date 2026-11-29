// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The batched two-bone solve against single solves one after another,
// every local's bits and every reached flag compared, on a body with two
// arms, two legs, a neck and a tail: random poses, goals, poles, hinges,
// twists, softening and weights, one to six chains in any order (a
// second group of four reusing the first's root path); straight chains
// without a hinge, no pole, a goal at the start; scaled and mirrored
// parents; the body scaled by 2^-80 and 2^80, whose lengths the lanes
// leave to the scalar code; the refusals, with nothing written.

#include "test_harness.h"

#include "maul-anim/base.h"
#include "maul-anim/build.h"
#include "maul-anim/ik.h"
#include "maul-anim/pose.h"
#include "maul-anim/skeleton.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

enum
{
    kRoot,
    kPelvis,
    kSpine,
    kChest,
    kNeck,
    kHead,
    kHeadTop,
    kClavicleL,
    kUpperArmL,
    kForearmL,
    kHandL,
    kClavicleR,
    kUpperArmR,
    kForearmR,
    kHandR,
    kThighL,
    kKneeL,
    kShinL,
    kAnkleL,
    kThighR,
    kKneeR,
    kShinR,
    kAnkleR,
    kTail1,
    kTail2,
    kTail3,
    kBones,
};

static _Alignas(16) uint8_t s_skeletonFile[8192];
static _Alignas(MANI_POSE_ALIGNMENT) uint8_t s_memory[2][8192];
static maniSkeleton s_skeleton;
static maniPose* s_single;
static maniPose* s_batch;
static uint64_t s_state = 0x9E3779B97F4A7C15ull;

static double Random(void)
{
    s_state ^= s_state << 13;
    s_state ^= s_state >> 7;
    s_state ^= s_state << 17;
    return (double)(s_state >> 11) * 0x1p-53;
}

// A float in [lo, hi).
static float Between(double lo, double hi)
{
    return (float)(lo + (hi - lo) * Random());
}

// A random unit quaternion, made unit in binary64.
static maniQuat RandomTurn(double size)
{
    double x = size * (2.0 * Random() - 1.0);
    double y = size * (2.0 * Random() - 1.0);
    double z = size * (2.0 * Random() - 1.0);
    double l = sqrt(x * x + y * y + z * z + 1.0);
    return (maniQuat){(float)(x / l), (float)(y / l), (float)(z / l), (float)(1.0 / l)};
}

static void Setup(void)
{
    // name, parent, translation
    static const struct
    {
        const char* name;
        int parent;
        float x, y, z;
    } kList[kBones] = {
        {"root", -1, 0.0f, 0.0f, 0.0f},         {"pelvis", 0, 0.0f, 1.0f, 0.0f},
        {"spine", 1, 0.0f, 0.15f, 0.0f},        {"chest", 2, 0.0f, 0.2f, 0.0f},
        {"neck", 3, 0.0f, 0.25f, 0.0f},         {"head", 4, 0.0f, 0.1f, 0.02f},
        {"headtop", 5, 0.0f, 0.18f, 0.0f},      {"clavicle_l", 3, 0.05f, 0.2f, 0.0f},
        {"upperarm_l", 7, 0.15f, 0.0f, 0.0f},   {"forearm_l", 8, 0.28f, 0.0f, 0.0f},
        {"hand_l", 9, 0.25f, 0.0f, 0.0f},       {"clavicle_r", 3, -0.05f, 0.2f, 0.0f},
        {"upperarm_r", 11, -0.15f, 0.0f, 0.0f}, {"forearm_r", 12, -0.28f, 0.0f, 0.0f},
        {"hand_r", 13, -0.25f, 0.0f, 0.0f},     {"thigh_l", 1, 0.1f, -0.05f, 0.0f},
        {"knee_l", 15, 0.0f, -0.45f, 0.0f},     {"shin_l", 16, 0.0f, -0.2f, 0.0f},
        {"ankle_l", 17, 0.0f, -0.22f, 0.0f},    {"thigh_r", 1, -0.1f, -0.05f, 0.0f},
        {"knee_r", 19, 0.0f, -0.45f, 0.0f},     {"shin_r", 20, 0.0f, -0.2f, 0.0f},
        {"ankle_r", 21, 0.0f, -0.22f, 0.0f},    {"tail1", 1, 0.0f, 0.0f, -0.1f},
        {"tail2", 23, 0.0f, 0.0f, -0.2f},       {"tail3", 24, 0.0f, 0.0f, -0.2f},
    };
    maniBoneSource bones[kBones];
    for (int b = 0; b < kBones; ++b)
    {
        bones[b] = (maniBoneSource){
            kList[b].name,
            (uint32_t)strlen(kList[b].name),
            kList[b].parent,
            {{kList[b].x, kList[b].y, kList[b].z}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}};
    }
    maniBuilderDef def = maniDefaultBuilderDef();
    maniBuilder* builder = NULL;
    maniSkeletonSource source = {bones, kBones};
    size_t size = 0;
    CHECK(maniCreateBuilder(&def, &builder) == mani_success &&
              maniBuildSkeleton(builder, &source).result == mani_success &&
              maniBuilder_CopyBuilt(builder, s_skeletonFile, sizeof s_skeletonFile, &size) ==
                  mani_success &&
              maniOpenSkeleton(s_skeletonFile, size, &s_skeleton).result == mani_success,
          "the skeleton");
    maniDestroyBuilder(builder);
    for (int b = 0; b < kBones; ++b)
    {
        CHECK(maniSkeleton_FindBone(&s_skeleton, kList[b].name, (uint32_t)strlen(kList[b].name)) ==
                  (uint32_t)b,
              "the bones in order");
    }
    CHECK(maniInitPose(&s_skeleton, s_memory[0], sizeof s_memory[0], &s_single) == mani_success &&
              maniInitPose(&s_skeleton, s_memory[1], sizeof s_memory[1], &s_batch) == mani_success,
          "the poses");
}

// Both poses posed alike: every local turned at random by up to size,
// the root scaled by rootScale, the chest by chestScale.
static void Posed(double size, maniVec3 rootScale, maniVec3 chestScale)
{
    CHECK(maniPose_SetRest(s_single, &s_skeleton) == mani_success, "rest");
    for (uint32_t b = 0; b < kBones; ++b)
    {
        maniTransform t = maniPose_GetLocal(s_single, b);
        t.rotation = RandomTurn(size);
        t.scale = b == kRoot ? rootScale : b == kChest ? chestScale : t.scale;
        maniPose_SetLocal(s_single, b, t);
    }
    for (uint32_t b = 0; b < kBones; ++b)
    {
        maniPose_SetLocal(s_batch, b, maniPose_GetLocal(s_single, b));
    }
}

static maniTwoBoneSolve Chain(int which)
{
    static const uint32_t kChains[6][3] = {
        {kUpperArmL, kForearmL, kHandL}, {kUpperArmR, kForearmR, kHandR},
        {kThighL, kKneeL, kAnkleL},      {kThighR, kKneeR, kAnkleR},
        {kNeck, kHead, kHeadTop},        {kTail1, kTail2, kTail3},
    };
    return (maniTwoBoneSolve){.start = kChains[which][0],
                              .middle = kChains[which][1],
                              .end = kChains[which][2],
                              .soften = 1.0f,
                              .weight = 1.0f};
}

// Random settings around a model point, scaled by k.
static void Randomize(maniTwoBoneSolve* s, float k)
{
    s->goal = (maniVec3){Between(-1.2, 1.2) * k, Between(0.0, 2.0) * k, Between(-1.2, 1.2) * k};
    int pole = (int)(Random() * 4.0);
    s->pole = pole == 0 ? (maniVec3){0.0f, 0.0f, 0.0f}
                        : (maniVec3){Between(-1.0, 1.0), Between(-1.0, 1.0), Between(-1.0, 1.0)};
    int hinge = (int)(Random() * 3.0);
    s->hinge = hinge == 0 ? (maniVec3){0.0f, 0.0f, 0.0f}
               : hinge == 1
                   ? (maniVec3){1.0f, 0.0f, 0.0f}
                   : (maniVec3){Between(-1.0, 1.0), Between(-1.0, 1.0), Between(-1.0, 1.0)};
    s->twist = Random() < 0.3 ? Between(-1.0, 1.0) : 0.0f;
    s->soften = Random() < 0.4 ? Between(0.8, 1.0) : 1.0f;
    s->weight = Random() < 0.25 ? Between(0.0, 1.0) : 1.0f;
}

// The batch against single solves in order: every local and flag.
static bool Same(const maniTwoBoneSolve* solves, uint32_t count)
{
    bool singleReached[6] = {false};
    bool batchReached[6] = {false};
    bool ok = true;
    for (uint32_t i = 0; i < count; ++i)
    {
        ok = ok && maniPose_SolveTwoBone(s_single, &s_skeleton, &solves[i], &singleReached[i]) ==
                       mani_success;
    }
    ok = ok &&
         maniPose_SolveTwoBones(s_batch, &s_skeleton, solves, count, batchReached) == mani_success;
    for (uint32_t b = 0; b < kBones; ++b)
    {
        maniTransform x = maniPose_GetLocal(s_single, b);
        maniTransform y = maniPose_GetLocal(s_batch, b);
        ok = ok && memcmp(&x, &y, sizeof x) == 0;
    }
    return ok && memcmp(singleReached, batchReached, sizeof singleReached) == 0;
}

// 4,000 rounds of one to six chains in random order on random poses.
static void TestRandom(void)
{
    bool same = true;
    for (int round = 0; round < 4000; ++round)
    {
        Posed(0.6, (maniVec3){1.0f, 1.0f, 1.0f}, (maniVec3){1.0f, 1.0f, 1.0f});
        int order[6] = {0, 1, 2, 3, 4, 5};
        for (int i = 5; i > 0; --i)
        {
            int j = (int)(Random() * (double)(i + 1));
            int t = order[i];
            order[i] = order[j];
            order[j] = t;
        }
        uint32_t count = 1 + (uint32_t)(Random() * 6.0);
        maniTwoBoneSolve solves[6];
        for (uint32_t i = 0; i < count; ++i)
        {
            solves[i] = Chain(order[i]);
            Randomize(&solves[i], 1.0f);
        }
        same = same && Same(solves, count);
    }
    CHECK(same, "the single solves' bits for random chains");
}

// The lanes' edges: straight chains without a hinge or pole, a goal at
// the start, goals out of reach and folded, scaled and mirrored chests.
static void TestEdges(void)
{
    bool same = true;
    for (int round = 0; round < 400; ++round)
    {
        int kind = round % 5;
        maniVec3 chest = kind == 3   ? (maniVec3){1.0f, 2.0f, 0.5f}
                         : kind == 4 ? (maniVec3){-1.0f, 1.0f, 1.0f}
                                     : (maniVec3){1.0f, 1.0f, 1.0f};
        Posed(kind == 0 ? 0.0 : 0.5, (maniVec3){1.0f, 1.0f, 1.0f}, chest);
        maniTwoBoneSolve solves[6];
        for (uint32_t i = 0; i < 6; ++i)
        {
            solves[i] = Chain((int)i);
            Randomize(&solves[i], 1.0f);
            if (kind == 0)
            {
                solves[i].hinge = (maniVec3){0.0f, 0.0f, 0.0f};
                solves[i].pole = (maniVec3){0.0f, 0.0f, 0.0f};
            }
        }
        if (kind == 1)
        {
            // A goal at a start, one far out of reach, one at the middle.
            CHECK(maniPose_ComputeModel(s_single, &s_skeleton) == mani_success, "the model");
            solves[0].goal = maniPose_GetModelTransform(s_single, solves[0].start).translation;
            solves[1].goal = (maniVec3){40.0f, 0.0f, 0.0f};
            solves[2].goal = maniPose_GetModelTransform(s_single, solves[2].middle).translation;
        }
        same = same && Same(solves, 6);
    }
    CHECK(same, "the single solves' bits at the edges");
}

// The body scaled by 2^-80 and 2^80: lengths whose squares leave the
// lanes' range, solved lane by lane by the scalar code.
static void TestFarScales(void)
{
    bool same = true;
    const float scales[2] = {0x1p-80f, 0x1p80f};
    for (int round = 0; round < 200; ++round)
    {
        float k = scales[round % 2];
        Posed(0.5, (maniVec3){k, k, k}, (maniVec3){1.0f, 1.0f, 1.0f});
        maniTwoBoneSolve solves[6];
        for (uint32_t i = 0; i < 6; ++i)
        {
            solves[i] = Chain((int)i);
            Randomize(&solves[i], k);
        }
        same = same && Same(solves, 6);
    }
    CHECK(same, "the single solves' bits at far scales");
}

static void TestRefusals(void)
{
    Posed(0.5, (maniVec3){1.0f, 1.0f, 1.0f}, (maniVec3){1.0f, 1.0f, 1.0f});
    uint8_t before[sizeof s_memory[1]];
    memcpy(before, s_memory[1], sizeof before);
    maniTwoBoneSolve solves[3] = {Chain(0), Chain(2), Chain(0)};
    CHECK(maniPose_SolveTwoBones(s_batch, &s_skeleton, solves, 3, NULL) == mani_errorInvalid,
          "a chain twice");
    // A chain from the clavicle turns the upper arm, the arm chain's
    // start.
    solves[2] = (maniTwoBoneSolve){.start = kClavicleL,
                                   .middle = kUpperArmL,
                                   .end = kForearmL,
                                   .soften = 1.0f,
                                   .weight = 1.0f};
    CHECK(maniPose_SolveTwoBones(s_batch, &s_skeleton, solves, 3, NULL) == mani_errorInvalid,
          "a chain turning a bone on another's root path");
    // The spine above every chain.
    solves[2] = (maniTwoBoneSolve){
        .start = kPelvis, .middle = kSpine, .end = kChest, .soften = 1.0f, .weight = 1.0f};
    CHECK(maniPose_SolveTwoBones(s_batch, &s_skeleton, solves, 3, NULL) == mani_errorInvalid,
          "a chain above the others");
    solves[2] = Chain(4);
    solves[2].weight = 2.0f;
    CHECK(maniPose_SolveTwoBones(s_batch, &s_skeleton, solves, 3, NULL) == mani_errorInvalid,
          "a solve the single solve refuses");
    CHECK(maniPose_SolveTwoBones(s_batch, &s_skeleton, NULL, 2, NULL) == mani_errorInvalid &&
              maniPose_SolveTwoBones(NULL, &s_skeleton, solves, 1, NULL) == mani_errorInvalid &&
              maniPose_SolveTwoBones(s_batch, NULL, solves, 1, NULL) == mani_errorInvalid,
          "NULL arguments");
    CHECK(memcmp(before, s_memory[1], sizeof before) == 0, "nothing written when refused");
    CHECK(maniPose_SolveTwoBones(s_batch, &s_skeleton, NULL, 0, NULL) == mani_success &&
              memcmp(before, s_memory[1], sizeof before) == 0,
          "no solves, nothing written");
}

int main(void)
{
    Setup();
    TestRandom();
    TestEdges();
    TestFarScales();
    TestRefusals();
    return s_failures == 0 ? 0 : 1;
}
