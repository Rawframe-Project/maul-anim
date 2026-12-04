// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The batched aim against single aims one after another, every local's
// bits and every reached flag compared, on a body with two arms, two
// legs, a neck and a tail: random poses, goals, poles, forwards, offsets,
// ups, twists, cones and weights, one to six aims in any order (a second
// group of four reusing the first's root path), aims at one bone and at
// chains of bones; goals at the bone, nearer than its offset and far
// away; scaled and mirrored parents and a scaled aiming bone; the body
// scaled by 2^-80 and 2^80, whose lengths the lanes leave to the scalar
// code; the refusals, with nothing written; aims under two roots.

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

// An aim of slot which: its aiming bone alone, or with its chain above.
static maniAimSolve Aim(int which, bool chain)
{
    static const uint32_t kChains[6][3] = {
        {kChest, kNeck, kHead},          {kUpperArmL, kForearmL, kHandL},
        {kUpperArmR, kForearmR, kHandR}, {kThighL, kKneeL, kAnkleL},
        {kThighR, kKneeR, kAnkleR},      {kTail1, kTail2, kTail3},
    };
    maniAimSolve s = {.count = 1, .forward = {0.0f, 1.0f, 0.0f}, .weight = 1.0f};
    s.bones[0] = kChains[which][2];
    s.shares[0] = 1.0f;
    if (chain)
    {
        // The head's chain starts at the neck, below the chest the arms
        // hang from.
        uint32_t first = which == 0 ? 1u : 0u;
        s.count = 3 - first;
        for (uint32_t k = 0; k < s.count; ++k)
        {
            s.bones[k] = kChains[which][first + k];
            s.shares[k] = 0.5f + (float)k;
        }
    }
    return s;
}

static maniVec3 RandomVec(double size)
{
    return (maniVec3){Between(-size, size), Between(-size, size), Between(-size, size)};
}

// A random direction of length 1 within the check's thousandth.
static maniVec3 RandomUnit(void)
{
    double x = 2.0 * Random() - 1.0;
    double y = 2.0 * Random() - 1.0;
    double z = 2.0 * Random() - 1.0;
    double l = sqrt(x * x + y * y + z * z);
    if (l < 0.1)
    {
        return (maniVec3){0.0f, 0.0f, 1.0f};
    }
    return (maniVec3){(float)(x / l), (float)(y / l), (float)(z / l)};
}

// Random settings around a model point, scaled by k; a chain of bones
// for about one aim in five.
static maniAimSolve Randomized(int which, float k)
{
    maniAimSolve s = Aim(which, Random() < 0.2);
    s.goal = (maniVec3){Between(-1.5, 1.5) * k, Between(-0.5, 2.5) * k, Between(-1.5, 1.5) * k};
    s.pole = Random() < 0.3 ? (maniVec3){0.0f, 0.0f, 0.0f} : RandomVec(1.0);
    s.forward = RandomUnit();
    s.offset = Random() < 0.4 ? (maniVec3){0.0f, 0.0f, 0.0f} : RandomVec(0.1 * (double)k);
    s.up = Random() < 0.3 ? (maniVec3){0.0f, 0.0f, 0.0f} : RandomUnit();
    s.twist = Random() < 0.3 ? Between(-1.0, 1.0) : 0.0f;
    s.cone = Random() < 0.15 ? Between(0.1, 2.0) : 0.0f;
    s.weight = Random() < 0.25 ? Between(0.0, 1.0) : 1.0f;
    return s;
}

// The batch against single aims in order: every local and flag.
static bool Same(const maniAimSolve* solves, uint32_t count)
{
    bool singleReached[6] = {false};
    bool batchReached[6] = {false};
    bool ok = true;
    for (uint32_t i = 0; i < count; ++i)
    {
        ok = ok && maniPose_SolveAim(s_single, &s_skeleton, &solves[i], &singleReached[i]) ==
                       mani_success;
    }
    ok =
        ok && maniPose_SolveAims(s_batch, &s_skeleton, solves, count, batchReached) == mani_success;
    for (uint32_t b = 0; b < kBones; ++b)
    {
        maniTransform x = maniPose_GetLocal(s_single, b);
        maniTransform y = maniPose_GetLocal(s_batch, b);
        ok = ok && memcmp(&x, &y, sizeof x) == 0;
    }
    return ok && memcmp(singleReached, batchReached, sizeof singleReached) == 0;
}

static void Shuffled(int order[6])
{
    for (int i = 0; i < 6; ++i)
    {
        order[i] = i;
    }
    for (int i = 5; i > 0; --i)
    {
        int j = (int)(Random() * (double)(i + 1));
        int t = order[i];
        order[i] = order[j];
        order[j] = t;
    }
}

// 4,000 rounds of one to six aims in random order on random poses.
static void TestRandom(void)
{
    bool same = true;
    for (int round = 0; round < 4000; ++round)
    {
        Posed(0.6, (maniVec3){1.0f, 1.0f, 1.0f}, (maniVec3){1.0f, 1.0f, 1.0f});
        int order[6];
        Shuffled(order);
        uint32_t count = 1 + (uint32_t)(Random() * 6.0);
        maniAimSolve solves[6];
        for (uint32_t i = 0; i < count; ++i)
        {
            solves[i] = Randomized(order[i], 1.0f);
        }
        same = same && Same(solves, count);
    }
    CHECK(same, "the single aims' bits for random aims");
}

// The lanes' edges: a goal at the aiming bone, one nearer than the
// offset lies from the forward line, one far away and one past 2^24, an
// offset far along the forward;
// scaled and mirrored chests; a scaled aiming bone; no pole and no up.
static void TestEdges(void)
{
    bool same = true;
    for (int round = 0; round < 500; ++round)
    {
        int kind = round % 5;
        maniVec3 chest = kind == 2   ? (maniVec3){1.0f, 2.0f, 0.5f}
                         : kind == 3 ? (maniVec3){-1.0f, 1.0f, 1.0f}
                                     : (maniVec3){1.0f, 1.0f, 1.0f};
        Posed(0.5, (maniVec3){1.0f, 1.0f, 1.0f}, chest);
        maniAimSolve solves[6];
        for (int i = 0; i < 6; ++i)
        {
            solves[i] = Randomized(i, 1.0f);
            solves[i].cone = 0.0f;
        }
        if (kind == 0)
        {
            CHECK(maniPose_ComputeModel(s_single, &s_skeleton) == mani_success, "the model");
            uint32_t last = solves[0].bones[solves[0].count - 1];
            solves[0].goal = maniPose_GetModelTransform(s_single, last).translation;
            // The goal 0.05 from the hand, its offset 0.5 aside.
            last = solves[1].bones[solves[1].count - 1];
            maniVec3 hand = maniPose_GetModelTransform(s_single, last).translation;
            solves[1].goal = (maniVec3){hand.x + 0.05f, hand.y, hand.z};
            solves[1].offset = (maniVec3){0.5f, 0.0f, 0.0f};
            solves[2].goal = (maniVec3){4000.0f, -3000.0f, 1000.0f};
            solves[3].goal = (maniVec3){0x1p30f, 0x1p29f, -0x1p28f};
            solves[4].pole = (maniVec3){0.0f, 0.0f, 0.0f};
            // An offset point 2^70 along the forward, which maniIkRescale
            // brings near unit size before its squares are taken.
            maniVec3 f = solves[4].forward;
            solves[4].offset = (maniVec3){f.x * 0x1p70f + 0.25f, f.y * 0x1p70f, f.z * 0x1p70f};
            solves[5].up = (maniVec3){0.0f, 0.0f, 0.0f};
        }
        if (kind == 4)
        {
            maniTransform hand = maniPose_GetLocal(s_single, kHandL);
            hand.scale = (maniVec3){1.5f, 1.0f, 0.75f};
            maniPose_SetLocal(s_single, kHandL, hand);
            maniPose_SetLocal(s_batch, kHandL, hand);
        }
        same = same && Same(solves, 6);
    }
    CHECK(same, "the single aims' bits at the edges");
}

// Translations scaled by 2^-80 and 2^80 under unscaled frames: lengths
// whose squares leave the lanes' range, solved lane by lane by the
// scalar code; the body scaled by a scaled root, solved by it whole.
static void TestFarScales(void)
{
    bool same = true;
    const float scales[2] = {0x1p-80f, 0x1p80f};
    for (int round = 0; round < 400; ++round)
    {
        float k = scales[round % 2];
        bool scaledRoot = round % 4 >= 2;
        float rootScale = scaledRoot ? k : 1.0f;
        Posed(0.5, (maniVec3){rootScale, rootScale, rootScale}, (maniVec3){1.0f, 1.0f, 1.0f});
        for (uint32_t b = 0; !scaledRoot && b < kBones; ++b)
        {
            maniTransform t = maniPose_GetLocal(s_single, b);
            t.translation =
                (maniVec3){t.translation.x * k, t.translation.y * k, t.translation.z * k};
            maniPose_SetLocal(s_single, b, t);
            maniPose_SetLocal(s_batch, b, t);
        }
        maniAimSolve solves[6];
        for (int i = 0; i < 6; ++i)
        {
            solves[i] = Randomized(i, k);
        }
        same = same && Same(solves, 6);
    }
    CHECK(same, "the single aims' bits at far scales");
}

static void TestRefusals(void)
{
    Posed(0.5, (maniVec3){1.0f, 1.0f, 1.0f}, (maniVec3){1.0f, 1.0f, 1.0f});
    uint8_t before[sizeof s_memory[1]];
    memcpy(before, s_memory[1], sizeof before);
    maniAimSolve solves[3] = {Aim(0, false), Aim(1, false), Aim(0, false)};
    CHECK(maniPose_SolveAims(s_batch, &s_skeleton, solves, 3, NULL) == mani_errorInvalid,
          "an aim twice");
    // The neck, on the head's root path.
    solves[2] = Aim(0, true);
    solves[0] = Aim(3, false);
    solves[1] = Aim(0, false);
    CHECK(maniPose_SolveAims(s_batch, &s_skeleton, solves, 3, NULL) == mani_errorInvalid,
          "an aim turning a bone on another's root path");
    // The chest above the arms.
    solves[0] = Aim(1, false);
    solves[1] = Aim(2, false);
    solves[2] = (maniAimSolve){.bones = {kChest},
                               .shares = {1.0f},
                               .count = 1,
                               .forward = {0.0f, 1.0f, 0.0f},
                               .weight = 1.0f};
    CHECK(maniPose_SolveAims(s_batch, &s_skeleton, solves, 3, NULL) == mani_errorInvalid,
          "an aim above the others");
    solves[2] = Aim(5, false);
    solves[2].weight = 2.0f;
    CHECK(maniPose_SolveAims(s_batch, &s_skeleton, solves, 3, NULL) == mani_errorInvalid,
          "an aim the single aim refuses");
    solves[2].weight = 1.0f;
    solves[2].count = MANI_MAX_AIM_BONES + 1;
    CHECK(maniPose_SolveAims(s_batch, &s_skeleton, solves, 3, NULL) == mani_errorLimit,
          "an aim of too many bones");
    solves[2].count = 0;
    CHECK(maniPose_SolveAims(s_batch, &s_skeleton, solves, 3, NULL) == mani_errorInvalid,
          "an aim of no bones");
    solves[2] = Aim(5, false);
    CHECK(maniPose_SolveAims(s_batch, &s_skeleton, NULL, 2, NULL) == mani_errorInvalid &&
              maniPose_SolveAims(NULL, &s_skeleton, solves, 1, NULL) == mani_errorInvalid &&
              maniPose_SolveAims(s_batch, NULL, solves, 1, NULL) == mani_errorInvalid,
          "NULL arguments");
    CHECK(memcmp(before, s_memory[1], sizeof before) == 0, "nothing written when refused");
    CHECK(maniPose_SolveAims(s_batch, &s_skeleton, NULL, 0, NULL) == mani_success &&
              memcmp(before, s_memory[1], sizeof before) == 0,
          "no aims, nothing written");
    CHECK(maniPose_SolveAims(s_batch, &s_skeleton, solves, 3, NULL) == mani_success,
          "the arms and the tail aimed together");
}

// Two roots, so the aims' paths share no bone: aims under each root, at
// a root's child and at a root, in every order; random poses, the
// single aims' bits.
static void TestRoots(void)
{
    // a0 -> a1 -> a2, b0 -> b1.
    static const char* const kNames[5] = {"a0", "a1", "a2", "b0", "b1"};
    static const int kParents[5] = {-1, 0, 1, -1, 3};
    static _Alignas(16) uint8_t file[2048];
    static _Alignas(MANI_POSE_ALIGNMENT) uint8_t memory[2][2048];
    maniBoneSource bones[5];
    for (int b = 0; b < 5; ++b)
    {
        bones[b] = (maniBoneSource){
            kNames[b],
            2,
            kParents[b],
            {{0.1f * (float)b, 0.3f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}};
    }
    maniBuilderDef def = maniDefaultBuilderDef();
    maniBuilder* builder = NULL;
    maniSkeletonSource source = {bones, 5};
    size_t size = 0;
    maniSkeleton skeleton;
    maniPose* single = NULL;
    maniPose* batch = NULL;
    bool made = maniCreateBuilder(&def, &builder) == mani_success &&
                maniBuildSkeleton(builder, &source).result == mani_success &&
                maniBuilder_CopyBuilt(builder, file, sizeof file, &size) == mani_success &&
                maniOpenSkeleton(file, size, &skeleton).result == mani_success &&
                maniInitPose(&skeleton, memory[0], sizeof memory[0], &single) == mani_success &&
                maniInitPose(&skeleton, memory[1], sizeof memory[1], &batch) == mani_success;
    maniDestroyBuilder(builder);
    CHECK(made, "a skeleton of two roots");
    if (!made)
    {
        return;
    }
    // Bones by the order kNames gives them; each set aims at bones none
    // of the others' paths hold.
    static const uint32_t kSets[4][4] = {{2, 4, 0, 0}, {4, 2, 0, 0}, {1, 4, 0, 0}, {2, 3, 0, 0}};
    static const uint32_t kCounts[4] = {2, 2, 2, 2};
    bool same = true;
    for (int round = 0; round < 400; ++round)
    {
        int set = round % 4;
        uint32_t ids[4];
        for (uint32_t k = 0; k < kCounts[set]; ++k)
        {
            ids[k] = maniSkeleton_FindBone(&skeleton, kNames[kSets[set][k]], 2);
        }
        for (uint32_t b = 0; b < 5; ++b)
        {
            maniTransform t = maniPose_GetLocal(single, b);
            t.rotation = RandomTurn(0.8);
            maniPose_SetLocal(single, b, t);
            maniPose_SetLocal(batch, b, t);
        }
        maniAimSolve solves[4];
        bool singleReached[4] = {false};
        bool batchReached[4] = {false};
        for (uint32_t k = 0; k < kCounts[set]; ++k)
        {
            solves[k] = (maniAimSolve){.count = 1,
                                       .forward = RandomUnit(),
                                       .goal = RandomVec(1.0),
                                       .up = RandomUnit(),
                                       .weight = 1.0f};
            solves[k].bones[0] = ids[k];
            solves[k].shares[0] = 1.0f;
            same = same && maniPose_SolveAim(single, &skeleton, &solves[k], &singleReached[k]) ==
                               mani_success;
        }
        same = same && maniPose_SolveAims(batch, &skeleton, solves, kCounts[set], batchReached) ==
                           mani_success;
        for (uint32_t b = 0; b < 5; ++b)
        {
            maniTransform x = maniPose_GetLocal(single, b);
            maniTransform y = maniPose_GetLocal(batch, b);
            same = same && memcmp(&x, &y, sizeof x) == 0;
        }
        same = same && memcmp(singleReached, batchReached, sizeof singleReached) == 0;
    }
    CHECK(same, "the single aims' bits under two roots");
}

int main(void)
{
    Setup();
    TestRandom();
    TestEdges();
    TestFarScales();
    TestRefusals();
    TestRoots();
    return s_failures == 0 ? 0 : 1;
}
