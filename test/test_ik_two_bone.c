// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Two-bone inverse kinematics on a leg: hip, knee, a shin
// twist bone and the ankle (the end two bones below the middle). Goals
// within reach are reached with the bones' lengths kept and the knee
// toward the pole; a goal out of reach straightens the leg toward it,
// softening keeps it short of full extension; a solve on its own result
// changes nothing; a pole swept across the goal line moves the knee
// continuously; weight 0 changes nothing; a goal at the hip turns
// nothing there; the hinge given or the bend plane's alike, a short
// hinge as a unit one; a mirrored
// parent; the same turns at any power-of-two scale; goals within reach
// met to 2^-21 of the leg's length against a binary64 reference; the
// refusals.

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
#include <stdio.h>
#include <string.h>

enum
{
    kRoot,
    kHip,
    kKnee,
    kShin,
    kAnkle,
    kBones,
};

// The pinned solves' locals; computed by the scalar code.
#define PINNED_TWO_BONE_HASH 0x4036bf90188812f3ull

static _Alignas(16) uint8_t s_skeletonFile[4096];
static _Alignas(MANI_POSE_ALIGNMENT) uint8_t s_memory[2][4096];
static maniSkeleton s_skeleton;
static maniPose* s_pose;
static maniPose* s_other;
static uint32_t s_bone[kBones];

static maniQuat Turn(maniVec3 axis, float angle)
{
    float s = sinf(0.5f * angle);
    return (maniQuat){axis.x * s, axis.y * s, axis.z * s, cosf(0.5f * angle)};
}

static float Distance(maniVec3 a, maniVec3 b)
{
    float x = a.x - b.x;
    float y = a.y - b.y;
    float z = a.z - b.z;
    return sqrtf(x * x + y * y + z * z);
}

static maniVec3 At(maniPose* pose, int bone)
{
    CHECK(maniPose_ComputeModel(pose, &s_skeleton) == mani_success, "the model");
    maniAffine m = maniPose_GetModel(pose, s_bone[bone]);
    return (maniVec3){m.m[9], m.m[10], m.m[11]};
}

static void Setup(void)
{
    const maniBoneSource bones[kBones] = {
        {"root", 4, -1, {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
        {"hip", 3, 0, {{0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
        {"knee", 4, 1, {{0.0f, -0.5f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
        {"shin", 4, 2, {{0.0f, -0.2f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
        {"ankle", 5, 3, {{0.0f, -0.25f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}}};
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
    const char* names[kBones] = {"root", "hip", "knee", "shin", "ankle"};
    for (int b = 0; b < kBones; ++b)
    {
        s_bone[b] = maniSkeleton_FindBone(&s_skeleton, names[b], (uint32_t)strlen(names[b]));
    }
    CHECK(maniInitPose(&s_skeleton, s_memory[0], sizeof s_memory[0], &s_pose) == mani_success &&
              maniInitPose(&s_skeleton, s_memory[1], sizeof s_memory[1], &s_other) == mani_success,
          "the poses");
}

// The leg at rest with the knee bent forward (about x) by bend and the
// hip turned about y by turn.
static void Bent(maniPose* pose, float bend, float turn)
{
    CHECK(maniPose_SetRest(pose, &s_skeleton) == mani_success, "rest");
    maniTransform knee = maniPose_GetLocal(pose, s_bone[kKnee]);
    knee.rotation = Turn((maniVec3){1.0f, 0.0f, 0.0f}, bend);
    maniPose_SetLocal(pose, s_bone[kKnee], knee);
    maniTransform hip = maniPose_GetLocal(pose, s_bone[kHip]);
    hip.rotation = Turn((maniVec3){0.0f, 1.0f, 0.0f}, turn);
    maniPose_SetLocal(pose, s_bone[kHip], hip);
}

static maniTwoBoneSolve Solve(maniVec3 goal, maniVec3 pole)
{
    return (maniTwoBoneSolve){.start = s_bone[kHip],
                              .middle = s_bone[kKnee],
                              .end = s_bone[kAnkle],
                              .goal = goal,
                              .pole = pole,
                              .soften = 1.0f,
                              .weight = 1.0f};
}

static void TestReach(void)
{
    // Goals around the hip within reach (0.05 to 0.95 away), the knee
    // toward a pole ahead (+z).
    const maniVec3 goals[4] = {
        {0.1f, 0.3f, 0.2f}, {-0.3f, 0.6f, 0.4f}, {0.0f, 0.2f, 0.0f}, {0.5f, 0.9f, -0.2f}};
    bool reached = true;
    bool kept = true;
    bool toward = true;
    for (int k = 0; k < 4; ++k)
    {
        Bent(s_pose, 0.4f, 0.3f);
        maniTwoBoneSolve solve = Solve(goals[k], (maniVec3){0.0f, 0.0f, 1.0f});
        bool r = false;
        CHECK(maniPose_SolveTwoBone(s_pose, &s_skeleton, &solve, &r) == mani_success, "solved");
        maniVec3 hip = At(s_pose, kHip);
        maniVec3 knee = At(s_pose, kKnee);
        maniVec3 ankle = At(s_pose, kAnkle);
        reached = reached && r && Distance(ankle, goals[k]) < 1e-5f;
        kept = kept && fabsf(Distance(hip, knee) - 0.5f) < 1e-5f &&
               fabsf(Distance(knee, ankle) - 0.45f) < 1e-5f;
        // The knee off the hip-to-goal line toward the pole's side.
        maniVec3 u = {goals[k].x - hip.x, goals[k].y - hip.y, goals[k].z - hip.z};
        float l = sqrtf(u.x * u.x + u.y * u.y + u.z * u.z);
        maniVec3 d = {knee.x - hip.x, knee.y - hip.y, knee.z - hip.z};
        float along = (d.x * u.x + d.y * u.y + d.z * u.z) / (l * l);
        float off = d.z - along * u.z;
        toward = toward && off > 0.0f;
    }
    CHECK(reached, "goals within reach reached");
    CHECK(kept, "the bones' lengths kept");
    CHECK(toward, "the knee toward the pole");
}

static void TestSides(void)
{
    // The knee bent forward, poles to the side and behind: the bend turns
    // to them; a knee folded nearly shut opened past a right angle.
    const maniVec3 poles[3] = {{1.0f, 0.0f, 0.0f}, {-1.0f, 0.0f, 0.2f}, {0.1f, 0.0f, -1.0f}};
    maniVec3 goal = {0.05f, 0.45f, 0.05f};
    bool toward = true;
    for (int k = 0; k < 3; ++k)
    {
        Bent(s_pose, 0.4f, 0.0f);
        maniTwoBoneSolve solve = Solve(goal, poles[k]);
        CHECK(maniPose_SolveTwoBone(s_pose, &s_skeleton, &solve, NULL) == mani_success, "solved");
        maniVec3 hip = At(s_pose, kHip);
        maniVec3 knee = At(s_pose, kKnee);
        maniVec3 u = {goal.x - hip.x, goal.y - hip.y, goal.z - hip.z};
        float l = u.x * u.x + u.y * u.y + u.z * u.z;
        maniVec3 d = {knee.x - hip.x, knee.y - hip.y, knee.z - hip.z};
        float along = (d.x * u.x + d.y * u.y + d.z * u.z) / l;
        maniVec3 off = {d.x - along * u.x, d.y - along * u.y, d.z - along * u.z};
        toward = toward && off.x * poles[k].x + off.y * poles[k].y + off.z * poles[k].z > 0.0f &&
                 Distance(At(s_pose, kAnkle), goal) < 1e-5f;
    }
    CHECK(toward, "the bend turned to a pole aside or behind");
    Bent(s_pose, 2.8f, 0.0f);
    goal = (maniVec3){0.0f, 0.15f, 0.2f};
    maniTwoBoneSolve solve = Solve(goal, (maniVec3){0.0f, 0.0f, 1.0f});
    bool r = false;
    CHECK(maniPose_SolveTwoBone(s_pose, &s_skeleton, &solve, &r) == mani_success && r &&
              Distance(At(s_pose, kAnkle), goal) < 1e-5f,
          "a folded knee opened past a right angle");
    // Closer than the bones' difference (0.05): folded, not reached.
    Bent(s_pose, 0.4f, 0.0f);
    solve = Solve((maniVec3){0.0f, 0.98f, 0.0f}, (maniVec3){0.0f, 0.0f, 1.0f});
    r = true;
    CHECK(maniPose_SolveTwoBone(s_pose, &s_skeleton, &solve, &r) == mani_success && !r,
          "a goal inside the bones' difference not reached");
}

static void TestOutOfReach(void)
{
    // 2 m away: straight toward it, not reached; softened, short of it.
    maniVec3 goal = {0.0f, -1.0f, 1.0f};
    Bent(s_pose, 0.4f, 0.0f);
    maniTwoBoneSolve solve = Solve(goal, (maniVec3){0.0f, 0.0f, 1.0f});
    bool r = true;
    CHECK(maniPose_SolveTwoBone(s_pose, &s_skeleton, &solve, &r) == mani_success && !r,
          "out of reach");
    maniVec3 hip = At(s_pose, kHip);
    maniVec3 ankle = At(s_pose, kAnkle);
    float straight = Distance(hip, ankle);
    maniVec3 u = {goal.x - hip.x, goal.y - hip.y, goal.z - hip.z};
    maniVec3 d = {ankle.x - hip.x, ankle.y - hip.y, ankle.z - hip.z};
    float cosine = (u.x * d.x + u.y * d.y + u.z * d.z) / (straight * Distance(goal, hip));
    CHECK(fabsf(straight - 0.95f) < 1e-5f && cosine > 1.0f - 1e-6f, "straight toward the goal");
    Bent(s_pose, 0.4f, 0.0f);
    solve.soften = 0.8f;
    goal = (maniVec3){0.0f, 0.1f, 0.0f};
    solve.goal = goal;
    CHECK(maniPose_SolveTwoBone(s_pose, &s_skeleton, &solve, &r) == mani_success && !r, "softened");
    float softened = Distance(At(s_pose, kHip), At(s_pose, kAnkle));
    CHECK(softened > 0.8f * 0.95f && softened < 0.9f, "short of the goal, past the soft start");
}

static void TestIdempotent(void)
{
    Bent(s_pose, 0.4f, 0.3f);
    maniTwoBoneSolve solve = Solve((maniVec3){0.2f, 0.4f, 0.3f}, (maniVec3){0.3f, 0.0f, 1.0f});
    solve.twist = 0.0f;
    CHECK(maniPose_SolveTwoBone(s_pose, &s_skeleton, &solve, NULL) == mani_success, "once");
    maniTransform hip = maniPose_GetLocal(s_pose, s_bone[kHip]);
    maniTransform knee = maniPose_GetLocal(s_pose, s_bone[kKnee]);
    CHECK(maniPose_SolveTwoBone(s_pose, &s_skeleton, &solve, NULL) == mani_success, "twice");
    maniTransform hip2 = maniPose_GetLocal(s_pose, s_bone[kHip]);
    maniTransform knee2 = maniPose_GetLocal(s_pose, s_bone[kKnee]);
    float apart =
        fabsf(hip.rotation.x - hip2.rotation.x) + fabsf(hip.rotation.y - hip2.rotation.y) +
        fabsf(hip.rotation.z - hip2.rotation.z) + fabsf(hip.rotation.w - hip2.rotation.w) +
        fabsf(knee.rotation.x - knee2.rotation.x) + fabsf(knee.rotation.w - knee2.rotation.w);
    CHECK(apart < 1e-5f, "a solve on its own result changes nothing");
}

static void TestPoleSweep(void)
{
    // The pole swept through the hip-to-goal line: the knee moves in
    // small steps throughout.
    maniVec3 goal = {0.0f, 0.4f, 0.1f};
    float worst = 0.0f;
    maniVec3 last = {0.0f, 0.0f, 0.0f};
    for (int i = 0; i <= 400; ++i)
    {
        float x = -1.0f + (float)i / 200.0f;
        Bent(s_pose, 0.4f, 0.0f);
        // The line from the hip runs (0, -0.6, 0.1); the pole crosses it.
        maniTwoBoneSolve solve = Solve(goal, (maniVec3){x * 0.1f, -0.6f, 0.1f + x * 0.02f});
        CHECK(maniPose_SolveTwoBone(s_pose, &s_skeleton, &solve, NULL) == mani_success, "swept");
        maniVec3 knee = At(s_pose, kKnee);
        if (i > 0)
        {
            float step = Distance(knee, last);
            worst = step > worst ? step : worst;
        }
        last = knee;
    }
    CHECK(worst < 0.02f, "the knee continuous through the pole's line");
}

static void TestEdges(void)
{
    // Weight 0: nothing turns.
    Bent(s_pose, 0.4f, 0.3f);
    Bent(s_other, 0.4f, 0.3f);
    maniTwoBoneSolve solve = Solve((maniVec3){0.3f, 0.2f, 0.2f}, (maniVec3){0.0f, 0.0f, 1.0f});
    solve.weight = 0.0f;
    bool r = true;
    CHECK(maniPose_SolveTwoBone(s_pose, &s_skeleton, &solve, &r) == mani_success && !r, "weight 0");
    maniTransform a = maniPose_GetLocal(s_pose, s_bone[kHip]);
    maniTransform b = maniPose_GetLocal(s_other, s_bone[kHip]);
    CHECK(fabsf(a.rotation.x - b.rotation.x) + fabsf(a.rotation.y - b.rotation.y) < 1e-6f,
          "nothing turned at weight 0");
    // A goal at the hip: the hip keeps its turn, the knee folds.
    Bent(s_pose, 0.4f, 0.3f);
    solve = Solve((maniVec3){0.0f, 1.0f, 0.0f}, (maniVec3){0.0f, 0.0f, 1.0f});
    CHECK(maniPose_SolveTwoBone(s_pose, &s_skeleton, &solve, NULL) == mani_success, "at the hip");
    a = maniPose_GetLocal(s_pose, s_bone[kHip]);
    CHECK(fabsf(a.rotation.y - b.rotation.y) < 1e-6f && fabsf(a.rotation.w - b.rotation.w) < 1e-6f,
          "the hip unturned for a goal at it");
    // The hinge given as the knee's x, the bend plane's: alike.
    Bent(s_pose, 0.4f, 0.3f);
    Bent(s_other, 0.4f, 0.3f);
    solve = Solve((maniVec3){0.1f, 0.3f, 0.2f}, (maniVec3){0.0f, 0.0f, 1.0f});
    maniTwoBoneSolve hinged = solve;
    hinged.hinge = (maniVec3){-1.0f, 0.0f, 0.0f};
    CHECK(maniPose_SolveTwoBone(s_pose, &s_skeleton, &solve, NULL) == mani_success &&
              maniPose_SolveTwoBone(s_other, &s_skeleton, &hinged, NULL) == mani_success,
          "with and without the hinge");
    CHECK(Distance(At(s_pose, kKnee), At(s_other, kKnee)) < 1e-5f, "the hinge as the bend plane's");
    // A hinge 2^-80 long acts as the unit hinge, bit for bit, off the
    // bend plane so that taking it as none would show.
    Bent(s_pose, 0.4f, 0.3f);
    Bent(s_other, 0.4f, 0.3f);
    maniTwoBoneSolve unit = solve;
    unit.hinge = (maniVec3){-0.8f, 0.0f, 0.6f};
    maniTwoBoneSolve shorter = solve;
    shorter.hinge = (maniVec3){-0.8f * 0x1p-80f, 0.0f, 0.6f * 0x1p-80f};
    CHECK(maniPose_SolveTwoBone(s_pose, &s_skeleton, &unit, NULL) == mani_success &&
              maniPose_SolveTwoBone(s_other, &s_skeleton, &shorter, NULL) == mani_success,
          "with either hinge");
    maniQuat knees[2] = {maniPose_GetLocal(s_pose, s_bone[kKnee]).rotation,
                         maniPose_GetLocal(s_other, s_bone[kKnee]).rotation};
    CHECK(memcmp(&knees[0], &knees[1], sizeof knees[0]) == 0, "a short hinge as the unit hinge");
    // A straight leg without hinge or pole still bends to reach.
    Bent(s_pose, 0.0f, 0.0f);
    solve = Solve((maniVec3){0.0f, 0.4f, 0.0f}, (maniVec3){0.0f, 0.0f, 0.0f});
    CHECK(maniPose_SolveTwoBone(s_pose, &s_skeleton, &solve, &r) == mani_success && r &&
              Distance(At(s_pose, kAnkle), solve.goal) < 1e-5f,
          "a straight leg bends to reach");
}

static void TestTwistAndMirror(void)
{
    // A twist turns the knee about the hip-to-goal line by its angle.
    maniVec3 goal = {0.2f, 0.4f, 0.1f};
    Bent(s_pose, 0.4f, 0.3f);
    Bent(s_other, 0.4f, 0.3f);
    maniTwoBoneSolve solve = Solve(goal, (maniVec3){0.0f, 0.0f, 1.0f});
    maniTwoBoneSolve twisted = solve;
    twisted.twist = 0.7f;
    CHECK(maniPose_SolveTwoBone(s_pose, &s_skeleton, &solve, NULL) == mani_success &&
              maniPose_SolveTwoBone(s_other, &s_skeleton, &twisted, NULL) == mani_success,
          "twisted and not");
    maniVec3 hip = At(s_pose, kHip);
    maniVec3 u = {goal.x - hip.x, goal.y - hip.y, goal.z - hip.z};
    float l = sqrtf(u.x * u.x + u.y * u.y + u.z * u.z);
    u = (maniVec3){u.x / l, u.y / l, u.z / l};
    maniVec3 k = At(s_pose, kKnee);
    maniVec3 d = {k.x - hip.x, k.y - hip.y, k.z - hip.z};
    // d turned by 0.7 about u (Rodrigues).
    float c = cosf(0.7f);
    float sn = sinf(0.7f);
    float dot = d.x * u.x + d.y * u.y + d.z * u.z;
    maniVec3 cross = {u.y * d.z - u.z * d.y, u.z * d.x - u.x * d.z, u.x * d.y - u.y * d.x};
    maniVec3 turned = {hip.x + d.x * c + cross.x * sn + u.x * dot * (1.0f - c),
                       hip.y + d.y * c + cross.y * sn + u.y * dot * (1.0f - c),
                       hip.z + d.z * c + cross.z * sn + u.z * dot * (1.0f - c)};
    CHECK(Distance(At(s_other, kKnee), turned) < 1e-5f &&
              Distance(At(s_other, kAnkle), goal) < 1e-5f,
          "the twist turns the bend about the goal line");
    // Under a root mirrored through x the goal is still reached, the
    // knee toward the pole.
    Bent(s_pose, 0.4f, 0.3f);
    maniTransform root = maniPose_GetLocal(s_pose, s_bone[kRoot]);
    root.scale = (maniVec3){-1.0f, 1.0f, 1.0f};
    root.rotation = Turn((maniVec3){0.0f, 0.0f, 1.0f}, 0.2f);
    maniPose_SetLocal(s_pose, s_bone[kRoot], root);
    goal = (maniVec3){0.3f, 0.5f, 0.2f};
    solve = Solve(goal, (maniVec3){0.0f, 0.0f, 1.0f});
    bool r = false;
    CHECK(maniPose_SolveTwoBone(s_pose, &s_skeleton, &solve, &r) == mani_success && r,
          "under a mirror");
    hip = At(s_pose, kHip);
    k = At(s_pose, kKnee);
    u = (maniVec3){goal.x - hip.x, goal.y - hip.y, goal.z - hip.z};
    l = u.x * u.x + u.y * u.y + u.z * u.z;
    d = (maniVec3){k.x - hip.x, k.y - hip.y, k.z - hip.z};
    float along = (d.x * u.x + d.y * u.y + d.z * u.z) / l;
    CHECK(Distance(At(s_pose, kAnkle), goal) < 1e-5f && d.z - along * u.z > 0.0f,
          "the goal reached under a mirrored root, the knee toward the pole");
}

// A knee scaled on z alone, the shin set off along z so the scale moves
// it: the goal still reached (the knee's frame composed as a matrix,
// not as a rotation alone).
static void TestScaled(void)
{
    const maniVec3 goals[2] = {{0.1f, 0.3f, 0.2f}, {-0.2f, 0.5f, 0.3f}};
    for (int g = 0; g < 2; ++g)
    {
        Bent(s_pose, 0.4f, 0.3f);
        maniTransform knee = maniPose_GetLocal(s_pose, s_bone[kKnee]);
        knee.scale = (maniVec3){1.0f, 1.0f, 2.0f};
        maniPose_SetLocal(s_pose, s_bone[kKnee], knee);
        maniTransform shin = maniPose_GetLocal(s_pose, s_bone[kShin]);
        shin.translation.z = 0.1f;
        maniPose_SetLocal(s_pose, s_bone[kShin], shin);
        maniTwoBoneSolve solve = Solve(goals[g], (maniVec3){0.0f, 0.0f, 1.0f});
        bool r = false;
        CHECK(maniPose_SolveTwoBone(s_pose, &s_skeleton, &solve, &r) == mani_success && r &&
                  Distance(At(s_pose, kAnkle), goals[g]) < 1e-5f,
              "the goal reached under a knee scaled on z");
    }
}

// A chain scaled by a power of two takes the same turns bit for bit:
// the leg under a root scale from 2^-60 to 2^60, mirrored through x or
// not, against 2^1 (a scale of 1 composes the frames as rotations, not
// as matrices). Products of up to four lengths (the bend's test, the law
// of cosines' sine) and a mirrored parent's determinant would leave
// binary32's range there; at 2^-20 and 2^20 the solve scales nothing.
static void TestFarScales(void)
{
    const int exponents[7] = {1, -60, -40, -20, 20, 40, 60};
    bool same = true;
    bool reached = true;
    for (int mirrored = 0; mirrored < 2; ++mirrored)
    {
        maniQuat first[2] = {{0}};
        for (int e = 0; e < 7; ++e)
        {
            float k = ldexpf(1.0f, exponents[e]);
            Bent(s_pose, 0.4f, 0.3f);
            maniTransform root = maniPose_GetLocal(s_pose, s_bone[kRoot]);
            root.scale = (maniVec3){mirrored ? -k : k, k, k};
            maniPose_SetLocal(s_pose, s_bone[kRoot], root);
            maniVec3 goal = {0.1f * k, 0.3f * k, 0.2f * k};
            maniTwoBoneSolve solve = Solve(goal, (maniVec3){0.0f, 0.0f, 1.0f});
            bool r = false;
            CHECK(maniPose_SolveTwoBone(s_pose, &s_skeleton, &solve, &r) == mani_success, "solved");
            maniVec3 ankle = At(s_pose, kAnkle);
            reached = reached && r && Distance(ankle, goal) < 1e-5f * k;
            maniQuat turns[2] = {maniPose_GetLocal(s_pose, s_bone[kHip]).rotation,
                                 maniPose_GetLocal(s_pose, s_bone[kKnee]).rotation};
            if (e == 0)
            {
                memcpy(first, turns, sizeof turns);
            }
            same = same && memcmp(first, turns, sizeof turns) == 0;
        }
    }
    CHECK(reached, "the goal reached at every scale");
    CHECK(same, "the same turns at every scale");
}

// A quaternion made unit in binary64, whose square root and division are
// correctly rounded on every platform, from exact inputs.
static maniQuat Unit(double x, double y, double z, double w)
{
    double l = sqrt(x * x + y * y + z * z + w * w);
    return (maniQuat){(float)(x / l), (float)(y / l), (float)(z / l), (float)(w / l)};
}

// FNV-1a over a pose's locals.
static uint64_t HashLocals(const maniPose* pose, uint32_t count, uint64_t hash)
{
    for (uint32_t b = 0; b < count; ++b)
    {
        maniTransform t = maniPose_GetLocal(pose, b);
        const uint8_t* p = (const uint8_t*)&t;
        for (size_t i = 0; i < sizeof t; ++i)
        {
            hash = (hash ^ p[i]) * 0x100000001b3ull;
        }
    }
    return hash;
}
// 48 solves pinned by their bits, which every platform and every vector
// backend gives the same: the knee and the hip turned by exact unit
// quaternions, goals around the chain and past its reach, with the
// softening, the weight, the twist and the pole varied.
static void TestPinned(void)
{
    uint64_t hash = 0xcbf29ce484222325ull;
    for (int c = 0; c < 48; ++c)
    {
        CHECK(maniPose_SetRest(s_pose, &s_skeleton) == mani_success, "rest");
        maniTransform knee = maniPose_GetLocal(s_pose, s_bone[kKnee]);
        knee.rotation = Unit(0.1 * (c % 9) - 0.2, 0.05 * (c % 3), 0.0, 1.0);
        maniPose_SetLocal(s_pose, s_bone[kKnee], knee);
        maniTransform hip = maniPose_GetLocal(s_pose, s_bone[kHip]);
        hip.rotation = Unit(0.0, 0.2 * (c % 5 - 2), 0.1, 1.0);
        maniPose_SetLocal(s_pose, s_bone[kHip], hip);
        maniTwoBoneSolve s =
            Solve((maniVec3){0.15f * (float)(c % 7 - 3), 0.1f + 0.05f * (float)(c % 11),
                             0.1f * (float)(c % 4) - 0.15f},
                  c % 2 == 0 ? (maniVec3){0.0f, 0.0f, 1.0f} : (maniVec3){1.0f, 0.0f, 0.5f});
        s.soften = c % 3 == 0 ? 0.85f : 1.0f;
        s.weight = c % 5 == 4 ? 0.625f : 1.0f;
        s.twist = c % 4 == 3 ? 0.375f : 0.0f;
        CHECK(maniPose_SolveTwoBone(s_pose, &s_skeleton, &s, NULL) == mani_success,
              "a pinned solve");
        hash = HashLocals(s_pose, kBones, hash);
    }
    CHECK(hash == PINNED_TWO_BONE_HASH, "the same bits on every platform and backend");
    if (hash != PINNED_TWO_BONE_HASH)
    {
        printf("pinned 0x%016llx\n", (unsigned long long)hash);
    }
}

// The ankle's model origin from the pose's locals in binary64: each
// bone's origin its parent's plus the parent's rotation of its
// translation, each rotation the parent's then its own.
static void Ankle64(const maniPose* pose, double out[3])
{
    double r[4] = {0.0, 0.0, 0.0, 1.0};
    double p[3] = {0.0, 0.0, 0.0};
    for (int b = kRoot; b <= kAnkle; ++b)
    {
        maniTransform t = maniPose_GetLocal(pose, s_bone[b]);
        double v[3] = {(double)t.translation.x, (double)t.translation.y, (double)t.translation.z};
        // v + 2 w (u x v) + 2 u x (u x v), u and w of r.
        double c[3] = {r[1] * v[2] - r[2] * v[1], r[2] * v[0] - r[0] * v[2],
                       r[0] * v[1] - r[1] * v[0]};
        double cc[3] = {r[1] * c[2] - r[2] * c[1], r[2] * c[0] - r[0] * c[2],
                        r[0] * c[1] - r[1] * c[0]};
        for (int k = 0; k < 3; ++k)
        {
            p[k] += v[k] + 2.0 * r[3] * c[k] + 2.0 * cc[k];
        }
        double q[4] = {(double)t.rotation.x, (double)t.rotation.y, (double)t.rotation.z,
                       (double)t.rotation.w};
        double n[4] = {r[3] * q[0] + r[0] * q[3] + r[1] * q[2] - r[2] * q[1],
                       r[3] * q[1] - r[0] * q[2] + r[1] * q[3] + r[2] * q[0],
                       r[3] * q[2] + r[0] * q[1] - r[1] * q[0] + r[2] * q[3],
                       r[3] * q[3] - r[0] * q[0] - r[1] * q[1] - r[2] * q[2]};
        double l = sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2] + n[3] * n[3]);
        for (int k = 0; k < 4; ++k)
        {
            r[k] = n[k] / l;
        }
    }
    memcpy(out, p, sizeof p);
}

// How closely a goal within reach is met: 20,000 solves from bent legs
// toward goals at every distance the leg spans, the ankle's origin from
// the written locals in binary64 against the goal, the largest miss as
// a share of the leg's length.
static void TestAccuracy(void)
{
    uint64_t state = 0x9E3779B97F4A7C15ull;
    double worst = 0.0;
    for (int round = 0; round < 20000; ++round)
    {
        double r[6];
        for (int k = 0; k < 6; ++k)
        {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            r[k] = (double)(state >> 11) * 0x1p-53;
        }
        Bent(s_pose, (float)(r[0] * 2.5), (float)(r[1] * 6.0 - 3.0));
        // A direction on the sphere, at a distance in (0.05, 0.95).
        double z = 2.0 * r[2] - 1.0;
        double a = 6.283185307179586 * r[3];
        double s = sqrt(1.0 - z * z);
        double d = 0.0505 + 0.899 * r[4];
        maniVec3 goal = {(float)(s * cos(a) * d), (float)(1.0 + s * sin(a) * d), (float)(z * d)};
        maniTwoBoneSolve solve =
            Solve(goal, r[5] < 0.5 ? (maniVec3){0.0f, 0.0f, 1.0f} : (maniVec3){1.0f, 0.0f, 0.0f});
        CHECK(maniPose_SolveTwoBone(s_pose, &s_skeleton, &solve, NULL) == mani_success, "solved");
        double ankle[3];
        Ankle64(s_pose, ankle);
        double e[3] = {ankle[0] - (double)goal.x, ankle[1] - (double)goal.y,
                       ankle[2] - (double)goal.z};
        double miss = sqrt(e[0] * e[0] + e[1] * e[1] + e[2] * e[2]) / 0.95;
        worst = miss > worst ? miss : worst;
    }
    // The binary32 lengths miss by at most 5.6 x 2^-24 here, the binary64
    // ones they replaced by 4.9 x 2^-24.
    CHECK(worst <= 0x1p-21, "a goal within reach met within 2^-21 of the leg's length");
}

static void TestRefusals(void)
{
    Bent(s_pose, 0.4f, 0.0f);
    maniTwoBoneSolve good = Solve((maniVec3){0.1f, 0.3f, 0.2f}, (maniVec3){0.0f, 0.0f, 1.0f});
    maniTwoBoneSolve bad[10];
    for (int k = 0; k < 10; ++k)
    {
        bad[k] = good;
    }
    bad[0].start = s_bone[kKnee];
    bad[1].middle = s_bone[kRoot];
    bad[2].end = 99;
    bad[3].goal.x = NAN;
    bad[4].pole.y = INFINITY;
    bad[5].hinge.z = NAN;
    bad[6].twist = INFINITY;
    bad[7].soften = 1.5f;
    bad[8].weight = -0.1f;
    bad[9].end = s_bone[kHip];
    bool refused = maniPose_SolveTwoBone(NULL, &s_skeleton, &good, NULL) == mani_errorInvalid &&
                   maniPose_SolveTwoBone(s_pose, NULL, &good, NULL) == mani_errorInvalid &&
                   maniPose_SolveTwoBone(s_pose, &s_skeleton, NULL, NULL) == mani_errorInvalid;
    for (int k = 0; k < 10; ++k)
    {
        refused = refused &&
                  maniPose_SolveTwoBone(s_pose, &s_skeleton, &bad[k], NULL) == mani_errorInvalid;
    }
    CHECK(refused, "the refusals");
}

int main(void)
{
    Setup();
    TestReach();
    TestSides();
    TestOutOfReach();
    TestIdempotent();
    TestPoleSweep();
    TestEdges();
    TestTwistAndMirror();
    TestScaled();
    TestFarScales();
    TestRefusals();
    TestPinned();
    TestAccuracy();
    return s_failures == 0 ? 0 : 1;
}
