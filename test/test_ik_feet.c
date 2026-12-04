// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Feet placed on uneven ground, a pelvis over two legs of 0.9 with
// their knees a little forward, the ankles 0.1 above the model's floor:
// a foot on a step raised to it with the pelvis kept; a foot in a hole
// reached by dropping the pelvis, the other leg bending; the drop held
// to its limit, the leg then short of its place; feet turned toward a
// slope's normal within the tilt and by their weights; no turn for a
// normal against up; up of any length; a foot of weight 0 left where it
// was; every refusal, the pose unchanged. References are the method's
// description in binary64.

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
    kPelvis,
    kHipL,
    kKneeL,
    kAnkleL,
    kHipR,
    kKneeR,
    kAnkleR,
    kBones,
};

static _Alignas(16) uint8_t s_skeletonFile[4096];
static _Alignas(MANI_POSE_ALIGNMENT) uint8_t s_memory[4096];
static maniSkeleton s_skeleton;
static maniPose* s_pose;
static uint32_t s_bone[kBones];

static void Setup(void)
{
    const maniBoneSource bones[kBones] = {
        {"pelvis", 6, -1, {{0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
        {"hipL", 4, 0, {{-0.1f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
        {"kneeL", 5, 1, {{0.0f, -0.45f, 0.02f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
        {"ankleL", 6, 2, {{0.0f, -0.45f, -0.02f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
        {"hipR", 4, 0, {{0.1f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
        {"kneeR", 5, 4, {{0.0f, -0.45f, 0.02f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}},
        {"ankleR", 6, 5, {{0.0f, -0.45f, -0.02f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}}};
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
        s_bone[b] =
            maniSkeleton_FindBone(&s_skeleton, bones[b].name, (uint32_t)bones[b].nameLength);
    }
    CHECK(maniInitPose(&s_skeleton, s_memory, sizeof s_memory, &s_pose) == mani_success,
          "the pose");
}

static maniTransform Model(int bone)
{
    CHECK(maniPose_ComputeModel(s_pose, &s_skeleton) == mani_success, "the model");
    return maniPose_GetModelTransform(s_pose, s_bone[bone]);
}

static bool Near(double a, double b, double tolerance)
{
    return fabs(a - b) <= tolerance;
}

static bool At(int bone, double x, double y, double z)
{
    maniTransform t = Model(bone);
    return Near((double)t.translation.x, x, 1e-5) && Near((double)t.translation.y, y, 1e-5) &&
           Near((double)t.translation.z, z, 1e-5);
}

// The turn about z by angle, w positive.
static bool TurnedAboutZ(int bone, double angle)
{
    maniQuat q = Model(bone).rotation;
    double sign = q.w < 0.0f ? -1.0 : 1.0;
    return Near(sign * (double)q.x, 0.0, 1e-6) && Near(sign * (double)q.y, 0.0, 1e-6) &&
           Near(sign * (double)q.z, sin(0.5 * angle), 1e-6) &&
           Near(sign * (double)q.w, cos(0.5 * angle), 1e-6);
}

static maniFootSolve s_feet[2];

// Both feet on flat ground of up normals, weight 1; the pelvis may drop
// 0.3, a foot tilt 0.5.
static maniFeetSolve Flat(void)
{
    static const int kLegs[2][3] = {{kHipL, kKneeL, kAnkleL}, {kHipR, kKneeR, kAnkleR}};
    for (int i = 0; i < 2; ++i)
    {
        s_feet[i] = (maniFootSolve){s_bone[kLegs[i][0]], s_bone[kLegs[i][1]],
                                    s_bone[kLegs[i][2]], {i == 0 ? -0.1f : 0.1f, 0.0f, 0.0f},
                                    {0.0f, 1.0f, 0.0f},  {0.0f, 0.0f, 0.0f},
                                    {0.0f, 0.0f, 0.0f},  1.0f};
    }
    CHECK(maniPose_SetRest(s_pose, &s_skeleton) == mani_success, "rest");
    return (maniFeetSolve){s_bone[kPelvis], {0.0f, 1.0f, 0.0f}, s_feet, 2, 0.3f, 0.5f, 1.0f};
}

static void Place(const maniFeetSolve* solve, bool* reached, float* drop)
{
    CHECK(maniPose_PlaceFeet(s_pose, &s_skeleton, solve, reached, drop) == mani_success, "places");
}

// The left foot on a step 0.2 high: raised by it, the pelvis kept, the
// right foot where it was.
static void TestStep(void)
{
    maniFeetSolve solve = Flat();
    s_feet[0].ground.y = 0.2f;
    bool reached[2] = {false, false};
    float drop = -1.0f;
    Place(&solve, reached, &drop);
    CHECK(drop == 0.0f && reached[0] && reached[1], "no drop, both reached");
    CHECK(At(kPelvis, 0.0, 1.0, 0.0), "the pelvis kept");
    CHECK(At(kAnkleL, -0.1, 0.3, 0.0) && At(kAnkleR, 0.1, 0.1, 0.0), "the step's foot raised");
    CHECK(Model(kKneeL).translation.z > 0.02f, "the raised leg's knee forward");
}

// The right foot over a hole 0.1 deep: the pelvis drops 0.1, the right
// ankle reaches it, the left keeps its place, its knee bending; both
// feet keep their rotations as the legs bend.
static void TestDrop(void)
{
    maniFeetSolve solve = Flat();
    s_feet[1].ground.y = -0.1f;
    bool reached[2] = {false, false};
    float drop = -1.0f;
    Place(&solve, reached, &drop);
    CHECK(drop == 0.1f && reached[0] && reached[1], "dropped by the hole");
    CHECK(At(kPelvis, 0.0, 0.9, 0.0), "the pelvis lowered");
    CHECK(At(kAnkleL, -0.1, 0.1, 0.0) && At(kAnkleR, 0.1, 0.0, 0.0), "both feet placed");
    CHECK(TurnedAboutZ(kAnkleL, 0.0) && TurnedAboutZ(kAnkleR, 0.0), "the feet kept level");
}

// A hole 0.2 deep with a drop limit of 0.05: the leg short of it.
static void TestLimit(void)
{
    maniFeetSolve solve = Flat();
    solve.drop = 0.05f;
    s_feet[1].ground.y = -0.2f;
    bool reached[2] = {false, true};
    float drop = -1.0f;
    Place(&solve, reached, &drop);
    CHECK(drop == 0.05f && reached[0] && !reached[1], "the drop at its limit");
    CHECK(At(kPelvis, 0.0, 0.95, 0.0) && Model(kAnkleR).translation.y > -0.05f,
          "the leg straight, short of the hole");
}

// A slope of 0.3 radians about z under the left foot: turned by the
// angle within the tilt, times its weight; the right foot's normal up.
static void TestTilt(void)
{
    static const struct
    {
        float tilt;
        float weight;
        double angle;
    } kCases[3] = {{0.5f, 1.0f, 0.3}, {0.2f, 1.0f, 0.2}, {0.2f, 0.5f, 0.1}};
    for (int k = 0; k < 3; ++k)
    {
        maniFeetSolve solve = Flat();
        solve.tilt = kCases[k].tilt;
        s_feet[0].normal = (maniVec3){-sinf(0.3f), cosf(0.3f), 0.0f};
        s_feet[0].weight = kCases[k].weight;
        Place(&solve, NULL, NULL);
        CHECK(TurnedAboutZ(kAnkleL, (double)(float)kCases[k].angle) && TurnedAboutZ(kAnkleR, 0.0),
              "a foot turned toward its slope");
        CHECK(At(kAnkleL, -0.1, 0.1, 0.0), "about its ankle");
    }
    // A normal against up, and one of any length.
    maniFeetSolve solve = Flat();
    s_feet[0].normal = (maniVec3){0.0f, -3.0f, 0.0f};
    s_feet[1].normal = (maniVec3){-4.0f * sinf(0.3f), 4.0f * cosf(0.3f), 0.0f};
    Place(&solve, NULL, NULL);
    CHECK(TurnedAboutZ(kAnkleL, 0.0) && TurnedAboutZ(kAnkleR, 0.3), "against up, and long");
}

// Up of length 2 gives the same bits as up of length 1; a foot of
// weight 0 stays where the pose had it.
static void TestUpAndWeight(void)
{
    static _Alignas(MANI_POSE_ALIGNMENT) uint8_t first[4096];
    maniFeetSolve solve = Flat();
    s_feet[0].ground.y = 0.15f;
    s_feet[1].ground.y = -0.05f;
    Place(&solve, NULL, NULL);
    memcpy(first, s_memory, sizeof first);
    solve = Flat();
    s_feet[0].ground.y = 0.15f;
    s_feet[1].ground.y = -0.05f;
    solve.up = (maniVec3){0.0f, 2.0f, 0.0f};
    Place(&solve, NULL, NULL);
    CHECK(memcmp(first, s_memory, maniSkeleton_GetPoseSize(&s_skeleton)) == 0,
          "up taken normalized");
    solve = Flat();
    s_feet[1].ground.y = -0.3f;
    s_feet[1].normal = (maniVec3){0.5f, 1.0f, 0.0f};
    s_feet[1].weight = 0.0f;
    float drop = -1.0f;
    Place(&solve, NULL, &drop);
    CHECK(drop == 0.0f && At(kAnkleR, 0.1, 0.1, 0.0) && TurnedAboutZ(kAnkleR, 0.0),
          "a foot of weight 0 kept");
}

// A foot of weight 0 under a soften of 0.5: with the pelvis kept, its
// leg is not written and it counts as reached; with the pelvis dropped by
// the other foot's hole, its ankle keeps its place, level.
static void TestWeightZeroSoftened(void)
{
    static const int kRight[3] = {kHipR, kKneeR, kAnkleR};
    maniFeetSolve solve = Flat();
    solve.soften = 0.5f;
    s_feet[0].ground.y = 0.1f;
    s_feet[1].weight = 0.0f;
    maniTransform before[3];
    for (int k = 0; k < 3; ++k)
    {
        before[k] = maniPose_GetLocal(s_pose, s_bone[kRight[k]]);
    }
    bool reached[2] = {false, false};
    float drop = -1.0f;
    Place(&solve, reached, &drop);
    bool same = true;
    for (int k = 0; k < 3; ++k)
    {
        maniTransform after = maniPose_GetLocal(s_pose, s_bone[kRight[k]]);
        same = same && memcmp(&before[k], &after, sizeof after) == 0;
    }
    CHECK(drop == 0.0f && reached[1] && same, "a foot of weight 0 not written");
    solve = Flat();
    solve.soften = 0.5f;
    s_feet[0].ground.y = -0.1f;
    s_feet[1].weight = 0.0f;
    Place(&solve, NULL, &drop);
    CHECK(drop == 0.1f && At(kAnkleR, 0.1, 0.1, 0.0) && TurnedAboutZ(kAnkleR, 0.0),
          "a foot of weight 0 kept as the pelvis drops");
}

static void TestRefusals(void)
{
    static _Alignas(MANI_POSE_ALIGNMENT) uint8_t before[4096];
    maniFeetSolve good = Flat();
    memcpy(before, s_memory, sizeof before);
    bool reached[2];
    CHECK(maniPose_PlaceFeet(NULL, &s_skeleton, &good, reached, NULL) == mani_errorInvalid &&
              maniPose_PlaceFeet(s_pose, NULL, &good, reached, NULL) == mani_errorInvalid &&
              maniPose_PlaceFeet(s_pose, &s_skeleton, NULL, reached, NULL) == mani_errorInvalid,
          "NULL arguments");
    maniFeetSolve s = good;
    s.count = 0;
    CHECK(maniPose_PlaceFeet(s_pose, &s_skeleton, &s, reached, NULL) == mani_errorInvalid,
          "no feet");
    s.count = MANI_MAX_FEET + 1;
    CHECK(maniPose_PlaceFeet(s_pose, &s_skeleton, &s, reached, NULL) == mani_errorInvalid,
          "too many feet");
    s = good;
    s.feet = NULL;
    CHECK(maniPose_PlaceFeet(s_pose, &s_skeleton, &s, reached, NULL) == mani_errorInvalid,
          "NULL feet");
    const struct
    {
        int field;
        float value;
        const char* what;
    } kSolve[] = {{0, 0.0f, "up of length 0"},  {0, NAN, "up not finite"},
                  {1, -0.1f, "a drop below 0"}, {1, INFINITY, "an endless drop"},
                  {2, -0.1f, "a tilt below 0"}, {2, 3.2f, "a tilt past pi"},
                  {3, 1.5f, "a soften past 1"}, {3, NAN, "a soften not a number"}};
    for (size_t k = 0; k < sizeof kSolve / sizeof kSolve[0]; ++k)
    {
        s = good;
        float* fields[4] = {&s.up.y, &s.drop, &s.tilt, &s.soften};
        *fields[kSolve[k].field] = kSolve[k].value;
        CHECK(maniPose_PlaceFeet(s_pose, &s_skeleton, &s, reached, NULL) == mani_errorInvalid,
              kSolve[k].what);
    }
    const struct
    {
        int field;
        float value;
        const char* what;
    } kFoot[] = {{0, NAN, "a ground not finite"},    {1, 0.0f, "a normal of length 0"},
                 {2, INFINITY, "a pole not finite"}, {3, NAN, "a hinge not finite"},
                 {4, -0.5f, "a weight below 0"},     {4, 1.5f, "a weight past 1"}};
    for (size_t k = 0; k < sizeof kFoot / sizeof kFoot[0]; ++k)
    {
        s = Flat();
        float* fields[5] = {&s_feet[1].ground.y, &s_feet[1].normal.y, &s_feet[1].pole.x,
                            &s_feet[1].hinge.z, &s_feet[1].weight};
        *fields[kFoot[k].field] = kFoot[k].value;
        CHECK(maniPose_PlaceFeet(s_pose, &s_skeleton, &s, reached, NULL) == mani_errorInvalid,
              kFoot[k].what);
    }
    const struct
    {
        int foot;
        int field;
        int bone;
        const char* what;
    } kBonesWrong[] = {{1, 0, kPelvis, "a hip that is the pelvis"},
                       {1, 1, kAnkleR, "a knee below the ankle"},
                       {1, 2, kKneeL, "an ankle off the leg"}};
    for (size_t k = 0; k < sizeof kBonesWrong / sizeof kBonesWrong[0]; ++k)
    {
        s = Flat();
        uint32_t* fields[3] = {&s_feet[kBonesWrong[k].foot].hip, &s_feet[kBonesWrong[k].foot].knee,
                               &s_feet[kBonesWrong[k].foot].ankle};
        *fields[kBonesWrong[k].field] = s_bone[kBonesWrong[k].bone];
        CHECK(maniPose_PlaceFeet(s_pose, &s_skeleton, &s, reached, NULL) == mani_errorInvalid,
              kBonesWrong[k].what);
    }
    s = Flat();
    s_feet[1].hip = s_feet[0].hip;
    s_feet[1].knee = s_feet[0].knee;
    s_feet[1].ankle = s_feet[0].ankle;
    CHECK(maniPose_PlaceFeet(s_pose, &s_skeleton, &s, reached, NULL) == mani_errorInvalid,
          "two feet on one leg");
    s = Flat();
    s.pelvis = s_bone[kHipL];
    CHECK(maniPose_PlaceFeet(s_pose, &s_skeleton, &s, reached, NULL) == mani_errorInvalid,
          "a pelvis above one hip only");
    s = Flat();
    s_feet[1].ankle = kBones;
    CHECK(maniPose_PlaceFeet(s_pose, &s_skeleton, &s, reached, NULL) == mani_errorInvalid,
          "a bone past the count");
    CHECK(memcmp(before, s_memory, sizeof before) == 0, "the pose unchanged");
}

int main(void)
{
    Setup();
    TestStep();
    TestDrop();
    TestLimit();
    TestTilt();
    TestUpAndWeight();
    TestWeightZeroSoftened();
    TestRefusals();
    return s_failures == 0 ? 0 : 1;
}
