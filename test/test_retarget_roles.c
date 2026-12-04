// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Retargeting maps from humanoid roles: a source with a spine bone of
// no role between its spine and chest and no upper chest, and a target
// with an upper chest, a second neck bone of no role and toes, give the
// same file as the map built by hand (the spine to the head one chain,
// each leg's and arm's roles pairs, the toes left out, the hips the
// pelvis); every refusal; the roles' names.

#include "source_padding.h"
#include "test_harness.h"

#include "maul-anim/base.h"
#include "maul-anim/build.h"
#include "maul-anim/retarget.h"
#include "maul-anim/retargetbuild.h"
#include "maul-anim/skeleton.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static _Alignas(16) uint8_t s_files[2][8192];
static maniSkeleton s_skeletons[2];
static uint32_t s_roles[2][MANI_HUMANOID_ROLES];

#define T(x, y, z)                                                                                 \
    {                                                                                              \
        {(x), (y), (z)}, {0.0f, 0.0f, 0.0f, 1.0f}, { 1.0f, 1.0f, 1.0f }                          \
    }

static maniBuilder* NewBuilder(void)
{
    maniBuilderDef def = maniDefaultBuilderDef();
    maniBuilder* builder = NULL;
    CHECK(maniCreateBuilder(&def, &builder) == mani_success, "builder");
    return builder;
}

static void Open(int side, const maniBoneSource* bones, uint32_t count)
{
    maniBuilder* builder = NewBuilder();
    maniSkeletonSource source = {bones, count};
    size_t size = 0;
    CHECK(maniBuildSkeleton(builder, &source).result == mani_success &&
              maniBuilder_CopyBuilt(builder, s_files[side], sizeof s_files[side], &size) ==
                  mani_success &&
              maniOpenSkeleton(s_files[side], size, &s_skeletons[side]).result == mani_success,
          "a skeleton");
    maniDestroyBuilder(builder);
}

static uint32_t Bone(int side, const char* name)
{
    return maniSkeleton_FindBone(&s_skeletons[side], name, strlen(name));
}

// Each side's roles, by its bones' names.
static void Assign(int side, const char* const* names)
{
    for (uint32_t r = 0; r < MANI_HUMANOID_ROLES; ++r)
    {
        s_roles[side][r] = MANI_NO_BONE;
    }
    for (uint32_t r = 0; r < MANI_HUMANOID_ROLES; ++r)
    {
        if (names[r] != NULL)
        {
            s_roles[side][r] = Bone(side, names[r]);
            CHECK(s_roles[side][r] != MANI_NO_BONE, "a named bone");
        }
    }
}

static void Setup(void)
{
    static const maniBoneSource kSource[20] = {
        {"hips", 4, -1, T(0.0f, 1.0f, 0.0f)},     {"spine", 5, 0, T(0.0f, 0.1f, 0.0f)},
        {"spine1", 6, 1, T(0.0f, 0.1f, 0.0f)},    {"chest", 5, 2, T(0.0f, 0.1f, 0.0f)},
        {"neck", 4, 3, T(0.0f, 0.15f, 0.0f)},     {"head", 4, 4, T(0.0f, 0.1f, 0.0f)},
        {"thighL", 6, 0, T(-0.1f, 0.0f, 0.0f)},   {"shinL", 5, 6, T(0.0f, -0.45f, 0.0f)},
        {"footL", 5, 7, T(0.0f, -0.45f, 0.0f)},   {"thighR", 6, 0, T(0.1f, 0.0f, 0.0f)},
        {"shinR", 5, 9, T(0.0f, -0.45f, 0.0f)},   {"footR", 5, 10, T(0.0f, -0.45f, 0.0f)},
        {"clavL", 5, 3, T(-0.05f, 0.1f, 0.0f)},   {"armL", 4, 12, T(-0.1f, 0.0f, 0.0f)},
        {"elbowL", 6, 13, T(-0.25f, 0.0f, 0.0f)}, {"handL", 5, 14, T(-0.25f, 0.0f, 0.0f)},
        {"clavR", 5, 3, T(0.05f, 0.1f, 0.0f)},    {"armR", 4, 16, T(0.1f, 0.0f, 0.0f)},
        {"elbowR", 6, 17, T(0.25f, 0.0f, 0.0f)},  {"handR", 5, 18, T(0.25f, 0.0f, 0.0f)}};
    static const maniBoneSource kTarget[23] = {
        {"Hips", 4, -1, T(0.0f, 0.9f, 0.0f)},         {"Spine", 5, 0, T(0.0f, 0.1f, 0.0f)},
        {"Chest", 5, 1, T(0.0f, 0.1f, 0.0f)},         {"UpperChest", 10, 2, T(0.0f, 0.1f, 0.0f)},
        {"Neck", 4, 3, T(0.0f, 0.1f, 0.0f)},          {"Neck2", 5, 4, T(0.0f, 0.05f, 0.0f)},
        {"Head", 4, 5, T(0.0f, 0.1f, 0.0f)},          {"LeftUpLeg", 9, 0, T(-0.1f, 0.0f, 0.0f)},
        {"LeftLeg", 7, 7, T(0.0f, -0.4f, 0.0f)},      {"LeftFoot", 8, 8, T(0.0f, -0.4f, 0.0f)},
        {"LeftToe", 7, 9, T(0.0f, -0.05f, 0.1f)},     {"RightUpLeg", 10, 0, T(0.1f, 0.0f, 0.0f)},
        {"RightLeg", 8, 11, T(0.0f, -0.4f, 0.0f)},    {"RightFoot", 9, 12, T(0.0f, -0.4f, 0.0f)},
        {"RightToe", 8, 13, T(0.0f, -0.05f, 0.1f)},   {"LeftShoulder", 12, 3, T(-0.05f, 0.1f, 0.0f)},
        {"LeftArm", 7, 15, T(-0.1f, 0.0f, 0.0f)},     {"LeftForeArm", 11, 16, T(-0.2f, 0.0f, 0.0f)},
        {"LeftHand", 8, 17, T(-0.2f, 0.0f, 0.0f)},    {"RightShoulder", 13, 3, T(0.05f, 0.1f, 0.0f)},
        {"RightArm", 8, 19, T(0.1f, 0.0f, 0.0f)},     {"RightForeArm", 12, 20, T(0.2f, 0.0f, 0.0f)},
        {"RightHand", 9, 21, T(0.2f, 0.0f, 0.0f)}};
    Open(0, kSource, 20);
    Open(1, kTarget, 23);
    const char* source[MANI_HUMANOID_ROLES] = {NULL};
    source[maniRoleHips] = "hips";
    source[maniRoleSpine] = "spine";
    source[maniRoleChest] = "chest";
    source[maniRoleNeck] = "neck";
    source[maniRoleHead] = "head";
    source[maniRoleLeftUpperLeg] = "thighL";
    source[maniRoleLeftLowerLeg] = "shinL";
    source[maniRoleLeftFoot] = "footL";
    source[maniRoleRightUpperLeg] = "thighR";
    source[maniRoleRightLowerLeg] = "shinR";
    source[maniRoleRightFoot] = "footR";
    source[maniRoleLeftShoulder] = "clavL";
    source[maniRoleLeftUpperArm] = "armL";
    source[maniRoleLeftLowerArm] = "elbowL";
    source[maniRoleLeftHand] = "handL";
    source[maniRoleRightShoulder] = "clavR";
    source[maniRoleRightUpperArm] = "armR";
    source[maniRoleRightLowerArm] = "elbowR";
    source[maniRoleRightHand] = "handR";
    Assign(0, source);
    const char* target[MANI_HUMANOID_ROLES] = {NULL};
    target[maniRoleHips] = "Hips";
    target[maniRoleSpine] = "Spine";
    target[maniRoleChest] = "Chest";
    target[maniRoleUpperChest] = "UpperChest";
    target[maniRoleNeck] = "Neck";
    target[maniRoleHead] = "Head";
    target[maniRoleLeftUpperLeg] = "LeftUpLeg";
    target[maniRoleLeftLowerLeg] = "LeftLeg";
    target[maniRoleLeftFoot] = "LeftFoot";
    target[maniRoleLeftToes] = "LeftToe";
    target[maniRoleRightUpperLeg] = "RightUpLeg";
    target[maniRoleRightLowerLeg] = "RightLeg";
    target[maniRoleRightFoot] = "RightFoot";
    target[maniRoleRightToes] = "RightToe";
    target[maniRoleLeftShoulder] = "LeftShoulder";
    target[maniRoleLeftUpperArm] = "LeftArm";
    target[maniRoleLeftLowerArm] = "LeftForeArm";
    target[maniRoleLeftHand] = "LeftHand";
    target[maniRoleRightShoulder] = "RightShoulder";
    target[maniRoleRightUpperArm] = "RightArm";
    target[maniRoleRightLowerArm] = "RightForeArm";
    target[maniRoleRightHand] = "RightHand";
    Assign(1, target);
}

static maniRetargetRolesSource Roles(void)
{
    return (maniRetargetRolesSource){&s_skeletons[0], &s_skeletons[1], NULL, NULL,
                                     s_roles[0],      s_roles[1],      {0.0f, 1.0f, 0.0f},
                                     false};
}

// The built file in a heap copy of its size; NULL when the build failed.
static uint8_t* Built(maniBuilder* builder, maniBuildResult r, size_t* size)
{
    if (r.result != mani_success ||
        maniBuilder_CopyBuilt(builder, NULL, 0, size) != mani_errorCapacity)
    {
        return NULL;
    }
    uint8_t* bytes = malloc(*size);
    CHECK(bytes != NULL &&
              maniBuilder_CopyBuilt(builder, bytes, *size, size) == mani_success,
          "copies");
    return bytes;
}

static void TestAgainstHand(void)
{
    maniBuilder* builder = NewBuilder();
    maniRetargetRolesSource roles = Roles();
    size_t fromRolesSize = 0;
    uint8_t* fromRoles =
        Built(builder, maniBuildRetargetMapFromRoles(builder, &roles), &fromRolesSize);
    CHECK(fromRoles != NULL, "builds from roles");
    // The same bytes whatever pads the source.
    uint8_t* padded[2];
    size_t paddedSizes[2] = {0, 0};
    for (int k = 0; k < 2; ++k)
    {
        maniRetargetRolesSource s = roles;
        TEST_PAD(&s, 1, kFieldsRetargetRolesSource, kTestPadPatterns[k]);
        maniBuilder* patterned = TestPatternBuilder(kTestPadPatterns[k]);
        padded[k] = maniBuildRetargetMapFromRoles(patterned, &s).result == mani_success
                        ? TestCopyBuilt(patterned, &paddedSizes[k])
                        : NULL;
        maniDestroyBuilder(patterned);
    }
    CHECK(padded[0] != NULL && paddedSizes[0] == fromRolesSize &&
              memcmp(padded[0], fromRoles, fromRolesSize) == 0,
          "padding ignored");
    CHECK(TestSameBuilt(padded, paddedSizes), "the same under both patterns");
    // By hand: the spine to the head one chain (the source's spine1 and
    // the target's upper chest and Neck2 between roles), each leg's and
    // arm's roles paired in order, the toes the source lacks left out.
    static const char* const kPairs[14][2] = {
        {"thighL", "LeftUpLeg"},  {"shinL", "LeftLeg"},       {"footL", "LeftFoot"},
        {"thighR", "RightUpLeg"}, {"shinR", "RightLeg"},      {"footR", "RightFoot"},
        {"clavL", "LeftShoulder"}, {"armL", "LeftArm"},       {"elbowL", "LeftForeArm"},
        {"handL", "LeftHand"},    {"clavR", "RightShoulder"}, {"armR", "RightArm"},
        {"elbowR", "RightForeArm"}, {"handR", "RightHand"}};
    maniRetargetPairSource pairs[14];
    for (int k = 0; k < 14; ++k)
    {
        pairs[k] = (maniRetargetPairSource){Bone(1, kPairs[k][1]), Bone(0, kPairs[k][0]), 1.0f,
                                            maniRetargetTranslationOwn, false};
    }
    maniRetargetChainSource chain = {Bone(0, "spine"),
                                     Bone(0, "head"),
                                     Bone(1, "Spine"),
                                     Bone(1, "Head"),
                                     maniRetargetRotationInterpolated,
                                     1.0f,
                                     maniRetargetTranslationOwn,
                                     false};
    maniRetargetPelvisSource pelvis = {Bone(0, "hips"),  Bone(1, "Hips"),   {0.0f, 1.0f, 0.0f},
                                       1.0f,             1.0f,              {0.0f, 0.0f, 0.0f},
                                       {0.0f, 0.0f, 0.0f}, 1.0f,            1.0f};
    maniRetargetMapSource hand = {&s_skeletons[0], &s_skeletons[1], NULL, NULL, pairs, &chain,
                                  &pelvis,         14,              1,    false};
    size_t byHandSize = 0;
    uint8_t* byHand = Built(builder, maniBuildRetargetMap(builder, &hand), &byHandSize);
    CHECK(byHand != NULL && byHandSize == fromRolesSize &&
              memcmp(byHand, fromRoles, byHandSize) == 0,
          "the same map as by hand");
    // A map that opens and is the target's.
    maniRetargetMap map;
    CHECK(maniOpenRetargetMap(fromRoles, fromRolesSize, &map).result == mani_success &&
              maniRetargetMap_GetTargetIdentity(&map) == maniSkeleton_GetIdentity(&s_skeletons[1]),
          "opens");
    free(byHand);
    free(fromRoles);
    maniDestroyBuilder(builder);
}

static void Expect(const maniRetargetRolesSource* roles, maniBuildReason reason, uint32_t item,
                   uint32_t other, const char* what)
{
    maniBuilder* builder = NewBuilder();
    maniBuildResult r = maniBuildRetargetMapFromRoles(builder, roles);
    CHECK(r.result == mani_errorInvalid && r.reason == reason && r.item == item &&
              r.other == other,
          what);
    maniDestroyBuilder(builder);
}

static void TestRefusals(void)
{
    maniRetargetRolesSource roles = Roles();
    CHECK(maniBuildRetargetMapFromRoles(NULL, &roles).result == mani_errorInvalid, "no builder");
    Expect(NULL, maniBuildReasonNone, 0, 0, "no source");
    roles.targetRoles = NULL;
    Expect(&roles, maniBuildReasonNone, 0, 0, "no roles");
    roles = Roles();
    uint32_t kept = s_roles[1][maniRoleJaw];
    s_roles[1][maniRoleJaw] = 23;
    Expect(&roles, maniBuildReasonRetargetRole, (uint32_t)maniRoleJaw, 1, "a bone past the count");
    s_roles[1][maniRoleJaw] = kept;
    kept = s_roles[0][maniRoleLeftEye];
    s_roles[0][maniRoleLeftEye] = s_roles[0][maniRoleHead];
    Expect(&roles, maniBuildReasonRetargetRole, (uint32_t)maniRoleLeftEye, 0, "a bone of two roles");
    s_roles[0][maniRoleLeftEye] = kept;
    uint32_t chest = s_roles[0][maniRoleChest];
    s_roles[0][maniRoleChest] = s_roles[0][maniRoleHead];
    s_roles[0][maniRoleHead] = chest;
    Expect(&roles, maniBuildReasonRetargetRole, (uint32_t)maniRoleNeck, 0, "a neck above its chest");
    s_roles[0][maniRoleHead] = s_roles[0][maniRoleChest];
    s_roles[0][maniRoleChest] = chest;
    roles.up = (maniVec3){0.0f, 2.0f, 0.0f};
    Expect(&roles, maniBuildReasonRetargetPelvis, 0, 0, "the map's own refusal");
}

static void TestNames(void)
{
    CHECK(strcmp(maniHumanoidRole_GetName(maniRoleHips), "hips") == 0 &&
              strcmp(maniHumanoidRole_GetName(maniRoleUpperChest), "upperChest") == 0 &&
              strcmp(maniHumanoidRole_GetName(maniRoleLeftThumbMetacarpal),
                     "leftThumbMetacarpal") == 0 &&
              strcmp(maniHumanoidRole_GetName(maniRoleRightLittleDistal), "rightLittleDistal") ==
                  0 &&
              maniHumanoidRole_GetName((maniHumanoidRole)MANI_HUMANOID_ROLES) == NULL &&
              maniHumanoidRole_GetName((maniHumanoidRole)-1) == NULL,
          "names");
    for (int32_t r = 0; r < (int32_t)MANI_HUMANOID_ROLES; ++r)
    {
        const char* name = maniHumanoidRole_GetName((maniHumanoidRole)r);
        CHECK((int32_t)maniFindHumanoidRole(name, strlen(name)) == r, "found by name");
    }
    CHECK(maniFindHumanoidRole("hip", 3) == -1 && maniFindHumanoidRole("hipsX", 5) == -1 &&
              maniFindHumanoidRole(NULL, 0) == -1,
          "names no role has");
}

int main(void)
{
    Setup();
    TestAgainstHand();
    TestRefusals();
    TestNames();
    return s_failures == 0 ? 0 : 1;
}
