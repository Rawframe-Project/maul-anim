// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Bone modifiers on an arm (an upper arm resting turned, a forearm with
// two twist bones and a hand) and a prop under a turned holder scaled
// by 2: a local copy of every channel with its offset, and of the
// rotation alone by a weight; a model copy onto the prop, its model
// rotation and origin the hand's then the offset's; a forearm's twist,
// measured once, spread at shares with the forearm unwound, and an
// upper arm's twist measured from its rest; a hinge, a cone and a twist
// range held, a box held by a weight; modifiers in order as calls one
// after another; weight 0 changes nothing; the refusals, which leave
// the pose as it was. Each against a binary64 reference from the
// method's description.

#include "test_harness.h"

#include "maul-anim/base.h"
#include "maul-anim/build.h"
#include "maul-anim/ik.h"
#include "maul-anim/modify.h"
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
    kUpper,
    kLower,
    kTwistA,
    kTwistB,
    kHand,
    kHolder,
    kProp,
    kBones,
};

static _Alignas(16) uint8_t s_skeletonFile[4096];
static _Alignas(MANI_POSE_ALIGNMENT) uint8_t s_memory[2][8192];
static maniSkeleton s_skeleton;
static maniPose* s_pose;
static maniPose* s_other;
static uint32_t s_bone[kBones];

typedef struct Q
{
    double x, y, z, w;
} Q;

typedef struct V
{
    double x, y, z;
} V;

static Q Turn(double x, double y, double z, double angle)
{
    double s = sin(0.5 * angle);
    return (Q){x * s, y * s, z * s, cos(0.5 * angle)};
}

static maniQuat ToQuat(Q q)
{
    return (maniQuat){(float)q.x, (float)q.y, (float)q.z, (float)q.w};
}

static Q FromQuat(maniQuat q)
{
    return (Q){(double)q.x, (double)q.y, (double)q.z, (double)q.w};
}

static Q Mul(Q a, Q b)
{
    return (Q){a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
               a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
               a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
               a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}

static Q Normalized(Q q)
{
    double l = sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    return (Q){q.x / l, q.y / l, q.z / l, q.w / l};
}

// The normalized lerp from a to b by t, b taken on a's side.
static Q Nlerp(Q a, Q b, double t)
{
    double d = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    double s = d < 0.0 ? -1.0 : 1.0;
    return Normalized((Q){a.x + t * (s * b.x - a.x), a.y + t * (s * b.y - a.y),
                          a.z + t * (s * b.z - a.z), a.w + t * (s * b.w - a.w)});
}

static V Rotate(Q q, V v)
{
    Q p = Mul(Mul(q, (Q){v.x, v.y, v.z, 0.0}), (Q){-q.x, -q.y, -q.z, q.w});
    return (V){p.x, p.y, p.z};
}

static V FromVec(maniVec3 v)
{
    return (V){(double)v.x, (double)v.y, (double)v.z};
}

// Whether a rotation lies within tolerance of the reference, either sign.
static bool NearQ(maniQuat got, Q want, double tolerance)
{
    Q g = FromQuat(got);
    double d = g.x * want.x + g.y * want.y + g.z * want.z + g.w * want.w;
    double s = d < 0.0 ? -1.0 : 1.0;
    return fabs(g.x - s * want.x) <= tolerance && fabs(g.y - s * want.y) <= tolerance &&
           fabs(g.z - s * want.z) <= tolerance && fabs(g.w - s * want.w) <= tolerance;
}

static bool NearV(maniVec3 got, V want, double tolerance)
{
    V g = FromVec(got);
    return fabs(g.x - want.x) <= tolerance && fabs(g.y - want.y) <= tolerance &&
           fabs(g.z - want.z) <= tolerance;
}

static bool Same(const maniTransform* a, const maniTransform* b)
{
    return memcmp(a, b, sizeof *a) == 0;
}

// Whether the two poses' locals hold the same bits.
static bool SamePoses(void)
{
    bool same = true;
    for (uint32_t b = 0; b < kBones; ++b)
    {
        maniTransform a = maniPose_GetLocal(s_pose, b);
        maniTransform o = maniPose_GetLocal(s_other, b);
        same = same && Same(&a, &o);
    }
    return same;
}

static void Setup(void)
{
    const maniTransform one = {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}};
    maniBoneSource bones[kBones] = {
        {"root", 4, -1, one},  {"upper", 5, 0, one}, {"lower", 5, 1, one},  {"twistA", 6, 2, one},
        {"twistB", 6, 2, one}, {"hand", 4, 2, one},  {"holder", 6, 0, one}, {"prop", 4, 6, one},
    };
    bones[kUpper].rest.translation = (maniVec3){0.0f, 1.0f, 0.0f};
    bones[kUpper].rest.rotation = ToQuat(Turn(0.0, 1.0, 0.0, 0.3));
    bones[kLower].rest.translation = (maniVec3){0.3f, 0.0f, 0.0f};
    bones[kTwistA].rest.translation = (maniVec3){0.1f, 0.0f, 0.0f};
    bones[kTwistB].rest.translation = (maniVec3){0.2f, 0.0f, 0.0f};
    bones[kHand].rest.translation = (maniVec3){0.3f, 0.0f, 0.0f};
    bones[kHolder].rest =
        (maniTransform){{1.0f, 0.0f, 0.0f}, ToQuat(Turn(0.0, 0.0, 1.0, 0.5)), {2.0f, 2.0f, 2.0f}};
    bones[kProp].rest.translation = (maniVec3){0.0f, 0.2f, 0.0f};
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
    CHECK(maniInitPose(&s_skeleton, s_memory[0], sizeof s_memory[0], &s_pose) == mani_success &&
              maniInitPose(&s_skeleton, s_memory[1], sizeof s_memory[1], &s_other) == mani_success,
          "the poses");
}

static maniTransform Local(maniPose* pose, int bone)
{
    return maniPose_GetLocal(pose, s_bone[bone]);
}

static void SetRotation(maniPose* pose, int bone, Q q)
{
    maniTransform t = Local(pose, bone);
    t.rotation = ToQuat(q);
    maniPose_SetLocal(pose, s_bone[bone], t);
}

// The pose at rest, the upper arm, the forearm and the prop turned.
static void Posed(maniPose* pose)
{
    CHECK(maniPose_SetRest(pose, &s_skeleton) == mani_success, "rest");
    SetRotation(pose, kUpper, Mul(Turn(0.0, 1.0, 0.0, 0.3), Turn(0.0, 0.0, 1.0, 0.4)));
    SetRotation(pose, kLower, Turn(0.6, 0.0, 0.8, 0.7));
    SetRotation(pose, kProp, Turn(1.0, 0.0, 0.0, -0.2));
}

static maniResult Apply(maniPose* pose, const maniModifier* m, uint32_t count)
{
    return maniPose_ApplyModifiers(pose, &s_skeleton, m, count);
}

static void TestCopyLocal(void)
{
    Posed(s_pose);
    maniTransform upper = {
        {0.1f, 1.0f, 0.2f}, ToQuat(Turn(0.0, 0.0, 1.0, 0.6)), {1.0f, 1.5f, 1.0f}};
    maniPose_SetLocal(s_pose, s_bone[kUpper], upper);
    maniTransform offset = {
        {0.05f, 0.0f, 0.0f}, ToQuat(Turn(1.0, 0.0, 0.0, 0.4)), {2.0f, 1.0f, 1.0f}};
    maniModifier m = {.kind = maniModifierCopy, .weight = 1.0f};
    m.copy = (maniCopyModifier){s_bone[kUpper], s_bone[kProp],
                                MANI_COPY_ROTATION | MANI_COPY_TRANSLATION | MANI_COPY_SCALE, false,
                                offset};
    CHECK(Apply(s_pose, &m, 1) == mani_success, "a local copy");
    maniTransform got = Local(s_pose, kProp);
    Q rotation = Normalized(Mul(FromQuat(upper.rotation), FromQuat(offset.rotation)));
    CHECK(NearQ(got.rotation, rotation, 2e-7) &&
              NearV(got.translation, (V){0.1 + 0.05, 1.0, 0.2}, 1e-7) &&
              NearV(got.scale, (V){2.0, 1.5, 1.0}, 0.0),
          "the source's rotation then the offset's, translations added, scales multiplied");

    Posed(s_pose);
    maniPose_SetLocal(s_pose, s_bone[kUpper], upper);
    maniTransform before = Local(s_pose, kProp);
    m.weight = 0.25f;
    m.copy.channels = MANI_COPY_ROTATION;
    CHECK(Apply(s_pose, &m, 1) == mani_success, "a weighted copy");
    got = Local(s_pose, kProp);
    CHECK(NearQ(got.rotation, Nlerp(FromQuat(before.rotation), rotation, 0.25), 2e-7) &&
              memcmp(&got.translation, &before.translation, sizeof got.translation) == 0 &&
              memcmp(&got.scale, &before.scale, sizeof got.scale) == 0,
          "the rotation alone, a quarter of the way, the rest kept");
}

// A bone's model rotation and origin composed from the root, every bone
// on the way unscaled.
static void ModelOf(maniPose* pose, int bone, Q* rotation, V* origin)
{
    uint32_t path[kBones];
    uint32_t depth = 0;
    for (uint32_t b = s_bone[bone]; b != MANI_NO_BONE; b = maniSkeleton_GetParent(&s_skeleton, b))
    {
        path[depth++] = b;
    }
    *rotation = (Q){0.0, 0.0, 0.0, 1.0};
    *origin = (V){0.0, 0.0, 0.0};
    while (depth > 0)
    {
        maniTransform t = maniPose_GetLocal(pose, path[--depth]);
        V step = Rotate(*rotation, FromVec(t.translation));
        *origin = (V){origin->x + step.x, origin->y + step.y, origin->z + step.z};
        *rotation = Mul(*rotation, FromQuat(t.rotation));
    }
}

static void TestCopyModel(void)
{
    Posed(s_pose);
    maniTransform offset = {
        {0.0f, 0.1f, 0.0f}, ToQuat(Turn(0.0, 1.0, 0.0, 0.2)), {1.0f, 1.0f, 1.0f}};
    maniModifier m = {.kind = maniModifierCopy, .weight = 1.0f};
    m.copy = (maniCopyModifier){s_bone[kHand], s_bone[kProp],
                                MANI_COPY_ROTATION | MANI_COPY_TRANSLATION, true, offset};
    Q hand;
    V origin;
    ModelOf(s_pose, kHand, &hand, &origin);
    maniVec3 scale = Local(s_pose, kProp).scale;
    CHECK(Apply(s_pose, &m, 1) == mani_success &&
              maniPose_ComputeModel(s_pose, &s_skeleton) == mani_success,
          "a model copy under a scaled parent");
    maniTransform got = maniPose_GetModelTransform(s_pose, s_bone[kProp]);
    CHECK(NearQ(got.rotation, Normalized(Mul(hand, FromQuat(offset.rotation))), 1e-6) &&
              NearV(got.translation, (V){origin.x, origin.y + 0.1, origin.z}, 1e-6),
          "the prop's model rotation the hand's then the offset's, its origin the hand's moved");
    maniTransform prop = Local(s_pose, kProp);
    CHECK(memcmp(&prop.scale, &scale, sizeof scale) == 0, "its scale kept");
}

static void TestTwist(void)
{
    // The forearm swung about z after a twist of 0.9 about its axis x.
    Posed(s_pose);
    Q forearm = Mul(Turn(0.0, 0.0, 1.0, 0.3), Turn(1.0, 0.0, 0.0, 0.9));
    SetRotation(s_pose, kLower, forearm);
    SetRotation(s_pose, kTwistB, Turn(0.0, 1.0, 0.0, 0.1));
    const uint32_t bones[3] = {s_bone[kLower], s_bone[kTwistA], s_bone[kTwistB]};
    const float shares[3] = {-0.5f, 0.25f, 0.5f};
    maniModifier m = {.kind = maniModifierTwist, .weight = 0.8f};
    m.twist = (maniTwistModifier){s_bone[kLower], {1.0f, 0.0f, 0.0f}, bones, shares, 3};
    CHECK(Apply(s_pose, &m, 1) == mani_success, "a twist spread");
    CHECK(NearQ(Local(s_pose, kLower).rotation, Mul(forearm, Turn(1.0, 0.0, 0.0, -0.9 * 0.5 * 0.8)),
                2e-6) &&
              NearQ(Local(s_pose, kTwistA).rotation, Turn(1.0, 0.0, 0.0, 0.9 * 0.25 * 0.8), 2e-6) &&
              NearQ(Local(s_pose, kTwistB).rotation,
                    Mul(Turn(0.0, 1.0, 0.0, 0.1), Turn(1.0, 0.0, 0.0, 0.9 * 0.5 * 0.8)), 2e-6),
          "each bone turned by its share of the twist measured before any turned");

    // The upper arm's twist measured from its rest's rotation.
    Posed(s_pose);
    SetRotation(s_pose, kUpper, Mul(Turn(0.0, 1.0, 0.0, 0.3), Turn(1.0, 0.0, 0.0, 0.7)));
    const float all[1] = {1.0f};
    m = (maniModifier){.kind = maniModifierTwist, .weight = 1.0f};
    m.twist = (maniTwistModifier){s_bone[kUpper], {1.0f, 0.0f, 0.0f}, &bones[1], all, 1};
    CHECK(Apply(s_pose, &m, 1) == mani_success &&
              NearQ(Local(s_pose, kTwistA).rotation, Turn(1.0, 0.0, 0.0, 0.7), 2e-6),
          "the twist relative to the rest");
}

static maniModifier Limited(int bone, maniJointLimit limit)
{
    maniModifier m = {.kind = maniModifierLimit, .weight = 1.0f};
    m.limit = (maniLimitModifier){s_bone[bone], {1.0f, 0.0f, 0.0f}, limit,
                                  false,        {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}};
    return m;
}

static void TestLimit(void)
{
    const double pi = 3.14159265358979323846;
    const maniJointLimit hinge = {maniJointLimitHinge, {0.0f, 0.0f, 1.0f}, 0.0f, -0.5f, 0.5f,
                                  -(float)pi,          (float)pi};
    Posed(s_pose);
    SetRotation(s_pose, kLower, Turn(0.0, 0.0, 1.0, 0.9));
    maniModifier m = Limited(kLower, hinge);
    CHECK(Apply(s_pose, &m, 1) == mani_success &&
              NearQ(Local(s_pose, kLower).rotation, Turn(0.0, 0.0, 1.0, 0.5), 2e-6),
          "a hinge held at its high end");

    Q rest = Turn(0.0, 1.0, 0.0, 0.3);
    maniJointLimit cone = {maniJointLimitCone, {0.0f, 0.0f, 0.0f}, 0.4f, 0.0f, 0.0f,
                           -(float)pi,         (float)pi};
    Posed(s_pose);
    SetRotation(s_pose, kUpper, Mul(rest, Turn(0.0, 0.0, 1.0, 1.0)));
    m = Limited(kUpper, cone);
    CHECK(Apply(s_pose, &m, 1) == mani_success &&
              NearQ(Local(s_pose, kUpper).rotation, Mul(rest, Turn(0.0, 0.0, 1.0, 0.4)), 2e-6),
          "a swing held at the cone's edge, relative to the rest");

    cone = (maniJointLimit){
        maniJointLimitCone, {0.0f, 0.0f, 0.0f}, (float)pi, 0.0f, 0.0f, -0.3f, 0.3f};
    Posed(s_pose);
    SetRotation(s_pose, kUpper, Mul(rest, Turn(1.0, 0.0, 0.0, 1.2)));
    m = Limited(kUpper, cone);
    CHECK(Apply(s_pose, &m, 1) == mani_success &&
              NearQ(Local(s_pose, kUpper).rotation, Mul(rest, Turn(1.0, 0.0, 0.0, 0.3)), 2e-6),
          "a twist held within its range");

    Posed(s_pose);
    maniTransform t = Local(s_pose, kProp);
    t.translation = (maniVec3){0.5f, -0.2f, 0.0625f};
    maniPose_SetLocal(s_pose, s_bone[kProp], t);
    m = Limited(kProp, (maniJointLimit){.kind = maniJointLimitNone});
    m.weight = 0.5f;
    m.limit.box = true;
    m.limit.low = (maniVec3){-0.125f, -0.125f, -0.125f};
    m.limit.high = (maniVec3){0.125f, 0.125f, 0.125f};
    CHECK(Apply(s_pose, &m, 1) == mani_success, "a box");
    maniTransform got = Local(s_pose, kProp);
    CHECK(NearV(got.translation,
                (V){0.5 + 0.5 * (0.125 - 0.5), -0.2 + 0.5 * (-0.125 + 0.2), 0.0625}, 1e-7) &&
              memcmp(&got.rotation, &t.rotation, sizeof t.rotation) == 0,
          "the translation half way into the box, the rotation kept");
}

static void TestOrder(void)
{
    const maniJointLimit hinge = {
        maniJointLimitHinge, {0.0f, 0.0f, 1.0f}, 0.0f, -0.5f, 0.5f, -3.0f, 3.0f};
    maniModifier m[2] = {{.kind = maniModifierCopy, .weight = 0.75f}, Limited(kLower, hinge)};
    m[0].copy =
        (maniCopyModifier){s_bone[kUpper],
                           s_bone[kLower],
                           MANI_COPY_ROTATION,
                           false,
                           {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}}};
    m[1].weight = 0.5f;
    Posed(s_pose);
    Posed(s_other);
    CHECK(Apply(s_pose, m, 2) == mani_success && Apply(s_other, &m[0], 1) == mani_success &&
              Apply(s_other, &m[1], 1) == mani_success,
          "in order");
    CHECK(SamePoses(),
          "each modifier sees the pose the one before left, as calls one after another");
    maniModifier reversed[2] = {m[1], m[0]};
    Posed(s_other);
    CHECK(Apply(s_other, reversed, 2) == mani_success && !SamePoses(),
          "the other order another pose");

    Posed(s_pose);
    Posed(s_other);
    m[0].weight = 0.0f;
    m[1].weight = 0.0f;
    CHECK(Apply(s_pose, m, 2) == mani_success && Apply(s_pose, NULL, 0) == mani_success &&
              SamePoses(),
          "weight 0 and no modifiers change nothing");
}

static void TestRefusals(void)
{
    const uint32_t bones[MANI_MAX_TWIST_BONES + 1] = {0};
    const float shares[MANI_MAX_TWIST_BONES + 1] = {0};
    const float over[1] = {1.5f};
    const maniTransform one = {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}};
    const maniCopyModifier copy = {s_bone[kUpper], s_bone[kProp], MANI_COPY_ROTATION, false, one};
    const maniTwistModifier twist = {s_bone[kLower], {1.0f, 0.0f, 0.0f}, bones, shares, 1};
    const maniJointLimit hinge = {
        maniJointLimitHinge, {0.0f, 0.0f, 1.0f}, 0.0f, -0.5f, 0.5f, -3.0f, 3.0f};
    maniModifier good = {.kind = maniModifierCopy, .weight = 1.0f, .copy = copy};
    maniModifier bad[26];
    for (int k = 0; k < 26; ++k)
    {
        bad[k] = good;
    }
    for (int k = 13; k < 20; ++k)
    {
        bad[k].kind = maniModifierTwist;
        bad[k].twist = twist;
    }
    for (int k = 20; k < 26; ++k)
    {
        bad[k] = Limited(kLower, hinge);
    }
    bad[0].kind = 3;
    bad[1].weight = -0.125f;
    bad[2].weight = NAN;
    bad[3].weight = 1.5f;
    bad[4].copy.source = kBones;
    bad[5].copy.target = s_bone[kUpper];
    bad[6].copy.channels = 0;
    bad[7].copy.channels = 8;
    bad[8].copy.model = true;
    bad[8].copy.channels = MANI_COPY_SCALE;
    bad[9].copy.offset.rotation.w = 0.5f;
    bad[10].copy.offset.translation.x = INFINITY;
    bad[11].copy.offset.scale.y = NAN;
    bad[12].copy.target = kBones;
    bad[13].twist.count = MANI_MAX_TWIST_BONES + 1;
    bad[14].twist.count = 0;
    bad[15].twist.axis = (maniVec3){0.5f, 0.0f, 0.0f};
    bad[16].twist.shares = over;
    bad[17].twist.bones = NULL;
    bad[18].twist.source = kBones;
    bad[19].twist.shares = NULL;
    bad[20].limit.bone = kBones;
    bad[21].limit.axis = (maniVec3){0.5f, 0.0f, 0.0f};
    bad[22].limit.rotation.axis = (maniVec3){1.0f, 0.0f, 0.0f};
    bad[23].limit.rotation.kind = 7;
    bad[24].limit.box = true;
    bad[24].limit.low.x = 1.0f;
    bad[25].limit.box = true;
    bad[25].limit.high.z = NAN;
    Posed(s_pose);
    Posed(s_other);
    bool refused = maniPose_ApplyModifiers(NULL, &s_skeleton, &good, 1) == mani_errorInvalid &&
                   maniPose_ApplyModifiers(s_pose, NULL, &good, 1) == mani_errorInvalid &&
                   maniPose_ApplyModifiers(s_pose, &s_skeleton, NULL, 1) == mani_errorInvalid;
    for (int k = 0; k < 26; ++k)
    {
        maniResult want = k == 13 ? mani_errorLimit : mani_errorInvalid;
        maniModifier pair[2] = {good, bad[k]};
        refused = refused && Apply(s_pose, pair, 2) == want;
    }
    CHECK(refused, "the refusals, a twist past MANI_MAX_TWIST_BONES at the limit");
    CHECK(SamePoses(), "a refused call leaves the pose as it was");
}

int main(void)
{
    Setup();
    TestCopyLocal();
    TestCopyModel();
    TestTwist();
    TestLimit();
    TestOrder();
    TestRefusals();
    return s_failures == 0 ? 0 : 1;
}
