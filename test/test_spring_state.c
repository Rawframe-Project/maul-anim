// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Spring states on the fixture's chain: the colliders' and
// limits' cases, the step bound, reset, save and restore with every
// check of the saved bytes, the calls' refusals, the work area's size
// and the inputs a call keeps for the next.

#include "file_tag.h"
#include "spring_fixture.h"
#include "spring_shape.h"
#include "spring_state.h"
#include "spring_view.h"
#include "state_prefix.h"

#include "maul-anim/blend.h"

#include <stdlib.h>
#include <string.h>

static _Alignas(32) uint8_t s_differenceMemory[4096];

static void TestStepBound(void)
{
    MakeSet(&kSwing);
    maniSpringState* a = NewState(0);
    maniSpringState* b = NewState(1);
    CHECK(Frame(a, 10.0f, NULL) && Frame(b, 20.0f / 60.0f, NULL), "frames");
    CHECK(maniSpringState_Save(a, s_saved[0], sizeof s_saved[0], NULL) == mani_success &&
              maniSpringState_Save(b, s_saved[1], sizeof s_saved[1], NULL) == mani_success &&
              memcmp(s_saved[0], s_saved[1], SavedSpringSize(a)) == 0,
          "a long delta plays as the bound's steps");
    // Either sign of delta moves on alike.
    a = NewState(0);
    b = NewState(1);
    CHECK(Frame(a, -0.05f, NULL) && Frame(b, 0.05f, NULL), "frames");
    CHECK(maniSpringState_Save(a, s_saved[0], sizeof s_saved[0], NULL) == mani_success &&
              maniSpringState_Save(b, s_saved[1], sizeof s_saved[1], NULL) == mani_success &&
              memcmp(s_saved[0], s_saved[1], SavedSpringSize(a)) == 0,
          "a negative delta moves on by its magnitude");
}

static void TestReset(void)
{
    MakeSet(&kSwing);
    maniSpringState* a = NewState(0);
    maniSpringState* b = NewState(1);
    CHECK(Frames(a, 1.0f / 60.0f, 50), "frames");
    maniSpringState_Reset(a);
    maniSpringState_Reset(NULL);
    CHECK(Frames(a, 1.0f / 60.0f, 1) && Frames(b, 1.0f / 60.0f, 1), "frames");
    CHECK(maniSpringState_Save(a, s_saved[0], sizeof s_saved[0], NULL) == mani_success &&
              maniSpringState_Save(b, s_saved[1], sizeof s_saved[1], NULL) == mani_success &&
              memcmp(s_saved[0], s_saved[1], SavedSpringSize(a)) == 0,
          "a reset state starts over");
}

// Restoring the saved bytes with one word changed fails with result at
// want, and leaves the state as it was.
static bool RefusedWith(maniSpringState* state, uint64_t at, uint32_t value, maniResult result,
                        uint64_t want)
{
    size_t size = SavedSpringSize(state);
    static uint8_t s_before[4096];
    CHECK(maniSpringState_Save(state, s_before, sizeof s_before, NULL) == mani_success, "saved");
    memcpy(s_saved[1], s_saved[0], size);
    maniStoreU32(s_saved[1] + at, value);
    maniFileResult r = maniSpringState_Restore(state, s_saved[1], size);
    uint8_t after[4096];
    CHECK(maniSpringState_Save(state, after, sizeof after, NULL) == mani_success, "saved");
    return r.result == result && r.offset == want && memcmp(after, s_before, size) == 0;
}

static bool RefusedAt(maniSpringState* state, uint64_t at, uint32_t value, uint64_t want)
{
    return RefusedWith(state, at, value, mani_errorFormat, want);
}

static uint32_t Bits(float v)
{
    uint32_t bits = 0;
    memcpy(&bits, &v, sizeof bits);
    return bits;
}

static void TestSaveRestore(void)
{
    Config c = {0.5f, 1.0f, 0.2f, maniSpringLimitNone, 0.0f, s_root, 0, {0.0f, 0.0f, 0.0f},
                0.0f, 0.0f};
    MakeSet(&c);
    maniSpringState* a = NewState(0);
    maniSpringState* b = NewState(1);
    size_t size = 0;
    CHECK(maniSpringState_Save(a, NULL, 0, &size) == mani_errorCapacity && size > 0,
          "the saved size measured");
    CHECK(Frames(a, 1.0f / 50.0f, 30), "frames");
    size_t written = 0;
    size_t refused = 0;
    CHECK(maniSpringState_Save(a, s_saved[0], size - 1, &refused) == mani_errorCapacity &&
              refused == size &&
              maniSpringState_Save(a, s_saved[0], size, &written) == mani_success &&
              written == size &&
              maniSpringState_Restore(b, s_saved[0], size).result == mani_success,
          "saved and restored");
    CHECK(Frames(a, 1.0f / 50.0f, 30) && Frames(b, 1.0f / 50.0f, 30), "frames");
    uint8_t other[4096];
    CHECK(maniSpringState_Save(a, s_saved[0], size, NULL) == mani_success &&
              maniSpringState_Save(b, other, size, NULL) == mani_success &&
              memcmp(s_saved[0], other, size) == 0,
          "a restored state moves as the saved one");
    // The header, then the block's words (byte h + 4 * word).
    const uint64_t h = MANI_SPRING_STATE_HEADER_SIZE;
    uint64_t joint1 = h + 4 * (24 + 17);
    uint64_t collider = h + 4 * (24 + 2 * 17);
    uint64_t center = collider + 4 * 30;
    CHECK(RefusedAt(b, 0, 0, 0) && RefusedWith(b, 4, MANI_ABI_VERSION + 1, mani_errorVersion, 4) &&
              RefusedWith(b, 8, MANI_SPRING_STATE_VERSION + 1, mani_errorVersion, 8) &&
              RefusedAt(b, 12, 24, 12) && RefusedAt(b, 16, 1, 16) &&
              RefusedAt(b, 24, (uint32_t)size + 4, 24) && RefusedAt(b, h, 2, h) &&
              RefusedAt(b, h + 4, 1, h + 4) && RefusedAt(b, h + 12, 0x7FF00000u, h + 8) &&
              RefusedAt(b, h + 12, 0xBFF00000u, h + 8) && RefusedAt(b, h + 12, 0x3FA00000u, h + 8),
          "the prefix, header, motion and clock checked");
    CHECK(RefusedAt(b, h + 4 * 7, Bits(2.0f), h + 4 * 7) &&
              RefusedAt(b, h + 4 * 11, Bits(NAN), h + 4 * 11) &&
              RefusedAt(b, h + 4 * 17, Bits(0.5f), h + 4 * 14) &&
              RefusedAt(b, h + 4 * 8, Bits(NAN), h + 4 * 8) &&
              RefusedAt(b, joint1 + 4 * 13, Bits(INFINITY), joint1 + 4 * 13) &&
              RefusedAt(b, collider + 4 * 1, Bits(NAN), collider + 4 * 1) &&
              RefusedAt(b, collider + 4 * 13, Bits(NAN), collider + 4 * 13) &&
              RefusedAt(b, joint1, Bits(INFINITY), joint1) &&
              RefusedAt(b, joint1 + 4 * 9, Bits(0.5f), joint1 + 4 * 9) &&
              RefusedAt(b, joint1 + 4 * 13, Bits(-1.0f), joint1 + 4 * 13) &&
              RefusedAt(b, joint1 + 4 * 16, Bits(NAN), joint1 + 4 * 16) &&
              RefusedAt(b, center + 4 * 9, Bits(NAN), center + 4 * 9),
          "every value checked");
    // Without motion every word is 0.
    maniSpringState_Reset(b);
    CHECK(maniSpringState_Save(b, s_saved[0], size, NULL) == mani_success &&
              RefusedAt(b, h + 4 * 30, 1, h + 4 * 30),
          "a state without motion holds only zeros");
    CHECK(maniSpringState_Restore(b, s_saved[0], MANI_STATE_PREFIX_SIZE - 1).offset == 0 &&
              maniSpringState_Restore(b, s_saved[0], h - 1).offset == 12 &&
              maniSpringState_Restore(b, s_saved[0], size - 1).offset == 24 &&
              maniSpringState_Restore(NULL, s_saved[0], size).result == mani_errorInvalid &&
              maniSpringState_Restore(b, NULL, size).result == mani_errorInvalid &&
              maniSpringState_Save(NULL, s_saved[0], size, NULL) == mani_errorInvalid &&
              maniSpringState_Save(b, NULL, size, NULL) == mani_errorInvalid &&
              maniSpringState_Save(b, NULL, 1, NULL) == mani_errorInvalid,
          "the sizes and arguments checked");
    // A spring without a center keeps zeros in its center's words.
    MakeSet(&kSwing);
    a = NewState(0);
    CHECK(Frames(a, 1.0f / 60.0f, 2), "frames");
    CHECK(maniSpringState_Save(a, s_saved[0], size, NULL) == mani_success &&
              RefusedAt(a, center + 4 * 3, Bits(1.0f), center + 4 * 3),
          "no center, no transform");
}

static void TestRefusals(void)
{
    MakeSet(&kSwing);
    maniSpringState* state = NULL;
    size_t size = maniSpringSet_GetStateSize(&s_set);
    maniSpringSet other = s_set;
    other.skeletonIdentity ^= 1u;
    maniSpringSet more = s_set;
    more.boneCount += 1;
    // An odd count of words still gives a size of whole alignments: one
    // joint of the chain's two, a view that still fits its file.
    maniSpringSet odd = s_set;
    odd.jointCount = 1;
    CHECK(maniSpringSet_GetStateSize(&odd) % MANI_SPRING_STATE_ALIGNMENT == 0, "rounded up");
    CHECK(size > 0 && size % MANI_SPRING_STATE_ALIGNMENT == 0 &&
              maniSpringSet_GetStateSize(NULL) == 0,
          "the state's size, a multiple of its alignment");
    // The block, then the work area: per joint its head, per collider
    // and spring a bone, per collider a shape.
    uint64_t work = 14u * odd.jointCount + 10u * odd.colliderCount + 10u * odd.springCount +
                    9u * odd.colliderCount;
    CHECK(maniSpringWorkWords(&odd) == work &&
              maniSpringSet_GetStateSize(&odd) >=
                  sizeof(maniSpringState) + 4 * (size_t)(maniSpringBlockWords(&odd) + work),
          "room for the block and the work area");
    CHECK(maniInitSpringState(&more, &s_skeleton, s_memory[0], size, &state) == mani_errorInvalid,
          "a set of more bones than the skeleton");
    CHECK(maniInitSpringState(NULL, &s_skeleton, s_memory[0], size, &state) == mani_errorInvalid &&
              maniInitSpringState(&s_set, NULL, s_memory[0], size, &state) == mani_errorInvalid &&
              maniInitSpringState(&s_set, &s_skeleton, NULL, size, &state) == mani_errorInvalid &&
              maniInitSpringState(&s_set, &s_skeleton, s_memory[0], size, NULL) ==
                  mani_errorInvalid &&
              maniInitSpringState(&s_set, &s_skeleton, s_memory[0] + 4, size, &state) ==
                  mani_errorInvalid &&
              maniInitSpringState(&s_set, &s_lone, s_memory[0], size, &state) ==
                  mani_errorInvalid &&
              maniInitSpringState(&other, &s_skeleton, s_memory[0], size, &state) ==
                  mani_errorInvalid &&
              maniInitSpringState(&s_set, &s_skeleton, s_memory[0], size - 1, &state) ==
                  mani_errorCapacity &&
              state == NULL,
          "making a state checked");
    state = NewState(0);
    maniTransform bad = {{NAN, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}};
    maniTransform flat = {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 0.0f}, {1.0f, 1.0f, 1.0f}};
    CHECK(
        maniSpringState_Step(NULL, s_pose, NULL, NULL, NULL, 0.1f) == mani_errorInvalid &&
            maniSpringState_Step(state, NULL, NULL, NULL, NULL, 0.1f) == mani_errorInvalid &&
            maniSpringState_Step(state, s_pose, NULL, NULL, NULL, NAN) == mani_errorInvalid &&
            maniSpringState_Step(state, s_pose, NULL, NULL, NULL, INFINITY) == mani_errorInvalid &&
            maniSpringState_Step(state, s_pose, &bad, NULL, NULL, 0.1f) == mani_errorInvalid &&
            maniSpringState_Step(state, s_pose, &flat, NULL, NULL, 0.1f) == mani_errorInvalid &&
            maniSpringState_Step(state, s_lonePose, NULL, NULL, NULL, 0.1f) == mani_errorInvalid &&
            maniSpringState_Apply(NULL, s_pose) == mani_errorInvalid &&
            maniSpringState_Apply(state, NULL) == mani_errorInvalid &&
            maniSpringState_Apply(state, s_lonePose) == mani_errorInvalid,
        "the calls' arguments checked");
    maniPose* difference = NULL;
    CHECK(maniInitPose(&s_skeleton, s_differenceMemory, sizeof s_differenceMemory, &difference) ==
                  mani_success &&
              maniSkeleton_ComputePoseDifference(&s_skeleton, s_pose, s_pose, difference) ==
                  mani_success &&
              maniSpringState_Step(state, difference, NULL, NULL, NULL, 0.1f) ==
                  mani_errorInvalid &&
              maniSpringState_Apply(state, difference) == mani_errorInvalid,
          "a difference refused");
    // Applying before any step leaves the pose; a stale model is composed.
    CHECK(maniPose_SetRest(s_pose, &s_skeleton) == mani_success, "rest");
    maniTransform local = maniPose_GetLocal(s_pose, s_b[1]);
    maniPose_SetLocal(s_pose, s_root, maniPose_GetLocal(s_pose, s_root));
    CHECK(maniSpringState_Apply(state, s_pose) == mani_success, "applied");
    maniTransform after = maniPose_GetLocal(s_pose, s_b[1]);
    CHECK(memcmp(&local, &after, sizeof local) == 0 && maniPose_IsModelCurrent(s_pose),
          "no motion, no change");
}

static bool Near3(maniVec3 a, maniVec3 b)
{
    return Distance(a, b) < 1e-6f;
}

// A collision's direction and distance, or no collision.
static bool Hits(maniSpringShape shape, maniVec3 tail, maniVec3 direction, float distance)
{
    maniVec3 d = {0.0f, 0.0f, 0.0f};
    float at = 0.0f;
    return maniSpringCollide(&shape, tail, 0.1f, &d, &at) && Near3(d, direction) &&
           fabsf(at - distance) < 1e-6f;
}

static bool Misses(maniSpringShape shape, maniVec3 tail)
{
    maniVec3 d = {0.0f, 0.0f, 0.0f};
    float at = 0.0f;
    return !maniSpringCollide(&shape, tail, 0.1f, &d, &at);
}

static void TestShapes(void)
{
    const maniVec3 o = {0.0f, 0.0f, 0.0f};
    maniSpringShape ball = {o, o, 1.0f, maniColliderSphere, 0};
    CHECK(Misses(ball, (maniVec3){1.5f, 0.0f, 0.0f}) &&
              Hits(ball, (maniVec3){0.5f, 0.0f, 0.0f}, (maniVec3){1.0f, 0.0f, 0.0f}, -0.6f) &&
              Hits(ball, o, (maniVec3){0.0f, 1.0f, 0.0f}, -1.1f),
          "a sphere pushes out, up from its center");
    ball.inside = 1;
    CHECK(Misses(ball, (maniVec3){0.5f, 0.0f, 0.0f}) &&
              Hits(ball, (maniVec3){0.0f, 0.0f, 0.95f}, (maniVec3){0.0f, 0.0f, -1.0f}, -0.05f),
          "an inside sphere pulls in");
    maniSpringShape capsule = {o, {2.0f, 0.0f, 0.0f}, 0.5f, maniColliderCapsule, 0};
    CHECK(Misses(capsule, (maniVec3){1.0f, 0.7f, 0.0f}) &&
              Hits(capsule, (maniVec3){1.0f, 0.3f, 0.0f}, (maniVec3){0.0f, 1.0f, 0.0f}, -0.3f) &&
              Hits(capsule, (maniVec3){-0.3f, 0.0f, 0.0f}, (maniVec3){-1.0f, 0.0f, 0.0f}, -0.3f) &&
              Hits(capsule, (maniVec3){2.0f, 0.0f, 0.4f}, (maniVec3){0.0f, 0.0f, 1.0f}, -0.2f) &&
              Hits(capsule, (maniVec3){2.3f, 0.0f, 0.0f}, (maniVec3){1.0f, 0.0f, 0.0f}, -0.3f),
          "a capsule pushes out from its segment");
    capsule.inside = 1;
    CHECK(Misses(capsule, (maniVec3){1.0f, 0.3f, 0.0f}) &&
              Hits(capsule, (maniVec3){1.0f, -0.45f, 0.0f}, (maniVec3){0.0f, 1.0f, 0.0f}, -0.05f),
          "an inside capsule pulls in");
    maniSpringShape point = {o, o, 0.5f, maniColliderCapsule, 0};
    CHECK(Hits(point, (maniVec3){0.0f, 0.0f, 0.3f}, (maniVec3){0.0f, 0.0f, 1.0f}, -0.3f),
          "a capsule of no length is a sphere");
    maniSpringShape plane = {{0.0f, 1.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, 0.0f, maniColliderPlane, 0};
    CHECK(Misses(plane, (maniVec3){0.0f, 1.2f, 0.0f}) &&
              Hits(plane, (maniVec3){3.0f, 1.05f, 2.0f}, (maniVec3){0.0f, 1.0f, 0.0f}, -0.05f) &&
              Hits(plane, (maniVec3){0.0f, 0.5f, 0.0f}, (maniVec3){0.0f, 1.0f, 0.0f}, -0.6f),
          "a plane pushes along its normal");
}

static bool Limited(maniSpringLimit limit, float angle, float yaw, maniVec3 in, maniVec3 out)
{
    maniVec3 got = maniSpringLimitDirection(limit, angle, yaw, in);
    return Distance(got, out) < 1e-5f;
}

static void TestLimitDirections(void)
{
    const maniVec3 x = {1.0f, 0.0f, 0.0f};
    const maniVec3 y = {0.0f, 1.0f, 0.0f};
    const maniVec3 z = {0.0f, 0.0f, 1.0f};
    const maniVec3 down = {0.0f, -1.0f, 0.0f};
    float c = cosf(0.5f);
    float s = sinf(0.5f);
    CHECK(Limited(maniSpringLimitNone, 0.5f, 0.0f, down, down) &&
              Limited(maniSpringLimitCone, 0.5f, 0.0f, y, y) &&
              Limited(maniSpringLimitCone, 0.5f, 0.0f, x, (maniVec3){s, c, 0.0f}) &&
              Limited(maniSpringLimitCone, 0.5f, 0.0f, down, (maniVec3){0.0f, c, s}) &&
              Limited(maniSpringLimitCone, 0.5f, 0.0f, (maniVec3){0.6f, -0.8f, 0.0f},
                      (maniVec3){s, c, 0.0f}) &&
              Limited(maniSpringLimitCone, 0.5f, 0.0f, (maniVec3){0.0f, 0.95f, 0.31224990f},
                      (maniVec3){0.0f, 0.95f, 0.31224990f}),
          "a cone");
    CHECK(Limited(maniSpringLimitHinge, 0.5f, 0.0f, x, y) &&
              Limited(maniSpringLimitHinge, 0.5f, 0.0f, (maniVec3){0.6f, 0.8f, 0.0f}, y) &&
              Limited(maniSpringLimitHinge, 0.5f, 0.0f, (maniVec3){0.0f, 0.0f, -1.0f},
                      (maniVec3){0.0f, c, -s}) &&
              Limited(maniSpringLimitHinge, 0.5f, 0.0f, (maniVec3){0.6f, 0.0f, 0.8f},
                      (maniVec3){0.0f, c, s}) &&
              Limited(maniSpringLimitHinge, 0.5f, 0.0f, (maniVec3){0.0f, 0.95f, -0.31224990f},
                      (maniVec3){0.0f, 0.95f, -0.31224990f}),
          "a hinge in the yz plane");
    float cy = cosf(0.3f);
    CHECK(Limited(maniSpringLimitSpherical, 0.5f, 0.3f, y, y) &&
              Limited(maniSpringLimitSpherical, 0.5f, 0.3f, z, (maniVec3){0.0f, c, s}) &&
              Limited(maniSpringLimitSpherical, 0.5f, 0.3f, (maniVec3){0.0f, 0.0f, -1.0f},
                      (maniVec3){0.0f, c, -s}) &&
              Limited(maniSpringLimitSpherical, 0.5f, 0.3f, x, (maniVec3){sinf(0.3f), cy, 0.0f}) &&
              Limited(maniSpringLimitSpherical, 0.5f, 0.3f, (maniVec3){-1.0f, 0.0f, 0.0f},
                      (maniVec3){-sinf(0.3f), cy, 0.0f}) &&
              Limited(maniSpringLimitSpherical, 0.5f, 0.3f, down, (maniVec3){0.0f, c, s}) &&
              Limited(maniSpringLimitSpherical, 0.5f, 0.3f, (maniVec3){0.0f, -1.0f, -0.0f},
                      (maniVec3){0.0f, c, s}) &&
              Limited(maniSpringLimitSpherical, 3.0f, 1.5f, (maniVec3){0.6f, 0.8f, 0.0f},
                      (maniVec3){0.6f, 0.8f, 0.0f}),
          "a spherical limit's pitch and yaw");
}

static void TestScaleWords(void)
{
    // A head's scale is its model scale's largest, whichever axis.
    MakeSet(&kSwing);
    maniSpringState* state = NewState(0);
    s_rootLocal.scale = (maniVec3){1.0f, 2.0f, 3.0f};
    CHECK(Frame(state, 1.0f / 60.0f, NULL), "a frame");
    float z = SavedFloat(state, 24 + 13);
    s_rootLocal.scale = (maniVec3){1.0f, 3.0f, 2.0f};
    CHECK(Frame(state, 1.0f / 60.0f, NULL), "a frame");
    float y = SavedFloat(state, 24 + 13);
    Still();
    CHECK(fabsf(z - 3.0f) < 1e-5f && fabsf(y - 3.0f) < 1e-5f, "the largest scale");
}

static void TestClockRounding(void)
{
    // A clock and a delta whose sum rounds to a step though the step's
    // time is past the delta: the time is kept just short of the step,
    // which comes at the next call, not lost.
    MakeSet(&kSwing);
    maniSpringState* state = NewState(0);
    CHECK(Frames(state, 1.0f / 60.0f, 3), "frames");
    size_t size = SavedSpringSize(state);
    CHECK(maniSpringState_Save(state, s_saved[0], size, NULL) == mani_success, "saved");
    double clock = 0.0020946870247522975;
    uint64_t bits = 0;
    memcpy(&bits, &clock, sizeof bits);
    maniStoreU64(s_saved[0] + MANI_SPRING_STATE_HEADER_SIZE + 8, bits);
    CHECK(maniSpringState_Restore(state, s_saved[0], size).result == mani_success, "restored");
    CHECK(Frame(state, 0.014571979641914368f, NULL), "a frame");
    CHECK(maniSpringState_Save(state, s_saved[1], size, NULL) == mani_success, "saved");
    memcpy(&clock, s_saved[1] + MANI_SPRING_STATE_HEADER_SIZE + 8, sizeof clock);
    CHECK(clock > 0.0166 && clock < 1.0 / 60.0, "the clock just short of a step");
    CHECK(maniSpringState_Restore(state, s_saved[1], size).result == mani_success,
          "and restorable");
}

// A call keeps the pose it read as the next call's last inputs: each
// joint's head position, rotation and largest scale and its tail's
// position, each collider's bone, as the pose's model space holds them.
static void TestKeptInputs(void)
{
    Config c = kSwing;
    c.collider = 1;
    MakeSet(&c);
    maniSpringState* state = NewState(0);
    CHECK(maniPose_SetRest(s_pose, &s_skeleton) == mani_success, "rest");
    maniTransform b1 = maniPose_GetLocal(s_pose, s_b[1]);
    b1.rotation = (maniQuat){0.0f, sinf(0.3f), 0.0f, cosf(0.3f)};
    b1.scale = (maniVec3){1.0f, 1.5f, 1.0f};
    maniPose_SetLocal(s_pose, s_b[1], b1);
    CHECK(maniSpringState_Step(state, s_pose, NULL, NULL, NULL, 1.0f / 60.0f) == mani_success,
          "stepped");
    const uint32_t* block = maniSpringConstBlock(state);
    bool same = true;
    for (uint32_t j = 0; j < s_set.jointCount; ++j)
    {
        const uint8_t* e = maniSpringJoint(&s_set, j);
        maniTransform head =
            maniPose_GetModelTransform(s_pose, maniLoadU32(e + maniSpringJointHead));
        maniAffine tail = maniPose_GetModel(s_pose, maniLoadU32(e + maniSpringJointTail));
        uint64_t at = maniSpringJointAt(j);
        maniVec3 p = maniSpringVec(block, at + maniSpringHeadPosition);
        maniQuat q = maniSpringQuat(block, at + maniSpringHeadRotation);
        maniVec3 t = maniSpringVec(block, at + maniSpringTailPosition);
        float largest =
            fabsf(head.scale.x) > fabsf(head.scale.y) ? fabsf(head.scale.x) : fabsf(head.scale.y);
        largest = fabsf(head.scale.z) > largest ? fabsf(head.scale.z) : largest;
        same = same && memcmp(&p, &head.translation, sizeof p) == 0 &&
               memcmp(&q, &head.rotation, sizeof q) == 0 &&
               maniSpringWord(block, at + maniSpringHeadScale) == largest && t.x == tail.m[9] &&
               t.y == tail.m[10] && t.z == tail.m[11];
    }
    maniTransform bone =
        maniPose_GetModelTransform(s_pose, maniLoadU32(maniSpringCollider(&s_set, 0)));
    maniVec3 kept = maniSpringVec(block, maniSpringColliderAt(&s_set, 0) + 7);
    CHECK(same && memcmp(&kept, &bone.scale, sizeof kept) == 0, "the inputs kept as read");
}

// A state is opaque state the caller holds: memory no init wrote, here
// every byte 0xA5, is refused by every call, and Reset leaves it. A state keeps the views its
// init copied, so the caller's views changed after the init (counts far
// past the set's, a skeleton without a base) change nothing: the state,
// in a heap block of exactly its size, steps, applies, saves and restores
// as one made from the views as they were, reading and writing only
// within its block and work area.
static void TestStateChecked(void)
{
    MakeSet(&kSwing);
    size_t size = maniSpringSet_GetStateSize(&s_set);
    uint8_t* zeroBlock = NULL;
    uint8_t* zero = TestExactCopy(size, &zeroBlock);
    CHECK(zero != NULL, "a block of the state's size");
    memset(zero, 0xA5, size);
    maniSpringState* unmade = (maniSpringState*)(void*)zero;
    uint8_t saved[4096];
    size_t savedSize = 0;
    maniSpringState* made = NewState(0);
    CHECK(maniSpringState_Save(made, saved, sizeof saved, &savedSize) == mani_success,
          "a saved state");
    maniSpringState_Reset(unmade);
    bool untouched = true;
    for (size_t i = 0; i < size; ++i)
    {
        untouched = untouched && zero[i] == 0xA5;
    }
    CHECK(maniSpringState_Step(unmade, s_pose, NULL, NULL, NULL, 0.1f) == mani_errorInvalid &&
              maniSpringState_Apply(unmade, s_pose) == mani_errorInvalid &&
              maniSpringState_Save(unmade, saved, sizeof saved, NULL) == mani_errorInvalid &&
              maniSpringState_Restore(unmade, saved, savedSize).result == mani_errorInvalid &&
              untouched,
          "memory no init wrote refused, and left by Reset");
    // A made state's copy with its stamp changed: whole otherwise, and
    // still refused.
    memcpy(zero, made, size);
    unmade->stamp ^= 1u;
    CHECK(maniSpringState_Step(unmade, s_pose, NULL, NULL, NULL, 0.1f) == mani_errorInvalid &&
              maniSpringState_Apply(unmade, s_pose) == mani_errorInvalid &&
              maniSpringState_Save(unmade, saved, sizeof saved, NULL) == mani_errorInvalid &&
              maniSpringState_Restore(unmade, saved, savedSize).result == mani_errorInvalid,
          "a state of another stamp refused");
    static maniSpringSet held;
    static maniSkeleton heldSkeleton;
    held = s_set;
    heldSkeleton = s_skeleton;
    uint8_t* block = NULL;
    uint8_t* memory = TestExactCopy(size, &block);
    maniSpringState* state = NULL;
    CHECK(memory != NULL &&
              maniInitSpringState(&held, &heldSkeleton, memory, size, &state) == mani_success,
          "a state in a block of its size");
    held.jointCount = 60000;
    held.colliderCount = 60000;
    held.springCount = 60000;
    maniSpringState* other = NewState(1);
    uint8_t mine[4096];
    uint8_t theirs[4096];
    CHECK(Frames(state, 1.0f / 60.0f, 20) && Frames(other, 1.0f / 60.0f, 20) &&
              maniSpringState_Save(state, mine, sizeof mine, NULL) == mani_success &&
              maniSpringState_Save(other, theirs, sizeof theirs, NULL) == mani_success &&
              memcmp(mine, theirs, SavedSpringSize(other)) == 0,
          "the set's view changed after the init changes nothing");
    heldSkeleton.base = NULL;
    maniPose_SetLocal(s_pose, s_root, maniPose_GetLocal(s_pose, s_root));
    CHECK(Frames(state, 1.0f / 60.0f, 5) && Frames(other, 1.0f / 60.0f, 5) &&
              maniSpringState_Save(state, mine, sizeof mine, NULL) == mani_success &&
              maniSpringState_Save(other, theirs, sizeof theirs, NULL) == mani_success &&
              memcmp(mine, theirs, SavedSpringSize(other)) == 0,
          "the skeleton's view changed after the init changes nothing");
    maniSpringState_Reset(state);
    CHECK(maniSpringState_Restore(state, theirs, SavedSpringSize(other)).result == mani_success &&
              maniSpringState_Save(state, mine, sizeof mine, NULL) == mani_success &&
              memcmp(mine, theirs, SavedSpringSize(other)) == 0,
          "reset and restored within the block");
    free(block);
    free(zeroBlock);
}

// Bytes changed after the open are read only within the set, the state
// and the pose, and give what the header says. On a chain colliding with
// the ball behind the far spheres (more links than an apply makes at
// once), a spring's joint and link counts made far past the set's are cut
// at the set's end, and a link's collider made past the colliders, a far
// sphere's, is skipped: each steps and applies as the set as it was. A
// spring's first joint and first link made past the set's leave it none,
// and it steps and applies within the set and the state.
static void TestChangedBytes(void)
{
    Config c = kSwing;
    c.collider = 1;
    s_crowd = true;
    MakeSet(&c);
    s_crowd = false;
    size_t setSize = (size_t)s_set.size;
    uint8_t* setBlock = NULL;
    uint8_t* bytes = TestExactCopy(setSize, &setBlock);
    CHECK(bytes != NULL, "a block of the set's length");
    memcpy(bytes, s_set.base, setSize);
    static maniSpringSet changed;
    CHECK(maniOpenSpringSet(bytes, setSize, &changed).result == mani_success, "the copy opened");
    uint8_t* spring = bytes + changed.sections[1];
    uint8_t* links = bytes + changed.sections[3];
    const uint32_t words[5][2] = {{4, 1000}, {12, 1000}, {0, 1000}, {0, 1000}, {8, 1000}};
    const char* what[5] = {"a joint count past the joints cut at their end",
                           "a link count past the links cut at their end",
                           "a link's collider past the colliders skipped",
                           "a first joint past the joints: none",
                           "a first link past the links: none"};
    for (uint32_t k = 0; k < 5; ++k)
    {
        size_t size = maniSpringSet_GetStateSize(&changed);
        uint8_t* stateBlock = NULL;
        uint8_t* memory = TestExactCopy(size, &stateBlock);
        maniSpringState* state = NULL;
        CHECK(memory != NULL &&
                  maniInitSpringState(&changed, &s_skeleton, memory, size, &state) == mani_success,
              "a state in a block of its size");
        uint8_t* word = k == 2 ? links + words[k][0] : spring + words[k][0];
        uint32_t kept = maniLoadU32(word);
        maniStoreU32(word, words[k][1]);
        maniSpringState* other = NewState(1);
        uint8_t mine[4096];
        uint8_t theirs[4096];
        bool same = k < 3;
        CHECK(Frames(state, 1.0f / 60.0f, 30) && Frames(other, 1.0f / 60.0f, 30) &&
                  maniSpringState_Save(state, mine, sizeof mine, NULL) == mani_success &&
                  maniSpringState_Save(other, theirs, sizeof theirs, NULL) == mani_success &&
                  (!same || memcmp(mine, theirs, SavedSpringSize(other)) == 0),
              what[k]);
        maniStoreU32(word, kept);
        free(stateBlock);
    }
    free(setBlock);
}

int main(void)
{
    Setup();
    TestShapes();
    TestLimitDirections();
    TestStepBound();
    TestReset();
    TestSaveRestore();
    TestRefusals();
    TestStateChecked();
    TestChangedBytes();
    TestScaleWords();
    TestClockRounding();
    TestKeptInputs();
    maniDestroyBuilder(s_builder);
    return s_failures == 0 ? 0 : 1;
}
