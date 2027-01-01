// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Spring bones' external force and wind on the fixture's chain: a
// force moves the chain as gravity of the same size and direction does,
// in the world whatever the character's turn, scaled with the head, at
// the reference's step and at another; a wind changing every frame moves
// alike at 30, 60 and 144 Hz hosts, the force interpolated between calls;
// a steady force steady from the first call, and from the first after a
// reset, at 30 and 120 Hz hosts; no force ramping down as a zero force,
// stopped at once by a call of no time. The air's velocity: a character
// that goes through still air as one that stands in air coming at it, and
// one that goes with the air as one in none, at any drag; more drag taken
// further, and by a drag that grows with the speed to the lift that the
// balance gives at any step rate; alike at every host rate. A teleport leaves the tails behind
// unless the state is reset. A force or air not finite is refused
// and a saved state's are checked. The poses of a chain under a character
// that turns as it goes, with a limit and a ball, in still air and in a
// wind with a growing drag, are pinned.

#include "spring_fixture.h"
#include "spring_state.h"

#include "maul-anim/base.h"
#include "maul-anim/pose.h"
#include "maul-anim/spring.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>

// The pinned runs' poses. They change only with a deliberate change of
// results, which the pull request names.
// At the reference rate, and at another.
#define PINNED_RUN_HASH   0x66ab2ad41cb07324ull
#define PINNED_OTHER_HASH 0xc4b5c613f49a918aull

static const Config kStill = {
    0.5f, 0.0f, 0.2f, maniSpringLimitNone, 0.0f, MANI_NO_BONE, 0, {0.0f, 0.0f, 0.0f}, 0.0f, 0.0f};

// The last tail after frames at 60 Hz under the placement.
static maniVec3 After(uint32_t frames, const maniTransform* place)
{
    maniSpringState* state = NewState(0);
    for (uint32_t i = 0; i < frames; ++i)
    {
        CHECK(Frame(state, 1.0f / 60.0f, place), "a frame");
    }
    return Position(s_b[2]);
}

// A force as gravity: the chain moves as under gravity of the force's
// size and direction, in the world (the character turned a quarter about
// x, the force still along the world's -y, across the chain), scaled
// with b0.
static void TestAsGravity(void)
{
    const maniTransform turned = {
        {0.3f, 0.0f, 0.0f}, {0.70710678f, 0.0f, 0.0f, 0.70710678f}, {1.0f, 1.0f, 1.0f}};
    const maniTransform* places[2] = {NULL, &turned};
    for (int scaled = 0; scaled < 3; ++scaled)
    {
        for (int p = 0; p < 2; ++p)
        {
            // The third pass steps at 120 Hz: a step's share of the force
            // is no longer the reference frame's.
            Config c = kStill;
            c.rate = scaled == 2 ? 120.0f : 0.0f;
            Still();
            s_b0Scale = scaled == 1 ? (maniVec3){1.5f, 1.5f, 1.5f} : s_b0Scale;
            c.gravity = 1.5f;
            MakeSet(&c);
            maniVec3 gravity = After(90, places[p]);
            Still();
            s_b0Scale = scaled == 1 ? (maniVec3){1.5f, 1.5f, 1.5f} : s_b0Scale;
            c.gravity = 0.0f;
            MakeSet(&c);
            s_force = (maniVec3){0.0f, -1.5f, 0.0f};
            s_forced = true;
            maniVec3 forced = After(90, places[p]);
            s_forced = false;
            maniVec3 none = After(90, places[p]);
            CHECK(Distance(gravity, forced) < 1e-5f && Distance(forced, none) > 0.05f,
                  "a force moves the chain as gravity of its size does");
        }
    }
    Still();
}

// The chain's last tail after a second of a wind across the chain (along
// z) changing at a hertz, at a host rate.
static maniVec3 AfterWind(uint32_t rate)
{
    maniSpringState* state = NewState(0);
    s_forced = true;
    for (uint32_t i = 1; i <= rate; ++i)
    {
        s_force = (maniVec3){0.0f, 0.0f, 3.0f * sinf(6.2831853f * (float)i / (float)rate)};
        CHECK(Frame(state, 1.0f / (float)rate, NULL), "a frame");
    }
    Still();
    return Position(s_b[2]);
}

static void TestHostRates(void)
{
    MakeSet(&kStill);
    maniVec3 at60 = AfterWind(60);
    maniVec3 calm = After(60, NULL);
    // Interpolated between frames, the wind moves the chain alike at
    // every host rate; held over a call, it would not.
    CHECK(Distance(at60, calm) > 0.05f && Distance(AfterWind(30), at60) < 2e-3f &&
              Distance(AfterWind(144), at60) < 5e-4f,
          "a changing wind alike at every host rate");
}

// The chain's last tail after a second of a steady force from the first
// call (or the first after a reset, a half second of another force
// before it) at a host rate.
static maniVec3 AfterSteady(uint32_t rate, bool reset)
{
    maniSpringState* state = NewState(0);
    s_forced = true;
    if (reset)
    {
        s_force = (maniVec3){2.0f, 0.0f, 0.0f};
        CHECK(Frames(state, 1.0f / 60.0f, 30), "frames before");
        maniSpringState_Reset(state);
    }
    s_force = (maniVec3){0.0f, 0.0f, 3.0f};
    CHECK(Frames(state, 1.0f / (float)rate, rate), "a second of a steady force");
    Still();
    return Position(s_b[2]);
}

static void TestFirstCall(void)
{
    // The first call has no last force and takes its own for both ends:
    // a steady force is steady from the first step at any host rate.
    MakeSet(&kStill);
    maniVec3 at30 = AfterSteady(30, false);
    maniVec3 calm = After(60, NULL);
    CHECK(Distance(at30, calm) > 0.05f && Distance(AfterSteady(120, false), at30) < 1e-5f,
          "a steady force from the first call alike at two rates");
    CHECK(Distance(AfterSteady(30, true), at30) < 1e-5f &&
              Distance(AfterSteady(120, true), at30) < 1e-5f,
          "and from the first call after a reset");
}

static void TestNoForce(void)
{
    // No force after one ramps it down over the call; a call of no time
    // without it first stops it at once.
    MakeSet(&kStill);
    maniVec3 tails[3];
    for (int k = 0; k < 3; ++k)
    {
        maniSpringState* state = NewState(0);
        s_forced = true;
        s_force = (maniVec3){0.0f, 0.0f, 3.0f};
        CHECK(Frames(state, 1.0f / 60.0f, 30), "frames in a force");
        s_forced = k == 2;
        s_force = (maniVec3){0.0f, 0.0f, 0.0f};
        if (k == 1)
        {
            CHECK(Frame(state, 0.0f, NULL), "a call of no time without a force");
        }
        CHECK(Frame(state, 0.25f, NULL), "a call without a force");
        tails[k] = Position(s_b[2]);
    }
    Still();
    CHECK(Distance(tails[0], tails[1]) > 1e-3f && Distance(tails[0], tails[2]) == 0.0f,
          "no force ramps down as a zero force does; stopped at once by a call of no time");
}

// The last tail, in the character's space, after frames at 60 Hz of a
// character that goes at a velocity, turned as place says, in air of a
// velocity (NULL for none given).
static maniVec3 InAir(uint32_t frames, maniTransform place, maniVec3 going, const maniVec3* air)
{
    maniSpringState* state = NewState(0);
    s_airy = air != NULL;
    s_air = air != NULL ? *air : s_air;
    maniVec3 from = place.translation;
    for (uint32_t i = 0; i < frames; ++i)
    {
        float t = (float)i / 60.0f;
        place.translation =
            (maniVec3){from.x + going.x * t, from.y + going.y * t, from.z + going.z * t};
        CHECK(Frame(state, 1.0f / 60.0f, &place), "a frame in the air");
    }
    s_airy = false;
    return Position(s_b[2]);
}

static void TestAir(void)
{
    // Only the velocity against the air counts: a character that goes
    // through still air is as one that stands in air coming at it, and one
    // that goes with the air as one that stands in still air, whatever the
    // drag, growing or not, turned or not, at the reference's step or half of it. The rest
    // is the rounding of a place up to 16 away.
    const maniTransform places[2] = {
        {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}},
        {{0.3f, 0.0f, 0.0f}, {0.70710678f, 0.0f, 0.0f, 0.70710678f}, {1.0f, 1.0f, 1.0f}}};
    const maniVec3 none = {0.0f, 0.0f, 0.0f};
    const maniVec3 going = {0.5f, 0.0f, 1.5f};
    const maniVec3 against = {-0.5f, 0.0f, -1.5f};
    static const float kDrags[2] = {0.1f, 0.6f};
    maniVec3 blown[2];
    Still();
    for (int k = 0; k < 16; ++k)
    {
        const maniTransform place = places[k / 2 % 2];
        s_growth = k >= 8 ? 0.2f : 0.0f;
        Config c = kStill;
        c.drag = kDrags[k % 2];
        c.rate = k % 8 >= 4 ? 120.0f : 0.0f;
        MakeSet(&c);
        maniVec3 still = InAir(600, place, none, NULL);
        maniVec3 stands = InAir(600, place, none, &against);
        CHECK(Distance(stands, still) > 0.02f &&
                  Distance(stands, InAir(600, place, going, NULL)) < 5e-4f,
              "through still air as in air that comes");
        CHECK(Distance(still, InAir(600, place, going, &going)) < 5e-4f, "with the air as in none");
        CHECK(Distance(still, InAir(600, place, none, &none)) == 0.0f, "air at rest as none");
        blown[k % 2] = k < 2 ? stands : blown[k % 2];
    }
    s_growth = 0.0f;
    // The same air takes the tail of more drag further.
    Config c = kStill;
    c.drag = kDrags[0];
    MakeSet(&c);
    maniVec3 still = InAir(600, places[0], none, NULL);
    CHECK(Distance(blown[1], still) > 2.0f * Distance(blown[0], still), "by each joint's drag");
    // Without drag the air has no hold.
    c.drag = 0.0f;
    MakeSet(&c);
    CHECK(Distance(InAir(50, places[0], none, NULL), InAir(50, places[0], none, &against)) == 0.0f,
          "no drag, no wind");
}

// A chain without stiffness hangs in steady air along what gravity and the
// air's hold make together: across by (drag + growth * speed) * speed,
// down by the gravity power. So it is at any step rate, whatever the speed.
static void TestLift(void)
{
    static const float kRates[3] = {30.0f, 60.0f, 144.0f};
    static const float kSpeeds[4] = {1.0f, 4.0f, 12.0f, 40.0f};
    static const float kGrowths[2] = {0.0f, 0.05f};
    Still();
    for (int k = 0; k < 24; ++k)
    {
        Config c = kStill;
        c.stiffness = 0.0f;
        c.gravity = 1.0f;
        c.drag = 0.05f;
        c.rate = kRates[k % 3];
        s_growth = kGrowths[k / 12];
        MakeSet(&c);
        double speed = (double)kSpeeds[k / 3 % 4];
        s_airy = true;
        s_air = (maniVec3){(float)speed, 0.0f, 0.0f};
        CHECK(Frames(NewState(0), 1.0f / 60.0f, 1200), "twenty seconds of air");
        maniVec3 a = Position(s_b[1]);
        maniVec3 b = Position(s_b[2]);
        double lift = atan2((double)(b.x - a.x), (double)(a.y - b.y));
        double want = atan2(((double)c.drag + (double)s_growth * speed) * speed, 1.0);
        CHECK(fabs(lift - want) < 1e-3, "hangs where gravity and the air leave it");
    }
    s_growth = 0.0f;
    Still();
}

// A character set down 100 away in one frame: the tails point the way it
// came from, in moving air as in none, unless the state is reset, which
// makes it a new state's at the new place.
static void TestTeleport(void)
{
    const maniTransform here = {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}};
    maniTransform there = here;
    there.translation.x = 100.0f;
    Still();
    MakeSet(&kStill);
    for (int airy = 0; airy < 2; ++airy)
    {
        s_airy = airy == 1;
        s_air = (maniVec3){0.0f, 0.0f, 4.0f};
        maniSpringState* states[3] = {NewState(0), NewState(1), NULL};
        maniVec3 tails[3];
        for (int k = 0; k < 2; ++k)
        {
            for (int i = 0; i < 60; ++i)
            {
                CHECK(Frame(states[k], 1.0f / 60.0f, &here), "a frame before");
            }
            tails[2] = Position(s_b[2]);
            if (k == 1)
            {
                maniSpringState_Reset(states[k]);
            }
            CHECK(Frame(states[k], 1.0f / 60.0f, &there), "the frame after");
            tails[k] = Position(s_b[2]);
        }
        states[2] = NewState(0);
        CHECK(Frame(states[2], 1.0f / 60.0f, &there), "a new state's frame");
        maniVec3 fresh = Position(s_b[2]);
        CHECK(tails[0].x < tails[2].x - 0.5f, "the tails left behind");
        CHECK(Distance(tails[1], fresh) == 0.0f, "reset, as a new state there");
    }
    Still();
}

// A gust that changes every frame moves the chain alike at every host
// rate, and a steady one is steady from the first call.
static maniVec3 AfterGust(uint32_t rate, bool steady)
{
    maniSpringState* state = NewState(0);
    s_airy = true;
    for (uint32_t i = 0; i <= 2 * rate; ++i)
    {
        float t = (float)i / (float)rate;
        s_air = (maniVec3){0.0f, 0.0f, steady ? 4.0f : 4.0f * sinf(6.2831853f * t)};
        CHECK(Frame(state, 1.0f / (float)rate, NULL), "a frame in a gust");
    }
    s_airy = false;
    return Position(s_b[2]);
}

static void TestAirRates(void)
{
    Still();
    MakeSet(&kStill);
    for (int k = 0; k < 2; ++k)
    {
        maniVec3 at60 = AfterGust(60, k == 1);
        CHECK(Distance(at60, After(120, NULL)) > 0.02f &&
                  Distance(AfterGust(30, k == 1), at60) < 5e-3f &&
                  Distance(AfterGust(144, k == 1), at60) < 5e-3f,
              "a gust alike at every host rate");
    }
}

static void TestRefusalsAndSaved(void)
{
    MakeSet(&kStill);
    maniSpringState* state = NewState(0);
    CHECK(maniPose_SetRest(s_pose, &s_skeleton) == mani_success, "rest");
    const maniVec3 bad[3] = {{NAN, 0.0f, 0.0f}, {0.0f, INFINITY, 0.0f}, {0.0f, 0.0f, -INFINITY}};
    bool refused = true;
    for (int k = 0; k < 3; ++k)
    {
        refused =
            refused &&
            maniSpringState_Step(state, s_pose, NULL, &bad[k], NULL, 0.01f) == mani_errorInvalid &&
            maniSpringState_Step(state, s_pose, NULL, NULL, &bad[k], 0.01f) == mani_errorInvalid;
    }
    CHECK(refused, "a force or air not finite refused");
    const maniVec3 wind = {0.5f, 0.0f, 0.25f};
    const maniVec3 air = {1.0f, 2.0f, 3.0f};
    CHECK(maniSpringState_Step(state, s_pose, NULL, &wind, &air, 1.0f / 60.0f) == mani_success &&
              maniSpringState_Step(state, s_pose, NULL, &wind, &air, 1.0f / 60.0f) == mani_success,
          "stepped in a wind");
    maniVec3 kept = maniSpringVec(maniSpringConstBlock(state), maniSpringForce);
    CHECK(kept.x == 0.5f && kept.y == 0.0f && kept.z == 0.25f, "the call's force kept");
    kept = maniSpringVec(maniSpringConstBlock(state), maniSpringAir);
    CHECK(kept.x == 1.0f && kept.y == 2.0f && kept.z == 3.0f, "and its air");
    size_t size = SavedSpringSize(state);
    CHECK(maniSpringState_Save(state, s_saved[0], size, NULL) == mani_success, "saved");
    maniStoreU32(s_saved[0] + MANI_SPRING_STATE_HEADER_SIZE + 4 * (maniSpringForce + 1),
                 0x7FC00000u);
    maniFileResult r = maniSpringState_Restore(state, s_saved[0], size);
    CHECK(r.result == mani_errorFormat &&
              r.offset == MANI_SPRING_STATE_HEADER_SIZE + 4 * (maniSpringForce + 1),
          "a saved force not finite refused at its word");
    CHECK(maniSpringState_Save(state, s_saved[0], size, NULL) == mani_success, "saved again");
    maniStoreU32(s_saved[0] + MANI_SPRING_STATE_HEADER_SIZE + 4 * (maniSpringAir + 2), 0x7F800000u);
    r = maniSpringState_Restore(state, s_saved[0], size);
    CHECK(r.result == mani_errorFormat &&
              r.offset == MANI_SPRING_STATE_HEADER_SIZE + 4 * (maniSpringAir + 2),
          "a saved air not finite likewise");
}

// The chain's locals hashed over three seconds of a character that turns
// and bobs on its way, at two host rates in turn. The path uses only
// arithmetic, which is the same on every platform.
static uint64_t HashRun(uint64_t hash, const Config* c)
{
    MakeSet(c);
    maniSpringState* state = NewState(0);
    for (int i = 0; i < 180; ++i)
    {
        float t = (float)(i - 90) / 64.0f;
        // A turn about y by twice the angle whose tangent is t.
        float n = 1.0f / (1.0f + t * t);
        float bob = (float)(i % 24 < 12 ? i % 12 : 12 - i % 12) / 128.0f;
        maniTransform place = {{3.0f * t, 0.0f, t * t},
                               {0.0f, 2.0f * t * n, 0.0f, (1.0f - t * t) * n},
                               {1.0f, 1.0f, 1.0f}};
        s_rootLocal.translation.y = bob;
        CHECK(Frame(state, i % 3 != 0 ? 1.0f / 64.0f : 1.0f / 90.0f, &place), "a frame");
        for (int k = 0; k < 3; ++k)
        {
            maniTransform local = maniPose_GetLocal(s_pose, s_b[k]);
            hash = maniHash64(hash, &local, (int64_t)sizeof local);
        }
    }
    return hash;
}

static void CheckPinned(uint64_t hash, uint64_t pinned)
{
    CHECK(hash == pinned, "the same bits on every platform and backend");
    if (hash != pinned)
    {
        printf("pinned 0x%016llx\n", (unsigned long long)hash);
    }
}

// In a wind and under a force, with a drag that grows; then the same about
// a center.
static uint64_t HashWind(uint64_t hash, float rate)
{
    Config c = kSwing;
    c.rate = rate;
    c.drag = 0.05f;
    s_growth = 0.05f;
    s_airy = true;
    s_air = (maniVec3){2.0f, 0.5f, -3.0f};
    s_forced = true;
    s_force = (maniVec3){0.25f, 0.0f, 0.5f};
    hash = HashRun(hash, &c);
    c.center = s_root;
    hash = HashRun(hash, &c);
    s_growth = 0.0f;
    Still();
    return hash;
}

static void TestPinned(void)
{
    // In still air under a limit and beside the ball.
    Still();
    Config c = kSwing;
    c.limit = maniSpringLimitCone;
    c.angle = 1.2f;
    c.collider = 1;
    uint64_t hash = HashRun(MANI_HASH_INIT, &c);
    CheckPinned(HashWind(hash, 0.0f), PINNED_RUN_HASH);
    Still();
    c.rate = 90.0f;
    hash = HashRun(MANI_HASH_INIT, &c);
    CheckPinned(HashWind(hash, 90.0f), PINNED_OTHER_HASH);
}

int main(void)
{
    Setup();
    TestAsGravity();
    TestHostRates();
    TestFirstCall();
    TestNoForce();
    TestAir();
    TestLift();
    TestTeleport();
    TestAirRates();
    TestRefusalsAndSaved();
    TestPinned();
    maniDestroyBuilder(s_builder);
    return s_failures == 0 ? 0 : 1;
}
