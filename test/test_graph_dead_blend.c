// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Dead blending: the walk extrapolated from its last output
// at its speed and blended into the run, over the shortest stop, one
// lengthened and nearly the longest; a still turn slerped into the next;
// scale in log space, an axis turned negative holding; a turn's speed and
// distance on the shorter arc; a tiny speed; no speed over a step of 0;
// no time to last carrying nothing; saved mid-blend and restored, a time
// no capture gives refused.

#include "graph_dead_blend.h"
#include "graph_inertia_fixture.h"
#include "pose_memory.h"

// Dead blending's capture word k of bone b: the last output 0 to 9, the
// speeds 10 to 18, the seconds they last 19 to 27.
static float DeadWord(maniGraphInstance* instance, const maniGraph* g, uint32_t b, uint32_t k)
{
    return maniGraphInertiaGet(Block(instance, g, 3), CaptureAt(maniGraphDeadBlending, b) + k);
}

// The seconds a speed v lasts, the input d away: 0.1, and where d lies
// ahead by r more than that stop covers, as much of 0.3 more as covers
// the reciprocal of the sum of the reciprocals of r and of |v| 0.3 / 2.
static double Lasts(double v, double d)
{
    double speed = fabs(v);
    double r = (v < 0.0 ? -d : d) - 0.5 * 0.1 * speed;
    if (r <= 0.0)
    {
        return 0.1;
    }
    double glide = 0.5 * 0.3 * speed;
    return 0.1 + (speed > 0.0 ? 2.0 * (1.0 / (1.0 / r + 1.0 / glide)) / speed : 0.3);
}

// How far a speed v falling evenly to 0 over s seconds goes in t: the
// mean of its speeds at the ends, times the time it moved.
static double Gone(double v, double s, double t)
{
    double u = t < s ? t : s;
    return 0.5 * (v + v * (1.0 - u / s)) * u;
}

// The walk extrapolated from x at speed v, lasting s, t seconds in,
// blended into the run's xIn by the smoothstep of t over 0.5.
static double Extrapolated(double x, double v, double s, double t, double xIn)
{
    double e = x + Gone(v, s, t);
    double u = t / 0.5;
    double w = u * u * (3.0 - 2.0 * u);
    return e + (xIn - e) * w;
}

// The walk at twice its speed away from the run: the shortest stop;
// backward toward it: a longer one; slowly toward it: nearly the
// longest. Each extrapolated and blended into the run, the run
// alone at the half second.
static void TestDead(void)
{
    static const float kSpeeds[3] = {2.0f, -1.0f, -0.1f};
    static const double kLast[3] = {0.6, 0.7, 0.97};
    static const double kLasts[3] = {0.1, 0.34375, 0.39539};
    for (int k = 0; k < 3; ++k)
    {
        maniGraph g;
        maniGraphInstance* instance = Eased(Dead(), 3, kSpeeds[k], 1, &g);
        Steps(instance, 3);
        Pull(instance, 0);
        maniTransform x = Step(instance, 0.1f, 0);
        double y = Lasts((double)kSpeeds[k], -kLast[k]);
        CHECK(NearF(DeadWord(instance, &g, 0, 0), kLast[k]) &&
                  fabs((double)DeadWord(instance, &g, 0, 10) - (double)kSpeeds[k]) < 1e-4 &&
                  fabs((double)DeadWord(instance, &g, 0, 19) - y) < 1e-4 &&
                  fabs(y - kLasts[k]) < 1e-4 && DeadWord(instance, &g, 0, 11) == 0.0f &&
                  DeadWord(instance, &g, 0, 13) == 0.0f,
              "captured: the last output, its speed, how long it lasts");
        double want = Extrapolated(kLast[k], (double)kSpeeds[k], y, 0.1, 0.0);
        CHECK(fabs((double)x.translation.x - want) < 1e-4 && x.translation.y == 1.0f,
              "extrapolated and blended into the run");
        for (int s = 1; s <= 3; ++s)
        {
            x = Step(instance, 0.1f, 0);
            want = Extrapolated(kLast[k], (double)kSpeeds[k], y, 0.1 * (s + 1), 0.3 * s);
            CHECK(fabs((double)x.translation.x - want) < 1e-4, "blending on");
        }
        x = Step(instance, 0.1f, 0);
        CHECK(Run(x.translation.x, 0.4) &&
                  (Block(instance, &g, 3)[0] & maniGraphInertiaActive) == 0,
              "the run alone at the half second");
    }
}

// The spine still in turn A, then turn B: no speed, so turn A slerped
// into turn B by the smoothstep.
static void TestDeadRotation(void)
{
    maniGraph g;
    maniGraphNodeSource node = Dead();
    node.inertialize.trigger = MANI_NO_PARAMETER;
    maniGraphInstance* instance = Eased(node, 7, 1.0f, 8, &g);
    Steps(instance, 2);
    Pull(instance, 0);
    maniTransform x = Step(instance, 0.1f, 1);
    maniQuat a = {0.0f, 0.0f, 1.0f, 0.0f};
    maniQuat b = {0.0f, 0.0f, -0.9f, 0.43588989f};
    maniQuat want = maniQuatSlerp(a, b, 0.104f);
    CHECK(DeadWord(instance, &g, 1, 15) == 0.0f && NearF(x.rotation.z, (double)want.z) &&
              NearF(x.rotation.w, (double)want.w),
          "turn A slerped into turn B");
    for (int k = 0; k < 4; ++k)
    {
        x = Step(instance, 0.1f, 1);
    }
    CHECK(NearF(x.rotation.z, -0.9) && NearF(x.rotation.w, 0.43588989), "turn B alone at the end");
}

static _Alignas(32) uint32_t s_deadBlock[MANI_GRAPH_INERTIA_BLOCK(3, 1)];

// Scale in log space, captured and applied directly: axes growing from
// 1.8 to 2, away from 1, stop in the shortest time; an axis now negative
// (positive before) takes no speed and holds.
static void TestDeadScale(void)
{
    maniGraphInertia node = {3, maniGraphDeadBlending, 0.1f, 0.3f, 0.0f, NULL, 0};
    maniGraphResetInertia(s_deadBlock, &node);
    maniGraphTrs last = {{0, 0, 0}, {0, 0, 0, 1}, {2.0f, 2.0f, -1.0f}};
    maniGraphTrs before = {{0, 0, 0}, {0, 0, 0, 1}, {1.8f, 1.8f, 1.5f}};
    maniGraphTrsHold(s_deadBlock, maniGraphInertiaHistory(s_deadBlock, 3, true), 0, last);
    maniGraphTrsHold(s_deadBlock, maniGraphInertiaHistory(s_deadBlock, 3, false), 0, before);
    maniPose_SetLocal(s_pose, 0, (maniTransform){{0, 0, 0}, {0, 0, 0, 1}, {1.0f, 1.0f, 1.0f}});
    maniGraphDeadCapture(s_deadBlock, &node, maniPoseLocals(s_pose), true, 0.1f);
    double v = log(2.0 / 1.8) / 0.1;
    float* words = (float*)(s_deadBlock + CaptureAt(maniGraphDeadBlending, 0));
    CHECK(fabs((double)words[16] - v) < 1e-4 && fabs((double)words[17] - v) < 1e-4 &&
              words[18] == 0.0f && fabs((double)words[25] - 0.1) < 1e-6,
          "the scale's speed in log space, none for a negative axis");
    maniGraphDeadApply(s_deadBlock, &node, maniPoseLocals(s_pose), 0.1f, 0.5f);
    maniTransform x = maniPose_GetLocal(s_pose, 0);
    double e = 2.0 * exp(Gone(v, 0.1, 0.1));
    CHECK(fabs((double)x.scale.x - (e + (1.0 - e) * 0.104)) < 1e-4 &&
              fabs((double)x.scale.y - (e + (1.0 - e) * 0.104)) < 1e-4 &&
              NearF(x.scale.z, -1.0 + 2.0 * 0.104),
          "extrapolated by its logarithm, blended");
}

static float DeadAt(uint32_t k)
{
    return maniGraphInertiaGet(s_deadBlock, CaptureAt(maniGraphDeadBlending, 0) + k);
}

// Bone 0 kept as last and before (dt seconds apart), the input set,
// captured for dead blending.
static void DeadCaptures(maniGraphTrs last, maniGraphTrs before, maniTransform input, float dt)
{
    maniGraphInertia node = {3, maniGraphDeadBlending, 0.1f, 0.3f, 0.0f, NULL, 0};
    maniGraphResetInertia(s_deadBlock, &node);
    maniGraphTrsHold(s_deadBlock, maniGraphInertiaHistory(s_deadBlock, 3, true), 0, last);
    maniGraphTrsHold(s_deadBlock, maniGraphInertiaHistory(s_deadBlock, 3, false), 0, before);
    maniPose_SetLocal(s_pose, 0, input);
    maniGraphDeadCapture(s_deadBlock, &node, maniPoseLocals(s_pose), true, dt);
}

// A turn closing on the input at 1 per second, kept as the negated
// quaternion: its speed and distance on the shorter arc, extrapolated and
// slerped; a tiny speed toward the input lasting the longest.
static void TestDeadTurn(void)
{
    maniQuat q = AboutZ(0.4f);
    maniGraphTrs last = {{0, 0, 0}, {-q.x, -q.y, -q.z, -q.w}, {1, 1, 1}};
    maniGraphTrs before = {{0, 0, 0}, AboutZ(0.5f), {1, 1, 1}};
    DeadCaptures(last, before, (maniTransform){{0, 0, 0}, {0, 0, 0, 1}, {1, 1, 1}}, 0.1f);
    double y = Lasts(-1.0, -0.4);
    CHECK(fabs((double)DeadAt(15) + 1.0) < 1e-3 && fabs((double)DeadAt(24) - y) < 1e-3,
          "a turn's speed and time on the shorter arc");
    maniGraphInertia node = {3, maniGraphDeadBlending, 0.1f, 0.3f, 0.0f, NULL, 0};
    maniGraphDeadApply(s_deadBlock, &node, maniPoseLocals(s_pose), 0.1f, 0.5f);
    maniTransform x = maniPose_GetLocal(s_pose, 0);
    double angle = (0.4 - Gone(1.0, y, 0.1)) * (1.0 - 0.104);
    double got = 2.0 * atan2(fabs((double)x.rotation.z), fabs((double)x.rotation.w));
    CHECK(fabs(got - angle) < 1e-4, "extrapolated and slerped");
    maniGraphTrs slow = {{1.0f, 0, 0}, {0, 0, 0, 1}, {1, 1, 1}};
    maniGraphTrs slower = {{1.00000012f, 0, 0}, {0, 0, 0, 1}, {1, 1, 1}};
    DeadCaptures(slow, slower, (maniTransform){{0, 0, 0}, {0, 0, 0, 1}, {1, 1, 1}}, 1000.0f);
    CHECK(DeadAt(10) < 0.0f && DeadAt(10) > -1e-8f && fabs((double)DeadAt(19) - 0.4) < 1e-6,
          "a tiny speed toward the input lasts the longest");
}

// The angle in degrees about z of bone 0 after a blend at t of half a
// second into an input at an angle, given as either of its quaternions.
static double Turned(double degrees, bool negated, float t)
{
    maniGraphInertia node = {3, maniGraphDeadBlending, 0.1f, 0.3f, 0.0f, NULL, 0};
    const double kDegree = 3.14159265358979323846 / 180.0;
    maniQuat q = AboutZ((float)(degrees * kDegree));
    q = negated ? (maniQuat){-q.x, -q.y, -q.z, -q.w} : q;
    maniPose_SetLocal(s_pose, 0, (maniTransform){{0, 0, 0}, q, {1, 1, 1}});
    maniGraphDeadApply(s_deadBlock, &node, maniPoseLocals(s_pose), t, 0.5f);
    maniTransform x = maniPose_GetLocal(s_pose, 0);
    return 2.0 * atan2((double)x.rotation.z, (double)x.rotation.w) / kDegree;
}

// Whether two angles are one turn's, whole turns apart or not.
static bool SameTurn(double a, double b)
{
    return fabs(remainder(a - b, 360.0)) < 0.01;
}

// An input that passes half a turn from the bone kept still: the bone goes
// on by the side it was on, to either hand, whichever quaternion the input
// comes as, until the way round passes five sixths of a turn; evaluated
// twice the same; and begun beyond half a turn, by the shorter side.
static void TestDeadSide(void)
{
    maniGraphTrs still = {{0, 0, 0}, {0, 0, 0, 1}, {1, 1, 1}};
    for (int hand = -1; hand <= 1; hand += 2)
    {
        double from = 120.0 * hand;
        DeadCaptures(still, still,
                     (maniTransform){{0, 0, 0}, AboutZ((float)hand * 2.0943951f), {1, 1, 1}}, 0.1f);
        bool kept = true;
        bool twice = true;
        for (int k = 0; k <= 34; ++k)
        {
            double u = 0.2 + 0.02 * k;
            double w = u * u * (3.0 - 2.0 * u);
            double at = from + 5.0 * k * hand;
            float t = (float)(0.5 * u);
            double x = Turned(at, k % 3 == 1, t);
            kept = kept && SameTurn(x, at * w);
            twice = twice && SameTurn(Turned(at, k % 2 == 0, t), x);
        }
        CHECK(kept && twice, "by the side it was on, past half a turn");
        // At 290 so far; 304 is past the limit.
        CHECK(SameTurn(Turned(304.0 * hand, false, 0.45f), -56.0 * hand * 0.972) &&
                  SameTurn(Turned(290.0 * hand, false, 0.45f), -70.0 * hand * 0.972),
              "the other side near a whole turn, and kept in its turn");
        DeadCaptures(still, still,
                     (maniTransform){{0, 0, 0}, AboutZ((float)hand * 3.4906585f), {1, 1, 1}}, 0.1f);
        CHECK(SameTurn(Turned(200.0 * hand, false, 0.25f), -160.0 * hand * 0.5),
              "begun by the shorter side");
    }
}

// Two outputs from one instant (a step of 0) give no speed; a speed with
// no time to last, which only a saved state holds, carries nothing.
static void TestDeadEdges(void)
{
    maniGraphTrs last = {{1.0f, 0, 0}, {0, 0, 0, 1}, {1, 1, 1}};
    maniGraphTrs before = {{0.9f, 0, 0}, {0, 0, 0, 1}, {1, 1, 1}};
    DeadCaptures(last, before, (maniTransform){{0, 0, 0}, {0, 0, 0, 1}, {1, 1, 1}}, 0.0f);
    CHECK(DeadAt(10) == 0.0f, "a step of 0: no speed");
    DeadCaptures(last, before, (maniTransform){{0, 0, 0}, {0, 0, 0, 1}, {1, 1, 1}}, 0.1f);
    uint32_t at = CaptureAt(maniGraphDeadBlending, 0);
    maniGraphInertiaSet(s_deadBlock, at + 19, 0.0f);
    maniGraphInertia node = {3, maniGraphDeadBlending, 0.1f, 0.3f, 0.0f, NULL, 0};
    maniGraphDeadApply(s_deadBlock, &node, maniPoseLocals(s_pose), 0.1f, 0.5f);
    CHECK(NearF(maniPose_GetLocal(s_pose, 0).translation.x, 1.0 - 0.104),
          "no time to last: nothing carried");
}

// Two outputs a very short step apart, every axis moved: a finite capture
// and a finite pose, whatever the step. The shortest steps give no speed.
static void TestDeadShortSteps(void)
{
    static const float kSteps[7] = {1e-45f, 2.8e-39f, 1e-36f, 1e-30f, 1e-20f, 1e-9f, 1e-4f};
    maniGraphTrs last = {{1.0f, -2.0f, 3.0f}, {0.6f, 0, 0, 0.8f}, {2.0f, 1.0f, 0.5f}};
    maniGraphTrs before = {{0.9f, 5.0f, -3.0f}, {0, 0.6f, 0, 0.8f}, {1.0f, 2.0f, 0.4f}};
    maniGraphInertia node = {3, maniGraphDeadBlending, 0.1f, 0.3f, 0.0f, NULL, 0};
    for (int k = 0; k < 7; ++k)
    {
        DeadCaptures(last, before, (maniTransform){{0, 0, 0}, {0, 0, 0, 1}, {1, 1, 1}}, kSteps[k]);
        bool finite = true;
        for (uint32_t w = 0; w < 32; ++w)
        {
            finite = finite && isfinite(DeadAt(w));
        }
        CHECK(finite, "a very short step: a finite capture");
        for (uint32_t w = 13; w < 19; ++w)
        {
            finite = finite && DeadAt(w) == 0.0f;
        }
        CHECK(finite && (k > 3 || DeadAt(10) == 0.0f), "very short steps: jumps, no speed");
        maniGraphDeadApply(s_deadBlock, &node, maniPoseLocals(s_pose), 0.1f, 0.5f);
        maniTransform x = maniPose_GetLocal(s_pose, 0);
        float f[10];
        memcpy(f, &x, sizeof f);
        for (int w = 0; w < 10; ++w)
        {
            finite = finite && isfinite(f[w]);
        }
        CHECK(finite, "a very short step: a finite pose");
    }
}

// The largest scale and turn from the input over half a second's blend.
static void DeadPeaks(double* scale, double* angle)
{
    maniGraphInertia node = {3, maniGraphDeadBlending, 0.1f, 0.3f, 0.0f, NULL, 0};
    *scale = 0.0;
    *angle = 0.0;
    for (int k = 1; k < 60; ++k)
    {
        maniPose_SetLocal(s_pose, 0, (maniTransform){{0, 0, 0}, {0, 0, 0, 1}, {1, 1, 1}});
        maniGraphDeadApply(s_deadBlock, &node, maniPoseLocals(s_pose), (float)k / 120.0f, 0.5f);
        maniTransform x = maniPose_GetLocal(s_pose, 0);
        double a = 2.0 * atan2(fabs((double)x.rotation.z), fabs((double)x.rotation.w));
        *scale = fmax(*scale, (double)x.scale.x);
        *angle = fmax(*angle, a);
    }
}

// A scale that doubles and a turn of 2.6 radians within one update are
// jumps at any rate: they carry no speed, and the blend never passes
// where they ended. The fastest motions below the limits, 9.9 a second in
// the scale's logarithm and 79 radians a second, are carried on.
static void TestDeadJumps(void)
{
    maniTransform input = {{0, 0, 0}, {0, 0, 0, 1}, {1, 1, 1}};
    maniGraphTrs last = {{0, 0, 0}, AboutZ(2.6f), {2.0f, 2.0f, 2.0f}};
    maniGraphTrs before = {{0, 0, 0}, {0, 0, 0, 1}, {1, 1, 1}};
    static const float kRates[4] = {31.0f, 60.0f, 120.0f, 1000.0f};
    for (int k = 0; k < 4; ++k)
    {
        DeadCaptures(last, before, input, 1.0f / kRates[k]);
        double scale = 0.0;
        double angle = 0.0;
        DeadPeaks(&scale, &angle);
        CHECK(DeadAt(15) == 0.0f && DeadAt(16) == 0.0f && scale <= 2.0 && angle <= 2.6001,
              "a jump: no speed, nothing past where it ended");
        float dt = 1.0f / kRates[k];
        maniGraphTrs near = {{0, 0, 0}, AboutZ(79.0f * dt), {expf(9.9f * dt), 1.0f, 1.0f}};
        DeadCaptures(near, before, input, dt);
        CHECK(fabs((double)DeadAt(15) - 79.0) < 0.05 && fabs((double)DeadAt(16) - 9.9) < 0.01,
              "a fast motion: its speed");
        maniGraphTrs past = {{0, 0, 0}, AboutZ(81.0f * dt), {expf(10.1f * dt), 1.0f, 1.0f}};
        DeadCaptures(past, before, input, dt);
        CHECK(DeadAt(15) == 0.0f && DeadAt(16) == 0.0f, "past the limits: none");
    }
}

// A bone that moves by one unit within an update, under a greatest speed
// of 15 units a second: a jump at any rate, no speed, and the blend never
// passes where it ended; just below the limit its speed is carried on.
// Without a limit the bone runs on.
static void TestDeadTeleport(void)
{
    maniTransform input = {{0, 0, 0}, {0, 0, 0, 1}, {1, 1, 1}};
    maniGraphTrs before = {{0, 0, 0}, {0, 0, 0, 1}, {1, 1, 1}};
    maniGraphTrs last = {{0.6f, 0, 0.8f}, {0, 0, 0, 1}, {1, 1, 1}};
    maniGraphInertia node = {3, maniGraphDeadBlending, 0.1f, 0.3f, 15.0f, NULL, 0};
    static const float kRates[4] = {16.0f, 60.0f, 240.0f, 1000.0f};
    for (int k = 0; k < 4; ++k)
    {
        float dt = 1.0f / kRates[k];
        DeadCaptures(last, before, input, dt);
        CHECK(DeadAt(10) > 9.0f && DeadAt(12) > 12.0f, "no limit: the jump's speed");
        maniGraphDeadCapture(s_deadBlock, &node, maniPoseLocals(s_pose), true, dt);
        CHECK(DeadAt(10) == 0.0f && DeadAt(11) == 0.0f && DeadAt(12) == 0.0f,
              "past the limit by its length: a jump, no speed");
        maniGraphDeadApply(s_deadBlock, &node, maniPoseLocals(s_pose), 0.1f, 0.5f);
        maniTransform x = maniPose_GetLocal(s_pose, 0);
        CHECK(NearF(x.translation.x, 0.6 * (1.0 - 0.104)) &&
                  NearF(x.translation.z, 0.8 * (1.0 - 0.104)),
              "blended from where it was");
        maniGraphTrs near = {{8.9f * dt, 0, 11.9f * dt}, {0, 0, 0, 1}, {1, 1, 1}};
        DeadCaptures(near, before, input, dt);
        maniGraphDeadCapture(s_deadBlock, &node, maniPoseLocals(s_pose), true, dt);
        CHECK(fabs((double)DeadAt(10) - 8.9) < 1e-3 && fabs((double)DeadAt(12) - 11.9) < 1e-3,
              "below the limit: its speed");
    }
    maniGraph g;
    static const float kLimits[2] = {1.0f, 3.0f};
    for (int k = 0; k < 2; ++k)
    {
        maniGraphNodeSource limited = Dead();
        limited.inertialize.maxSpeed = kLimits[k];
        maniGraphInstance* instance = Eased(limited, 3, 2.0f, 1, &g);
        Steps(instance, 3);
        Pull(instance, 0);
        (void)Step(instance, 0.1f, 0);
        CHECK(fabs((double)DeadWord(instance, &g, 0, 10) - (k == 0 ? 0.0 : 2.0)) < 1e-4,
              "a walk at 2 units a second under the node's own limit");
    }
}

static _Alignas(8) uint8_t s_saved[2][8192];
static _Alignas(8) uint8_t s_other[16384];

// Dead blending saved mid-blend and restored: both go on alike; a
// time no capture gives refused at its word.
static void TestDeadSaved(void)
{
    maniGraph g;
    maniGraphInstance* instance = Eased(Dead(), 3, -1.0f, 1, &g);
    Steps(instance, 2);
    Pull(instance, 0);
    Steps(instance, 1);
    size_t size = SavedGraphSize(instance);
    maniGraphInstance* other = NULL;
    CHECK(maniGraphInstance_Save(instance, s_saved[0], sizeof s_saved[0], NULL) == mani_success &&
              maniInitGraphInstance(instance->binding, s_other, sizeof s_other, &other) ==
                  mani_success &&
              maniGraphInstance_Restore(other, s_saved[0], size).result == mani_success,
          "saved and restored");
    maniTransform a = Step(instance, 0.1f, 0);
    maniTransform b = Step(other, 0.1f, 0);
    CHECK(a.translation.x == b.translation.x && a.translation.x != 0.0f, "blended alike");
    size_t block = size - 4 * (size_t)MANI_GRAPH_INERTIA_BLOCK(3, maniGraphDeadBlending);
    uint32_t capture = CaptureAt(maniGraphDeadBlending, 2);
    // Six are speeds past a limit: 2e18 units, 81 radians, 10.1; the last
    // the side.
    const uint32_t kBad[12][2] = {
        {capture + 4, 0x7F800000u},  {capture + 18, 0x7FC00000u}, {capture + 27, 0xBF800000u},
        {capture + 19, 0x40400000u}, {capture + 20, 0x3B000000u}, {capture + 10, 0x5DDE0B6Bu},
        {capture + 10, 0xDDDE0B6Bu}, {capture + 13, 0x42A20000u}, {capture + 13, 0xC2A20000u},
        {capture + 16, 0x4121999Au}, {capture + 18, 0xC121999Au}, {capture + 31, 0x7F800000u}};
    for (int k = 0; k < 12; ++k)
    {
        memcpy(s_saved[1], s_saved[0], size);
        maniStoreU32(s_saved[1] + block + 4 * kBad[k][0], kBad[k][1]);
        maniFileResult r = maniGraphInstance_Restore(other, s_saved[1], size);
        CHECK(r.result == mani_errorFormat && r.offset == block + 4 * kBad[k][0],
              "a saved block refused at its word");
    }
    maniGraphNodeSource limited = Dead();
    limited.inertialize.maxSpeed = 3.0f;
    instance = Eased(limited, 3, 2.0f, 1, &g);
    Steps(instance, 2);
    Pull(instance, 0);
    Steps(instance, 1);
    CHECK(Restores(instance), "a speed below the node's own limit restored");
    maniGraphInertiaSet(Block(instance, &g, 3), CaptureAt(maniGraphDeadBlending, 0) + 10, 3.1f);
    CHECK(!Restores(instance), "one past it refused");
}

int main(void)
{
    Open();
    CHECK(maniInitPose(&s_skeleton, s_poseMemory, sizeof s_poseMemory, &s_pose) == mani_success,
          "a pose");
    TestDead();
    TestDeadRotation();
    TestDeadScale();
    TestDeadTurn();
    TestDeadSide();
    TestDeadEdges();
    TestDeadShortSteps();
    TestDeadJumps();
    TestDeadTeleport();
    TestDeadSaved();
    return s_failures == 0 ? 0 : 1;
}
