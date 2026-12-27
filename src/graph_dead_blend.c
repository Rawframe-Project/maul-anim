// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Dead blending over a pose. Per bone and axis a speed and a distance to
// the input: translation's from the last two outputs, rotation's the
// scaled axis-angle of the turn between them on the shorter arc, scale's
// in log space (so the extrapolation stays positive; an axis not positive
// in either takes none). How each speed carries its axis on, for how long
// and the input's share are carry_blend.h's; the two are blended by lerp
// and slerp.

#include "graph_dead_blend.h"

#include "carry_blend.h"
#include "elementary_float.h"
#include "graph_file.h"
#include "graph_inertia.h"
#include "pose_memory.h"
#include "scalar.h"
#include "vecmath.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

// A capture's words after the bone's history: the last output, its
// speeds, the seconds each lasts.
enum
{
    Origin = 0,
    Speed = 10,
    Stop = 19,
};

// A scale axis's logarithm, or none (0, false) when not positive.
MANI_NODISCARD static bool LogScale(float s, float* out)
{
    *out = s > 0.0f ? maniLogF(s) : 0.0f;
    return s > 0.0f;
}

static float Get(const maniVec3* v, uint32_t k)
{
    return k == 0 ? v->x : (k == 1 ? v->y : v->z);
}

// The fastest a bone may move, turn and change its scale; anything faster
// is a jump between two poses (a key that pops, a cut), not a motion to
// carry on, and has no speed. Per second, so that a motion meets the same
// limit at any step. Turning: 80 radians, over 12 turns; in the clips
// measured bones turn at up to 58. Scale: a factor of e^10, a judgement,
// as only one of the clips animates scale, by e^1.1. A position is in the
// host's units, which name no such limit; its own keeps the pose a number.
#define MOST_LENGTH 1e18f
#define MOST_TURN   80.0f
#define MOST_LOG    10.0f

// One channel's speeds and the seconds they last, from the distances to
// the input.
static void Channel(uint32_t* block, uint32_t at, const maniGraphInertia* node, maniVec3 speed,
                    maniVec3 distance)
{
    const maniCarryDef def = {node->stopTime, node->glideTime};
    for (uint32_t k = 0; k < 3; ++k)
    {
        maniCarry carry = maniMakeCarry(&def, Get(&speed, k), Get(&distance, k));
        maniGraphInertiaSet(block, at + Speed + k, carry.speed);
        maniGraphInertiaSet(block, at + Stop + k, carry.stopTime);
    }
}

// The speed, or none past most or when it is no number.
static maniVec3 Motion(maniVec3 speed, float most)
{
    return maniVec3Length(speed) <= most ? speed : (maniVec3){0.0f, 0.0f, 0.0f};
}

// The scale's speeds and distances in log space.
static void Scales(maniVec3 last, maniVec3 before, maniVec3 input, float rate, maniVec3* speed,
                   maniVec3* distance)
{
    const float x[3] = {last.x, last.y, last.z};
    const float p[3] = {before.x, before.y, before.z};
    const float in[3] = {input.x, input.y, input.z};
    float v[3];
    float d[3];
    for (uint32_t k = 0; k < 3; ++k)
    {
        float lx = 0.0f;
        float lp = 0.0f;
        float li = 0.0f;
        bool positive = LogScale(x[k], &lx);
        bool earlier = LogScale(p[k], &lp);
        bool target = LogScale(in[k], &li);
        float grown = positive && earlier ? (lx - lp) * rate : 0.0f;
        v[k] = fabsf(grown) <= MOST_LOG ? grown : 0.0f;
        d[k] = positive && target ? li - lx : 0.0f;
    }
    *speed = (maniVec3){v[0], v[1], v[2]};
    *distance = (maniVec3){d[0], d[1], d[2]};
}

void maniGraphDeadCapture(uint32_t* block, const maniGraphInertia* node, float* locals, bool moving,
                          float dt)
{
    // 1 / dt, or 0 for no speed.
    float rate = moving && dt > 0.0f ? 1.0f / dt : 0.0f;
    uint32_t lastAt = maniGraphInertiaHistory(block, node->bones, true);
    uint32_t beforeAt = maniGraphInertiaHistory(block, node->bones, false);
    for (uint32_t b = 0; b < node->bones; ++b)
    {
        if (!maniGraphInertiaEvaluates(node, b))
        {
            continue;
        }
        maniGraphTrs in = maniGraphTrsRead(maniPoseSlot(locals, b));
        maniGraphTrs x = maniGraphTrsHeld(block, lastAt, b);
        // With no speed the rate zeroes every difference from it.
        maniGraphTrs p = maniGraphTrsHeld(block, beforeAt, b);
        uint32_t capture = maniGraphInertiaCapture(node, b);
        maniGraphTrsKeep(block, capture + Origin, x);
        maniVec3 moved = maniVec3Scale(maniVec3Sub(x.t, p.t), rate);
        Channel(block, capture, node, Motion(moved, MOST_LENGTH), maniVec3Sub(in.t, x.t));
        maniVec3 turn =
            maniVec3Scale(maniQuatToRotationVector(maniQuatMul(x.r, maniQuatConjugate(p.r))), rate);
        Channel(block, capture + 3, node, Motion(turn, MOST_TURN),
                maniQuatToRotationVector(maniQuatMul(in.r, maniQuatConjugate(x.r))));
        maniVec3 speed;
        maniVec3 distance;
        Scales(x.s, p.s, in.s, rate, &speed, &distance);
        Channel(block, capture + 6, node, speed, distance);
    }
}

// How far an axis has run on after t seconds (nothing for no speed, as
// most bones hold their translation and scale, and for a capture not
// taken, whose words are 0).
static float Carry(float speed, float stopTime, float t)
{
    if (speed == 0.0f || !(stopTime > 0.0f))
    {
        return 0.0f;
    }
    const maniCarry carry = {speed, stopTime, 1.0f / stopTime};
    return maniSampleCarry(&carry, t);
}

// A scale axis grown by e to the carried logarithm.
static float Grow(float s, float carried)
{
    return carried != 0.0f ? s * maniExpF(carried) : s;
}

static maniVec3 Carried(const uint32_t* block, uint32_t at, float t)
{
    float c[3];
    for (uint32_t k = 0; k < 3; ++k)
    {
        c[k] = Carry(maniGraphInertiaGet(block, at + Speed + k),
                     maniGraphInertiaGet(block, at + Stop + k), t);
    }
    return (maniVec3){c[0], c[1], c[2]};
}

static maniVec3 Lerp(maniVec3 a, maniVec3 b, float w)
{
    return maniVec3Add(a, maniVec3Scale(maniVec3Sub(b, a), w));
}

void maniGraphDeadApply(const uint32_t* block, const maniGraphInertia* node, float* locals, float t,
                        float duration)
{
    float w = maniSampleCarryShare(t, duration);
    for (uint32_t b = 0; b < node->bones; ++b)
    {
        if (!maniGraphInertiaEvaluates(node, b))
        {
            continue;
        }
        uint32_t capture = maniGraphInertiaCapture(node, b);
        float* slot = maniPoseSlot(locals, b);
        maniGraphTrs in = maniGraphTrsRead(slot);
        maniGraphTrs x = maniGraphTrsKept(block, capture + Origin);
        maniVec3 s = Carried(block, capture + 6, t);
        x.t = maniVec3Add(x.t, Carried(block, capture, t));
        x.r = maniQuatMul(maniQuatFromRotationVector(Carried(block, capture + 3, t)), x.r);
        x.s = (maniVec3){Grow(x.s.x, s.x), Grow(x.s.y, s.y), Grow(x.s.z, s.z)};
        maniGraphTrsWrite(slot, (maniGraphTrs){Lerp(x.t, in.t, w), maniQuatSlerp(x.r, in.r, w),
                                               Lerp(x.s, in.s, w)});
    }
}
