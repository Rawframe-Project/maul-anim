// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The IK's four-lane quaternion product and rotation against
// vecmath.h's scalar ones, every result's bits compared (NaN for NaN),
// on random values and on the edges: signed zeros, subnormals, values
// near binary32's range, infinities and NaN, unit quaternions and not.
// It runs on every backend a build chooses (SSE2, NEON, wasm simd128
// and the scalar fallback).

#include "ik_lanes.h"
#include "test_harness.h"
#include "vecmath.h"

#include <float.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

#define ROUNDS 100000

static uint64_t s_state = 0x2545F4914F6CDD1Dull;

static uint32_t Next(void)
{
    s_state ^= s_state << 13;
    s_state ^= s_state >> 7;
    s_state ^= s_state << 17;
    return (uint32_t)(s_state >> 32);
}

static float FromBits(uint32_t bits)
{
    float f;
    memcpy(&f, &bits, sizeof f);
    return f;
}

static uint32_t Bits(float f)
{
    uint32_t bits;
    memcpy(&bits, &f, sizeof bits);
    return bits;
}

// An edge value one time in eight, random bits one in eight, else of
// ordinary size.
static float Value(void)
{
    static const float kEdges[] = {
        0.0f,  -0.0f,  1.0f,    -1.0f,    FLT_MIN,  -FLT_MIN, 1e-40f, -1e-40f,
        1e19f, -1e19f, FLT_MAX, -FLT_MAX, INFINITY, NAN,      0.5f,   -0.70710677f,
    };
    uint32_t r = Next();
    if (r % 8 == 0)
    {
        return kEdges[(r >> 8) % (sizeof kEdges / sizeof kEdges[0])];
    }
    if (r % 8 == 1)
    {
        return FromBits(Next());
    }
    return (float)((int32_t)Next() % 2000000) / 1048576.0f;
}

static int SameFloat(float a, float b)
{
    return Bits(a) == Bits(b) || (isnan(a) && isnan(b));
}

static maniQuat Quat(void)
{
    maniQuat q = {Value(), Value(), Value(), Value()};
    // Half of them made unit, as the solves' quaternions are.
    return Next() % 2 == 0 ? maniQuatNormalize(q) : q;
}

static void TestQuatMul(void)
{
    int same = 1;
    for (int round = 0; round < ROUNDS; ++round)
    {
        maniQuat a = Quat();
        maniQuat b = Quat();
        maniQuat want = maniQuatMul(a, b);
        maniQuat got = maniIkQuatMul(a, b);
        same &= SameFloat(got.x, want.x) && SameFloat(got.y, want.y) && SameFloat(got.z, want.z) &&
                SameFloat(got.w, want.w);
    }
    CHECK(same, "the four-lane quaternion product gives maniQuatMul's bits");
}

static void TestRotate(void)
{
    int same = 1;
    for (int round = 0; round < ROUNDS; ++round)
    {
        maniQuat q = Quat();
        maniVec3 v = {Value(), Value(), Value()};
        maniVec3 want = maniQuatRotate(q, v);
        maniVec3 got = maniIkQuatRotate(q, v);
        same &= SameFloat(got.x, want.x) && SameFloat(got.y, want.y) && SameFloat(got.z, want.z);
    }
    CHECK(same, "the four-lane rotation gives maniQuatRotate's bits");
}

// The signs of zeros, which the shuffles and sign flips must keep: a
// product whose every term is a zero of either sign.
static void TestSignedZeros(void)
{
    int same = 1;
    for (uint32_t m = 0; m < 256; ++m)
    {
        maniQuat a = {(m & 1) ? -0.0f : 0.0f, (m & 2) ? -0.0f : 0.0f, (m & 4) ? -0.0f : 0.0f,
                      (m & 8) ? -1.0f : 1.0f};
        maniQuat b = {(m & 16) ? -0.0f : 0.0f, (m & 32) ? -0.0f : 0.0f, (m & 64) ? -0.0f : 0.0f,
                      (m & 128) ? -1.0f : 1.0f};
        maniQuat want = maniQuatMul(a, b);
        maniQuat got = maniIkQuatMul(a, b);
        same &= Bits(got.x) == Bits(want.x) && Bits(got.y) == Bits(want.y) &&
                Bits(got.z) == Bits(want.z) && Bits(got.w) == Bits(want.w);
        maniVec3 v = {b.x, b.y, b.z};
        maniVec3 r = maniQuatRotate(a, v);
        maniVec3 s = maniIkQuatRotate(a, v);
        same &= Bits(r.x) == Bits(s.x) && Bits(r.y) == Bits(s.y) && Bits(r.z) == Bits(s.z);
    }
    CHECK(same, "zeros keep their signs through the lanes");
}

int main(void)
{
    TestQuatMul();
    TestRotate();
    TestSignedZeros();
    return s_failures == 0 ? 0 : 1;
}
