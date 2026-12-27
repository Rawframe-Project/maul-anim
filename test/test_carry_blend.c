// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// How an old speed carries on after a switch, one number at a time:
// against the integral of a speed that falls evenly, taken in binary64 by
// steps; exact at both ends of a transition; never past the new value but
// by the shortest stop; bounded and changing little for little changes,
// signs included; finite for every finite speed and distance.

#include "carry_blend.h"
#include "test_harness.h"

#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

static const maniCarryDef kDef = {MANI_CARRY_STOP_TIME, MANI_CARRY_GLIDE_TIME};

static uint64_t s_state = 0x9E3779B97F4A7C15ull;

static uint32_t Next(void)
{
    s_state ^= s_state << 13;
    s_state ^= s_state >> 7;
    s_state ^= s_state << 17;
    return (uint32_t)(s_state >> 32);
}

static float Random(float low, float high)
{
    return low + (high - low) * ((float)(Next() >> 8) / 16777216.0f);
}

// The speed summed over 4,096 steps, each at its middle: exact for a
// speed that falls on a line, but in the step where it comes to rest.
static void TestIntegral(void)
{
    double worst = 0.0;
    for (int i = 0; i < 200; ++i)
    {
        float v = Random(-20.0f, 20.0f);
        maniCarry carry = maniMakeCarry(&kDef, v, Random(-3.0f, 3.0f));
        float time = Random(0.0f, 0.6f);
        double step = (double)time / 4096.0;
        double gone = 0.0;
        for (int k = 0; k < 4096; ++k)
        {
            double left = 1.0 - (k + 0.5) * step / (double)carry.stopTime;
            gone += (left > 0.0 ? (double)v * left : 0.0) * step;
        }
        worst = fmax(worst, fabs((double)maniSampleCarry(&carry, time) - gone));
    }
    CHECK(worst < 1e-5, "the integral of a speed that falls evenly");
}

static void TestEnds(void)
{
    maniCarry carry = maniMakeCarry(&kDef, 3.0f, 1.0f);
    CHECK(maniSampleCarry(&carry, 0.0f) == 0.0f, "nothing gone at the switch");
    CHECK(fabsf(maniSampleCarry(&carry, 1e-3f) / 1e-3f - 3.0f) < 0.01f, "at the old speed");
    CHECK(maniSampleCarry(&carry, 1.0f) == maniSampleCarry(&carry, 0.5f), "at rest after its stop");
    CHECK(maniSampleCarryShare(0.0f, 0.3f) == 0.0f && maniSampleCarryShare(0.3f, 0.3f) == 1.0f &&
              maniSampleCarryShare(0.4f, 0.3f) == 1.0f && maniSampleCarryShare(0.15f, 0.3f) == 0.5f,
          "none of the new motion at 0, all of it from the end on");
    maniCarry still = maniMakeCarry(&kDef, 0.0f, 5.0f);
    CHECK(maniSampleCarry(&still, 0.2f) == 0.0f, "no speed, nothing gone");
}

// The bounds for speeds up to 20 a second, and what a small change of the
// speed or the distance changes, across 0 too.
static void TestBounds(void)
{
    bool bounded = true;
    bool calm = true;
    for (int i = 0; i < 200000; ++i)
    {
        float scale = i % 3 == 0 ? 0.01f : 1.0f;
        float v = Random(-20.0f, 20.0f) * scale;
        float d = Random(-6.0f, 6.0f) * scale;
        float t = Random(0.0f, 1.0f);
        maniCarry carry = maniMakeCarry(&kDef, v, d);
        float gone = maniSampleCarry(&carry, t) * (v < 0.0f ? -1.0f : 1.0f);
        float ahead = v < 0.0f ? -d : d;
        float least = 0.05f * fabsf(v);
        bounded = bounded && gone >= 0.0f && gone <= 0.2f * fabsf(v) * 1.00001f &&
                  gone <= (ahead > least ? ahead : least) * 1.00001f;
        float dv = Random(-0.01f, 0.01f);
        float dd = Random(-0.01f, 0.01f);
        maniCarry faster = maniMakeCarry(&kDef, v + dv, d);
        maniCarry further = maniMakeCarry(&kDef, v, d + dd);
        float at = maniSampleCarry(&carry, t);
        calm = calm && fabsf(maniSampleCarry(&faster, t) - at) <= 0.2f * fabsf(dv) + 2e-6f &&
               fabsf(maniSampleCarry(&further, t) - at) <= fabsf(dd) + 2e-6f;
    }
    CHECK(bounded,
          "past the new value by the shortest stop at most, and 0.2 s of the speed in all");
    CHECK(calm, "a small change of the speed or the distance changes little");
}

static bool Finite(float v, float d, const maniCarryDef* def)
{
    maniCarry carry = maniMakeCarry(def, v, d);
    return isfinite(carry.stopTime) && carry.stopTime >= 0.01f && carry.stopTime <= 2.0f &&
           isfinite(maniSampleCarry(&carry, 0.0f)) && isfinite(maniSampleCarry(&carry, 0.05f)) &&
           isfinite(maniSampleCarry(&carry, 1.0f)) && isfinite(maniSampleCarry(&carry, FLT_MAX));
}

static void TestExtremes(void)
{
    static const float kValues[] = {0.0f,  -0.0f, 1e-45f, -1e-45f, FLT_MIN,
                                    1e-8f, 1.0f,  -1.0f,  FLT_MAX, -FLT_MAX};
    static const maniCarryDef kDefs[] = {
        {0.1f, 0.3f}, {0.01f, 0.0f}, {0.01f, 1.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}};
    size_t n = sizeof kValues / sizeof kValues[0];
    bool finite = true;
    for (size_t k = 0; k < sizeof kDefs / sizeof kDefs[0]; ++k)
    {
        for (size_t i = 0; i < n * n; ++i)
        {
            finite = finite && Finite(kValues[i / n], kValues[i % n], &kDefs[k]);
        }
    }
    CHECK(finite, "finite at the ends of the range");
    for (int i = 0; i < 200000; ++i)
    {
        uint32_t bits[2] = {Next(), Next()};
        float x[2];
        memcpy(x, bits, sizeof x);
        finite = finite && (!isfinite(x[0]) || !isfinite(x[1]) || Finite(x[0], x[1], &kDef));
    }
    CHECK(finite, "finite for any finite bits");
}

int main(void)
{
    TestIntegral();
    TestEnds();
    TestBounds();
    TestExtremes();
    return s_failures == 0 ? 0 : 1;
}
