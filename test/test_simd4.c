// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The four-lane vectors of src/simd.h against their scalar forms: each
// operation, lane by lane, on random bit patterns and on the edges
// (signed zeros, subnormals, the largest finite values, infinities,
// NaN), every result's bits compared (NaN for NaN). It runs on every
// backend a build chooses: SSE2, NEON, wasm simd128 and the scalar
// fallback, which the forced-scalar build tests against itself.

#include "simd.h"
#include "test_harness.h"

#include <float.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

#define ROUNDS 20000

static uint64_t s_state = 0x9E3779B97F4A7C15ull;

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

// A value: an edge one time in four, else random bits, half of them of
// ordinary size so that sums and products keep digits.
static float Value(void)
{
    static const float kEdges[] = {0.0f,   -0.0f,   1.0f,    -1.0f,    FLT_MIN,  -FLT_MIN,
                                   1e-40f, -1e-40f, FLT_MAX, -FLT_MAX, INFINITY, -INFINITY,
                                   NAN,    0.5f,    3.0f,    1e-30f,   1e30f,    -2.5f};
    uint32_t r = Next();
    if (r % 4 == 0)
    {
        return kEdges[(r >> 8) % (sizeof kEdges / sizeof kEdges[0])];
    }
    if (r % 4 == 1)
    {
        return FromBits(Next());
    }
    return (float)((int32_t)Next() % 2000000) / 1024.0f;
}

static void Fill(float v[4])
{
    for (int i = 0; i < 4; ++i)
    {
        v[i] = Value();
    }
}

// The same bits, NaN for NaN: which NaN an operation carries is not
// part of the law.
static int Same(const float* a, const float* b)
{
    for (int i = 0; i < 4; ++i)
    {
        if (Bits(a[i]) != Bits(b[i]) && !(isnan(a[i]) && isnan(b[i])))
        {
            return 0;
        }
    }
    return 1;
}

static int SameMask(manif4 m, const int expect[4])
{
    for (int i = 0; i < 4; ++i)
    {
        uint32_t want = expect[i] ? 0xFFFFFFFFu : 0u;
        if (Bits(maniF4Lane(m, i)) != want)
        {
            return 0;
        }
    }
    return 1;
}

static void TestArithmetic(void)
{
    int add = 1;
    int sub = 1;
    int mul = 1;
    int div = 1;
    int sqrt4 = 1;
    int fma4 = 1;
    int neg = 1;
    for (int round = 0; round < ROUNDS; ++round)
    {
        float a[4];
        float b[4];
        float c[4];
        Fill(a);
        Fill(b);
        Fill(c);
        manif4 va = maniF4Load(a);
        manif4 vb = maniF4Load(b);
        manif4 vc = maniF4Load(c);
        float got[4];
        float want[4];
        for (int i = 0; i < 4; ++i)
        {
            want[i] = a[i] + b[i];
        }
        maniF4Store(got, maniF4Add(va, vb));
        add &= Same(got, want);
        for (int i = 0; i < 4; ++i)
        {
            want[i] = a[i] - b[i];
        }
        maniF4Store(got, maniF4Sub(va, vb));
        sub &= Same(got, want);
        for (int i = 0; i < 4; ++i)
        {
            want[i] = a[i] * b[i];
        }
        maniF4Store(got, maniF4Mul(va, vb));
        mul &= Same(got, want);
        for (int i = 0; i < 4; ++i)
        {
            want[i] = a[i] / b[i];
        }
        maniF4Store(got, maniF4Div(va, vb));
        div &= Same(got, want);
        for (int i = 0; i < 4; ++i)
        {
            want[i] = sqrtf(a[i]);
        }
        maniF4Store(got, maniF4Sqrt(va));
        sqrt4 &= Same(got, want);
        for (int i = 0; i < 4; ++i)
        {
            want[i] = fmaf(a[i], b[i], c[i]);
        }
        maniF4Store(got, maniF4MulAdd(va, vb, vc));
        fma4 &= Same(got, want);
        for (int i = 0; i < 4; ++i)
        {
            want[i] = -a[i];
        }
        maniF4Store(got, maniF4Neg(va));
        neg &= Same(got, want);
    }
    CHECK(add, "add gives the scalar sum's bits");
    CHECK(sub, "sub gives the scalar difference's bits");
    CHECK(mul, "mul gives the scalar product's bits");
    CHECK(div, "div gives the scalar quotient's bits");
    CHECK(sqrt4, "sqrt gives sqrtf's bits");
    CHECK(fma4, "MulAdd gives fmaf's bits");
    CHECK(neg, "neg flips each sign");
}

static void TestCompareAndSelect(void)
{
    int compare = 1;
    int select = 1;
    int minmax = 1;
    int bits = 1;
    for (int round = 0; round < ROUNDS; ++round)
    {
        float a[4];
        float b[4];
        Fill(a);
        Fill(b);
        manif4 va = maniF4Load(a);
        manif4 vb = maniF4Load(b);
        int gt[4];
        int lt[4];
        int eq[4];
        float sel[4];
        float max[4];
        float min[4];
        for (int i = 0; i < 4; ++i)
        {
            gt[i] = a[i] > b[i];
            lt[i] = a[i] < b[i];
            eq[i] = a[i] == b[i];
            sel[i] = gt[i] ? a[i] : b[i];
            max[i] = a[i] > b[i] ? a[i] : b[i];
            min[i] = a[i] < b[i] ? a[i] : b[i];
        }
        compare &= SameMask(maniF4GT(va, vb), gt) && SameMask(maniF4LT(va, vb), lt) &&
                   SameMask(maniF4EQ(va, vb), eq);
        float got[4];
        maniF4Store(got, maniF4Select(maniF4GT(va, vb), va, vb));
        for (int i = 0; i < 4; ++i)
        {
            select &= Bits(got[i]) == Bits(sel[i]);
        }
        // The law holds bit for bit, which NaN or zero included.
        maniF4Store(got, maniF4Max(va, vb));
        for (int i = 0; i < 4; ++i)
        {
            minmax &= Bits(got[i]) == Bits(max[i]);
        }
        maniF4Store(got, maniF4Min(va, vb));
        for (int i = 0; i < 4; ++i)
        {
            minmax &= Bits(got[i]) == Bits(min[i]);
        }
        maniF4Store(got, maniF4And(va, vb));
        for (int i = 0; i < 4; ++i)
        {
            bits &= Bits(got[i]) == (Bits(a[i]) & Bits(b[i]));
        }
        maniF4Store(got, maniF4Xor(va, vb));
        for (int i = 0; i < 4; ++i)
        {
            bits &= Bits(got[i]) == (Bits(a[i]) ^ Bits(b[i]));
        }
    }
    CHECK(compare, "compares give all-ones lanes where the scalar compare holds");
    CHECK(select, "select takes each lane by its mask");
    CHECK(minmax, "max and min keep the ternary law, NaN and zeros included");
    CHECK(bits, "and and xor combine each lane's bits");
}

static void TestMoves(void)
{
    float v[4] = {1.5f, -0.0f, FLT_MIN, -3.25f};
    manif4 x = maniF4Load(v);
    int set = 1;
    manif4 s = maniF4Set(v[0], v[1], v[2], v[3]);
    for (int i = 0; i < 4; ++i)
    {
        set &= Bits(maniF4Lane(s, i)) == Bits(v[i]) && Bits(maniF4Lane(x, i)) == Bits(v[i]) &&
               Bits(maniF4Lane(maniF4Set1(v[2]), i)) == Bits(v[2]) &&
               Bits(maniF4Lane(maniF4Zero(), i)) == 0u;
    }
    CHECK(set, "load, set, set1, zero and lane");
    float y[4];
    float wantShuffle[4] = {v[3], v[0], v[2], v[1]};
    maniF4Store(y, MANI_F4_SHUFFLE(x, 3, 0, 2, 1));
    int shuffle = Same(y, wantShuffle);
    maniF4Store(y, MANI_F4_SHUFFLE(x, 1, 1, 1, 1));
    float wantSplat[4] = {v[1], v[1], v[1], v[1]};
    shuffle &= Same(y, wantSplat) && Bits(y[0]) == Bits(-0.0f);
    CHECK(shuffle, "a shuffle takes lane i from lane ii, signed zero kept");
    maniF4Store(y, maniF4FlipSigns(x, maniF4Set(0.0f, -0.0f, -0.0f, 0.0f)));
    float wantFlip[4] = {v[0], -v[1], -v[2], v[3]};
    CHECK(Same(y, wantFlip) && Bits(y[1]) == Bits(0.0f), "a sign flip of the lanes the mask names");
}

int main(void)
{
    TestArithmetic();
    TestCompareAndSelect();
    TestMoves();
    return s_failures == 0 ? 0 : 1;
}
