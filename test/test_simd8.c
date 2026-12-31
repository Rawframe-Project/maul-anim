// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The eight-lane vectors of src/simd.h against their scalar forms: each
// operation, lane by lane, on random bit patterns and on the edges
// (signed zeros, subnormals, the largest finite values, infinities,
// NaN), every result's bits compared (NaN for NaN). It runs on every
// backend a build chooses: AVX2, NEON, wasm simd128 and the scalar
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

static void Fill(float v[8])
{
    for (int i = 0; i < 8; ++i)
    {
        v[i] = Value();
    }
}

// The same bits, NaN for NaN: which NaN an operation carries is not
// part of the law.
static int Same(const float* a, const float* b)
{
    for (int i = 0; i < 8; ++i)
    {
        if (Bits(a[i]) != Bits(b[i]) && !(isnan(a[i]) && isnan(b[i])))
        {
            return 0;
        }
    }
    return 1;
}

static int SameMask(manif8 m, const int expect[8])
{
    float lanes[8];
    maniF8Store(lanes, m);
    for (int i = 0; i < 8; ++i)
    {
        uint32_t want = expect[i] ? 0xFFFFFFFFu : 0u;
        if (Bits(lanes[i]) != want)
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
    int sqrt8 = 1;
    int fma8 = 1;
    int negFma8 = 1;
    int neg = 1;
    for (int round = 0; round < ROUNDS; ++round)
    {
        float a[8];
        float b[8];
        float c[8];
        Fill(a);
        Fill(b);
        Fill(c);
        manif8 va = maniF8Load(a);
        manif8 vb = maniF8Load(b);
        manif8 vc = maniF8Load(c);
        float got[8];
        float want[8];
        for (int i = 0; i < 8; ++i)
        {
            want[i] = a[i] + b[i];
        }
        maniF8Store(got, maniF8Add(va, vb));
        add &= Same(got, want);
        for (int i = 0; i < 8; ++i)
        {
            want[i] = a[i] - b[i];
        }
        maniF8Store(got, maniF8Sub(va, vb));
        sub &= Same(got, want);
        for (int i = 0; i < 8; ++i)
        {
            want[i] = a[i] * b[i];
        }
        maniF8Store(got, maniF8Mul(va, vb));
        mul &= Same(got, want);
        for (int i = 0; i < 8; ++i)
        {
            want[i] = a[i] / b[i];
        }
        maniF8Store(got, maniF8Div(va, vb));
        div &= Same(got, want);
        for (int i = 0; i < 8; ++i)
        {
            want[i] = sqrtf(a[i]);
        }
        maniF8Store(got, maniF8Sqrt(va));
        sqrt8 &= Same(got, want);
        for (int i = 0; i < 8; ++i)
        {
            want[i] = fmaf(a[i], b[i], c[i]);
        }
        maniF8Store(got, maniF8MulAdd(va, vb, vc));
        fma8 &= Same(got, want);
        for (int i = 0; i < 8; ++i)
        {
            want[i] = fmaf(-a[i], b[i], c[i]);
        }
        maniF8Store(got, maniF8NegMulAdd(va, vb, vc));
        negFma8 &= Same(got, want);
        for (int i = 0; i < 8; ++i)
        {
            want[i] = -a[i];
        }
        maniF8Store(got, maniF8Neg(va));
        neg &= Same(got, want);
        for (int i = 0; i < 8; ++i)
        {
            neg &= (Bits(got[i]) ^ Bits(a[i])) >> 31 == 1; // a NaN's sign too
        }
    }
    CHECK(add, "add gives the scalar sum's bits");
    CHECK(sub, "sub gives the scalar difference's bits");
    CHECK(mul, "mul gives the scalar product's bits");
    CHECK(div, "div gives the scalar quotient's bits");
    CHECK(sqrt8, "sqrt gives sqrtf's bits");
    CHECK(fma8, "MulAdd gives fmaf's bits");
    CHECK(negFma8, "NegMulAdd gives fmaf's bits, the product negated");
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
        float a[8];
        float b[8];
        Fill(a);
        Fill(b);
        manif8 va = maniF8Load(a);
        manif8 vb = maniF8Load(b);
        int gt[8];
        int lt[8];
        int eq[8];
        float sel[8];
        float max[8];
        float min[8];
        for (int i = 0; i < 8; ++i)
        {
            gt[i] = a[i] > b[i];
            lt[i] = a[i] < b[i];
            eq[i] = a[i] == b[i];
            sel[i] = gt[i] ? a[i] : b[i];
            max[i] = a[i] > b[i] ? a[i] : b[i];
            min[i] = a[i] < b[i] ? a[i] : b[i];
        }
        compare &= SameMask(maniF8GT(va, vb), gt) && SameMask(maniF8LT(va, vb), lt) &&
                   SameMask(maniF8EQ(va, vb), eq);
        float got[8];
        maniF8Store(got, maniF8Select(maniF8GT(va, vb), va, vb));
        for (int i = 0; i < 8; ++i)
        {
            select &= Bits(got[i]) == Bits(sel[i]);
        }
        // The law holds bit for bit, which NaN or zero included.
        maniF8Store(got, maniF8Max(va, vb));
        for (int i = 0; i < 8; ++i)
        {
            minmax &= Bits(got[i]) == Bits(max[i]);
        }
        maniF8Store(got, maniF8Min(va, vb));
        for (int i = 0; i < 8; ++i)
        {
            minmax &= Bits(got[i]) == Bits(min[i]);
        }
        maniF8Store(got, maniF8And(va, vb));
        for (int i = 0; i < 8; ++i)
        {
            bits &= Bits(got[i]) == (Bits(a[i]) & Bits(b[i]));
        }
    }
    CHECK(compare, "compares give all-ones lanes where the scalar compare holds");
    CHECK(select, "select takes each lane by its mask");
    CHECK(minmax, "max and min keep the ternary law, NaN and zeros included");
    CHECK(bits, "and combines each lane's bits");
}

static void TestMoves(void)
{
    float v[8] = {1.5f, -0.0f, FLT_MIN, -3.25f, NAN, INFINITY, 1e-40f, 7.0f};
    float got[8];
    maniF8Store(got, maniF8Load(v));
    int moves = memcmp(got, v, sizeof v) == 0;
    maniF8Store(got, maniF8Set1(-0.0f));
    float zero[8];
    maniF8Store(zero, maniF8Zero());
    for (int i = 0; i < 8; ++i)
    {
        moves &= Bits(got[i]) == Bits(-0.0f) && Bits(zero[i]) == 0u;
    }
    CHECK(moves, "load, store, set1 and zero");
    // Eight rows apart, each float another value, a guard after each row.
    float rows[8][5];
    const float* from[8];
    for (int r = 0; r < 8; ++r)
    {
        for (int k = 0; k < 5; ++k)
        {
            rows[r][k] = (float)(10 * r + k);
        }
        from[r] = rows[r];
    }
    manif8 columns[4];
    maniF8LoadRows4(from, columns);
    int load = 1;
    for (int k = 0; k < 4; ++k)
    {
        maniF8Store(got, columns[k]);
        for (int r = 0; r < 8; ++r)
        {
            load &= Bits(got[r]) == Bits(rows[r][k]);
        }
    }
    CHECK(load, "eight rows load as four columns");
    float written[8][5];
    float* to[8];
    for (int r = 0; r < 8; ++r)
    {
        for (int k = 0; k < 5; ++k)
        {
            written[r][k] = -1.0f;
        }
        to[r] = written[r];
    }
    maniF8StoreRows4(to, columns);
    int store = 1;
    for (int r = 0; r < 8; ++r)
    {
        store &= memcmp(written[r], rows[r], 4 * sizeof(float)) == 0 &&
                 Bits(written[r][4]) == Bits(-1.0f);
    }
    CHECK(store, "four columns store as eight rows, and nothing past them");
}

int main(void)
{
    TestArithmetic();
    TestCompareAndSelect();
    TestMoves();
    return s_failures == 0 ? 0 : 1;
}
