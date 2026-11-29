// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Eight-lane f32 vectors (and four-lane ones, at the end) under a bit
// law: every operation is a single-rounding IEEE op with IDENTICAL
// semantics on every backend.
// The solver kernels are written once against this API; AVX2, NEON
// and the scalar fallback must be indistinguishable in their bits,
// and CI holds that as a hard gate (the sanitize cell runs the scalar
// backend and its hashes join the cross-platform comparison).
//
// Rules that keep the law:
// - min/max follow the ternary law a>b?a:b and a<b?a:b. NEON and the
//   scalar fallback spell it as compare + select, since NEON's native
//   min/max propagate NaN and order signed zeros, and MSVC on arm64
//   lowers the ternary differently. AVX2 uses MAXPS and MINPS, which
//   Intel defines as exactly that law (see F8Max below).
// - fused multiply-add is EXPLICIT and used identically everywhere:
//   _mm256_fmadd_ps, vfmaq_f32 and fmaf are all correctly rounded, so
//   they agree bit for bit. Implicit contraction stays forbidden by
//   the compiler flags; only this header spells fma.
// - negation is a sign flip (exact), so composed forms like
//   a*b - c == fma(a, b, -c) hold exactly on all three backends.

#ifndef MAUL_ANIM_SRC_SIMD_H
#define MAUL_ANIM_SRC_SIMD_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#if defined(MAUL_ANIM_SIMD_FORCE_SCALAR)
#define MANI_SIMD_SCALAR 1
#elif defined(__AVX2__) && (defined(__FMA__) || defined(_MSC_VER))
// MSVC defines __AVX2__ under /arch:AVX2 but never __FMA__; the AVX2
// baseline (Haswell+) always ships FMA3.
#define MANI_SIMD_AVX2 1
#elif defined(__aarch64__) || defined(_M_ARM64)
#define MANI_SIMD_NEON 1
#else
#define MANI_SIMD_SCALAR 1
#endif

#if defined(MANI_SIMD_AVX2)

#include <immintrin.h>

typedef __m256 manif8;

static inline manif8 maniF8Load(const float* p)
{
    return _mm256_loadu_ps(p);
}
static inline void maniF8Store(float* p, manif8 v)
{
    _mm256_storeu_ps(p, v);
}
static inline manif8 maniF8Set1(float x)
{
    return _mm256_set1_ps(x);
}
static inline manif8 maniF8Zero(void)
{
    return _mm256_setzero_ps();
}
static inline manif8 maniF8Add(manif8 a, manif8 b)
{
    return _mm256_add_ps(a, b);
}
static inline manif8 maniF8Sub(manif8 a, manif8 b)
{
    return _mm256_sub_ps(a, b);
}
static inline manif8 maniF8Mul(manif8 a, manif8 b)
{
    return _mm256_mul_ps(a, b);
}
static inline manif8 maniF8Neg(manif8 a)
{
    return _mm256_xor_ps(a, _mm256_set1_ps(-0.0f));
}
// a * b + c, one rounding.
static inline manif8 maniF8MulAdd(manif8 a, manif8 b, manif8 c)
{
    return _mm256_fmadd_ps(a, b, c);
}
// c - a * b, one rounding.
static inline manif8 maniF8NegMulAdd(manif8 a, manif8 b, manif8 c)
{
    return _mm256_fnmadd_ps(a, b, c);
}
// mask lanes are all-ones or all-zeros; mask ? a : b.
static inline manif8 maniF8Select(manif8 mask, manif8 a, manif8 b)
{
    return _mm256_blendv_ps(b, a, mask);
}
static inline manif8 maniF8GT(manif8 a, manif8 b)
{
    return _mm256_cmp_ps(a, b, _CMP_GT_OQ);
}
static inline manif8 maniF8LT(manif8 a, manif8 b)
{
    return _mm256_cmp_ps(a, b, _CMP_LT_OQ);
}
static inline manif8 maniF8EQ(manif8 a, manif8 b)
{
    return _mm256_cmp_ps(a, b, _CMP_EQ_OQ);
}
static inline manif8 maniF8Div(manif8 a, manif8 b)
{
    return _mm256_div_ps(a, b);
}
static inline manif8 maniF8Sqrt(manif8 a)
{
    return _mm256_sqrt_ps(a);
}
static inline manif8 maniF8And(manif8 a, manif8 b)
{
    return _mm256_and_ps(a, b);
}

#elif defined(MANI_SIMD_NEON)

#include <arm_neon.h>

typedef struct manif8
{
    float32x4_t lo;
    float32x4_t hi;
} manif8;

static inline manif8 maniF8Load(const float* p)
{
    manif8 r = {vld1q_f32(p), vld1q_f32(p + 4)};
    return r;
}
static inline void maniF8Store(float* p, manif8 v)
{
    vst1q_f32(p, v.lo);
    vst1q_f32(p + 4, v.hi);
}
static inline manif8 maniF8Set1(float x)
{
    manif8 r = {vdupq_n_f32(x), vdupq_n_f32(x)};
    return r;
}
static inline manif8 maniF8Zero(void)
{
    return maniF8Set1(0.0f);
}
static inline manif8 maniF8Add(manif8 a, manif8 b)
{
    manif8 r = {vaddq_f32(a.lo, b.lo), vaddq_f32(a.hi, b.hi)};
    return r;
}
static inline manif8 maniF8Sub(manif8 a, manif8 b)
{
    manif8 r = {vsubq_f32(a.lo, b.lo), vsubq_f32(a.hi, b.hi)};
    return r;
}
static inline manif8 maniF8Mul(manif8 a, manif8 b)
{
    manif8 r = {vmulq_f32(a.lo, b.lo), vmulq_f32(a.hi, b.hi)};
    return r;
}
static inline manif8 maniF8Neg(manif8 a)
{
    manif8 r = {vnegq_f32(a.lo), vnegq_f32(a.hi)};
    return r;
}
static inline manif8 maniF8MulAdd(manif8 a, manif8 b, manif8 c)
{
    // vfmaq(c, a, b) = c + a * b, one rounding.
    manif8 r = {vfmaq_f32(c.lo, a.lo, b.lo), vfmaq_f32(c.hi, a.hi, b.hi)};
    return r;
}
static inline manif8 maniF8NegMulAdd(manif8 a, manif8 b, manif8 c)
{
    // vfmsq(c, a, b) = c - a * b, one rounding.
    manif8 r = {vfmsq_f32(c.lo, a.lo, b.lo), vfmsq_f32(c.hi, a.hi, b.hi)};
    return r;
}
static inline manif8 maniF8Select(manif8 mask, manif8 a, manif8 b)
{
    manif8 r;
    r.lo = vbslq_f32(vreinterpretq_u32_f32(mask.lo), a.lo, b.lo);
    r.hi = vbslq_f32(vreinterpretq_u32_f32(mask.hi), a.hi, b.hi);
    return r;
}
static inline manif8 maniF8GT(manif8 a, manif8 b)
{
    manif8 r;
    r.lo = vreinterpretq_f32_u32(vcgtq_f32(a.lo, b.lo));
    r.hi = vreinterpretq_f32_u32(vcgtq_f32(a.hi, b.hi));
    return r;
}
static inline manif8 maniF8LT(manif8 a, manif8 b)
{
    manif8 r;
    r.lo = vreinterpretq_f32_u32(vcltq_f32(a.lo, b.lo));
    r.hi = vreinterpretq_f32_u32(vcltq_f32(a.hi, b.hi));
    return r;
}
static inline manif8 maniF8EQ(manif8 a, manif8 b)
{
    manif8 r;
    r.lo = vreinterpretq_f32_u32(vceqq_f32(a.lo, b.lo));
    r.hi = vreinterpretq_f32_u32(vceqq_f32(a.hi, b.hi));
    return r;
}
static inline manif8 maniF8Div(manif8 a, manif8 b)
{
    manif8 r = {vdivq_f32(a.lo, b.lo), vdivq_f32(a.hi, b.hi)};
    return r;
}
static inline manif8 maniF8Sqrt(manif8 a)
{
    manif8 r = {vsqrtq_f32(a.lo), vsqrtq_f32(a.hi)};
    return r;
}
static inline manif8 maniF8And(manif8 a, manif8 b)
{
    manif8 r = {
        vreinterpretq_f32_u32(vandq_u32(vreinterpretq_u32_f32(a.lo), vreinterpretq_u32_f32(b.lo))),
        vreinterpretq_f32_u32(vandq_u32(vreinterpretq_u32_f32(a.hi), vreinterpretq_u32_f32(b.hi)))};
    return r;
}

#else // MANI_SIMD_SCALAR

typedef struct manif8
{
    float v[8];
} manif8;

static inline manif8 maniF8Load(const float* p)
{
    manif8 r;
    memcpy(r.v, p, sizeof(r.v));
    return r;
}
static inline void maniF8Store(float* p, manif8 v)
{
    memcpy(p, v.v, sizeof(v.v));
}
static inline manif8 maniF8Set1(float x)
{
    manif8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        r.v[i] = x;
    }
    return r;
}
static inline manif8 maniF8Zero(void)
{
    return maniF8Set1(0.0f);
}
static inline manif8 maniF8Add(manif8 a, manif8 b)
{
    manif8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        r.v[i] = a.v[i] + b.v[i];
    }
    return r;
}
static inline manif8 maniF8Sub(manif8 a, manif8 b)
{
    manif8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        r.v[i] = a.v[i] - b.v[i];
    }
    return r;
}
static inline manif8 maniF8Mul(manif8 a, manif8 b)
{
    manif8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        r.v[i] = a.v[i] * b.v[i];
    }
    return r;
}
static inline manif8 maniF8Neg(manif8 a)
{
    manif8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        r.v[i] = -a.v[i];
    }
    return r;
}
static inline manif8 maniF8MulAdd(manif8 a, manif8 b, manif8 c)
{
    manif8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        r.v[i] = fmaf(a.v[i], b.v[i], c.v[i]);
    }
    return r;
}
static inline manif8 maniF8NegMulAdd(manif8 a, manif8 b, manif8 c)
{
    manif8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        r.v[i] = fmaf(-a.v[i], b.v[i], c.v[i]);
    }
    return r;
}
static inline manif8 maniF8Select(manif8 mask, manif8 a, manif8 b)
{
    manif8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        uint32_t m;
        uint32_t ua;
        uint32_t ub;
        memcpy(&m, &mask.v[i], 4);
        memcpy(&ua, &a.v[i], 4);
        memcpy(&ub, &b.v[i], 4);
        uint32_t out = (ua & m) | (ub & ~m);
        memcpy(&r.v[i], &out, 4);
    }
    return r;
}
// kind: 1 greater, 0 less, 2 equal.
static inline manif8 maniF8Cmp(int kind, manif8 a, manif8 b)
{
    manif8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        bool hit = kind == 1 ? a.v[i] > b.v[i] : (kind == 0 ? a.v[i] < b.v[i] : a.v[i] == b.v[i]);
        uint32_t m = hit ? 0xFFFFFFFFu : 0u;
        memcpy(&r.v[i], &m, 4);
    }
    return r;
}
static inline manif8 maniF8GT(manif8 a, manif8 b)
{
    return maniF8Cmp(1, a, b);
}
static inline manif8 maniF8LT(manif8 a, manif8 b)
{
    return maniF8Cmp(0, a, b);
}
static inline manif8 maniF8EQ(manif8 a, manif8 b)
{
    return maniF8Cmp(2, a, b);
}
static inline manif8 maniF8Div(manif8 a, manif8 b)
{
    manif8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        r.v[i] = a.v[i] / b.v[i];
    }
    return r;
}
static inline manif8 maniF8Sqrt(manif8 a)
{
    manif8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        r.v[i] = sqrtf(a.v[i]);
    }
    return r;
}
static inline manif8 maniF8And(manif8 a, manif8 b)
{
    manif8 r;
    for (int32_t i = 0; i < 8; ++i)
    {
        uint32_t ua;
        uint32_t ub;
        memcpy(&ua, &a.v[i], 4);
        memcpy(&ub, &b.v[i], 4);
        uint32_t out = ua & ub;
        memcpy(&r.v[i], &out, 4);
    }
    return r;
}

#endif

// Ternary-law min/max: a>b?a:b and a<b?a:b, identical on every
// backend. AVX2's MAXPS and MINPS are defined as exactly that law
// (the second operand when either is NaN or both are zero), so they
// stand in for compare + select. NEON's vmaxq/vminq propagate NaN and
// order signed zeros, so NEON and scalar keep compare + select.
#if defined(MANI_SIMD_AVX2)
static inline manif8 maniF8Max(manif8 a, manif8 b)
{
    return _mm256_max_ps(a, b);
}
static inline manif8 maniF8Min(manif8 a, manif8 b)
{
    return _mm256_min_ps(a, b);
}
#else
static inline manif8 maniF8Max(manif8 a, manif8 b)
{
    return maniF8Select(maniF8GT(a, b), a, b);
}
static inline manif8 maniF8Min(manif8 a, manif8 b)
{
    return maniF8Select(maniF8LT(a, b), a, b);
}
#endif

// Four-lane f32 vectors under the same bit law, for kernels on one
// small value a register (a quaternion, a vector and its w), such as
// the IK frame maths. Every operation is the single-rounding IEEE op of
// its scalar form, lane by lane, so a kernel that applies the scalar
// code's operations in the scalar code's order gives the scalar code's
// bits: shuffles and sign flips (exact) only move values. A kernel
// never reassociates and uses MulAdd only where its scalar code spells
// fmaf. Backends, chosen apart from the eight-lane one: SSE2 (every
// x86-64), NEON (arm64), wasm simd128, and the scalar fallback, which
// the forced-scalar build uses and the tests take as the oracle.
//
// - SSE2 has no fused multiply-add and wasm simd128 only a relaxed one,
//   whose rounding is not fixed, so both take fmaf lane by lane.
// - min/max keep the ternary law: SSE2's MAXPS and MINPS are that law,
//   as AVX2's; NEON, wasm (whose min and max propagate NaN) and the
//   scalar fallback spell it as compare + select.
// - Lane i of a shuffle comes from lane ii of its input; the indices
//   are constants (MANI_F4_SHUFFLE).
// - As for the scalar code on WebAssembly, the bits of a NaN result
//   are not part of the law there: wasm leaves NaN payloads open.

#if defined(MAUL_ANIM_SIMD_FORCE_SCALAR)
#define MANI_SIMD4_SCALAR 1
#elif defined(__SSE2__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP >= 2)
#define MANI_SIMD4_SSE2 1
#elif defined(__aarch64__) || defined(_M_ARM64)
#define MANI_SIMD4_NEON 1
#elif defined(__wasm_simd128__)
#define MANI_SIMD4_WASM 1
#else
#define MANI_SIMD4_SCALAR 1
#endif

#if defined(MANI_SIMD4_SSE2)

#include <emmintrin.h>

typedef __m128 manif4;

static inline manif4 maniF4Load(const float* p)
{
    return _mm_loadu_ps(p);
}
static inline void maniF4Store(float* p, manif4 v)
{
    _mm_storeu_ps(p, v);
}
static inline manif4 maniF4Set(float x, float y, float z, float w)
{
    return _mm_setr_ps(x, y, z, w);
}
static inline manif4 maniF4Add(manif4 a, manif4 b)
{
    return _mm_add_ps(a, b);
}
static inline manif4 maniF4Sub(manif4 a, manif4 b)
{
    return _mm_sub_ps(a, b);
}
static inline manif4 maniF4Mul(manif4 a, manif4 b)
{
    return _mm_mul_ps(a, b);
}
static inline manif4 maniF4Div(manif4 a, manif4 b)
{
    return _mm_div_ps(a, b);
}
static inline manif4 maniF4Sqrt(manif4 a)
{
    return _mm_sqrt_ps(a);
}
static inline manif4 maniF4GT(manif4 a, manif4 b)
{
    return _mm_cmpgt_ps(a, b);
}
static inline manif4 maniF4LT(manif4 a, manif4 b)
{
    return _mm_cmplt_ps(a, b);
}
static inline manif4 maniF4EQ(manif4 a, manif4 b)
{
    return _mm_cmpeq_ps(a, b);
}
static inline manif4 maniF4And(manif4 a, manif4 b)
{
    return _mm_and_ps(a, b);
}
static inline manif4 maniF4Xor(manif4 a, manif4 b)
{
    return _mm_xor_ps(a, b);
}
static inline manif4 maniF4Select(manif4 mask, manif4 a, manif4 b)
{
    return _mm_or_ps(_mm_and_ps(mask, a), _mm_andnot_ps(mask, b));
}
static inline manif4 maniF4Max(manif4 a, manif4 b)
{
    return _mm_max_ps(a, b);
}
static inline manif4 maniF4Min(manif4 a, manif4 b)
{
    return _mm_min_ps(a, b);
}
#define MANI_F4_SHUFFLE(v, i0, i1, i2, i3) _mm_shuffle_ps((v), (v), _MM_SHUFFLE(i3, i2, i1, i0))

#elif defined(MANI_SIMD4_NEON)

#include <arm_neon.h>

typedef float32x4_t manif4;

static inline manif4 maniF4Load(const float* p)
{
    return vld1q_f32(p);
}
static inline void maniF4Store(float* p, manif4 v)
{
    vst1q_f32(p, v);
}
static inline manif4 maniF4Set(float x, float y, float z, float w)
{
    const float lanes[4] = {x, y, z, w};
    return vld1q_f32(lanes);
}
static inline manif4 maniF4Add(manif4 a, manif4 b)
{
    return vaddq_f32(a, b);
}
static inline manif4 maniF4Sub(manif4 a, manif4 b)
{
    return vsubq_f32(a, b);
}
static inline manif4 maniF4Mul(manif4 a, manif4 b)
{
    return vmulq_f32(a, b);
}
static inline manif4 maniF4Div(manif4 a, manif4 b)
{
    return vdivq_f32(a, b);
}
static inline manif4 maniF4Sqrt(manif4 a)
{
    return vsqrtq_f32(a);
}
static inline manif4 maniF4MulAdd(manif4 a, manif4 b, manif4 c)
{
    return vfmaq_f32(c, a, b);
}
static inline manif4 maniF4GT(manif4 a, manif4 b)
{
    return vreinterpretq_f32_u32(vcgtq_f32(a, b));
}
static inline manif4 maniF4LT(manif4 a, manif4 b)
{
    return vreinterpretq_f32_u32(vcltq_f32(a, b));
}
static inline manif4 maniF4EQ(manif4 a, manif4 b)
{
    return vreinterpretq_f32_u32(vceqq_f32(a, b));
}
static inline manif4 maniF4And(manif4 a, manif4 b)
{
    return vreinterpretq_f32_u32(vandq_u32(vreinterpretq_u32_f32(a), vreinterpretq_u32_f32(b)));
}
static inline manif4 maniF4Xor(manif4 a, manif4 b)
{
    return vreinterpretq_f32_u32(veorq_u32(vreinterpretq_u32_f32(a), vreinterpretq_u32_f32(b)));
}
static inline manif4 maniF4Select(manif4 mask, manif4 a, manif4 b)
{
    return vbslq_f32(vreinterpretq_u32_f32(mask), a, b);
}
// A shuffle by a byte table: lane i takes the four bytes of lane ii.
static inline manif4 maniF4ShuffleNeon(manif4 v, int i0, int i1, int i2, int i3)
{
    const int lanes[4] = {i0, i1, i2, i3};
    uint8_t bytes[16];
    for (int k = 0; k < 16; ++k)
    {
        bytes[k] = (uint8_t)(4 * lanes[k / 4] + k % 4);
    }
    return vreinterpretq_f32_u8(vqtbl1q_u8(vreinterpretq_u8_f32(v), vld1q_u8(bytes)));
}
#define MANI_F4_SHUFFLE(v, i0, i1, i2, i3) maniF4ShuffleNeon((v), (i0), (i1), (i2), (i3))

#elif defined(MANI_SIMD4_WASM)

#include <wasm_simd128.h>

typedef v128_t manif4;

static inline manif4 maniF4Load(const float* p)
{
    return wasm_v128_load(p);
}
static inline void maniF4Store(float* p, manif4 v)
{
    wasm_v128_store(p, v);
}
static inline manif4 maniF4Set(float x, float y, float z, float w)
{
    return wasm_f32x4_make(x, y, z, w);
}
static inline manif4 maniF4Add(manif4 a, manif4 b)
{
    return wasm_f32x4_add(a, b);
}
static inline manif4 maniF4Sub(manif4 a, manif4 b)
{
    return wasm_f32x4_sub(a, b);
}
static inline manif4 maniF4Mul(manif4 a, manif4 b)
{
    return wasm_f32x4_mul(a, b);
}
static inline manif4 maniF4Div(manif4 a, manif4 b)
{
    return wasm_f32x4_div(a, b);
}
static inline manif4 maniF4Sqrt(manif4 a)
{
    return wasm_f32x4_sqrt(a);
}
static inline manif4 maniF4GT(manif4 a, manif4 b)
{
    return wasm_f32x4_gt(a, b);
}
static inline manif4 maniF4LT(manif4 a, manif4 b)
{
    return wasm_f32x4_lt(a, b);
}
static inline manif4 maniF4EQ(manif4 a, manif4 b)
{
    return wasm_f32x4_eq(a, b);
}
static inline manif4 maniF4And(manif4 a, manif4 b)
{
    return wasm_v128_and(a, b);
}
static inline manif4 maniF4Xor(manif4 a, manif4 b)
{
    return wasm_v128_xor(a, b);
}
static inline manif4 maniF4Select(manif4 mask, manif4 a, manif4 b)
{
    return wasm_v128_bitselect(a, b, mask);
}
#define MANI_F4_SHUFFLE(v, i0, i1, i2, i3) wasm_i32x4_shuffle((v), (v), i0, i1, i2, i3)

#else // MANI_SIMD4_SCALAR

typedef struct manif4
{
    float v[4];
} manif4;

static inline manif4 maniF4Load(const float* p)
{
    manif4 r;
    memcpy(r.v, p, sizeof(r.v));
    return r;
}
static inline void maniF4Store(float* p, manif4 v)
{
    memcpy(p, v.v, sizeof(v.v));
}
static inline manif4 maniF4Set(float x, float y, float z, float w)
{
    manif4 r = {{x, y, z, w}};
    return r;
}
static inline manif4 maniF4Add(manif4 a, manif4 b)
{
    manif4 r;
    for (int32_t i = 0; i < 4; ++i)
    {
        r.v[i] = a.v[i] + b.v[i];
    }
    return r;
}
static inline manif4 maniF4Sub(manif4 a, manif4 b)
{
    manif4 r;
    for (int32_t i = 0; i < 4; ++i)
    {
        r.v[i] = a.v[i] - b.v[i];
    }
    return r;
}
static inline manif4 maniF4Mul(manif4 a, manif4 b)
{
    manif4 r;
    for (int32_t i = 0; i < 4; ++i)
    {
        r.v[i] = a.v[i] * b.v[i];
    }
    return r;
}
static inline manif4 maniF4Div(manif4 a, manif4 b)
{
    manif4 r;
    for (int32_t i = 0; i < 4; ++i)
    {
        r.v[i] = a.v[i] / b.v[i];
    }
    return r;
}
static inline manif4 maniF4Sqrt(manif4 a)
{
    manif4 r;
    for (int32_t i = 0; i < 4; ++i)
    {
        r.v[i] = sqrtf(a.v[i]);
    }
    return r;
}
// The bits of each lane, combined: op 0 and, 1 xor, 2 a where mask
// else b.
static inline manif4 maniF4Bits(int op, manif4 mask, manif4 a, manif4 b)
{
    manif4 r;
    for (int32_t i = 0; i < 4; ++i)
    {
        uint32_t m;
        uint32_t ua;
        uint32_t ub;
        memcpy(&m, &mask.v[i], 4);
        memcpy(&ua, &a.v[i], 4);
        memcpy(&ub, &b.v[i], 4);
        uint32_t out = op == 0 ? (m & ua) : op == 1 ? (m ^ ua) : (ua & m) | (ub & ~m);
        memcpy(&r.v[i], &out, 4);
    }
    return r;
}
static inline manif4 maniF4And(manif4 a, manif4 b)
{
    return maniF4Bits(0, a, b, b);
}
static inline manif4 maniF4Xor(manif4 a, manif4 b)
{
    return maniF4Bits(1, a, b, b);
}
static inline manif4 maniF4Select(manif4 mask, manif4 a, manif4 b)
{
    return maniF4Bits(2, mask, a, b);
}
// kind: 1 greater, 0 less, 2 equal.
static inline manif4 maniF4Cmp(int kind, manif4 a, manif4 b)
{
    manif4 r;
    for (int32_t i = 0; i < 4; ++i)
    {
        bool hit = kind == 1 ? a.v[i] > b.v[i] : (kind == 0 ? a.v[i] < b.v[i] : a.v[i] == b.v[i]);
        uint32_t m = hit ? 0xFFFFFFFFu : 0u;
        memcpy(&r.v[i], &m, 4);
    }
    return r;
}
static inline manif4 maniF4GT(manif4 a, manif4 b)
{
    return maniF4Cmp(1, a, b);
}
static inline manif4 maniF4LT(manif4 a, manif4 b)
{
    return maniF4Cmp(0, a, b);
}
static inline manif4 maniF4EQ(manif4 a, manif4 b)
{
    return maniF4Cmp(2, a, b);
}
static inline manif4 maniF4ShuffleScalar(manif4 v, int i0, int i1, int i2, int i3)
{
    manif4 r = {{v.v[i0], v.v[i1], v.v[i2], v.v[i3]}};
    return r;
}
#define MANI_F4_SHUFFLE(v, i0, i1, i2, i3) maniF4ShuffleScalar((v), (i0), (i1), (i2), (i3))

#endif

// What every backend spells the same way.
static inline manif4 maniF4Set1(float x)
{
    return maniF4Set(x, x, x, x);
}
static inline manif4 maniF4Zero(void)
{
    return maniF4Set1(0.0f);
}
// Lane i of a vector.
static inline float maniF4Lane(manif4 v, int i)
{
    float lanes[4];
    maniF4Store(lanes, v);
    return lanes[i];
}
// A sign flip of every lane (exact), or of the lanes whose mask lane is
// -0.0f (the others +0.0f).
static inline manif4 maniF4Neg(manif4 a)
{
    return maniF4Xor(a, maniF4Set1(-0.0f));
}
static inline manif4 maniF4FlipSigns(manif4 a, manif4 signs)
{
    return maniF4Xor(a, signs);
}
#if !defined(MANI_SIMD4_SSE2)
static inline manif4 maniF4Max(manif4 a, manif4 b)
{
    return maniF4Select(maniF4GT(a, b), a, b);
}
static inline manif4 maniF4Min(manif4 a, manif4 b)
{
    return maniF4Select(maniF4LT(a, b), a, b);
}
#endif
#if !defined(MANI_SIMD4_NEON)
// fmaf lane by lane: correctly rounded, so it agrees with NEON's
// vfmaq_f32 bit for bit.
static inline manif4 maniF4MulAdd(manif4 a, manif4 b, manif4 c)
{
    float x[4];
    float y[4];
    float z[4];
    maniF4Store(x, a);
    maniF4Store(y, b);
    maniF4Store(z, c);
    float r[4];
    for (int32_t i = 0; i < 4; ++i)
    {
        r[i] = fmaf(x[i], y[i], z[i]);
    }
    return maniF4Load(r);
}
#endif

#endif // MAUL_ANIM_SRC_SIMD_H
