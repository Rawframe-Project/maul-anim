// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A compressed clip's samples decoded (its sections are checked at open
// by clip_compressed_open.c). Sub-tracks run in kind order: each kind of bone channel
// (rotation, translation, scale) over the tracks that store it, then the
// float tracks; a bone channel is the rest, constant or animated. An
// animated value at a sample is its bits at its segment's rate, through
// the segment range (with several segments) and the clip range. A kind
// is decoded eight sub-tracks at a time on the lanes, each lane with the
// scalar arithmetic in its order, so every backend gives the same bits.

#include "blend_lanes.h"
#include "bytes.h"
#include "clip_codec.h"
#include "clip_file.h"
#include "clip_lanes.h"
#include "clip_view.h"
#include "fpenv.h"
#include "invariant.h"
#include "pose_memory.h"
#include "simd.h"

#include "maul-anim/clip.h"
#include "maul-anim/pose.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define LANES MANI_POSE_GROUP_BONES

static float LoadF32(const uint8_t* p)
{
    uint32_t bits = maniLoadU32(p);
    float value;
    memcpy(&value, &bits, sizeof value);
    return value;
}

// Where a sample's animated sub-tracks are: its segment's rates and
// ranges, its bits, and how far along them the walk is.
typedef struct Walker
{
    const uint8_t* rates;
    const uint8_t* ranges;
    const uint8_t* stream;
    uint64_t bit;
    // The last bit a read starts at: its 64-bit load ends at the segment
    // data's end, whatever bit the bytes changed since the open give.
    uint64_t limit;
    bool several;
} Walker;

// A rate the codec has; 0 (constant in its segment) for another, from
// bytes changed since the open.
static uint32_t Rate(uint8_t rate)
{
    return rate < MANI_CODEC_RATES ? rate : 0;
}

static uint64_t At(uint64_t bit, uint64_t limit)
{
    return bit < limit ? bit : limit;
}

// The segment holding a sample: segments are about the same length, so
// a division lands on it or next to it.
static const uint8_t* SegmentOf(const maniClip* clip, uint32_t sample)
{
    uint32_t n = clip->segmentCount;
    // The view's check holds the segments to at most the samples.
    MANI_ASSERT(n >= 1 && n <= clip->sampleCount && sample < clip->sampleCount);
    const uint8_t* segments = maniClipSection(clip, maniClipTagSegments);
    uint32_t per = clip->sampleCount / n;
    uint32_t s = sample / per < n ? sample / per : n - 1;
    while (s > 0 && maniLoadU32(segments + (size_t)s * MANI_CLIP_SEGMENT_SIZE) > sample)
    {
        --s;
    }
    while (s + 1 < n && maniLoadU32(segments + (size_t)(s + 1) * MANI_CLIP_SEGMENT_SIZE) <= sample)
    {
        ++s;
    }
    // In bytes changed since the open it may not hold the sample: the
    // walker's reads stay within the segment data whatever bit it gives.
    return segments + (size_t)s * MANI_CLIP_SEGMENT_SIZE;
}

// A walker at a sample's first bone channel, or (floats) its first float.
static Walker WalkerAt(const maniClip* clip, uint32_t sample, bool floats)
{
    const uint8_t* e = SegmentOf(clip, sample);
    // The view's check holds the rates, ranges and eight spare bytes
    // within the data; a data offset in bytes changed since the open is
    // held at the last that keeps them there.
    uint64_t head = maniCompressedSegmentHead(clip);
    uint64_t room = maniClipSectionSize(clip, maniClipTagSegmentData) - head - 8;
    uint64_t offset = maniLoadU32(e + 8) <= room ? maniLoadU32(e + 8) : room;
    const uint8_t* base = maniClipSection(clip, maniClipTagSegmentData) + offset;
    uint64_t channelBits = maniLoadU32(e + 12);
    uint64_t sampleBits = channelBits + maniLoadU32(e + 16);
    uint64_t n = (uint64_t)clip->animatedChannels + clip->animatedFloats;
    Walker w = {base,
                base + n,
                base + head,
                (uint64_t)(sample - maniLoadU32(e)) * sampleBits,
                8 * (room - offset) + 7,
                clip->segmentCount > 1};
    if (floats)
    {
        w.rates += clip->animatedChannels;
        w.ranges += w.several ? 6 * (size_t)clip->animatedChannels : 0;
        w.bit += channelBits;
    }
    return w;
}

// The next animated float track's value at a walker, through its clip
// range.
static float DecodeFloat(Walker* w, float minimum, float extent)
{
    uint32_t rate = Rate(*w->rates++);
    const uint8_t* segment = w->ranges;
    w->ranges += w->several ? 2 : 0;
    uint32_t bits = maniCodecBits(rate);
    uint32_t q = rate == 0 ? 0 : maniBitRead(w->stream, At(w->bit, w->limit), bits);
    w->bit += bits;
    if (rate == MANI_CODEC_RAW_RATE)
    {
        float raw;
        memcpy(&raw, &q, sizeof q);
        return raw;
    }
    float n = rate == 0 ? maniCodecUnpack16(maniLoadU16(segment)) : maniCodecUnpack(q, bits);
    if (w->several && rate != 0)
    {
        n = maniCodecSegmentValue(n, segment[0], segment[1]);
    }
    return maniCodecValue(n, minimum, extent);
}

// How a group's coded values decode at one sample, lane by lane: the rate
// and its step (0 for a raw value), and with several segments the segment
// range's bytes.
typedef struct Scale
{
    float step[LANES];
    float rate[LANES];
    float low[3][LANES];
    float span[3][LANES];
} Scale;

// A scale's segment ranges on the lanes: each byte over 255 as
// maniCodecRangeByte gives it, or at rate 0 (the value constant in its
// segment) -0 and 1, which leave a value's bits.
typedef struct Ranges
{
    manif8 low[3];
    manif8 span[3];
} Ranges;

static void RangesOf(const Scale* s, Ranges* r)
{
    manif8 byte = maniF8Set1(maniCodecInverse[8]);
    manif8 constant = maniF8EQ(maniF8Load(s->rate), maniF8Zero());
    for (uint32_t k = 0; k < 3; ++k)
    {
        r->low[k] =
            maniF8Select(constant, maniF8Set1(-0.0f), maniF8Mul(maniF8Load(s->low[k]), byte));
        r->span[k] =
            maniF8Select(constant, maniF8Set1(1.0f), maniF8Mul(maniF8Load(s->span[k]), byte));
    }
}

// The block's sub-tracks that one word does not hold, from a bit on into their
// lanes: three components of 20 to 23 bits each, or a raw value's bits as they
// are. Out of line: seldom.
static MANI_NOINLINE void ReadWide(const Walker* w, uint64_t bit, uint32_t count, float (*q)[LANES])
{
    for (uint32_t i = 0; i < count; ++i)
    {
        uint32_t rate = Rate(w->rates[i]);
        uint32_t bits = maniCodecBits(rate);
        for (uint32_t k = 0; rate > 19u && k < 3; ++k)
        {
            uint32_t v = maniBitRead(w->stream, At(bit + (uint64_t)k * bits, w->limit), bits);
            float value = (float)v;
            if (rate == MANI_CODEC_RAW_RATE)
            {
                memcpy(&value, &v, sizeof value);
            }
            q[k][i] = value;
        }
        bit += 3 * (uint64_t)bits;
    }
}

// The words of a block's sub-tracks at one sample as components: three fields
// of a word, each so many bits wide. Plain loops over the lanes, which
// compilers turn into the vectors they may use. GCC 14.2 at -O3 with AVX2 gives
// wrong values where the shift is carried from field to field, so it is not.
static inline void Fields(const uint64_t word[LANES], const uint64_t width[LANES],
                          const uint64_t mask[LANES], float (*restrict q)[LANES])
{
    for (uint32_t k = 0; k < 3; ++k)
    {
        for (uint32_t i = 0; i < LANES; ++i)
        {
            q[k][i] = (float)(int32_t)(uint32_t)((word[i] >> (k * width[i])) & mask[i]);
        }
    }
}

// The next count animated sub-tracks at a walker into the lanes: their scales
// and their components, at its sample and, where qb is not NULL, at another of
// the segment so many bits apart. Up to 19 bits the three fields and the first
// one's place in its byte fit one 64-bit load. A value constant in its segment
// (rate 0) is read the same way, from its range's three 16-bit fields, so no
// branch turns on the rates but for wider ones. Out of line: random access and
// the decoder share it.
static MANI_NOINLINE void CodeBlock(Walker* w, uint64_t apart, uint32_t count, Scale* scale,
                                    float (*qa)[LANES], float (*qb)[LANES])
{
    MANI_ASSERT(count >= 1 && count <= LANES);
    uint64_t wordA[LANES] = {0};
    uint64_t wordB[LANES] = {0};
    uint64_t width[LANES] = {0};
    uint64_t mask[LANES] = {0};
    uint64_t segment[LANES] = {0};
    size_t stride = w->several ? 6 : 0;
    uint64_t start = w->bit;
    uint64_t bit = start;
    uint32_t wide = 0;
    for (uint32_t i = 0; i < count; ++i)
    {
        uint32_t rate = Rate(w->rates[i]);
        uint32_t bits = rate == 0 ? 16 : rate;
        // Six bytes of it; the stream and its spare bytes follow the last.
        uint64_t range = maniLoadU64(w->ranges + stride * i);
        uint64_t at = At(bit, w->limit);
        uint64_t word = maniLoadU64(w->stream + (at >> 3)) >> (at & 7u);
        wordA[i] = rate == 0 ? range : word;
        at = At(bit + apart, w->limit);
        word = maniLoadU64(w->stream + (at >> 3)) >> (at & 7u);
        wordB[i] = rate == 0 ? range : word;
        segment[i] = range;
        scale->rate[i] = (float)rate;
        width[i] = bits;
        mask[i] = ((uint64_t)1 << bits) - 1u;
        wide |= rate > 19u ? 1u : 0u;
        scale->step[i] = maniCodecInverse[bits < MANI_CODEC_RAW_RATE ? bits : 0];
        bit += 3 * (uint64_t)maniCodecBits(rate);
    }
    w->bit = bit;
    Fields(wordA, width, mask, qa);
    if (qb != NULL)
    {
        Fields(wordB, width, mask, qb);
    }
    for (uint32_t k = 0; w->several && k < 3; ++k)
    {
        for (uint32_t i = 0; i < LANES; ++i)
        {
            scale->low[k][i] = (float)(int32_t)(uint32_t)((segment[i] >> (8 * k)) & 255u);
            scale->span[k][i] = (float)(int32_t)(uint32_t)((segment[i] >> (24 + 8 * k)) & 255u);
        }
    }
    if (wide != 0)
    {
        ReadWide(w, start, count, qa);
    }
    if (wide != 0 && qb != NULL)
    {
        ReadWide(w, start + apart, count, qb);
    }
    w->rates += count;
    w->ranges += stride * count;
}

// Moves a walker past count animated sub-tracks unread. Out of line: seldom.
static MANI_NOINLINE void PassBlock(Walker* w, uint32_t count)
{
    uint32_t bits = 0;
    for (const uint8_t* end = w->rates + count; w->rates != end; ++w->rates)
    {
        bits += maniCodecBits(Rate(*w->rates));
        w->ranges += w->several ? 6 : 0;
    }
    w->bit += 3 * (uint64_t)bits;
}

// A group's values at one sample: q times the step, through the segment
// range, times the clip range's extent plus its minimum; a raw value as
// it is (maniCodecUnpack, maniCodecSegmentValue, maniCodecValue).
static void Values(const float (*q)[LANES], const Scale* scale, const Ranges* ranges,
                   const float (*minimum)[LANES], const float (*extent)[LANES], manif8 out[3])
{
    manif8 step = maniF8Load(scale->step);
    manif8 raw = maniF8EQ(maniF8Load(scale->rate), maniF8Set1((float)MANI_CODEC_RAW_RATE));
    for (uint32_t k = 0; k < 3; ++k)
    {
        manif8 v = maniF8Load(q[k]);
        manif8 n = maniF8Mul(v, step);
        if (ranges != NULL)
        {
            n = maniF8Add(ranges->low[k], maniF8Mul(n, ranges->span[k]));
        }
        manif8 value = maniF8Add(maniF8Mul(n, maniF8Load(extent[k])), maniF8Load(minimum[k]));
        out[k] = maniF8Select(raw, v, value);
    }
}

// maniCodecRebuild on the lanes: sqrt(|((1 - a*a) - b*b) - c*c|), the
// absolute value as fabsf's bits.
static manif8 Rebuild(manif8 a, manif8 b, manif8 c)
{
    uint32_t bits = 0x7FFFFFFFu;
    float magnitude;
    memcpy(&magnitude, &bits, sizeof magnitude);
    manif8 squared = maniF8Sub(maniF8Set1(1.0f), maniF8Mul(a, a));
    squared = maniF8Sub(squared, maniF8Mul(b, b));
    squared = maniF8Sub(squared, maniF8Mul(c, c));
    return maniF8Sqrt(maniF8And(squared, maniF8Set1(magnitude)));
}

// maniCodecRotation on the lanes: the rebuilt component at its place.
static void Place(const manif8 kept[3], manif8 dropped, manif8 q[4])
{
    manif8 a = kept[0];
    manif8 b = kept[1];
    manif8 c = kept[2];
    manif8 r = Rebuild(a, b, c);
    manif8 d0 = maniF8EQ(dropped, maniF8Zero());
    manif8 d1 = maniF8EQ(dropped, maniF8Set1(1.0f));
    manif8 d2 = maniF8EQ(dropped, maniF8Set1(2.0f));
    manif8 d3 = maniF8EQ(dropped, maniF8Set1(3.0f));
    q[0] = maniF8Select(d0, r, a);
    q[1] = maniF8Select(d0, a, maniF8Select(d1, r, b));
    q[2] = maniF8Select(maniF8LT(dropped, maniF8Set1(2.0f)), b, maniF8Select(d2, r, c));
    q[3] = maniF8Select(d3, r, c);
}

// A group's values at one sample, a rotation rebuilt with its dropped
// component (dropped not NULL; four rows) or a vector as it is (three).
// Out of line: random access and the decoder share it.
static MANI_NOINLINE void Decoded(const float (*q)[LANES], const Scale* scale, const Ranges* ranges,
                                  const float (*minimum)[LANES], const float (*extent)[LANES],
                                  const float* dropped, manif8* out)
{
    manif8 kept[3];
    Values(q, scale, ranges, minimum, extent, kept);
    if (dropped != NULL)
    {
        Place(kept, maniF8Load(dropped), out);
        return;
    }
    memcpy(out, kept, sizeof kept);
}

// Up to eight sub-tracks of one kind on the lanes: each lane's bone and
// whether it is stored (a bit a lane), its stored rotation's dropped
// component, and its values at the two samples: coded bits and their
// scales, or (caches) the values. Lanes past the count keep what an earlier
// group left, finite values never stored.
typedef struct Group
{
    uint32_t count;
    uint32_t stored;
    uint32_t bones[LANES];
    float dropped[LANES];
    float qa[4][LANES];
    float qb[4][LANES];
    Scale sa;
    Scale sb;
    float minimum[3][LANES];
    float extent[3][LANES];
} Group;

// A group's rows (first to first + count of a slot's components) into
// its slots: one store a row when its lanes are a whole group of the
// pose's bones in order.
static void Scatter(const Group* g, const manif8* rows, uint32_t first, uint32_t count,
                    float* locals)
{
    MANI_ASSERT(g->count >= 1 && g->count <= LANES && first + count <= MANI_POSE_COMPONENTS);
    if (g->stored == (1u << LANES) - 1u && g->bones[0] % LANES == 0 &&
        g->bones[LANES - 1] == g->bones[0] + 7)
    {
        for (uint32_t k = 0; k < count; ++k)
        {
            maniF8Store(maniPoseSlot(locals, g->bones[0]) + (size_t)(first + k) * LANES, rows[k]);
        }
        return;
    }
    float values[4][LANES];
    for (uint32_t k = 0; k < count; ++k)
    {
        maniF8Store(values[k], rows[k]);
    }
    for (uint32_t i = 0; i < g->count; ++i)
    {
        if ((g->stored >> i & 1u) == 0)
        {
            continue;
        }
        float* slot = maniPoseSlot(locals, g->bones[i]) + (size_t)first * LANES;
        for (uint32_t k = 0; k < count; ++k)
        {
            slot[k * LANES] = values[k][i];
        }
    }
}

// Two rotations a lane interpolated on the shorter arc and normalized as
// the scalar Nlerp does (both keep their dropped component positive, so
// the second is negated when they point apart), into the slots.
static void Rotations(const Group* g, const manif8 qa[4], const manif8 qb[4], float alpha,
                      float* locals)
{
    manif8 dot = maniF8Mul(qa[0], qb[0]);
    dot = maniF8Add(dot, maniF8Mul(qa[1], qb[1]));
    dot = maniF8Add(dot, maniF8Mul(qa[2], qb[2]));
    dot = maniF8Add(dot, maniF8Mul(qa[3], qb[3]));
    manif8 s = maniF8Select(maniF8LT(dot, maniF8Zero()), maniF8Set1(-1.0f), maniF8Set1(1.0f));
    manif8 t = maniF8Set1(alpha);
    float group[MANI_POSE_COMPONENTS * LANES];
    for (int k = 0; k < 4; ++k)
    {
        manif8 v = maniF8Add(qa[k], maniF8Mul(maniF8Sub(maniF8Mul(s, qb[k]), qa[k]), t));
        maniF8Store(group + (3 + k) * LANES, v);
    }
    maniBlendLanesNormalize(group);
    manif8 rows[4];
    for (int k = 0; k < 4; ++k)
    {
        rows[k] = maniF8Load(group + (3 + k) * LANES);
    }
    Scatter(g, rows, 3, 4, locals);
}

// Two vectors a lane interpolated, into the slots from first.
static void Vectors(const Group* g, const manif8 va[3], const manif8 vb[3], float alpha,
                    uint32_t first, float* locals)
{
    manif8 t = maniF8Set1(alpha);
    manif8 rows[3];
    for (int k = 0; k < 3; ++k)
    {
        rows[k] = maniF8Add(va[k], maniF8Mul(maniF8Sub(vb[k], va[k]), t));
    }
    Scatter(g, rows, first, 3, locals);
}

// The walk over the kinds' channels: the pose, the bones listed (or every
// one), the lanes' bones and the skeleton's bone count, the animated
// rotations' dropped components, the two samples' walkers (sharing their
// segment's rates and ranges when both are in it) or caches, how far
// along the lanes, constants and clip ranges it is.
typedef struct Sampling
{
    const maniClip* clip;
    const maniBoneList* list;
    float* locals;
    const uint8_t* lanes;
    uint32_t bones;
    const uint8_t* dropped;
    Walker a;
    Walker b;
    bool shared;
    const float* cacheA;
    const float* cacheB;
    const uint8_t* constant;
    const uint8_t* ranges;
    float alpha;
} Sampling;

MANI_NODISCARD static bool Listed(const Sampling* s, uint32_t bone, uint32_t* next)
{
    return s->list == NULL || maniBoneListed(s->list, bone, next);
}

// A block's dropped components, the first-th rotation's on: 3 less their 2 bits
// in the forms. A block begins on a whole byte of them, four in each.
static void Dropped(Group* g, const uint8_t* dropped, uint32_t first, uint32_t count)
{
    uint32_t fields = dropped[first / 4];
    fields |= count > 4 ? (uint32_t)dropped[first / 4 + 1] << 8 : 0;
    for (uint32_t i = 0; i < LANES; ++i)
    {
        g->dropped[i] = (float)(3 - (int32_t)((fields >> (2 * i)) & 3u));
    }
}

// The next lane's bone.
static uint32_t NextBone(Sampling* s)
{
    uint32_t bone = maniCompressedLaneBone(s->lanes, s->bones);
    s->lanes += 2;
    return bone;
}

static void LoadRows(const float (*rows)[LANES], uint32_t count, manif8* out)
{
    for (uint32_t k = 0; k < count; ++k)
    {
        out[k] = maniF8Load(rows[k]);
    }
}

// n constants of `width` components from slot component `first` into
// their bones' slots, as the file holds them (what a sample of each is:
// clip_file.h). Inlined at a fixed width a kind.
static inline void ConstantRun(Sampling* s, uint32_t n, uint32_t first, uint32_t width)
{
    uint32_t next = 0;
    for (uint32_t i = 0; i < n; ++i)
    {
        uint32_t bone = NextBone(s);
        const uint8_t* value = s->constant;
        s->constant += 4 * (size_t)width;
        if (!Listed(s, bone, &next))
        {
            continue;
        }
        float* slot = maniPoseSlot(s->locals, bone) + (size_t)first * LANES;
        for (uint32_t k = 0; k < width; ++k)
        {
            slot[k * LANES] = LoadF32(value + 4 * k);
        }
    }
}

// One kind's constants into their bones' slots.
static void Constants(Sampling* s, uint32_t kind)
{
    uint32_t n = s->clip->constantKinds[kind];
    if (kind == maniClipKindRotation)
    {
        ConstantRun(s, n, 3, 4);
        return;
    }
    ConstantRun(s, n, maniChannelFirst(maniClipKindChannel(kind)), 3);
}

// A group's clip ranges, its lanes block `first` of n sub-tracks: per
// component its count minimums, then per component its count extents
// (maniClipRangeAt).
static void GroupRanges(Group* g, const uint8_t* ranges, uint32_t n, uint32_t first)
{
    size_t count = g->count;
    MANI_ASSERT(count >= 1 && first + count <= n);
    const uint8_t* block = ranges + maniClipRangeAt(n, 3, first, 0, 0);
    if (count == LANES)
    {
        // A whole block of eight: six rows of a fixed size.
        memcpy(g->minimum, block, sizeof g->minimum);
        memcpy(g->extent, block + sizeof g->minimum, sizeof g->extent);
        return;
    }
    for (uint32_t k = 0; k < 3; ++k)
    {
        memcpy(g->minimum[k], block + 4 * k * count, 4 * count);
        memcpy(g->extent[k], block + 4 * (3 + k) * count, 4 * count);
    }
}

// A group's two samples' values interpolated into its slots.
static void Interpolate(const Group* g, uint32_t kind, const manif8* qa, const manif8* qb,
                        float alpha, float* locals)
{
    if (kind == maniClipKindRotation)
    {
        Rotations(g, qa, qb, alpha, locals);
        return;
    }
    Vectors(g, qa, qb, alpha, maniChannelFirst(maniClipKindChannel(kind)), locals);
}

// A group whose coded values, scales and clip ranges are in place:
// decoded at both samples, interpolated, into the slots.
static void DecodePlace(const Sampling* s, const Group* g, uint32_t kind)
{
    bool rotation = kind == maniClipKindRotation;
    manif8 qa[4];
    manif8 qb[4];
    Ranges r;
    const Ranges* ranges = NULL;
    if (s->a.several)
    {
        RangesOf(&g->sa, &r);
        ranges = &r;
    }
    const float* dropped = rotation ? g->dropped : NULL;
    Decoded(g->qa, &g->sa, ranges, g->minimum, g->extent, dropped, qa);
    const Scale* second = &g->sa;
    // Two segments: the clip has several.
    if (!s->shared)
    {
        RangesOf(&g->sb, &r);
        second = &g->sb;
    }
    Decoded(g->qb, second, ranges, g->minimum, g->extent, dropped, qb);
    Interpolate(g, kind, qa, qb, s->alpha, s->locals);
}

// The caches' next count sub-tracks into a group's lanes.
static MANI_NOINLINE void Cached(Sampling* s, Group* g, uint32_t width, uint32_t count)
{
    for (uint32_t i = 0; i < count; ++i)
    {
        for (uint32_t k = 0; k < width; ++k)
        {
            g->qa[k][i] = *s->cacheA++;
            g->qb[k][i] = *s->cacheB++;
        }
    }
}

// The bones of the next count sub-tracks into a group's lanes, and which of
// them are listed.
static void Bones(Sampling* s, Group* g, uint32_t count, uint32_t* next)
{
    g->count = count;
    g->stored = 0;
    for (uint32_t i = 0; i < count; ++i)
    {
        g->bones[i] = NextBone(s);
        g->stored |= (Listed(s, g->bones[i], next) ? 1u : 0u) << i;
    }
}

// The next count sub-tracks at both samples into a group: a pair in one
// segment shares its rates and ranges, so they are read once.
static void Code(Sampling* s, Group* g, uint32_t count)
{
    uint64_t apart = s->b.bit - s->a.bit;
    CodeBlock(&s->a, apart, count, &g->sa, g->qa, s->shared ? g->qb : NULL);
    if (!s->shared)
    {
        CodeBlock(&s->b, 0, count, &g->sb, g->qb, NULL);
        return;
    }
    s->b.bit = s->a.bit + apart;
}

static void Pass(Sampling* s, uint32_t count)
{
    uint64_t apart = s->b.bit - s->a.bit;
    PassBlock(&s->a, count);
    if (!s->shared)
    {
        PassBlock(&s->b, count);
        return;
    }
    s->b.bit = s->a.bit + apart;
}

// One kind's animated sub-tracks, a block of eight lanes at a time on a
// group of its own: a block with a listed bone decoded at both samples (or
// as the caches hold it), interpolated, and its listed lanes into the slots.
// Lanes past a group's count hold zeros, never stored.
static MANI_NOINLINE void Animated(Sampling* s, uint32_t kind)
{
    bool rotation = kind == maniClipKindRotation;
    uint32_t n = s->clip->animatedKinds[kind];
    uint32_t next = 0;
    Group g;
    for (uint32_t first = 0; first < n; first += LANES)
    {
        uint32_t count = n - first < LANES ? n - first : LANES;
        if (count < LANES)
        {
            memset(&g, 0, sizeof g);
        }
        Bones(s, &g, count, &next);
        if (s->cacheA != NULL)
        {
            uint32_t rows = rotation ? 4 : 3;
            manif8 qa[4];
            manif8 qb[4];
            Cached(s, &g, rows, count);
            LoadRows(g.qa, rows, qa);
            LoadRows(g.qb, rows, qb);
            Interpolate(&g, kind, qa, qb, s->alpha, s->locals);
            continue;
        }
        if (g.stored == 0)
        {
            Pass(s, count);
            continue;
        }
        Code(s, &g, count);
        if (rotation)
        {
            Dropped(&g, s->dropped, first, count);
        }
        GroupRanges(&g, s->ranges, n, first);
        DecodePlace(s, &g, kind);
    }
    s->ranges += 24 * (size_t)n;
}

// The bones at their rests: the identity for a difference, as maniSlotRest
// writes them channel by channel; a whole pose's rests copied whole from the
// skeleton's rest groups (the last group's padding lanes the identity, as the
// pose's are).
static void FillRests(float* locals, const maniSkeleton* skeleton, uint32_t bones, bool identity,
                      const maniBoneList* list)
{
    static const float kIdentity[MANI_POSE_COMPONENTS] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                                                          0.0f, 1.0f, 1.0f, 1.0f, 1.0f};
    if (list == NULL && !identity)
    {
        size_t groups = ((size_t)bones + MANI_POSE_GROUP_BONES - 1) / MANI_POSE_GROUP_BONES;
        memcpy(locals, maniSkeletonSection(skeleton, maniSkeletonRestGroups),
               groups * MANI_POSE_GROUP_BONES * MANI_POSE_COMPONENTS * sizeof(float));
        return;
    }
    uint32_t count = list != NULL ? list->count : bones;
    for (uint32_t i = 0; i < count; ++i)
    {
        uint32_t bone = list != NULL ? list->bones[i] : i;
        const float* rest = kIdentity;
        float values[MANI_POSE_COMPONENTS];
        if (!identity)
        {
            memcpy(values,
                   maniSkeletonSection(skeleton, maniSkeletonRests) +
                       MANI_POSE_COMPONENTS * sizeof(float) * (size_t)bone,
                   sizeof values);
            rest = values;
        }
        maniPoseSlotPut(maniPoseSlot(locals, bone), 0, rest, MANI_POSE_COMPONENTS);
    }
}

void maniSampleCompressedBones(const maniClip* clip, const maniSkeleton* skeleton,
                               const maniClipPair* pair, const maniBoneList* list, maniPose* pose)
{
    // The caches hold both samples, or the walkers read them.
    bool cached = pair->cacheA != NULL && pair->cacheB != NULL;
    MANI_ASSERT(skeleton->boneCount == clip->skeletonBoneCount && pair->alpha >= 0.0f &&
                pair->alpha <= 1.0f);
    MANI_ASSERT(!cached || list == NULL);
    MANI_ASSERT(cached || (pair->first < clip->sampleCount && pair->second < clip->sampleCount));
    Sampling s = {.clip = clip,
                  .list = list,
                  .locals = maniPoseLocals(pose),
                  .lanes = maniCompressedLanes(clip),
                  .bones = clip->skeletonBoneCount,
                  .dropped = maniCompressedDropped(clip),
                  .cacheA = cached ? pair->cacheA : NULL,
                  .cacheB = cached ? pair->cacheB : NULL,
                  .constant = maniClipSection(clip, maniClipTagConstants),
                  .ranges = maniClipSection(clip, maniClipTagRanges),
                  .alpha = pair->alpha};
    if (!cached)
    {
        s.a = WalkerAt(clip, pair->first, false);
        s.b = WalkerAt(clip, pair->second, false);
        s.shared = s.a.rates == s.b.rates;
    }
    // Every bone (or listed one) at rest, then each kind's stored
    // channels over their rests: an unlisted bone's are passed unread.
    FillRests(s.locals, skeleton, clip->skeletonBoneCount, clip->additive != maniAdditiveNone,
              list);
    for (uint32_t kind = 0; kind < maniClipKinds; ++kind)
    {
        Constants(&s, kind);
        Animated(&s, kind);
    }
    // The walk took every bone channel's lane, constant, clip range and
    // rate, and stopped at the floats'.
    MANI_ASSERT(s.lanes == maniCompressedDropped(clip) &&
                s.constant == maniClipSection(clip, maniClipTagConstants) +
                                  maniCompressedConstantChannelBytes(clip) &&
                s.ranges ==
                    maniClipSection(clip, maniClipTagRanges) + 24 * (size_t)clip->animatedChannels);
    MANI_ASSERT(cached || s.a.rates == WalkerAt(clip, pair->first, true).rates);
    maniPoseMarkStale(pose);
}

void maniSampleCompressedFloats(const maniClip* clip, const maniClipPair* pair, float* values)
{
    const float* cacheA = pair->floatsA;
    const float* cacheB = pair->floatsB;
    bool cached = cacheA != NULL && cacheB != NULL;
    // The bone channels' constants and ranges come first.
    const uint8_t* constant =
        maniClipSection(clip, maniClipTagConstants) + maniCompressedConstantChannelBytes(clip);
    const uint8_t* ranges =
        maniClipSection(clip, maniClipTagRanges) + 24 * (size_t)clip->animatedChannels;
    Walker a = {0};
    Walker b = {0};
    if (!cached)
    {
        a = WalkerAt(clip, pair->first, true);
        b = WalkerAt(clip, pair->second, true);
    }
    // The float constants the section holds past the bone channels', and
    // the animated floats the view counts: forms in bytes changed since
    // the open may claim more of either, which read as 0.
    const uint8_t* forms = maniCompressedFloatForms(clip);
    uint64_t constants = (maniClipSectionSize(clip, maniClipTagConstants) -
                          maniCompressedConstantChannelBytes(clip)) /
                         4;
    const uint8_t* floatTracks = maniClipSection(clip, maniClipTagFloatTracks);
    float alpha = pair->alpha;
    uint32_t n = clip->animatedFloats;
    uint32_t j = 0;
    uint64_t k = 0;
    for (uint32_t i = 0; i < clip->floatTrackCount; ++i)
    {
        float va = 0.0f;
        float vb = 0.0f;
        bool held = forms[i] == maniClipFormConstant;
        bool within = held ? k < constants : j < n;
        if (within && held)
        {
            va = LoadF32(constant + 4 * k++);
            vb = va;
        }
        else if (within && cached)
        {
            va = *cacheA++;
            vb = *cacheB++;
            ++j;
        }
        else if (within)
        {
            float minimum = LoadF32(ranges + maniClipRangeAt(n, 1, j, 0, 0));
            float extent = LoadF32(ranges + maniClipRangeAt(n, 1, j, 0, 1));
            va = DecodeFloat(&a, minimum, extent);
            vb = DecodeFloat(&b, minimum, extent);
            ++j;
        }
        bool step = maniLoadU32(floatTracks + (size_t)i * MANI_CLIP_NAMED_TRACK_SIZE + 16) != 0;
        values[i] = step ? (alpha < 1.0f ? va : vb) : va + (vb - va) * alpha;
    }
}

uint32_t maniCompressedSampleFloats(const maniClip* clip)
{
    uint32_t rotations = clip->animatedKinds[maniClipKindRotation];
    return 4 * rotations + 3 * (clip->animatedChannels - rotations) + clip->animatedFloats;
}

// Decoded rows of a group's lanes into out, a lane's width floats
// together.
static void Together(const Group* g, const manif8* values, uint32_t width, float* out)
{
    float rows[4][LANES];
    for (uint32_t k = 0; k < width; ++k)
    {
        maniF8Store(rows[k], values[k]);
    }
    for (uint32_t i = 0; i < g->count; ++i)
    {
        for (uint32_t k = 0; k < width; ++k)
        {
            out[width * i + k] = rows[k][i];
        }
    }
}

// The next g->count animated sub-tracks at a walker, block `first` of a
// kind's n, decoded: a rotation rebuilt (four rows), a vector (three).
static void DecodeBlock(Walker* w, Group* g, const uint8_t* ranges, uint32_t n, uint32_t first,
                        bool rotation, manif8 q[4])
{
    CodeBlock(w, 0, g->count, &g->sa, g->qa, NULL);
    GroupRanges(g, ranges, n, first);
    Ranges r;
    if (w->several)
    {
        RangesOf(&g->sa, &r);
    }
    Decoded(g->qa, &g->sa, w->several ? &r : NULL, g->minimum, g->extent,
            rotation ? g->dropped : NULL, q);
}

#if defined(MANI_CLIP_LANES)
// Decoded rows of a kind into its lanes' slots of a pose's groups; the
// lanes past them.
static MANI_NOINLINE const uint8_t* Placed(Group* g, const manif8* q, uint32_t kind,
                                           const uint8_t* lanes, uint32_t bones, float* groups)
{
    for (uint32_t i = 0; i < g->count; ++i, lanes += 2)
    {
        g->bones[i] = maniCompressedLaneBone(lanes, bones);
    }
    g->stored = (1u << g->count) - 1u;
    Scatter(g, q, maniChannelFirst(maniClipKindChannel(kind)), kind == maniClipKindRotation ? 4 : 3,
            groups);
    return lanes;
}
#endif

void maniDecodeCompressedSample(const maniClip* clip, uint32_t sample, float* groups, float* out)
{
    MANI_ASSERT(sample < clip->sampleCount);
    Walker w = WalkerAt(clip, sample, false);
    const uint8_t* ranges = maniClipSection(clip, maniClipTagRanges);
    const uint8_t* dropped = maniCompressedDropped(clip);
#if defined(MANI_CLIP_LANES)
    const uint8_t* lanes = maniCompressedLanes(clip);
#else
    MANI_ASSERT(groups == NULL);
    (void)groups;
#endif
    Group g;
    memset(&g, 0, sizeof g);
    for (uint32_t kind = 0; kind < maniClipKinds; ++kind)
    {
        bool rotation = kind == maniClipKindRotation;
        uint32_t width = rotation ? 4 : 3;
        uint32_t n = clip->animatedKinds[kind];
#if defined(MANI_CLIP_LANES)
        // The kind's constants' lanes come first.
        lanes += 2 * (size_t)clip->constantKinds[kind];
#endif
        for (uint32_t first = 0; first < n; first += LANES)
        {
            g.count = n - first < LANES ? n - first : LANES;
            if (rotation)
            {
                Dropped(&g, dropped, first, g.count);
            }
            manif8 q[4];
            DecodeBlock(&w, &g, ranges, n, first, rotation, q);
#if defined(MANI_CLIP_LANES)
            if (groups != NULL)
            {
                lanes = Placed(&g, q, kind, lanes, clip->skeletonBoneCount, groups);
                continue;
            }
#endif
            Together(&g, q, width, out);
            out += (size_t)width * g.count;
        }
        ranges += 24 * (size_t)n;
    }
    uint32_t n = clip->animatedFloats;
    for (uint32_t j = 0; j < n; ++j)
    {
        *out++ = DecodeFloat(&w, LoadF32(ranges + maniClipRangeAt(n, 1, j, 0, 0)),
                             LoadF32(ranges + maniClipRangeAt(n, 1, j, 0, 1)));
    }
    // Every sub-track's rate read: the rates end where the ranges begin.
    MANI_ASSERT(w.rates == WalkerAt(clip, sample, false).ranges);
}
