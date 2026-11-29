// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What the IK solvers share: model frames composed from a
// pose's locals along a root path, model-space turns as local
// corrections, turns from cosines and sines, the pole's plane blended to
// a chain's own near the aim line, weighting.

#ifndef MAUL_ANIM_SRC_IK_FRAME_H
#define MAUL_ANIM_SRC_IK_FRAME_H

#include "maul-anim/base.h"
#include "maul-anim/pose.h"
#include "maul-anim/skeleton.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

// A frame: a rotation and an origin while every scale composed into it
// is exactly 1 (composed as quaternions, its rotation read without a
// decomposition), else an affine matrix (scaled true).
typedef struct maniIkFrame
{
    union
    {
        maniAffine affine;
        struct
        {
            maniQuat rotation;
            maniVec3 origin;
        };
    };
    bool scaled;
} maniIkFrame;

// Frame a, then b within it.
maniIkFrame maniIkMul(const maniIkFrame* a, const maniIkFrame* b);

// A bone's frame in its ancestor top's frame (the model's for
// MANI_NO_BONE): the locals below top composed; the identity for top
// itself.
maniIkFrame maniIkBelow(const maniPose* pose, const maniSkeleton* skeleton, uint32_t top,
                        uint32_t bone);

// The model frame of a bone's parent; the identity for a root.
maniIkFrame maniIkParentModel(const maniPose* pose, const maniSkeleton* skeleton, uint32_t bone);

// A bone's local frame.
maniIkFrame maniIkLocal(const maniPose* pose, uint32_t bone);

// Whether ancestor is a strict ancestor of bone.
MANI_NODISCARD bool maniIkAbove(const maniSkeleton* skeleton, uint32_t ancestor, uint32_t bone);

// A frame's origin and rigid rotation.
maniVec3 maniIkOrigin(const maniIkFrame* f);
maniQuat maniIkRotation(const maniIkFrame* f);

// A model-space turn as the correction of a bone's local rotation under
// its parent's model frame: P* q P, mirrored through x under a mirrored
// parent.
maniQuat maniIkInParent(maniQuat q, const maniIkFrame* parent);

// The model-space turn a local correction under its parent's model
// frame makes: maniIkInParent undone, P c P*.
maniQuat maniIkFromParent(maniQuat c, const maniIkFrame* parent);

// The turn about unit axis u by the angle of cosine c and sine s (any
// common scale), without losing digits at small or near-half turns.
maniQuat maniIkHalf(maniVec3 u, float c, float s);

// The turn about unit axis u taking a onto b, both perpendicular to u.
maniQuat maniIkAbout(maniVec3 u, maniVec3 a, maniVec3 b);

// The turn about the unit aim line u taking normal n (made perpendicular
// to u) to the normal of the plane of u and the pole, cross(u, pole);
// blended to none as the pole's sine to the line falls below 0.05; none
// without a pole.
maniQuat maniIkPlane(maniVec3 u, maniVec3 n, maniVec3 pole);

// A correction, w kept at least 0, lerped from the identity by weight.
maniQuat maniIkWeighted(maniQuat q, float weight);

// A bone's local rotation turned by a correction before it.
void maniIkCorrect(maniPose* pose, uint32_t bone, maniQuat correction);

MANI_NODISCARD bool maniIkFiniteVec(maniVec3 v);

// Whether v is not zero: its length, which binary64 keeps for every
// finite vector, above 0. A binary32 dot(v, v) reads a vector shorter
// than about 2^-75 as zero.
MANI_NODISCARD bool maniIkNonzero(maniVec3 v);

// The largest of v's components, 0 when one is not finite.
static inline float maniIkLargest(maniVec3 v)
{
    float x = fabsf(v.x);
    float y = fabsf(v.y);
    float z = fabsf(v.z);
    float largest = x > y ? x : y;
    largest = largest > z ? largest : z;
    return isfinite(largest) ? largest : 0.0f;
}

// The exponent e of a finite x of at least 0 with x in [2^(e-1), 2^e),
// read from its bits (-126 for any subnormal and for 0).
static inline int maniIkExponent(float x)
{
    uint32_t bits = 0;
    memcpy(&bits, &x, sizeof bits);
    return (int)(bits >> 23) - 126;
}

// 2^n for n from -126 to 127, built from its bits.
static inline float maniIkPower(int n)
{
    uint32_t bits = (uint32_t)(127 + n) << 23;
    float x = 0.0f;
    memcpy(&x, &bits, sizeof x);
    return x;
}

// Scales v[0], v[1] and v[2] by one power of two, 2^-e, chosen from the
// first two: when their largest component is past 2^24 or below 2^-24,
// it lands in [0.5, 1) (a subnormal one moves by 2^126 only); any other
// leaves all three as they are, with their bits. A tiny pair is scaled
// up only as far as keeps v[2] finite. The scale is two factors, each
// within binary32's range, so each value that ends normal is scaled
// exactly. For a solve whose turns depend on shapes alone, whose
// products of lengths would leave binary32's range far from unit size.
void maniIkRescale(maniVec3 v[3]);

// A pose of the skeleton that is not a difference; the skeleton's view
// checked (maniSkeletonValid) by the caller.
MANI_NODISCARD bool maniIkPoseUsable(const maniPose* pose, const maniSkeleton* skeleton);

#endif // MAUL_ANIM_SRC_IK_FRAME_H
