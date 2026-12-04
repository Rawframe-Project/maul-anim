// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Poses: memory, locals, and the model pass against glTF's matrix
// composition computed in binary64, over random hierarchies with mirrors
// and non-uniform scales; the model pass's lanes against the scalar
// composition bit for bit, at every count from 1 bone, with several
// roots, and the last bone's model at the end of the pose's memory.

#include "test_harness.h"

#include "maul-anim/base.h"
#include "maul-anim/build.h"
#include "maul-anim/pose.h"
#include "maul-anim/skeleton.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

enum
{
    kBones = 37,
    kFileCapacity = 16384,
    kPoseCapacity = 8192,
};

static _Alignas(16) uint8_t s_file[kFileCapacity];
static _Alignas(32) uint8_t s_poseMemory[kPoseCapacity];
static _Alignas(32) uint8_t s_otherMemory[kPoseCapacity];
// Exactly a pose of 14 bones, so a store past its models is out of the
// object for AddressSanitizer.
static _Alignas(32) uint8_t s_exactMemory[1376];
static char s_names[kBones][8];

static uint64_t s_random = 0x9E3779B97F4A7C15ull;

static uint32_t Next(void)
{
    s_random ^= s_random << 13;
    s_random ^= s_random >> 7;
    s_random ^= s_random << 17;
    return (uint32_t)(s_random >> 32);
}

// A value in [low, high), from 24 random bits so it is a float exactly.
static float Uniform(float low, float high)
{
    return low + (high - low) * (float)(Next() >> 8) * 0x1p-24f;
}

static maniQuat RandomRotation(void)
{
    double x = (double)Uniform(-1.0f, 1.0f);
    double y = (double)Uniform(-1.0f, 1.0f);
    double z = (double)Uniform(-1.0f, 1.0f);
    double w = (double)Uniform(-1.0f, 1.0f);
    double length = sqrt(x * x + y * y + z * z + w * w);
    return (maniQuat){(float)(x / length), (float)(y / length), (float)(z / length),
                      (float)(w / length)};
}

static maniTransform RandomTransform(void)
{
    maniTransform t;
    t.translation = (maniVec3){Uniform(-2.0f, 2.0f), Uniform(-2.0f, 2.0f), Uniform(-2.0f, 2.0f)};
    t.rotation = RandomRotation();
    // Non-uniform scales, one bone in four mirrored on an axis.
    t.scale = (maniVec3){Uniform(0.5f, 1.5f), Uniform(0.5f, 1.5f), Uniform(0.5f, 1.5f)};
    if (Next() % 4 == 0)
    {
        t.scale.y = -t.scale.y;
    }
    return t;
}

// A random hierarchy (each bone's parent any earlier bone; with
// rootEvery, about one bone in rootEvery a root as well), built and
// opened.
static maniSkeleton BuildForest(uint32_t count, uint8_t* file, size_t capacity, uint32_t rootEvery)
{
    maniBoneSource bones[kBones];
    for (uint32_t i = 0; i < count; ++i)
    {
        s_names[i][0] = 'b';
        s_names[i][1] = (char)('a' + i / 26);
        s_names[i][2] = (char)('a' + i % 26);
        bones[i].name = s_names[i];
        bones[i].nameLength = 3;
        bool root = i == 0 || (rootEvery > 0 && Next() % rootEvery == 0);
        bones[i].parent = root ? -1 : (int32_t)(Next() % i);
        bones[i].rest = RandomTransform();
    }
    maniBuilderDef def = maniDefaultBuilderDef();
    maniBuilder* builder = NULL;
    CHECK(maniCreateBuilder(&def, &builder) == mani_success, "builder");
    maniSkeletonSource source = {bones, count};
    CHECK(maniBuildSkeleton(builder, &source).result == mani_success, "builds");
    size_t size = 0;
    CHECK(maniBuilder_CopyBuilt(builder, file, capacity, &size) == mani_success, "copies");
    maniDestroyBuilder(builder);
    maniSkeleton skeleton;
    CHECK(maniOpenSkeleton(file, size, &skeleton).result == mani_success, "opens");
    return skeleton;
}

static maniSkeleton BuildRandomSkeleton(uint32_t count, uint8_t* file, size_t capacity)
{
    return BuildForest(count, file, capacity, 0);
}

// glTF's composition in binary64: column-major 3x4, scale, rotation,
// translation.
typedef struct Matrix
{
    double m[12];
} Matrix;

static Matrix FromTransform(const maniTransform* t)
{
    double x = (double)t->rotation.x;
    double y = (double)t->rotation.y;
    double z = (double)t->rotation.z;
    double w = (double)t->rotation.w;
    double r[9] = {1 - 2 * (y * y + z * z), 2 * (x * y + z * w),     2 * (x * z - y * w),
                   2 * (x * y - z * w),     1 - 2 * (x * x + z * z), 2 * (y * z + x * w),
                   2 * (x * z + y * w),     2 * (y * z - x * w),     1 - 2 * (x * x + y * y)};
    double s[3] = {(double)t->scale.x, (double)t->scale.y, (double)t->scale.z};
    Matrix out;
    for (int c = 0; c < 3; ++c)
    {
        for (int k = 0; k < 3; ++k)
        {
            out.m[c * 3 + k] = r[c * 3 + k] * s[c];
        }
    }
    out.m[9] = (double)t->translation.x;
    out.m[10] = (double)t->translation.y;
    out.m[11] = (double)t->translation.z;
    return out;
}

static Matrix Multiply(const Matrix* a, const Matrix* b)
{
    Matrix out;
    for (int c = 0; c < 4; ++c)
    {
        for (int k = 0; k < 3; ++k)
        {
            double sum = c == 3 ? a->m[9 + k] : 0.0;
            for (int j = 0; j < 3; ++j)
            {
                sum += a->m[j * 3 + k] * b->m[c * 3 + j];
            }
            out.m[c * 3 + k] = sum;
        }
    }
    return out;
}

static void TestMemory(void)
{
    maniSkeleton s = BuildRandomSkeleton(kBones, s_file, sizeof s_file);
    size_t size = maniSkeleton_GetPoseSize(&s);
    CHECK(size % MANI_POSE_ALIGNMENT == 0 && size <= kPoseCapacity, "size");
    maniPose* pose = NULL;
    CHECK(maniInitPose(&s, s_poseMemory + 16, size, &pose) == mani_errorInvalid, "misaligned");
    CHECK(maniInitPose(&s, s_poseMemory, size - 1, &pose) == mani_errorCapacity, "too small");
    CHECK(maniInitPose(NULL, s_poseMemory, size, &pose) == mani_errorInvalid, "null skeleton");
    CHECK(maniInitPose(&s, s_poseMemory, size, NULL) == mani_errorInvalid, "null out");
    CHECK(maniInitPose(&s, NULL, size, &pose) == mani_errorInvalid, "null memory");
    CHECK(maniInitPose(&s, s_poseMemory, size, &pose) == mani_success, "inits");
    CHECK((void*)pose == (void*)s_poseMemory, "in the caller's memory");
    CHECK(maniPose_GetBoneCount(pose) == kBones, "count");
    CHECK(maniPose_IsModelCurrent(pose), "composed at init");
}

static void TestLocals(void)
{
    maniSkeleton s = BuildRandomSkeleton(kBones, s_file, sizeof s_file);
    maniPose* pose = NULL;
    CHECK(maniInitPose(&s, s_poseMemory, sizeof s_poseMemory, &pose) == mani_success, "inits");
    for (uint32_t bone = 0; bone < kBones; ++bone)
    {
        maniTransform rest = maniSkeleton_GetRest(&s, bone);
        maniTransform local = maniPose_GetLocal(pose, bone);
        CHECK(memcmp(&rest, &local, sizeof rest) == 0, "rest at init");
    }
    maniTransform t = RandomTransform();
    maniPose_SetLocal(pose, 9, t);
    maniTransform back = maniPose_GetLocal(pose, 9);
    CHECK(memcmp(&t, &back, sizeof t) == 0, "set and read");
    CHECK(!maniPose_IsModelCurrent(pose), "stale after a set");
    maniPose_SetLocal(pose, kBones, t);
    maniTransform past = maniPose_GetLocal(pose, kBones);
    CHECK(past.rotation.w == 1.0f && past.scale.x == 1.0f && past.translation.y == 0.0f,
          "identity past the count");

    maniTransform range[5];
    for (uint32_t i = 0; i < 5; ++i)
    {
        range[i] = RandomTransform();
    }
    CHECK(maniPose_WriteLocals(pose, kBones - 5, 5, range) == mani_success, "writes the end");
    maniTransform read[5];
    CHECK(maniPose_ReadLocals(pose, kBones - 5, 5, read) == mani_success, "reads the end");
    CHECK(memcmp(range, read, sizeof range) == 0, "the range back");
    CHECK(maniPose_ReadLocals(pose, kBones - 4, 5, read) == mani_errorInvalid, "past the end");
    CHECK(maniPose_WriteLocals(pose, kBones + 1, 0, range) == mani_errorInvalid, "start past");
    CHECK(maniPose_ReadLocals(pose, 0, 0, NULL) == mani_success, "an empty range");
    CHECK(maniPose_ReadLocals(pose, 0, 1, NULL) == mani_errorInvalid, "a null array");
    CHECK(maniPose_SetRest(pose, &s) == mani_success && maniPose_IsModelCurrent(pose),
          "rest again");
}

// A count that fills its last group: the bone past it is not read.
static void TestFullGroupEdge(void)
{
    maniSkeleton s = BuildRandomSkeleton(8, s_file, sizeof s_file);
    maniPose* pose = NULL;
    CHECK(maniInitPose(&s, s_poseMemory, sizeof s_poseMemory, &pose) == mani_success, "inits");
    for (uint32_t bone = 0; bone < 8; ++bone)
    {
        maniPose_SetLocal(pose, bone, RandomTransform());
    }
    CHECK(maniPose_ComputeModel(pose, &s) == mani_success, "composes");
    maniTransform past = maniPose_GetLocal(pose, 8);
    CHECK(past.rotation.w == 1.0f && past.rotation.x == 0.0f && past.translation.x == 0.0f &&
              past.scale.z == 1.0f,
          "identity just past a full group");
    maniAffine model = maniPose_GetModel(pose, 8);
    CHECK(model.m[0] == 1.0f && model.m[9] == 0.0f, "identity model just past");
}

static void TestModelAgainstBinary64(void)
{
    for (uint32_t round = 0; round < 20; ++round)
    {
        maniSkeleton s = BuildRandomSkeleton(kBones, s_file, sizeof s_file);
        maniPose* pose = NULL;
        CHECK(maniInitPose(&s, s_poseMemory, sizeof s_poseMemory, &pose) == mani_success, "inits");
        for (uint32_t bone = 0; bone < kBones; ++bone)
        {
            maniPose_SetLocal(pose, bone, RandomTransform());
        }
        CHECK(maniPose_ComputeModel(pose, &s) == mani_success, "composes");
        Matrix reference[kBones];
        double worst = 0.0;
        for (uint32_t bone = 0; bone < kBones; ++bone)
        {
            maniTransform local = maniPose_GetLocal(pose, bone);
            Matrix m = FromTransform(&local);
            uint32_t parent = maniSkeleton_GetParent(&s, bone);
            reference[bone] = parent == MANI_NO_BONE ? m : Multiply(&reference[parent], &m);
            maniAffine model = maniPose_GetModel(pose, bone);
            // Errors relative to the matrix's size, which grows with depth.
            double magnitude = 1.0;
            for (int k = 0; k < 12; ++k)
            {
                magnitude = fmax(magnitude, fabs(reference[bone].m[k]));
            }
            for (int k = 0; k < 12; ++k)
            {
                worst = fmax(worst, fabs((double)model.m[k] - reference[bone].m[k]) / magnitude);
            }
        }
        CHECK(worst < 2e-5, "within float rounding of binary64");
    }
}

// The scalar composition in binary32, maniAffineFromTrs's and
// maniAffineMul's expressions in their order.
typedef struct Matrix32
{
    float m[12];
} Matrix32;

static Matrix32 FromTransform32(const maniTransform* t)
{
    float x = t->rotation.x;
    float y = t->rotation.y;
    float z = t->rotation.z;
    float w = t->rotation.w;
    float xx = x * x;
    float yy = y * y;
    float zz = z * z;
    float xy = x * y;
    float xz = x * z;
    float yz = y * z;
    float wx = w * x;
    float wy = w * y;
    float wz = w * z;
    return (Matrix32){{
        (1.0f - 2.0f * (yy + zz)) * t->scale.x,
        2.0f * (xy + wz) * t->scale.x,
        2.0f * (xz - wy) * t->scale.x,
        2.0f * (xy - wz) * t->scale.y,
        (1.0f - 2.0f * (xx + zz)) * t->scale.y,
        2.0f * (yz + wx) * t->scale.y,
        2.0f * (xz + wy) * t->scale.z,
        2.0f * (yz - wx) * t->scale.z,
        (1.0f - 2.0f * (xx + yy)) * t->scale.z,
        t->translation.x,
        t->translation.y,
        t->translation.z,
    }};
}

static Matrix32 Multiply32(const Matrix32* a, const Matrix32* b)
{
    const float* m = a->m;
    Matrix32 out;
    for (int c = 0; c < 4; ++c)
    {
        const float* v = b->m + 3 * c;
        for (int k = 0; k < 3; ++k)
        {
            out.m[3 * c + k] = m[k] * v[0] + m[3 + k] * v[1] + m[6 + k] * v[2];
            out.m[3 * c + k] = c == 3 ? out.m[3 * c + k] + m[9 + k] : out.m[3 * c + k];
        }
    }
    return out;
}

// Whether every model is the scalar composition's, bit for bit.
static bool ScalarBits(const maniPose* pose, const maniSkeleton* s, uint32_t count)
{
    Matrix32 reference[kBones];
    bool same = true;
    for (uint32_t bone = 0; bone < count; ++bone)
    {
        maniTransform local = maniPose_GetLocal(pose, bone);
        Matrix32 m = FromTransform32(&local);
        uint32_t parent = maniSkeleton_GetParent(s, bone);
        reference[bone] = parent == MANI_NO_BONE ? m : Multiply32(&reference[parent], &m);
        maniAffine model = maniPose_GetModel(pose, bone);
        same = same && memcmp(model.m, reference[bone].m, sizeof model.m) == 0;
    }
    return same;
}

// Every count from 1 bone to kBones, so each lane and each partial group
// holds a last bone, with one root or several.
static void TestModelBits(void)
{
    bool same = true;
    for (uint32_t round = 0; round < 4; ++round)
    {
        for (uint32_t count = 1; count <= kBones; ++count)
        {
            maniSkeleton s = BuildForest(count, s_file, sizeof s_file, round % 2 == 0 ? 0u : 5u);
            maniPose* pose = NULL;
            CHECK(maniInitPose(&s, s_poseMemory, sizeof s_poseMemory, &pose) == mani_success,
                  "inits");
            for (uint32_t bone = 0; bone < count; ++bone)
            {
                maniPose_SetLocal(pose, bone, RandomTransform());
            }
            same = same && maniPose_ComputeModel(pose, &s) == mani_success &&
                   ScalarBits(pose, &s, count);
        }
    }
    CHECK(same, "the scalar composition's bits");
}

static void TestModelAtEnd(void)
{
    maniSkeleton s = BuildRandomSkeleton(14, s_file, sizeof s_file);
    CHECK(maniSkeleton_GetPoseSize(&s) == sizeof s_exactMemory, "a pose of 14 bones");
    maniPose* pose = NULL;
    CHECK(maniInitPose(&s, s_exactMemory, sizeof s_exactMemory, &pose) == mani_success, "inits");
    for (uint32_t bone = 0; bone < 14; ++bone)
    {
        maniPose_SetLocal(pose, bone, RandomTransform());
    }
    CHECK(maniPose_ComputeModel(pose, &s) == mani_success && ScalarBits(pose, &s, 14),
          "the last model at the end of the memory");
}

static void TestIdentityRefused(void)
{
    static _Alignas(16) uint8_t other[kFileCapacity];
    maniSkeleton a = BuildRandomSkeleton(kBones, s_file, sizeof s_file);
    maniSkeleton b = BuildRandomSkeleton(kBones, other, sizeof other);
    maniPose* pose = NULL;
    CHECK(maniInitPose(&a, s_poseMemory, sizeof s_poseMemory, &pose) == mani_success, "inits");
    CHECK(maniPose_ComputeModel(pose, &b) == mani_errorInvalid, "another skeleton");
    CHECK(maniPose_SetRest(pose, &b) == mani_errorInvalid, "another skeleton's rest");
    CHECK(maniPose_ComputeModel(NULL, &a) == mani_errorInvalid, "null pose");
    // Memory that no init made is not a pose: a copy of a real pose
    // without the tag in its first four bytes is refused.
    memcpy(s_otherMemory, s_poseMemory, maniSkeleton_GetPoseSize(&a));
    memset(s_otherMemory, 0, 4);
    CHECK(maniPose_ComputeModel((maniPose*)(void*)s_otherMemory, &a) == mani_errorInvalid,
          "no tag");
}

// A pose is its bytes: a copy composes the same matrices.
static void TestCopiedBytes(void)
{
    maniSkeleton s = BuildRandomSkeleton(kBones, s_file, sizeof s_file);
    maniPose* pose = NULL;
    CHECK(maniInitPose(&s, s_poseMemory, sizeof s_poseMemory, &pose) == mani_success, "inits");
    for (uint32_t bone = 0; bone < kBones; ++bone)
    {
        maniPose_SetLocal(pose, bone, RandomTransform());
    }
    size_t size = maniSkeleton_GetPoseSize(&s);
    memcpy(s_otherMemory, s_poseMemory, size);
    maniPose* copy = (maniPose*)(void*)s_otherMemory;
    CHECK(maniPose_ComputeModel(pose, &s) == mani_success, "original");
    CHECK(maniPose_ComputeModel(copy, &s) == mani_success, "copy");
    maniAffine a[kBones];
    maniAffine b[kBones];
    CHECK(maniPose_ReadModels(pose, 0, kBones, a) == mani_success, "reads");
    CHECK(maniPose_ReadModels(copy, 0, kBones, b) == mani_success, "reads the copy");
    CHECK(memcmp(a, b, sizeof a) == 0, "same bits");
    CHECK(maniPose_ReadModels(pose, 1, kBones, a) == mani_errorInvalid, "past the end");
}

int main(void)
{
    TestMemory();
    TestLocals();
    TestFullGroupEdge();
    TestModelAgainstBinary64();
    TestModelBits();
    TestModelAtEnd();
    TestIdentityRefused();
    TestCopiedBytes();
    return s_failures == 0 ? 0 : 1;
}
