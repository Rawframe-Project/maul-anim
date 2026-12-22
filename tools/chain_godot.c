// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The Godot differential of the chain solvers: random bent chains on one
// skeleton, each with a goal in its reach, solved from the same poses by
// maniPose_SolveCcd and maniPose_SolveFabrik and by Godot 4.7.2's
// CCDIK3D and FABRIK3D (tools/chain_godot.gd, run headless), with the same
// tolerance and iterations at most and no limits.
//
// FABRIK is one method on both sides, so each joint's place is compared:
// apart by no more than the tolerance, since Godot rebuilds the joints
// from rotations each iteration and its end lands up to about 2e-4 m off
// where a turn is near half a circle.
// Godot's CCD turns the joints otherwise: an iteration of its sweeps once
// from each joint out to the end, where the library's sweeps once from the
// end's parent to the root, so there the ends' distances to the goals are
// compared.
//
//   chain_godot write <in.txt> <chains> <bones>       the chains and goals
//   chain_godot check <in.txt> <out.txt> ccd|fabrik   the library's solves
//                                                     against Godot's
//   chain_godot time <in.txt> <reps> ccd|fabrik       the library's time
//
// in.txt: "chains C B", then for each chain B lines "tx ty tz qx qy qz qw"
// (each bone's rest, the first a child of the root at the origin) and its
// goal "x y z". out.txt, written by the script: C times B lines "x y z",
// each bone's model position. Not library code.

#include "bench_clock.h"

#include "maul-anim/build.h"
#include "maul-anim/ik.h"
#include "maul-anim/pose.h"
#include "maul-anim/skeleton.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum
{
    kMaxChains = 1024,
    kMaxChainBones = 16,
    kMaxBones = 1 + kMaxChains * kMaxChainBones,
};

// tools/chain_godot.gd sets the same two.
#define ITERATIONS 16u
#define TOLERANCE  1e-3f

typedef struct Chains
{
    int count;
    int bones;
    maniTransform rests[kMaxChains][kMaxChainBones];
    maniVec3 goals[kMaxChains];
} Chains;

typedef struct Point
{
    double x, y, z;
} Point;

static Chains s_chains;
static uint64_t s_state = 0x9E3779B97F4A7C15u;

static void Die(const char* what)
{
    fprintf(stderr, "chain_godot: %s\n", what);
    exit(2);
}

static double Random(double low, double high)
{
    s_state ^= s_state << 13;
    s_state ^= s_state >> 7;
    s_state ^= s_state << 17;
    return low + (high - low) * ((double)(s_state >> 11) / 9007199254740992.0);
}

static Point Direction(void)
{
    double z = Random(-1.0, 1.0);
    double a = Random(-3.14159265358979, 3.14159265358979);
    double r = sqrt(1.0 - z * z);
    return (Point){r * cos(a), r * sin(a), z};
}

// Bones 0.2 to 0.3 long, each turned by up to 1.2 radians, and a goal
// 0.3 to 0.9 of the chain's length from its start.
static void MakeChains(int count, int bones)
{
    s_chains.count = count;
    s_chains.bones = bones;
    for (int c = 0; c < count; ++c)
    {
        double length = 0.0;
        for (int b = 0; b < bones; ++b)
        {
            Point d = Direction();
            double l = Random(0.2, 0.3);
            Point axis = Direction();
            double half = 0.5 * Random(-1.2, 1.2);
            s_chains.rests[c][b] = (maniTransform){
                .rotation = {(float)(axis.x * sin(half)), (float)(axis.y * sin(half)),
                             (float)(axis.z * sin(half)), (float)cos(half)},
                .translation = {(float)(d.x * l), (float)(d.y * l), (float)(d.z * l)},
                .scale = {1.0f, 1.0f, 1.0f},
            };
            length += b > 0 ? l : 0.0;
        }
        maniVec3 start = s_chains.rests[c][0].translation;
        Point d = Direction();
        double reach = length * Random(0.3, 0.9);
        s_chains.goals[c] =
            (maniVec3){start.x + (float)(d.x * reach), start.y + (float)(d.y * reach),
                       start.z + (float)(d.z * reach)};
    }
}

static void Write(const char* path)
{
    FILE* f = fopen(path, "w");
    if (f == NULL)
    {
        Die("in.txt");
    }
    fprintf(f, "chains %d %d\n", s_chains.count, s_chains.bones);
    for (int c = 0; c < s_chains.count; ++c)
    {
        for (int b = 0; b < s_chains.bones; ++b)
        {
            const maniTransform* t = &s_chains.rests[c][b];
            fprintf(f, "%.9g %.9g %.9g %.9g %.9g %.9g %.9g\n", (double)t->translation.x,
                    (double)t->translation.y, (double)t->translation.z, (double)t->rotation.x,
                    (double)t->rotation.y, (double)t->rotation.z, (double)t->rotation.w);
        }
        const maniVec3* g = &s_chains.goals[c];
        fprintf(f, "%.9g %.9g %.9g\n", (double)g->x, (double)g->y, (double)g->z);
    }
    fclose(f);
}

static void ReadChains(const char* path)
{
    FILE* f = fopen(path, "r");
    if (f == NULL || fscanf(f, "chains %d %d\n", &s_chains.count, &s_chains.bones) != 2 ||
        s_chains.count < 1 || s_chains.count > kMaxChains || s_chains.bones < 2 ||
        s_chains.bones > kMaxChainBones)
    {
        Die("in.txt's chains");
    }
    for (int c = 0; c < s_chains.count; ++c)
    {
        for (int b = 0; b < s_chains.bones; ++b)
        {
            maniTransform* t = &s_chains.rests[c][b];
            t->scale = (maniVec3){1.0f, 1.0f, 1.0f};
            if (fscanf(f, "%f %f %f %f %f %f %f\n", &t->translation.x, &t->translation.y,
                       &t->translation.z, &t->rotation.x, &t->rotation.y, &t->rotation.z,
                       &t->rotation.w) != 7)
            {
                Die("in.txt's bones");
            }
        }
        maniVec3* g = &s_chains.goals[c];
        if (fscanf(f, "%f %f %f\n", &g->x, &g->y, &g->z) != 3)
        {
            Die("in.txt's goals");
        }
    }
    fclose(f);
}

// The skeleton of every chain under one root, and where each bone went.
static uint32_t s_at[kMaxChains][kMaxChainBones];
static maniSkeleton s_skeleton;
static maniPose* s_pose;

static void Build(void)
{
    static maniBoneSource bones[kMaxBones];
    static char names[kMaxBones][16];
    static _Alignas(16) uint8_t file[1 << 22];
    static _Alignas(MANI_POSE_ALIGNMENT) uint8_t memory[1 << 21];
    int count = 1;
    snprintf(names[0], sizeof names[0], "root");
    bones[0] = (maniBoneSource){
        .name = names[0],
        .nameLength = strlen(names[0]),
        .parent = -1,
        .rest = {.rotation = {0.0f, 0.0f, 0.0f, 1.0f}, .scale = {1.0f, 1.0f, 1.0f}}};
    for (int c = 0; c < s_chains.count; ++c)
    {
        for (int b = 0; b < s_chains.bones; ++b)
        {
            snprintf(names[count], sizeof names[count], "c%d_%d", c, b);
            bones[count] = (maniBoneSource){.name = names[count],
                                            .nameLength = strlen(names[count]),
                                            .parent = b == 0 ? 0 : count - 1,
                                            .rest = s_chains.rests[c][b]};
            ++count;
        }
    }
    maniBuilderDef def = maniDefaultBuilderDef();
    maniBuilder* builder = NULL;
    maniSkeletonSource source = {.bones = bones, .boneCount = (uint32_t)count};
    size_t size = 0;
    if (maniCreateBuilder(&def, &builder) != mani_success ||
        maniBuildSkeleton(builder, &source).result != mani_success ||
        maniBuilder_CopyBuilt(builder, file, sizeof file, &size) != mani_success ||
        maniOpenSkeleton(file, size, &s_skeleton).result != mani_success ||
        maniInitPose(&s_skeleton, memory, sizeof memory, &s_pose) != mani_success ||
        maniPose_SetRest(s_pose, &s_skeleton) != mani_success)
    {
        Die("the skeleton");
    }
    maniDestroyBuilder(builder);
    for (int c = 0; c < s_chains.count; ++c)
    {
        for (int b = 0; b < s_chains.bones; ++b)
        {
            char name[16];
            snprintf(name, sizeof name, "c%d_%d", c, b);
            s_at[c][b] = maniSkeleton_FindBone(&s_skeleton, name, strlen(name));
        }
    }
}

static bool Solve(int c, bool fabrik)
{
    maniChainSolve solve = {
        .root = s_at[c][0],
        .end = s_at[c][s_chains.bones - 1],
        .goal = s_chains.goals[c],
        .rotation = {0.0f, 0.0f, 0.0f, 1.0f},
        .iterations = ITERATIONS,
        .tolerance = TOLERANCE,
        .weight = 1.0f,
    };
    bool reached = false;
    maniResult r = fabrik ? maniPose_SolveFabrik(s_pose, &s_skeleton, &solve, &reached)
                          : maniPose_SolveCcd(s_pose, &s_skeleton, &solve, &reached);
    if (r != mani_success)
    {
        Die("a solve");
    }
    return reached;
}

static double Distance(Point a, Point b)
{
    double x = a.x - b.x;
    double y = a.y - b.y;
    double z = a.z - b.z;
    return sqrt(x * x + y * y + z * z);
}

// A chain's model positions, composed in binary64 from the pose's locals.
static void Positions(int c, Point* out)
{
    double q[4] = {0.0, 0.0, 0.0, 1.0};
    Point at = {0.0, 0.0, 0.0};
    for (int b = 0; b < s_chains.bones; ++b)
    {
        maniTransform t = maniPose_GetLocal(s_pose, s_at[c][b]);
        double v[3] = {(double)t.translation.x, (double)t.translation.y, (double)t.translation.z};
        double u[3] = {2.0 * (q[1] * v[2] - q[2] * v[1]), 2.0 * (q[2] * v[0] - q[0] * v[2]),
                       2.0 * (q[0] * v[1] - q[1] * v[0])};
        at.x += v[0] + q[3] * u[0] + q[1] * u[2] - q[2] * u[1];
        at.y += v[1] + q[3] * u[1] + q[2] * u[0] - q[0] * u[2];
        at.z += v[2] + q[3] * u[2] + q[0] * u[1] - q[1] * u[0];
        out[b] = at;
        double r[4] = {(double)t.rotation.x, (double)t.rotation.y, (double)t.rotation.z,
                       (double)t.rotation.w};
        double m[4] = {q[3] * r[0] + q[0] * r[3] + q[1] * r[2] - q[2] * r[1],
                       q[3] * r[1] - q[0] * r[2] + q[1] * r[3] + q[2] * r[0],
                       q[3] * r[2] + q[0] * r[1] - q[1] * r[0] + q[2] * r[3],
                       q[3] * r[3] - q[0] * r[0] - q[1] * r[1] - q[2] * r[2]};
        double n = sqrt(m[0] * m[0] + m[1] * m[1] + m[2] * m[2] + m[3] * m[3]);
        for (int k = 0; k < 4; ++k)
        {
            q[k] = m[k] / n;
        }
    }
}

static double Longest(double a, double b)
{
    return a > b ? a : b;
}

static int Check(const char* path, bool fabrik)
{
    FILE* f = fopen(path, "r");
    if (f == NULL)
    {
        Die("out.txt");
    }
    int reached[2] = {0, 0};
    double farthest[2] = {0.0, 0.0};
    double apart = 0.0;
    for (int c = 0; c < s_chains.count; ++c)
    {
        Point places[2][kMaxChainBones];
        (void)Solve(c, fabrik);
        Positions(c, places[0]);
        for (int b = 0; b < s_chains.bones; ++b)
        {
            Point* p = &places[1][b];
            if (fscanf(f, "%lf %lf %lf\n", &p->x, &p->y, &p->z) != 3)
            {
                Die("out.txt's places");
            }
            apart = Longest(apart, Distance(places[0][b], *p));
        }
        Point goal = {(double)s_chains.goals[c].x, (double)s_chains.goals[c].y,
                      (double)s_chains.goals[c].z};
        for (int side = 0; side < 2; ++side)
        {
            double left = Distance(places[side][s_chains.bones - 1], goal);
            // Past the tolerance by the rounding of binary32 only.
            reached[side] += left <= (double)TOLERANCE + 2e-6 ? 1 : 0;
            farthest[side] = Longest(farthest[side], left);
        }
    }
    fclose(f);
    printf("%s, %d chains of %d bones, %u iterations at most:\n", fabrik ? "FABRIK" : "CCD",
           s_chains.count, s_chains.bones, ITERATIONS);
    for (int side = 0; side < 2; ++side)
    {
        printf("  %s: %d within %g m of the goal, the farthest %.3g m\n",
               side == 0 ? "Maul Anim" : "Godot", reached[side], (double)TOLERANCE, farthest[side]);
    }
    printf("  joints apart by at most %.3g m\n", apart);
    bool good = reached[0] >= reached[1] && (!fabrik || apart <= (double)TOLERANCE);
    return good ? 0 : 1;
}

// Each chain set back to its rest and solved, reps times.
static void Time(long reps, bool fabrik)
{
    double start = BenchSeconds();
    long reached = 0;
    for (long r = 0; r < reps; ++r)
    {
        for (int c = 0; c < s_chains.count; ++c)
        {
            for (int b = 0; b < s_chains.bones; ++b)
            {
                maniPose_SetLocal(s_pose, s_at[c][b], s_chains.rests[c][b]);
            }
            reached += Solve(c, fabrik) ? 1 : 0;
        }
    }
    double seconds = BenchSeconds() - start;
    printf("%s of %d bones: %.0f ns a solve, %ld of %ld reached\n", fabrik ? "FABRIK" : "CCD",
           s_chains.bones, seconds / (double)(reps * s_chains.count) * 1e9, reached,
           reps * s_chains.count);
}

int main(int argc, char** argv)
{
    if (argc != 5)
    {
        Die("usage: chain_godot write <in.txt> <chains> <bones> | check <in.txt> <out.txt> "
            "ccd|fabrik | time <in.txt> <reps> ccd|fabrik");
    }
    if (strcmp(argv[1], "write") == 0)
    {
        int count = atoi(argv[3]);
        int bones = atoi(argv[4]);
        if (count < 1 || count > kMaxChains || bones < 2 || bones > kMaxChainBones)
        {
            Die("too few or too many chains or bones");
        }
        MakeChains(count, bones);
        Write(argv[2]);
        return 0;
    }
    ReadChains(argv[2]);
    Build();
    bool fabrik = strcmp(argv[4], "fabrik") == 0;
    if (strcmp(argv[1], "check") == 0)
    {
        return Check(argv[3], fabrik);
    }
    if (strcmp(argv[1], "time") != 0)
    {
        Die("a mode");
    }
    Time(atol(argv[3]), fabrik);
    return 0;
}
