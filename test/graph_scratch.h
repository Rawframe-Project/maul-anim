// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Nothing an evaluation gives or keeps may come from what stood in the
// caller's scratch, checked for every graph the node suites bind: two
// instances take the same steps over scratches filled with different
// bytes, evaluated for a bone at a time and between them whole, so a node
// that keeps an output over bones it did not compute meets them later.
// A whole evaluation leaves the pose's model matrices as they were last
// composed (maniPose_GetModel), whatever node writes the output.
// Every pose and every saved state has to be the same, and each state has
// to restore.

#ifndef MAUL_ANIM_TEST_GRAPH_SCRATCH_H
#define MAUL_ANIM_TEST_GRAPH_SCRATCH_H

#include "test_harness.h"

#include "maul-anim/graph.h"
#include "maul-anim/pose.h"
#include "maul-anim/skeleton.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

// A zeroed block at an alignment every kind of memory here meets; *freeOut
// is what to free.
static inline void* ScratchBlock(size_t size, void** freeOut)
{
    enum
    {
        kAlignment = 64
    };
    uint8_t* block = calloc(size + kAlignment, 1);
    CHECK(block != NULL, "memory");
    *freeOut = block;
    return block + (kAlignment - (uintptr_t)block % kAlignment) % kAlignment;
}

typedef struct ScratchRun
{
    void* frees[5];
    maniGraphInstance* instance;
    maniPose* pose;
    void* plan;
    uint8_t* scratch;
    uint8_t* state;
    size_t stateSize;
    // The last step's update and evaluation: a model whose data overflows
    // gives mani_errorFormat, in both runs alike.
    maniResult updated;
    maniResult evaluated;
} ScratchRun;

// Every model matrix of a pose into matrices: whether they were those.
static inline bool ScratchModels(const maniPose* pose, maniAffine* matrices)
{
    bool same = true;
    for (uint32_t b = 0; b < maniPose_GetBoneCount(pose); ++b)
    {
        maniAffine m = maniPose_GetModel(pose, b);
        same = memcmp(&m, &matrices[b], sizeof m) == 0 && same;
        matrices[b] = m;
    }
    return same;
}

static inline void TestScratchApart(const maniGraph* g, const maniGraphBinding* binding,
                                    const maniSkeleton* skeleton)
{
    enum
    {
        kSteps = 12,
        kStateRoom = 1 << 20
    };
    static const int kFills[2] = {0x00, 0xFF};
    size_t instanceSize = maniGraphBinding_GetInstanceSize(binding);
    size_t scratchSize = maniGraphBinding_GetScratchSize(binding);
    size_t planSize = maniGraphBinding_GetSubsetSize(binding);
    size_t poseSize = maniSkeleton_GetPoseSize(skeleton);
    uint32_t bones = maniSkeleton_GetBoneCount(skeleton);
    ScratchRun runs[2];
    void* matricesFree = NULL;
    maniAffine* matrices = ScratchBlock(bones * sizeof(maniAffine), &matricesFree);
    bool ok = true;
    for (int r = 0; r < 2; ++r)
    {
        ScratchRun* run = &runs[r];
        memset(run, 0, sizeof *run);
        void* memory = ScratchBlock(instanceSize, &run->frees[0]);
        void* poseMemory = ScratchBlock(poseSize, &run->frees[1]);
        run->plan = ScratchBlock(planSize, &run->frees[2]);
        run->scratch = ScratchBlock(scratchSize, &run->frees[3]);
        run->state = ScratchBlock(kStateRoom, &run->frees[4]);
        ok = ok &&
             maniInitGraphInstance(binding, memory, instanceSize, &run->instance) == mani_success &&
             maniInitPose(skeleton, poseMemory, poseSize, &run->pose) == mani_success;
    }
    CHECK(ok, "two instances of the graph");
    for (uint32_t k = 0; k < kSteps && ok; ++k)
    {
        bool whole = k % 4 == 3;
        for (int r = 0; r < 2 && ok; ++r)
        {
            ScratchRun* run = &runs[r];
            // Every trigger fired now and then; the call refuses the
            // parameters of another type.
            for (uint32_t p = 0; k % 3 == 2 && p < maniGraph_GetParameterCount(g); ++p)
            {
                (void)maniGraphInstance_SetParameter(run->instance, p, maniGraphParameterTrigger,
                                                     (maniGraphValue){.b = 1});
            }
            uint32_t events = 0;
            maniRootMove move;
            run->updated = maniGraphInstance_Update(run->instance, 0.07f, NULL, 0, &events, &move);
            memset(run->scratch, kFills[r], scratchSize);
            uint32_t bone = k * 7 % bones;
            maniGraphSubset* plan = NULL;
            ok = whole ||
                 maniPlanGraphSubset(binding, &bone, 1, run->plan, planSize, &plan) == mani_success;
            // The caller's pose stands for the output's slot, so before a
            // whole evaluation every bone holds a mark of its run, as the
            // scratch does, and its matrices are composed from those.
            static const maniTransform kMarks[2] = {
                {{7.0f, -5.0f, 3.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {2.0f, 2.0f, 2.0f}},
                {{-9.0f, 4.0f, 6.0f}, {1.0f, 0.0f, 0.0f, 0.0f}, {0.5f, 0.5f, 0.5f}}};
            ok = ok && (!whole || maniPose_SetRest(run->pose, skeleton) == mani_success);
            for (uint32_t b = 0; whole && b < bones; ++b)
            {
                maniPose_SetLocal(run->pose, b, kMarks[r]);
            }
            ok = ok && (!whole || maniPose_ComputeModel(run->pose, skeleton) == mani_success);
            (void)ScratchModels(run->pose, matrices);
            run->evaluated = whole ? maniGraphInstance_Evaluate(run->instance, run->scratch,
                                                                scratchSize, run->pose)
                                   : maniGraphInstance_EvaluateSubset(
                                         run->instance, plan, run->scratch, scratchSize, run->pose);
            CHECK(!whole ||
                      (ScratchModels(run->pose, matrices) && !maniPose_IsModelCurrent(run->pose)),
                  "the model matrices as last composed, and not current");
            ok = ok && (run->updated == mani_success || run->updated == mani_errorFormat) &&
                 (run->evaluated == mani_success || run->evaluated == mani_errorFormat);
            ok = ok &&
                 maniGraphInstance_Save(run->instance, run->state, kStateRoom, &run->stateSize) ==
                     mani_success &&
                 maniGraphInstance_Restore(run->instance, run->state, run->stateSize).result ==
                     mani_success;
        }
        CHECK(ok, "updated, evaluated, saved and restored over any scratch");
        CHECK(runs[0].updated == runs[1].updated && runs[0].evaluated == runs[1].evaluated,
              "the same results over any scratch");
        CHECK(!ok || (runs[0].stateSize == runs[1].stateSize &&
                      memcmp(runs[0].state, runs[1].state, runs[0].stateSize) == 0),
              "a state holds nothing of the scratch");
        bool same = maniPose_IsDifference(runs[0].pose) == maniPose_IsDifference(runs[1].pose);
        for (uint32_t b = 0; b < bones && same; ++b)
        {
            maniTransform x = maniPose_GetLocal(runs[0].pose, b);
            maniTransform y = maniPose_GetLocal(runs[1].pose, b);
            same = memcmp(&x, &y, sizeof x) == 0;
        }
        CHECK(!ok || same, "a pose holds nothing of the scratch");
    }
    free(matricesFree);
    for (int r = 0; r < 2; ++r)
    {
        for (int i = 0; i < 5; ++i)
        {
            free(runs[r].frees[i]);
        }
    }
}

#endif // MAUL_ANIM_TEST_GRAPH_SCRATCH_H
