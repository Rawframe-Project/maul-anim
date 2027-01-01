// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Laws that hold for any graph (graph_laws.h), on graphs and plays made
// from a generator's bytes: a graph in a mirrored world is its mirror
// image, and a part that no update reaches changes nothing. Most of the
// nodes' kinds take part. `test_graph_laws <number>` tries one case alone.

#include "graph_laws.h"
#include "test_harness.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

// How many cases to try; a build may ask for fewer.
#ifndef GRAPH_LAWS_CASES
#define GRAPH_LAWS_CASES 8000
#endif

enum
{
    kCases = GRAPH_LAWS_CASES,
    kLongest = 160
};

// splitmix64's output function.
static uint64_t Mix(uint64_t z)
{
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
}

// Case number's bytes, by splitmix64. The number is mixed first, or a
// case would have the bytes of the one before moved by one.
static const char* Try(uint32_t number)
{
    uint8_t bytes[kLongest];
    uint64_t state = Mix(number + 1);
    for (uint32_t i = 0; i < kLongest; ++i)
    {
        state += 0x9E3779B97F4A7C15ull;
        bytes[i] = (uint8_t)(Mix(state) >> 56);
    }
    return LawTry(bytes, 24 + number % (kLongest - 23));
}

int main(int argc, char** argv)
{
    CHECK(LawSetup(), "the character and its clips");
    if (s_failures != 0)
    {
        return 1;
    }
    uint32_t first = argc == 2 ? (uint32_t)strtoul(argv[1], NULL, 10) : 0;
    uint32_t end = argc == 2 ? first + 1 : kCases;
    uint32_t broken = 0;
    for (uint32_t k = first; k < end; ++k)
    {
        const char* law = Try(k);
        if (law != NULL && ++broken <= 20)
        {
            printf("case %u: %s\n", (unsigned)k, law);
        }
    }
    CHECK(broken == 0, "every law holds for every graph");
    if (argc != 2)
    {
        CHECK(s_law.played >= kCases / 2, "half of the cases make graphs");
        static const maniGraphNodeKind kKinds[] = {maniGraphNodeClip,
                                                   maniGraphNodeBlend,
                                                   maniGraphNodeMask,
                                                   maniGraphNodeAdditive,
                                                   maniGraphNodeSelect,
                                                   maniGraphNodeTimeScale,
                                                   maniGraphNodeSeek,
                                                   maniGraphNodeBlendSpace1D,
                                                   maniGraphNodeMachine,
                                                   maniGraphNodeOneShot,
                                                   maniGraphNodeInertialize,
                                                   maniGraphNodeMatch,
                                                   maniGraphNodeSpring,
                                                   maniGraphNodeMirror,
                                                   maniGraphNodeTurnLimit,
                                                   maniGraphNodeFootLock,
                                                   maniGraphNodeTwoBone,
                                                   maniGraphNodeAim,
                                                   maniGraphNodeCcd,
                                                   maniGraphNodeFabrik,
                                                   maniGraphNodeBodyXpbd,
                                                   maniGraphNodeBodySdls,
                                                   maniGraphNodeFeet,
                                                   maniGraphNodeBlendSpaceBands,
                                                   maniGraphNodeBlendSpaceTriangles,
                                                   maniGraphNodeModify,
                                                   maniGraphNodePose,
                                                   maniGraphNodeLearned};
        for (uint32_t k = 0; k < sizeof kKinds / sizeof kKinds[0]; ++k)
        {
            CHECK(s_law.kinds[kKinds[k]] >= kCases / 30, "every kind plays");
        }
    }
    printf("%u broken; %u graphs of %u cases\n", (unsigned)broken, (unsigned)s_law.played,
           (unsigned)(end - first));
    maniDestroyBuilder(s_law.builder);
    return s_failures == 0 ? 0 : 1;
}
