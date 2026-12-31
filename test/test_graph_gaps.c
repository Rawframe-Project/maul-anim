// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What a graph asks of its clips and they do not have: event conditions of
// a state, of any state and of a machine inside a state, each met by one
// clip beneath or by none; a finish no clip comes to; sync groups whose clips share a marker, carry
// names apart, carry none, or hold one that plays once; a
// buffer too small; and misuse.

#include "graph_space_fixture.h"

static maniGraphConditionSource Event(const char* name)
{
    return (maniGraphConditionSource){
        maniGraphConditionEvent, MANI_NO_PARAMETER, 0, (uint32_t)strlen(name), Int(0), name};
}

static maniGraphTransitionSource Go(uint32_t from, uint32_t to, uint32_t priority,
                                    const maniGraphConditionSource* conditions, uint32_t count)
{
    return (maniGraphTransitionSource){.from = from,
                                       .to = to,
                                       .priority = priority,
                                       .conditions = conditions,
                                       .conditionCount = count};
}

static uint64_t Hash(const char* name)
{
    return maniHashBytes(MANI_HASH_INIT, (const uint8_t*)name, strlen(name));
}

static bool Is(const maniGraphGap* g, uint32_t node, uint32_t from, uint32_t to, const char* name)
{
    return g->kind == maniGraphGapEvent && g->node == node && g->from == from && g->to == to &&
           g->syncGroup == MANI_GRAPH_NONE && g->nameHash == Hash(name);
}

// The walk has a left and a right step, the long clip a middle, the run
// nothing.
static void TestEvents(void)
{
    static const uint32_t kOuter[3] = {1, 2, 3};
    static const uint32_t kInner[2] = {4, 5};
    const maniGraphConditionSource left = Event("left");
    const maniGraphConditionSource middle = Event("middle");
    const maniGraphConditionSource gone = Event("gone");
    const maniGraphConditionSource both[2] = {Event("right"), Event("never")};
    const maniGraphTransitionSource outer[6] = {
        Go(0, 1, 0, &left, 1),   Go(1, 2, 1, &left, 1),
        Go(2, 0, 2, &middle, 1), Go(MANI_GRAPH_ANY_STATE, 2, 3, &middle, 1),
        Go(0, 2, 4, both, 2),    Go(MANI_GRAPH_ANY_STATE, 1, 5, &gone, 1)};
    const maniGraphTransitionSource inner[2] = {Go(0, 1, 0, &middle, 1), Go(1, 0, 1, &middle, 1)};
    const maniGraphNodeSource nodes[6] = {
        {maniGraphNodeMachine, 3, kOuter, .machine = {.transitions = outer, .transitionCount = 6}},
        ClipNode(0, 1.0f, maniGraphLoopRepeat),
        ClipNode(1, 1.0f, maniGraphLoopRepeat),
        {maniGraphNodeMachine, 2, kInner, .machine = {.transitions = inner, .transitionCount = 2}},
        ClipNode(4, 1.0f, maniGraphLoopRepeat),
        ClipNode(7, 1.0f, maniGraphLoopRepeat)};
    maniGraph g;
    const maniGraphInstance* instance = Make((maniGraphSource){.nodes = nodes, .nodeCount = 6}, &g);
    uint32_t top = maniGraph_GetOutputNode(&g);
    uint32_t under = 0;
    for (uint32_t p = 0; p < maniGraph_GetNodeCount(&g); ++p)
    {
        under = maniGraph_GetNodeSourcePlace(&g, p) == 3 ? p : under;
    }
    maniGraphGap gaps[8];
    uint32_t count = 0;
    CHECK(maniGraphBinding_GetGaps(instance->binding, gaps, 8, &count) == mani_success &&
              count == 4,
          "four waits for nothing");
    CHECK(Is(&gaps[0], under, 1, 0, "middle"), "the inner machine's second state has no middle");
    CHECK(Is(&gaps[1], top, 1, 2, "left"), "the run has no left step");
    CHECK(Is(&gaps[2], top, 0, 2, "never"), "one of a transition's two");
    CHECK(Is(&gaps[3], top, MANI_GRAPH_ANY_STATE, 1, "gone"), "an event no state has");
    maniGraphGap one[2] = {{0}, {.node = 77}};
    CHECK(maniGraphBinding_GetGaps(instance->binding, one, 1, &count) == mani_success &&
              count == 4 && memcmp(&one[0], &gaps[0], sizeof one[0]) == 0 && one[1].node == 77,
          "the true count past a small buffer");
    CHECK(maniGraphBinding_GetGaps(instance->binding, NULL, 0, &count) == mani_success &&
              count == 4,
          "counted without a buffer");
    CHECK(maniGraphBinding_GetGaps(NULL, gaps, 8, &count) == mani_errorInvalid &&
              maniGraphBinding_GetGaps(instance->binding, NULL, 1, &count) == mani_errorInvalid &&
              maniGraphBinding_GetGaps(instance->binding, gaps, 8, NULL) == mani_errorInvalid,
          "misuse");
}

// Two clips in one group, each by its slot and its loop: whether the group
// is told.
static bool Told(uint32_t a, uint32_t b, maniGraphLoop loop, uint32_t members)
{
    static const uint32_t kInputs[2] = {1, 2};
    static const maniGraphScalar kWeights[2] = {{MANI_NO_PARAMETER, 0.5f},
                                                {MANI_NO_PARAMETER, 0.5f}};
    static const maniGraphSyncGroupSource kGroups[2] = {{"none", 4, 0}, {"feet", 4, 0}};
    maniGraphNodeSource nodes[3] = {{maniGraphNodeBlend, 2, kInputs, .blend = {kWeights, 0}},
                                    ClipNode(a, 1.0f, maniGraphLoopRepeat),
                                    ClipNode(b, 1.0f, loop)};
    nodes[1].clip.syncGroup = 1;
    nodes[2].clip.syncGroup = members == 2 ? 1 : MANI_NO_SYNC_GROUP;
    maniGraph g;
    const maniGraphInstance* instance = Make(
        (maniGraphSource){
            .nodes = nodes, .nodeCount = 3, .syncGroups = kGroups, .syncGroupCount = 2},
        &g);
    maniGraphGap gap = {0};
    uint32_t count = 0;
    CHECK(maniGraphBinding_GetGaps(instance->binding, &gap, 1, &count) == mani_success &&
              count <= 1 &&
              (count == 0 || (gap.kind == maniGraphGapMarkers && gap.syncGroup == 1 &&
                              gap.node == MANI_GRAPH_NONE && gap.from == MANI_GRAPH_NONE &&
                              gap.to == MANI_GRAPH_NONE && gap.nameHash == 0)),
          "at most the group");
    return count == 1;
}

static void TestMarkers(void)
{
    CHECK(!Told(3, 5, maniGraphLoopRepeat, 2), "feet both have");
    CHECK(!Told(0, 1, maniGraphLoopRepeat, 2), "no markers at all: by phase, as asked");
    CHECK(Told(3, 1, maniGraphLoopRepeat, 2) && Told(1, 3, maniGraphLoopRepeat, 2),
          "one without the other's markers");
    CHECK(Told(3, 5, maniGraphLoopClamp, 2), "one played once");
    CHECK(!Told(3, 1, maniGraphLoopRepeat, 1), "one alone has nobody to keep step with");
}

// A state that is to finish: one clip that repeats, by the clip's own loop
// or the node's; one played once; one among several; and a machine inside,
// which finishes by its final states.
static void TestFinish(void)
{
    static const uint32_t kOuter[5] = {1, 2, 3, 4, 5};
    static const uint32_t kPair[2] = {6, 7};
    static const uint32_t kInner[1] = {8};
    static const uint32_t kFinal[1] = {0};
    static const maniGraphScalar kWeights[2] = {{MANI_NO_PARAMETER, 0.5f},
                                                {MANI_NO_PARAMETER, 0.5f}};
    const maniGraphConditionSource done = {
        maniGraphConditionFinished, MANI_NO_PARAMETER, 0, 0, Int(0), NULL};
    maniGraphTransitionSource t[5];
    for (uint32_t k = 0; k < 5; ++k)
    {
        t[k] = Go(k, (k + 1) % 5, k, &done, 1);
    }
    bool repeats = maniClip_GetLoopPolicy(&s_clips[1]) == maniLoopRepeat;
    const maniGraphNodeSource nodes[9] = {
        {maniGraphNodeMachine, 5, kOuter, .machine = {.transitions = t, .transitionCount = 5}},
        ClipNode(0, 1.0f, maniGraphLoopRepeat),
        ClipNode(1, 1.0f, maniGraphLoopClip),
        ClipNode(3, 1.0f, maniGraphLoopClamp),
        {maniGraphNodeBlend, 2, kPair, .blend = {kWeights, 0}},
        {maniGraphNodeMachine, 1, kInner, .machine = {.finalCount = 1, .finals = kFinal}},
        ClipNode(4, 1.0f, maniGraphLoopRepeat),
        ClipNode(5, 1.0f, maniGraphLoopClamp),
        ClipNode(6, 1.0f, maniGraphLoopRepeat)};
    maniGraph g;
    const maniGraphInstance* instance = Make((maniGraphSource){.nodes = nodes, .nodeCount = 9}, &g);
    maniGraphGap gaps[5];
    uint32_t count = 0;
    CHECK(maniGraphBinding_GetGaps(instance->binding, gaps, 5, &count) == mani_success &&
              count == (repeats ? 2u : 1u),
          "the ones that repeat");
    CHECK(gaps[0].kind == maniGraphGapFinish && gaps[0].node == maniGraph_GetOutputNode(&g) &&
              gaps[0].from == 0 && gaps[0].to == 1 && gaps[0].nameHash == 0 &&
              gaps[0].syncGroup == MANI_GRAPH_NONE,
          "named by its transition");
}

int main(void)
{
    Open();
    TestEvents();
    TestMarkers();
    TestFinish();
    return s_failures == 0 ? 0 : 1;
}
