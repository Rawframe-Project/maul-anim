// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A state machine sent to a state by its target. Random machines play
// random updates while the target comes, goes and changes, against a
// machine written here from the description: the ways counted by
// Floyd-Warshall, one transition an update, the first by priority among
// those that lead closer whose phase, finished and time conditions hold,
// and the conditions alone where no way leads. Then: the beginning in the
// target, also of a machine started over; staying there; a trigger on the
// way consumed; a fade not broken off; several transitions in one update;
// a state saved and restored; a machine in a subgraph; the JSON form; the
// builder's refusals, the longest way, and opening's checks of the table.

#include "graph_machine.h"
#include "graph_space_fixture.h"

#include "maul-anim/graphbuild.h"

#include <stdio.h>
#include <stdlib.h>

enum
{
    kMost = 7,
    kMostTransitions = 16,
    kFar = 1000
};

// Parameters: goal (int, none by default), hit (trigger), gait (int).
static maniGraphParameterSource s_parameters[3];

static void Parameters(void)
{
    s_parameters[0] = Parameter("goal", maniGraphParameterInt, Int(-1));
    s_parameters[1] = Parameter("hit", maniGraphParameterTrigger, Int(0));
    s_parameters[2] = Parameter("gait", maniGraphParameterInt, Int(0));
}

static const uint32_t kGoal[1] = {0};
static const maniGraphConditionSource kHit = {maniGraphConditionTrigger, 1, 0, 0, {{0}}, NULL};
// Never holds, as the tests leave gait at 0.
static const maniGraphConditionSource kNever = {
    maniGraphConditionParameter, 2, maniGraphCompareGreater, 0, {.i = 0}, NULL};

static maniGraphConditionSource After(float seconds)
{
    return (maniGraphConditionSource){
        maniGraphConditionTimeInState, MANI_NO_PARAMETER, 0, 0, Float(seconds), NULL};
}

static maniGraphTransitionSource Go(uint32_t from, uint32_t to, uint32_t priority, float duration,
                                    const maniGraphConditionSource* conditions, uint32_t count)
{
    return (maniGraphTransitionSource){from,
                                       to,
                                       priority,
                                       maniGraphInterruptionNone,
                                       maniGraphEntryRestart,
                                       maniGraphFadeLinear,
                                       duration,
                                       0.0f,
                                       conditions,
                                       count};
}

// A machine of states clips, the last node of its file.
static maniGraphInstance* Machine(const maniGraphTransitionSource* t, uint32_t count,
                                  uint32_t states, uint32_t entry, uint32_t chain, maniGraph* g)
{
    static const uint32_t kStates[kMost] = {1, 2, 3, 4, 5, 6, 7};
    static const uint32_t kClips[kMost] = {0, 1, 3, 4, 5, 6, 7};
    maniGraphNodeSource nodes[kMost + 1];
    Parameters();
    nodes[0] = (maniGraphNodeSource){maniGraphNodeMachine, states, kStates,
                                     .machine = {t, count, entry, chain, 0, NULL, kGoal}};
    for (uint32_t k = 0; k < states; ++k)
    {
        nodes[1 + k] = ClipNode(kClips[k], 1.0f, maniGraphLoopRepeat);
    }
    return Make((maniGraphSource){.parameters = s_parameters,
                                  .nodes = nodes,
                                  .parameterCount = 3,
                                  .nodeCount = states + 1},
                g);
}

static void Aim(maniGraphInstance* instance, int32_t state)
{
    Set(instance, 0, maniGraphParameterInt, Int(state));
}

static uint32_t Current(const maniGraphInstance* instance, const maniGraph* g)
{
    maniGraphNodeView view;
    CHECK(maniGraphInstance_InspectNode(instance, maniGraph_GetOutputNode(g), &view) ==
              mani_success,
          "inspected");
    return view.current;
}

static uint32_t Drawn(uint32_t* seed, uint32_t n)
{
    *seed = *seed * 1664525u + 1013904223u;
    return (*seed >> 16) % n;
}

// The machine by its description.
typedef struct Rule
{
    const maniGraphTransitionSource* t;
    uint32_t count;
    uint32_t states;
    uint32_t ways[kMost][kMost];
    uint32_t current;
    // The seconds in the state and of the fade under way, and its length,
    // 0 for none.
    double time;
    double elapsed;
    double fade;
    bool ran;
} Rule;

static bool Leaves(const maniGraphTransitionSource* t, uint32_t state)
{
    return (t->from == state || t->from == MANI_GRAPH_ANY_STATE) && t->to != state;
}

static void CountWays(Rule* r)
{
    for (uint32_t a = 0; a < r->states; ++a)
    {
        for (uint32_t b = 0; b < r->states; ++b)
        {
            r->ways[a][b] = a == b ? 0 : kFar;
            for (uint32_t t = 0; t < r->count; ++t)
            {
                r->ways[a][b] =
                    a != b && Leaves(&r->t[t], a) && r->t[t].to == b ? 1u : r->ways[a][b];
            }
        }
    }
    for (uint32_t k = 0; k < r->states; ++k)
    {
        for (uint32_t a = 0; a < r->states; ++a)
        {
            for (uint32_t b = 0; b < r->states; ++b)
            {
                uint32_t through = r->ways[a][k] + r->ways[k][b];
                r->ways[a][b] = through < r->ways[a][b] ? through : r->ways[a][b];
            }
        }
    }
}

static bool RuleHolds(const Rule* r, const maniGraphTransitionSource* t, bool toGoal)
{
    bool holds = true;
    for (uint32_t c = 0; c < t->conditionCount; ++c)
    {
        const maniGraphConditionSource* k = &t->conditions[c];
        holds =
            holds &&
            (k->kind == maniGraphConditionTimeInState ? r->time >= (double)k->value.f[0] : toGoal);
    }
    return holds;
}

static void RuleStep(Rule* r, int32_t goal, double delta)
{
    bool named = goal >= 0 && (uint32_t)goal < r->states;
    if (!r->ran && named && r->ways[r->current][goal] < kFar)
    {
        r->current = (uint32_t)goal;
    }
    r->ran = true;
    r->time += delta;
    r->elapsed += delta;
    if (r->elapsed < r->fade)
    {
        return;
    }
    r->fade = 0.0;
    bool toGoal = named && r->ways[r->current][goal] < kFar;
    const maniGraphTransitionSource* best = NULL;
    for (uint32_t t = 0; t < r->count; ++t)
    {
        const maniGraphTransitionSource* a = &r->t[t];
        bool closer = !toGoal || r->ways[a->to][goal] < r->ways[r->current][goal];
        if (Leaves(a, r->current) && closer && RuleHolds(r, a, toGoal) &&
            (best == NULL || a->priority < best->priority))
        {
            best = a;
        }
    }
    if (best != NULL)
    {
        r->current = best->to;
        r->time = 0.0;
        r->elapsed = 0.0;
        r->fade = (double)best->duration;
    }
}

static void TestRandomMachines(void)
{
    uint32_t seed = 11;
    uint32_t reached = 0;
    uint32_t none = 0;
    for (uint32_t made = 0; made < 120; ++made)
    {
        maniGraphTransitionSource t[kMostTransitions];
        maniGraphConditionSource c[kMostTransitions][2];
        Rule rule = {.t = t, .states = 2 + Drawn(&seed, kMost - 1)};
        rule.count = 1 + Drawn(&seed, kMostTransitions);
        for (uint32_t k = 0; k < rule.count; ++k)
        {
            uint32_t to = Drawn(&seed, rule.states);
            uint32_t from = (to + 1 + Drawn(&seed, rule.states - 1)) % rule.states;
            uint32_t conditions = Drawn(&seed, 3);
            for (uint32_t j = 0; j < conditions; ++j)
            {
                uint32_t kind = Drawn(&seed, 3);
                c[k][j] = kind == 0   ? kNever
                          : kind == 1 ? kHit
                                      : After((float)(1 + Drawn(&seed, 24)) / 64.0f);
            }
            // The priorities, all different, in an order of their own.
            t[k] = Go(Drawn(&seed, 6) == 0 ? MANI_GRAPH_ANY_STATE : from, to,
                      (k * 7 + made) % kMostTransitions,
                      (float)Drawn(&seed, 3) * (float)Drawn(&seed, 16) / 64.0f, c[k], conditions);
        }
        rule.current = Drawn(&seed, rule.states);
        CountWays(&rule);
        maniGraph g;
        maniGraphInstance* instance = Machine(t, rule.count, rule.states, rule.current, 1, &g);
        int32_t goal = (int32_t)Drawn(&seed, rule.states + 2) - 1;
        bool same = true;
        for (uint32_t u = 0; u < 160; ++u)
        {
            if (u > 0 && Drawn(&seed, 20) == 0)
            {
                goal = (int32_t)Drawn(&seed, rule.states + 2) - 1;
            }
            Aim(instance, goal);
            uint32_t steps = Drawn(&seed, 9);
            Update(instance, (float)steps / 64.0f);
            RuleStep(&rule, goal, (double)steps / 64.0);
            same = same && Current(instance, &g) == rule.current;
            bool named = goal >= 0 && (uint32_t)goal < rule.states;
            reached += named && rule.current == (uint32_t)goal ? 1u : 0u;
            none += named && rule.ways[rule.current][goal] >= kFar ? 1u : 0u;
        }
        CHECK(same, "each update in the state the description gives");
    }
    CHECK(reached > 1000 && none > 100, "targets reached and targets without a way");
}

// Rest 0, draw 1, hold 2 and a fall 3 nothing leads from: the target goes
// by the way between, each fade played out, and stays.
static void TestWay(void)
{
    const maniGraphTransitionSource t[4] = {
        Go(0, 1, 0, 0.25f, &kHit, 1), Go(1, 2, 1, 0.25f, &kNever, 1), Go(2, 0, 2, 0.25f, NULL, 0),
        Go(MANI_GRAPH_ANY_STATE, 3, 3, 0.25f, &kNever, 1)};
    maniGraph g;
    maniGraphInstance* instance = Machine(t, 4, 4, 0, 0, &g);
    Update(instance, 0.125f);
    CHECK(Current(instance, &g) == 0, "at rest");
    Aim(instance, 2);
    Set(instance, 1, maniGraphParameterTrigger, Int(1));
    Update(instance, 0.125f);
    CHECK(Current(instance, &g) == 1, "drawing, not holding at once");
    maniGraphValue hit = {{0}};
    CHECK(maniGraphInstance_GetParameter(instance, 1, &hit) == mani_success && hit.b == 0,
          "the trigger on the way consumed");
    Update(instance, 0.125f);
    CHECK(Current(instance, &g) == 1, "the fade not broken off");
    Update(instance, 0.125f);
    CHECK(Current(instance, &g) == 2, "then holding");
    for (int k = 0; k < 8; ++k)
    {
        Update(instance, 0.25f);
    }
    CHECK(Current(instance, &g) == 2, "and stays, though its way out asks nothing");
    Aim(instance, 3);
    Update(instance, 0.25f);
    CHECK(Current(instance, &g) == 3, "from any state");
    Aim(instance, 0);
    Update(instance, 0.5f);
    CHECK(Current(instance, &g) == 3, "no way back: by its conditions, none here");
    // Moved by the conditions once the target names nothing.
    instance = Machine(t, 4, 4, 2, 0, &g);
    Aim(instance, 2);
    Update(instance, 0.25f);
    Aim(instance, 4);
    Update(instance, 0.25f);
    CHECK(Current(instance, &g) == 0, "a number past the states is none");
}

// The target stands for an event, not for a phase or a finished clip.
static void TestConditions(void)
{
    const maniGraphConditionSource kinds[3] = {
        {maniGraphConditionEvent, MANI_NO_PARAMETER, 0, 5, {{0}}, "never"},
        {maniGraphConditionPhase, MANI_NO_PARAMETER, 0, 0, Float(0.5f), NULL},
        {maniGraphConditionFinished, MANI_NO_PARAMETER, 0, 0, {{0}}, NULL}};
    static const uint32_t kStates[2] = {1, 2};
    // The updates of 0.2 seconds until the clip of one second, played
    // once, lets the machine go.
    static const int kWaits[3] = {0, 3, 5};
    for (int k = 0; k < 3; ++k)
    {
        const maniGraphTransitionSource t[1] = {Go(0, 1, 0, 0.0f, &kinds[k], 1)};
        Parameters();
        const maniGraphNodeSource nodes[3] = {
            {maniGraphNodeMachine, 2, kStates, .machine = {t, 1, 0, 0, 0, NULL, kGoal}},
            ClipNode(0, 1.0f, maniGraphLoopClamp),
            ClipNode(1, 1.0f, maniGraphLoopClamp)};
        maniGraph g;
        maniGraphInstance* instance = Make(
            (maniGraphSource){
                .parameters = s_parameters, .nodes = nodes, .parameterCount = 3, .nodeCount = 3},
            &g);
        Update(instance, 0.0f);
        Aim(instance, 1);
        int waited = 0;
        for (Update(instance, 0.2f); Current(instance, &g) == 0 && waited < 20; ++waited)
        {
            Update(instance, 0.2f);
        }
        CHECK(waited == kWaits[k], "an event at once, a phase and an end in their time");
        if (waited != kWaits[k])
        {
            printf("kind %d waited %d\n", k, waited);
        }
    }
}

// Instant transitions: as many in one update as the chain allows.
static void TestChain(void)
{
    maniGraphTransitionSource t[5];
    for (uint32_t k = 0; k < 5; ++k)
    {
        t[k] = Go(k, k + 1, k, 0.0f, &kNever, 1);
    }
    maniGraph g;
    maniGraphInstance* instance = Machine(t, 5, 6, 0, 3, &g);
    Update(instance, 0.1f);
    Aim(instance, 5);
    Update(instance, 0.1f);
    CHECK(Current(instance, &g) == 3, "three of five");
    Update(instance, 0.1f);
    CHECK(Current(instance, &g) == 5, "then the rest");
}

// An instance whose first update knows its target begins there, at full
// weight; one without a way, or that has run, does not jump.
static void TestBegin(void)
{
    const maniGraphTransitionSource t[2] = {Go(0, 1, 0, 0.5f, &kNever, 1),
                                            Go(1, 2, 1, 0.5f, &kNever, 1)};
    maniGraph g;
    maniGraphInstance* instance = Machine(t, 2, 4, 0, 0, &g);
    Aim(instance, 2);
    Update(instance, 0.0f);
    const float kThere[4] = {0, 0, 1, 0};
    CHECK(Current(instance, &g) == 2 && Weights(instance, &g, kThere, 4), "begins in its target");
    instance = Machine(t, 2, 4, 0, 0, &g);
    Aim(instance, 3);
    Update(instance, 0.1f);
    CHECK(Current(instance, &g) == 0, "no way: begins at the entry");
    instance = Machine(t, 2, 4, 0, 0, &g);
    Update(instance, 0.0f);
    Aim(instance, 2);
    Update(instance, 0.0f);
    CHECK(Current(instance, &g) == 1, "one that has run goes the way");
}

// A machine in a state of another: started over as the state is entered,
// it begins in its target each time.
static void TestNested(void)
{
    static const uint32_t kOuter[2] = {1, 2};
    static const uint32_t kInner[2] = {3, 4};
    const maniGraphTransitionSource outer[2] = {Go(0, 1, 0, 0.0f, &kHit, 1),
                                                Go(1, 0, 1, 0.0f, &kHit, 1)};
    const maniGraphTransitionSource inner[1] = {Go(0, 1, 0, 5.0f, &kNever, 1)};
    Parameters();
    maniGraphNodeSource nodes[5] = {
        {maniGraphNodeMachine, 2, kOuter, .machine = {outer, 2, 0, 1, 0, NULL, NULL}},
        ClipNode(0, 1.0f, maniGraphLoopRepeat),
        {maniGraphNodeMachine, 2, kInner, .machine = {inner, 1, 0, 0, 0, NULL, kGoal}},
        ClipNode(1, 1.0f, maniGraphLoopRepeat),
        ClipNode(4, 1.0f, maniGraphLoopRepeat)};
    maniGraph g;
    maniGraphInstance* instance = Make(
        (maniGraphSource){
            .parameters = s_parameters, .nodes = nodes, .parameterCount = 3, .nodeCount = 5},
        &g);
    uint32_t machine = 0;
    for (uint32_t p = 0; p < maniGraph_GetNodeCount(&g); ++p)
    {
        maniGraphNodeView view;
        bool read = maniGraphInstance_InspectNode(instance, p, &view) == mani_success;
        machine = read && view.kind == maniGraphNodeMachine && p != maniGraph_GetOutputNode(&g)
                      ? p
                      : machine;
    }
    static const int32_t kGoals[3] = {1, -1, 1};
    for (int k = 0; k < 3; ++k)
    {
        Aim(instance, kGoals[k]);
        Set(instance, 1, maniGraphParameterTrigger, Int(1));
        Update(instance, 0.1f);
        maniGraphNodeView view;
        CHECK(maniGraphInstance_InspectNode(instance, machine, &view) == mani_success &&
                  view.current == (kGoals[k] == 1 ? 1u : 0u) && view.transition == MANI_GRAPH_NONE,
              "entered in its target, or at its entry without one");
        Set(instance, 1, maniGraphParameterTrigger, Int(1));
        Update(instance, 0.1f);
        CHECK(Current(instance, &g) == 0, "left again");
    }
}

// A state saved on the way goes on alike in another instance.
static void TestSaved(void)
{
    static _Alignas(8) uint8_t saved[2][4096];
    static _Alignas(8) uint8_t memory[8192];
    const maniGraphTransitionSource t[2] = {Go(0, 1, 0, 0.5f, &kNever, 1),
                                            Go(1, 2, 1, 0.5f, &kNever, 1)};
    maniGraph g;
    maniGraphInstance* instance = Machine(t, 2, 3, 0, 0, &g);
    maniGraphInstance* other = NULL;
    Update(instance, 0.1f);
    Aim(instance, 2);
    Update(instance, 0.1f);
    size_t size = SavedGraphSize(instance);
    CHECK(size <= sizeof saved[0] &&
              maniGraphInstance_Save(instance, saved[0], size, NULL) == mani_success &&
              maniInitGraphInstance(instance->binding, memory, sizeof memory, &other) ==
                  mani_success &&
              maniGraphInstance_Restore(other, saved[0], size).result == mani_success,
          "saved and restored");
    // Said not to have run, with a transition under way or away from its
    // entry: the next update would begin it in its target over the two.
    size_t started = MANI_GRAPH_STATE_HEADER_SIZE +
                     (size_t)(g.parameterCount + g.nodeCount) * MANI_GRAPH_VALUE_SIZE +
                     4 * (size_t)14;
    for (int k = 0; k < 2; ++k)
    {
        CHECK(maniGraphInstance_Save(instance, saved[1], size, NULL) == mani_success &&
                  maniLoadU32(saved[1] + started) == 1,
              "it has run");
        maniStoreU32(saved[1] + started, 0);
        maniStoreU32(saved[1] + started - 52,
                     k == 0 ? maniLoadU32(saved[1] + started - 52) : MANI_GRAPH_NO_TRANSITION);
        maniFileResult r = maniGraphInstance_Restore(other, saved[1], size);
        CHECK(r.result == mani_errorFormat && r.offset == started, "not run, yet on its way");
    }
    for (int k = 0; k < 12; ++k)
    {
        Update(instance, 0.1f);
        Update(other, 0.1f);
        CHECK(maniGraphInstance_Save(instance, saved[0], size, NULL) == mani_success &&
                  maniGraphInstance_Save(other, saved[1], size, NULL) == mani_success &&
                  memcmp(saved[0], saved[1], size) == 0,
              "the same after");
    }
    CHECK(Current(other, &g) == 2, "in the target");
}

static size_t Built(const maniGraphSource* source, uint8_t* out, size_t capacity)
{
    size_t size = 0;
    maniBuilder* builder = NewBuilder();
    CHECK(maniBuildGraph(builder, source).result == mani_success &&
              maniBuilder_CopyBuilt(builder, out, capacity, &size) == mani_success,
          "built");
    maniDestroyBuilder(builder);
    return size;
}

// The target of a machine in a subgraph reads the outer graph's
// parameter: the bytes of the same graph written flat. And the JSON form
// reads back to those bytes.
static void TestForms(void)
{
    static _Alignas(16) uint8_t files[3][16384];
    static char text[8192];
    static const uint32_t kStates[2] = {1, 2};
    static const uint32_t kMap[1] = {2};
    const maniGraphTransitionSource t[1] = {Go(0, 1, 0, 0.5f, NULL, 0)};
    Parameters();
    maniGraphParameterSource inner[1] = {Parameter("place", maniGraphParameterInt, Int(-1))};
    maniGraphNodeSource nodes[3] = {
        {maniGraphNodeMachine, 2, kStates, .machine = {t, 1, 0, 0, 0, NULL, kGoal}},
        ClipNode(0, 1.0f, maniGraphLoopClip),
        ClipNode(1, 1.0f, maniGraphLoopClip)};
    maniGraphSource sub = {.skeleton = &s_skeleton,
                           .parameters = inner,
                           .clips = kSlots,
                           .nodes = nodes,
                           .parameterCount = 1,
                           .clipCount = CLIPS,
                           .nodeCount = 3};
    maniGraphNodeSource around[1] = {{maniGraphNodeSubgraph, 0, NULL, .subgraph = {&sub, kMap}}};
    maniGraphSource outer = sub;
    outer.parameters = s_parameters;
    outer.parameterCount = 3;
    outer.nodes = around;
    outer.nodeCount = 1;
    maniGraphNodeSource flat[3] = {nodes[0], nodes[1], nodes[2]};
    flat[0].machine.target = kMap;
    maniGraphSource same = outer;
    same.nodes = flat;
    same.nodeCount = 3;
    size_t a = Built(&outer, files[0], sizeof files[0]);
    size_t b = Built(&same, files[1], sizeof files[1]);
    maniGraph g[2];
    CHECK(maniOpenGraph(files[0], a, &g[0]).result == mani_success &&
              maniOpenGraph(files[1], b, &g[1]).result == mani_success &&
              g[0].dataWords == g[1].dataWords &&
              memcmp(g[0].data, g[1].data, 4 * (size_t)g[0].dataWords) == 0,
          "a subgraph's target through its map");
    size_t length = 0;
    size_t size = 0;
    maniBuilder* builder = NewBuilder();
    CHECK(maniWriteGraphJson(builder, &same).result == mani_success &&
              maniBuilder_CopyBuilt(builder, text, sizeof text - 1, &length) == mani_success,
          "written");
    text[length < sizeof text ? length : 0] = '\0';
    CHECK(strstr(text, "\"target\": \"gait\"") != NULL, "by its name");
    CHECK(maniBuildGraphJson(
              builder, text, length,
              &(maniGraphNamedAssets){&s_skeleton, kSlots, NULL, NULL, NULL, CLIPS, 0, 0, 0, NULL})
                      .result == mani_success &&
              maniBuilder_CopyBuilt(builder, files[2], sizeof files[2], &size) == mani_success &&
              size == b && memcmp(files[1], files[2], b) == 0,
          "and read to the same bytes");
    maniDestroyBuilder(builder);
}

// A parameter that is no int or not there, and more states than the table
// has room for; the most states in one line, whose far end is 254 away.
static void TestLimits(void)
{
    static maniGraphNodeSource nodes[MANI_MAX_GRAPH_TARGET_STATES + 2];
    static maniGraphTransitionSource t[MANI_MAX_GRAPH_TARGET_STATES];
    static uint32_t states[MANI_MAX_GRAPH_TARGET_STATES + 1];
    static _Alignas(16) uint8_t file[1u << 18];
    static const uint32_t kBad[3] = {1, 3, MANI_NO_PARAMETER};
    Parameters();
    for (uint32_t k = 0; k <= MANI_MAX_GRAPH_TARGET_STATES; ++k)
    {
        states[k] = 1 + k;
        nodes[1 + k] = ClipNode(0, 1.0f, maniGraphLoopClip);
    }
    for (uint32_t k = 0; k < MANI_MAX_GRAPH_TARGET_STATES; ++k)
    {
        t[k] = Go(k, k + 1, 0, 0.0f, NULL, 0);
    }
    maniGraphSource source = {.skeleton = &s_skeleton,
                              .parameters = s_parameters,
                              .clips = kSlots,
                              .nodes = nodes,
                              .parameterCount = 3,
                              .clipCount = CLIPS,
                              .nodeCount = 3};
    maniBuilder* builder = NewBuilder();
    for (int k = 0; k < 3; ++k)
    {
        nodes[0] = (maniGraphNodeSource){maniGraphNodeMachine, 2, states,
                                         .machine = {t, 1, 0, 0, 0, NULL, &kBad[k]}};
        CHECK(Refused(maniBuildGraph(builder, &source), maniBuildReasonNode, 0),
              "a target that is no int parameter");
    }
    uint32_t most = MANI_MAX_GRAPH_TARGET_STATES;
    nodes[0] = (maniGraphNodeSource){maniGraphNodeMachine, most + 1, states,
                                     .machine = {t, most, 0, 0, 0, NULL, kGoal}};
    source.nodeCount = most + 2;
    CHECK(PastLimit(maniBuildGraph(builder, &source), maniBuildReasonNode, 0),
          "a state past the limit");
    nodes[0] = (maniGraphNodeSource){maniGraphNodeMachine, most, states,
                                     .machine = {t, most - 1, 0, 0, 0, NULL, kGoal}};
    source.nodeCount = most + 1;
    size_t size = 0;
    maniGraph g;
    CHECK(maniBuildGraph(builder, &source).result == mani_success &&
              maniBuilder_CopyBuilt(builder, file, sizeof file, &size) == mani_success &&
              maniOpenGraph(file, size, &g).result == mani_success,
          "a line of the most states");
    maniGraphMachine m = {&g, maniLoadU32(g.nodes + (size_t)most * MANI_GRAPH_NODE_SIZE + 12),
                          most};
    bool right = true;
    for (uint32_t a = 0; a < most; ++a)
    {
        for (uint32_t b = 0; b < most; ++b)
        {
            right = right && maniGraphMachineWay(&m, a, b) == (b >= a ? b - a : MANI_GRAPH_NO_WAY);
        }
    }
    CHECK(right, "every way of the line");
    maniDestroyBuilder(builder);
}

// Each byte of the table changed is refused at its word, as is a target
// that is not an int.
static void TestOpenRefusals(void)
{
    const maniGraphTransitionSource t[3] = {Go(0, 1, 0, 0.0f, NULL, 0), Go(1, 2, 1, 0.0f, NULL, 0),
                                            Go(MANI_GRAPH_ANY_STATE, 1, 2, 0.0f, &kHit, 1)};
    maniGraph g;
    (void)Machine(t, 3, 3, 0, 0, &g);
    uint32_t p = maniGraph_GetOutputNode(&g);
    CHECK(RefusedAtWord(&g, p, 6, 1) && RefusedAtWord(&g, p, 6, 3), "a target not an int");
    // Header 7 words, three transitions 24, a condition 4, three states 12.
    uint32_t table = 7 + 24 + 4 + 12;
    static const uint8_t kWays[12] = {0, 1, 2, MANI_GRAPH_NO_WAY, 0, 1, MANI_GRAPH_NO_WAY, 1, 0};
    for (uint32_t b = 0; b < 12; ++b)
    {
        uint32_t word = DataWord(&g, p, table + b / 4);
        uint32_t shift = 8 * (b % 4);
        CHECK((word >> shift & 0xFFu) == kWays[b], "the table's byte");
        for (uint32_t v = 1; v < 256; ++v)
        {
            uint32_t changed = word ^ v << shift;
            uint64_t at = 0;
            maniFileResult r = Crafted(&g, p, table + b / 4, changed, &at);
            // A wrong number may show first at a state it counts for.
            CHECK(r.result == mani_errorFormat && r.offset >= at + 4 * (uint64_t)table &&
                      r.offset < at + 4 * (uint64_t)(table + 3),
                  "a wrong way refused in the table");
        }
    }
}

int main(void)
{
    Open();
    TestRandomMachines();
    TestWay();
    TestConditions();
    TestChain();
    TestBegin();
    TestNested();
    TestSaved();
    TestForms();
    TestLimits();
    TestOpenRefusals();
    return s_failures == 0 ? 0 : 1;
}
