// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// An instance that goes on from another with other clips. A graph of a
// machine, a one-shot, a spring-like history (an inertialize node) and a
// pose parameter is built twice from one source with two sets of clips.
// Random play is carried from the one to the other and back, along with a
// second line that is rolled back at random: weights,
// states and transitions stay, a clip both hold plays on, the others keep
// their share of the length, and what lasted in a clip left is listed as
// ended. Between two bindings of the same clips the two go on bit for bit.
// Then a one-shot that learns what its new clip has left; the change eased
// by the inertialize node and at once without; the identity without clips,
// over what may and may not differ; and misuse.

#include "graph_inertia.h"
#include "graph_space_fixture.h"

#include "maul-anim/pose.h"

enum
{
    kSlotCount = 5,
    kNodes = 14,
    kParameters = 6
};

// Slots: idle, walk, aim, shot, and one that both sets hold.
static const char* const kNames[kSlotCount] = {"idle", "stroll", "aim", "shot", "shared"};
static const uint32_t kSword[kSlotCount] = {1, 3, 4, 7, 0};
static const uint32_t kBow[kSlotCount] = {5, 6, 3, 8, 0};

// One built, bound graph and an instance of it.
typedef struct Side
{
    _Alignas(32) uint8_t file[16384];
    _Alignas(32) uint8_t bindingMemory[1024];
    _Alignas(32) uint8_t instanceMemory[16384];
    _Alignas(32) uint8_t poseMemory[4096];
    maniGraph graph;
    maniGraphInstance* instance;
    maniPose* pose;
} Side;

static Side s_sides[3];
// Other instances on the bindings of the first two.
static Side s_again[2];
static _Alignas(32) uint8_t s_scratch[65536];
static maniGraphParameterSource s_parameters[kParameters];

static const maniGraphConditionSource kGo[1] = {{maniGraphConditionTrigger, 0, 0, 0, {{0}}, NULL}};

static maniGraphTransitionSource Go(uint32_t from, uint32_t to, uint32_t priority)
{
    return (maniGraphTransitionSource){.from = from,
                                       .to = to,
                                       .priority = priority,
                                       .interruption = maniGraphInterruptionAny,
                                       .duration = 0.4f,
                                       .conditions = kGo,
                                       .conditionCount = 1};
}

// An inertialize node over a one-shot over a machine of three states: the
// idle under an inertialize node of its own, a blend of the walk and the
// shared clip, the aim, played once, under a one-shot of a blend. Both
// shots play forward or back, by the pace.
static maniGraphSource Source(maniGraphNodeSource* nodes, const maniGraphTransitionSource* t)
{
    static const uint32_t kEase[1] = {1};
    static const uint32_t kShot[2] = {2, 3};
    static const uint32_t kStates[3] = {13, 5, 9};
    static const uint32_t kPair[2] = {7, 8};
    static const uint32_t kSwing[2] = {6, 10};
    static const uint32_t kSwings[2] = {12, 11};
    static const uint32_t kIdle[1] = {4};
    static const maniGraphScalar kWeights[2] = {{2, 0.0f}, {MANI_NO_PARAMETER, 0.5f}};
    s_parameters[0] = Parameter("go", maniGraphParameterTrigger, Int(0));
    s_parameters[1] = Parameter("fire", maniGraphParameterTrigger, Int(0));
    s_parameters[2] = Parameter("walk", maniGraphParameterFloat, Float(0.5f));
    s_parameters[3] = Parameter("body", maniGraphParameterPose, Int(0));
    s_parameters[4] = Parameter("pace", maniGraphParameterFloat, Float(1.0f));
    s_parameters[5] = Parameter("swing", maniGraphParameterTrigger, Int(0));
    nodes[0] = (maniGraphNodeSource){
        maniGraphNodeInertialize, 1, kEase,
        .inertialize = {.trigger = MANI_NO_PARAMETER, .duration = {MANI_NO_PARAMETER, 0.0f}}};
    nodes[1] = (maniGraphNodeSource){maniGraphNodeOneShot, 2, kShot,
                                     .oneShot = {1, MANI_NO_PARAMETER, MANI_NO_PARAMETER,
                                                 maniGraphFadeLinear, 0.125f, 0.25f, NULL}};
    nodes[2] = (maniGraphNodeSource){maniGraphNodeMachine, 3, kStates,
                                     .machine = {.transitions = t, .transitionCount = 3}};
    nodes[3] = ClipNode(3, 1.0f, maniGraphLoopClamp);
    nodes[3].clip.speed.parameter = 4;
    nodes[4] = ClipNode(0, 1.0f, maniGraphLoopRepeat);
    nodes[5] = (maniGraphNodeSource){maniGraphNodeBlend, 2, kPair, .blend = {kWeights, 0}};
    nodes[6] = ClipNode(2, 1.0f, maniGraphLoopClamp);
    nodes[7] = ClipNode(1, 1.0f, maniGraphLoopRepeat);
    nodes[8] = ClipNode(4, 1.0f, maniGraphLoopRepeat);
    nodes[9] = (maniGraphNodeSource){maniGraphNodeOneShot, 2, kSwing, .oneShot = nodes[1].oneShot};
    nodes[9].oneShot.fire = 5;
    nodes[10] = (maniGraphNodeSource){maniGraphNodeBlend, 2, kSwings, .blend = {kWeights, 0}};
    nodes[11] = nodes[3];
    nodes[12] = ClipNode(0, 1.0f, maniGraphLoopClamp);
    nodes[12].clip.speed.parameter = 4;
    nodes[13] = nodes[0];
    nodes[13].inputs = kIdle;
    return (maniGraphSource){.skeleton = &s_skeleton,
                             .parameters = s_parameters,
                             .parameterCount = kParameters,
                             .nodes = nodes,
                             .nodeCount = kNodes,
                             .output = 0};
}

static void Build(Side* side, maniGraphSource source, const uint32_t* set)
{
    maniGraphClipSource slots[kSlotCount];
    const maniClip* clips[kSlotCount];
    for (uint32_t k = 0; k < kSlotCount; ++k)
    {
        clips[k] = &s_clips[set[k]];
        slots[k] = (maniGraphClipSource){clips[k], kNames[k], (uint32_t)strlen(kNames[k]), NULL};
    }
    source.clips = slots;
    source.clipCount = kSlotCount;
    maniBuilder* builder = NewBuilder();
    size_t size = 0;
    maniGraphBinding* binding = NULL;
    CHECK(maniBuildGraph(builder, &source).result == mani_success &&
              maniBuilder_CopyBuilt(builder, side->file, sizeof side->file, &size) ==
                  mani_success &&
              maniOpenGraph(side->file, size, &side->graph).result == mani_success &&
              maniBindGraph(&side->graph,
                            &(maniGraphAssets){
                                .skeleton = &s_skeleton, .clips = clips, .clipCount = kSlotCount},
                            side->bindingMemory, sizeof side->bindingMemory, &binding,
                            NULL) == mani_success &&
              maniInitGraphInstance(binding, side->instanceMemory, sizeof side->instanceMemory,
                                    &side->instance) == mani_success &&
              maniGraphBinding_GetScratchSize(binding) <= sizeof s_scratch &&
              maniInitPose(&s_skeleton, side->poseMemory, sizeof side->poseMemory, &side->pose) ==
                  mani_success,
          "a side");
    maniDestroyBuilder(builder);
}

static void Sides(const uint32_t* first, const uint32_t* second)
{
    static maniGraphNodeSource nodes[kNodes];
    static maniGraphTransitionSource t[3];
    for (uint32_t k = 0; k < 3; ++k)
    {
        t[k] = Go(k, (k + 1) % 3, k);
    }
    Build(&s_sides[0], Source(nodes, t), first);
    Build(&s_sides[1], Source(nodes, t), second);
}

static uint32_t Random(uint32_t below)
{
    static uint32_t s_seed = 7;
    s_seed = s_seed * 1664525u + 1013904223u;
    return (s_seed >> 16) % below;
}

static void Evaluate(Side* side)
{
    CHECK(maniGraphInstance_Evaluate(side->instance, s_scratch, sizeof s_scratch, side->pose) ==
              mani_success,
          "evaluated");
}

static float Clip(const Side* side, uint32_t node)
{
    const uint8_t* record = side->graph.nodes + (size_t)node * MANI_GRAPH_NODE_SIZE;
    uint32_t slot = maniLoadU32(side->graph.data + 4 * (size_t)maniLoadU32(record + 12));
    return maniClip_GetDuration(side->instance->binding->clips[slot]);
}

// Every node of the two alike, but the place in a clip of another length.
static bool Alike(const Side* a, const Side* b)
{
    bool alike = true;
    for (uint32_t p = 0; p < maniGraph_GetNodeCount(&a->graph); ++p)
    {
        maniGraphNodeView x;
        maniGraphNodeView y;
        alike = alike && maniGraphInstance_InspectNode(a->instance, p, &x) == mani_success &&
                maniGraphInstance_InspectNode(b->instance, p, &y) == mani_success &&
                x.weight == y.weight && x.current == y.current && x.transition == y.transition &&
                x.progress == y.progress;
        if (alike && x.kind == maniGraphNodeClip)
        {
            alike = fabs(x.time / (double)Clip(a, p) - y.time / (double)Clip(b, p)) < 1e-12 &&
                    y.time <= (double)Clip(b, p);
        }
    }
    return alike;
}

// Clips of three lengths with an event that lasts in each, as Open's have
// none.
static void OpenLasting(void)
{
    static const float kTimes[3][2] = {{0.0f, 1.0f}, {0.0f, 2.0f}, {0.0f, 0.75f}};
    static const float kMove[3][6] = {{0, 1, 0, 1, 1, 0}, {0, 2, 0, 0, 1, 3}, {1, 1, 1, 2, 1, 0}};
    static const maniChannelSource kNone = {NULL, NULL, 0, maniInterpolationLinear};
    static const maniEventSource kEvents[3] = {
        {0.25f, 1, "trail", 5, 0.5f}, {0.5f, 2, "trail", 5, 1.0f}, {0.125f, 3, "aim", 3, 0.5f}};
    static const uint32_t kPlaces[3] = {1, 5, 8};
    maniBuilder* builder = NewBuilder();
    for (int k = 0; k < 3; ++k)
    {
        const maniBoneTrackSource track = {
            0, {kTimes[k], kMove[k], 2, maniInterpolationLinear}, kNone, kNone};
        OpenClip(builder, (int)kPlaces[k],
                 (maniClipSource){.boneTracks = &track, .events = &kEvents[k], .eventCount = 1});
    }
    maniDestroyBuilder(builder);
}

static void Step(Side* side, bool go, bool fire, float walk, float delta)
{
    if (go)
    {
        Set(side->instance, 0, maniGraphParameterTrigger, Int(1));
    }
    if (fire)
    {
        Set(side->instance, 1, maniGraphParameterTrigger, Int(1));
    }
    Set(side->instance, 2, maniGraphParameterFloat, Float(walk));
    Update(side->instance, delta);
}

// The events the change lists: the ends of what lasted in a clip that the
// new graph does not hold, in order.
static bool Ended(const maniGraphEvent* before, uint32_t count, const maniGraphEvent* listed,
                  uint32_t listedCount)
{
    uint32_t next = 0;
    for (uint32_t i = 0; i < count; ++i)
    {
        // Slot 4 is the shared one.
        if (before[i].clip == 4)
        {
            continue;
        }
        const maniGraphEvent* e = &listed[next];
        if (next >= listedCount || e->node != before[i].node || e->event != before[i].event ||
            e->nameHash != before[i].nameHash || e->time != before[i].time ||
            e->kind != maniGraphEventEnd || e->direction != 0)
        {
            return false;
        }
        ++next;
    }
    return next == listedCount;
}

// An instance of its own on the binding of a side.
static void Again(Side* again, const Side* side)
{
    const maniGraphBinding* binding = side->instance->binding;
    CHECK(maniInitGraphInstance(binding, again->instanceMemory, sizeof again->instanceMemory,
                                &again->instance) == mani_success &&
              maniInitPose(&s_skeleton, again->poseMemory, sizeof again->poseMemory,
                           &again->pose) == mani_success,
          "another instance");
}

// Saved and restored into its memory made anew, as a rollback does.
static void RollBack(Side* side)
{
    static uint8_t saved[16384];
    const maniGraphBinding* binding = side->instance->binding;
    size_t size = 0;
    CHECK(maniGraphInstance_Save(side->instance, saved, sizeof saved, &size) == mani_success,
          "saved");
    memset(side->instanceMemory, 0xA5, sizeof side->instanceMemory);
    CHECK(maniInitGraphInstance(binding, side->instanceMemory, sizeof side->instanceMemory,
                                &side->instance) == mani_success &&
              maniGraphInstance_Restore(side->instance, saved, size).result == mani_success,
          "and restored");
}

static bool SameState(const Side* a, const Side* b)
{
    static uint8_t saved[2][16384];
    size_t sizes[2] = {0, 1};
    return maniGraphInstance_Save(a->instance, saved[0], sizeof saved[0], &sizes[0]) ==
               mani_success &&
           maniGraphInstance_Save(b->instance, saved[1], sizeof saved[1], &sizes[1]) ==
               mani_success &&
           sizes[0] == sizes[1] && memcmp(saved[0], saved[1], sizes[0]) == 0;
}

// Whether every inertialize node the last update gave no weight holds no
// request, no easing and no output.
static bool IdleHoldNothing(const Side* side)
{
    bool nothing = true;
    for (uint32_t p = 0; p < maniGraph_GetNodeCount(&side->graph); ++p)
    {
        const uint32_t place = maniGraph_GetNodeSourcePlace(&side->graph, p);
        const uint32_t* block =
            place == 0 || place == 13 ? maniGraphNodeBlock(side->instance, p) : NULL;
        maniGraphNodeView view;
        CHECK(maniGraphInstance_InspectNode(side->instance, p, &view) == mani_success, "a node");
        nothing = nothing && (block == NULL || view.weight > 0.0f ||
                              (block[maniGraphInertiaFlags] == 0 &&
                               maniGraphInertiaGet(block, maniGraphInertiaPending) == HUGE_VALF));
    }
    return nothing;
}

// Two lines of play, the second rolled back at random moments, most often
// just before the clips change: they stay the same bit for bit.
static void TestRandomPlay(void)
{
    Sides(kSword, kBow);
    CHECK(maniGraph_GetIdentity(&s_sides[0].graph) != maniGraph_GetIdentity(&s_sides[1].graph) &&
              maniGraph_GetStructureIdentity(&s_sides[0].graph) ==
                  maniGraph_GetStructureIdentity(&s_sides[1].graph),
          "two graphs of one structure");
    uint32_t at = 0;
    bool alike = true;
    bool ended = true;
    bool shared = true;
    bool same = true;
    bool held = true;
    uint32_t ends = 0;
    for (uint32_t k = 0; k < 2; ++k)
    {
        Again(&s_again[k], &s_sides[k]);
    }
    for (uint32_t round = 0; round < 6000; ++round)
    {
        Side* const lines[2] = {&s_sides[at], &s_again[at]};
        const bool go = Random(8) == 0;
        const bool fire = Random(12) == 0;
        const bool swing = Random(6) == 0;
        const bool evaluated = Random(3) == 0;
        const float walk = (float)Random(5) / 4.0f;
        const float pace = Random(3) == 0 ? -1.0f : 1.0f;
        const float delta = (float)Random(12) / 64.0f;
        for (uint32_t k = 0; k < 2; ++k)
        {
            Set(lines[k]->instance, 4, maniGraphParameterFloat, Float(pace));
            if (swing)
            {
                Set(lines[k]->instance, 5, maniGraphParameterTrigger, Int(1));
            }
            Step(lines[k], go, fire, walk, delta);
            if (evaluated)
            {
                Evaluate(lines[k]);
            }
        }
        same = same && SameState(lines[0], lines[1]);
        held = held && IdleHoldNothing(lines[0]);
        if (Random(6) != 0)
        {
            continue;
        }
        Side* const next[2] = {&s_sides[1 - at], &s_again[1 - at]};
        const float seconds = Random(2) == 0 ? 0.25f : 0.0f;
        maniGraphEvent before[16];
        maniGraphEvent listed[2][16];
        uint32_t count = 0;
        uint32_t counts[2] = {0, 0};
        CHECK(maniGraphInstance_GetLastingEvents(lines[0]->instance, before, 16, &count) ==
                      mani_success &&
                  count <= 16,
              "what lasts before");
        if (Random(4) != 0)
        {
            RollBack(lines[1]);
        }
        for (uint32_t k = 0; k < 2; ++k)
        {
            CHECK(maniGraphInstance_Continue(next[k]->instance, lines[k]->instance, seconds,
                                             listed[k], 16, &counts[k]) == mani_success &&
                      counts[k] <= 16,
                  "goes on");
        }
        same = same && SameState(next[0], next[1]) && counts[0] == counts[1] &&
               memcmp(listed[0], listed[1], counts[0] * sizeof listed[0][0]) == 0;
        alike = alike && Alike(lines[0], next[0]);
        ended = ended && Ended(before, count, listed[0], counts[0]);
        ends += counts[0];
        uint32_t lasting = 0;
        CHECK(maniGraphInstance_GetLastingEvents(next[0]->instance, NULL, 0, &lasting) ==
                  mani_success,
              "what lasts");
        shared = shared && lasting == count - counts[0];
        at = 1 - at;
    }
    CHECK(same, "rolled back across a change, the same bit for bit");
    CHECK(held, "an inertialize node without weight holds nothing after an update");
    CHECK(alike, "weights, states and shares as they were");
    CHECK(ended && ends > 100, "what lasted in a clip left has ended");
    CHECK(shared, "what lasts in a clip both hold goes on");
}

// Two bindings of one set: the instance that went on and the one it left
// play the same bits, histories and pose parameter with them.
static void TestSameClips(void)
{
    static uint8_t saved[2][16384];
    Sides(kSword, kSword);
    Side* a = &s_sides[0];
    Side* b = &s_sides[1];
    maniPose_SetLocal(a->pose, 1,
                      (maniTransform){{1.0f, 2.0f, 3.0f}, {0.0f, 0.6f, 0.0f, 0.8f}, {1, 1, 1}});
    CHECK(maniGraphInstance_SetPose(a->instance, 3, a->pose) == mani_success, "the pose set");
    for (uint32_t k = 0; k < 20; ++k)
    {
        Step(a, k % 7 == 3, k % 9 == 2, 0.75f, 0.06f);
        Evaluate(a);
    }
    uint32_t count = 1;
    CHECK(maniGraphInstance_Continue(b->instance, a->instance, 0.0f, NULL, 0, &count) ==
                  mani_success &&
              count == 0,
          "nothing ends");
    bool same = true;
    for (uint32_t k = 0; k < 40; ++k)
    {
        size_t size = 0;
        size_t otherSize = 0;
        same =
            same &&
            maniGraphInstance_Save(a->instance, saved[0], sizeof saved[0], &size) == mani_success &&
            maniGraphInstance_Save(b->instance, saved[1], sizeof saved[1], &otherSize) ==
                mani_success &&
            size == otherSize && memcmp(saved[0], saved[1], size) == 0;
        for (uint32_t s = 0; s < 2; ++s)
        {
            Step(&s_sides[s], k % 11 == 5, k % 13 == 4, 0.25f, 0.05f);
            Evaluate(&s_sides[s]);
        }
        for (uint32_t bone = 0; bone < 3; ++bone)
        {
            maniTransform x = maniPose_GetLocal(a->pose, bone);
            maniTransform y = maniPose_GetLocal(b->pose, bone);
            same = same && memcmp(&x, &y, sizeof x) == 0;
        }
    }
    CHECK(same, "bit for bit");
}

// The weight of the clip node at a place in the source.
static float WeightAt(const Side* side, uint32_t place)
{
    float weight = -1.0f;
    for (uint32_t p = 0; p < maniGraph_GetNodeCount(&side->graph); ++p)
    {
        maniGraphNodeView view;
        CHECK(maniGraphInstance_InspectNode(side->instance, p, &view) == mani_success, "a node");
        weight = maniGraph_GetNodeSourcePlace(&side->graph, p) == place ? view.weight : weight;
    }
    return weight;
}

static float ShotWeight(const Side* side)
{
    return WeightAt(side, 3);
}

// A shot of a second at 0.6875 has 0.3125 seconds left, more than its fade
// of 0.25, and plays on. In a clip of 0.75 seconds the same share leaves
// 0.234, so it fades from the first update after the change: one update of
// the same length more is one quarter of the fade.
static void TestShot(void)
{
    Sides(kSword, kBow);
    Side* a = &s_sides[0];
    Side* b = &s_sides[1];
    Step(a, false, true, 0.5f, 0.0f);
    Step(a, false, false, 0.5f, 0.6875f);
    Side* late = &s_sides[2];
    static maniGraphNodeSource nodes[kNodes];
    static maniGraphTransitionSource t[3];
    for (uint32_t k = 0; k < 3; ++k)
    {
        t[k] = Go(k, (k + 1) % 3, k);
    }
    // The bow's shot played alone to the same place, as a measure.
    Build(late, Source(nodes, t), kBow);
    Step(late, false, true, 0.5f, 0.0f);
    Step(late, false, false, 0.5f, 0.6875f * 0.75f);
    CHECK(maniGraphInstance_Continue(b->instance, a->instance, 0.0f, NULL, 0, NULL) == mani_success,
          "goes on");
    bool same = true;
    float last = 1.0f;
    for (uint32_t k = 0; k < 4; ++k)
    {
        Step(b, false, false, 0.5f, 0.0625f);
        Step(late, false, false, 0.5f, 0.0625f);
        same = same && ShotWeight(b) == ShotWeight(late);
        last = ShotWeight(b);
    }
    CHECK(same && last < 0.5f, "fades as the new clip played by itself");
    Step(a, false, false, 0.5f, 0.0625f);
    CHECK(ShotWeight(a) == 1.0f, "the old one still plays whole");
}

// A shot of two clips of a second, both 0.3 seconds from their ends, goes on
// in one of two seconds and one of 0.75: it fades at once where the shorter
// leads, and not where the longer does.
static void TestShotOfTwo(bool longer)
{
    Sides(kSword, kBow);
    Side* a = &s_sides[0];
    Side* b = &s_sides[1];
    const float walk = longer ? 1.0f : 0.25f;
    Step(a, true, false, walk, 0.5f);
    Step(a, true, false, walk, 0.5f);
    Set(a->instance, 5, maniGraphParameterTrigger, Int(1));
    Step(a, false, false, walk, 0.5f);
    Step(a, false, false, walk, 0.7f);
    float whole = WeightAt(a, 12);
    CHECK(whole > 0.0f && (longer ? WeightAt(a, 11) < whole : WeightAt(a, 11) > whole),
          "the shot plays, led by one");
    CHECK(maniGraphInstance_Continue(b->instance, a->instance, 0.0f, NULL, 0, NULL) == mani_success,
          "goes on");
    Step(b, false, false, walk, 0.03f);
    Step(b, false, false, walk, 0.03f);
    CHECK(longer ? WeightAt(b, 12) == whole : WeightAt(b, 12) < whole, "by the one that leads");
}

// A shot that plays back, 0.3 seconds from its start, has 0.225 left in a
// clip of 0.75 and fades at once; the saved state says that it plays back.
static void TestShotBack(void)
{
    Sides(kSword, kBow);
    Side* a = &s_sides[0];
    Side* b = &s_sides[1];
    Step(a, false, true, 0.5f, 0.0f);
    Step(a, false, false, 0.5f, 0.5f);
    Set(a->instance, 4, maniGraphParameterFloat, Float(-1.0f));
    Step(a, false, false, 0.5f, 0.2f);
    CHECK(ShotWeight(a) == 1.0f, "the shot plays whole");
    RollBack(a);
    CHECK(maniGraphInstance_Continue(b->instance, a->instance, 0.0f, NULL, 0, NULL) == mani_success,
          "goes on");
    Step(b, false, false, 0.5f, 0.03f);
    Step(b, false, false, 0.5f, 0.03f);
    CHECK(ShotWeight(b) < 1.0f, "toward its start");
}

static double Apart(const maniPose* a, const maniPose* b)
{
    double most = 0.0;
    for (uint32_t bone = 0; bone < 3; ++bone)
    {
        maniTransform x = maniPose_GetLocal(a, bone);
        maniTransform y = maniPose_GetLocal(b, bone);
        most = fmax(most, fabs((double)(x.translation.x - y.translation.x)) +
                              fabs((double)(x.translation.y - y.translation.y)) +
                              fabs((double)(x.translation.z - y.translation.z)));
    }
    return most;
}

// The bow's idle stands elsewhere: the pose jumps there at once, or stays
// where it was at first and comes there by the end of the easing.
static void TestEased(void)
{
    for (uint32_t eased = 0; eased < 2; ++eased)
    {
        Sides(kSword, kBow);
        Side* a = &s_sides[0];
        Side* b = &s_sides[1];
        static Side* const plain = &s_sides[2];
        static maniGraphNodeSource nodes[kNodes];
        static maniGraphTransitionSource t[3];
        for (uint32_t k = 0; k < 3; ++k)
        {
            t[k] = Go(k, (k + 1) % 3, k);
        }
        Build(plain, Source(nodes, t), kBow);
        Update(a->instance, 0.5f);
        Evaluate(a);
        Update(a->instance, 0.0f);
        Evaluate(a);
        CHECK(maniGraphInstance_Continue(b->instance, a->instance, eased == 1 ? 0.5f : 0.0f, NULL,
                                         0, NULL) == mani_success &&
                  maniGraphInstance_Continue(plain->instance, a->instance, 0.0f, NULL, 0, NULL) ==
                      mani_success,
              "goes on");
        Update(b->instance, 0.0f);
        Evaluate(b);
        double first = Apart(a->pose, b->pose);
        CHECK(eased == 1 ? first < 1e-5 : first > 0.5, "stays at first, or jumps");
        Update(plain->instance, 0.0f);
        for (uint32_t k = 0; k < 12; ++k)
        {
            Update(b->instance, 0.05f);
            Evaluate(b);
            Update(plain->instance, 0.05f);
            Evaluate(plain);
        }
        CHECK(Apart(plain->pose, b->pose) < 1e-6, "and comes to where the new clip is");
    }
}

// The idle has an inertialize node of its own, which does not play while
// the clips change in another state, or is left by the first update after:
// two seconds later, chosen again, it eases nothing.
static void TestChosenAgain(bool plays)
{
    static maniGraphNodeSource nodes[kNodes];
    static maniGraphTransitionSource t[3];
    for (uint32_t k = 0; k < 3; ++k)
    {
        t[k] = Go(k, (k + 1) % 3, k);
    }
    // Entered where it was left: a state begun anew has nothing to ease.
    t[2].entry = maniGraphEntryKeep;
    t[0].duration = plays ? 0.0f : t[0].duration;
    Side* a = &s_sides[0];
    Side* const on[2] = {&s_sides[1], &s_sides[2]};
    Build(a, Source(nodes, t), kSword);
    Build(on[0], Source(nodes, t), kBow);
    Build(on[1], Source(nodes, t), kBow);
    for (uint32_t k = 0; k < 30; ++k)
    {
        Step(a, k == 10 && !plays, false, 0.5f, 0.05f);
        Evaluate(a);
    }
    double most = 0.0;
    for (uint32_t k = 0; k < 2; ++k)
    {
        CHECK(maniGraphInstance_Continue(on[k]->instance, a->instance, k == 0 ? 0.5f : 0.0f, NULL,
                                         0, NULL) == mani_success,
              "goes on");
    }
    for (uint32_t k = 0; k < 80; ++k)
    {
        for (uint32_t s = 0; s < 2; ++s)
        {
            Step(on[s], k == 20 || k == 40 || (k == 0 && plays), false, 0.5f, 0.05f);
            Evaluate(on[s]);
        }
        most = k > 12 ? fmax(most, Apart(on[0]->pose, on[1]->pose)) : most;
    }
    CHECK(most < 1e-5, "the old clip's pose does not show");
}

// Chosen by the very next update, the idle's own node, which did not play,
// eases nothing either, while the one above eases.
static void TestChosenNext(void)
{
    Sides(kSword, kBow);
    static maniGraphNodeSource nodes[kNodes];
    static maniGraphTransitionSource t[3];
    for (uint32_t k = 0; k < 3; ++k)
    {
        t[k] = Go(k, (k + 1) % 3, k);
        t[k].entry = maniGraphEntryKeep;
        t[k].duration = 0.0f;
    }
    Side* a = &s_sides[0];
    Side* b = &s_sides[1];
    Build(a, Source(nodes, t), kSword);
    Build(b, Source(nodes, t), kBow);
    for (uint32_t k = 0; k < 40; ++k)
    {
        Step(a, k == 10 || k == 25, false, 0.5f, 0.05f);
        Evaluate(a);
    }
    CHECK(maniGraphInstance_Continue(b->instance, a->instance, 0.5f, NULL, 0, NULL) == mani_success,
          "goes on");
    Step(b, true, false, 0.5f, 0.05f);
    Evaluate(b);
    uint32_t easing = 0;
    for (uint32_t p = 0; p < maniGraph_GetNodeCount(&b->graph); ++p)
    {
        uint32_t place = maniGraph_GetNodeSourcePlace(&b->graph, p);
        const uint32_t* block =
            place == 0 || place == 13 ? maniGraphNodeBlock(b->instance, p) : NULL;
        bool active = block != NULL && (block[maniGraphInertiaFlags] & maniGraphInertiaActive) != 0;
        easing += active ? 1u + place : 0u;
    }
    CHECK(easing == 1 && WeightAt(b, 13) > 0.0f, "the one above alone");
}

// What the identity without clips leaves out, and what it does not.
static void TestStructure(void)
{
    maniGraphNodeSource nodes[kNodes];
    maniGraphTransitionSource t[3] = {Go(0, 1, 0), Go(1, 2, 1), Go(2, 0, 2)};
    maniGraphSource source = Source(nodes, t);
    Side* a = &s_sides[0];
    Side* b = &s_sides[1];
    Build(a, source, kSword);
    uint64_t structure = maniGraph_GetStructureIdentity(&a->graph);
    CHECK(structure != 0 && structure != maniGraph_GetIdentity(&a->graph) &&
              maniGraph_GetStructureIdentity(NULL) == 0,
          "an identity of its own");
    for (uint32_t k = 0; k < 6; ++k)
    {
        maniGraphNodeSource changed[kNodes];
        maniGraphTransitionSource times[3] = {t[0], t[1], t[2]};
        maniGraphSource other = Source(changed, times);
        times[1].duration = k == 0 ? 0.5f : times[1].duration;
        times[0].to = k == 1 ? 2 : times[0].to;
        changed[7].clip.speed.value = k == 2 ? 2.0f : 1.0f;
        s_parameters[0].name = k == 3 ? "do" : "go";
        s_parameters[2].defaultValue = Float(k == 4 ? 0.75f : 0.5f);
        changed[8].clip.clip = k == 5 ? 1 : 4;
        Build(b, other, kBow);
        CHECK(maniGraph_GetStructureIdentity(&b->graph) != structure &&
                  maniGraphInstance_Continue(b->instance, a->instance, 0.0f, NULL, 0, NULL) ==
                      mani_errorInvalid,
              "more than the clips differs");
    }
    s_parameters[0].name = "go";
}

// A crafted file whose identity without clips is another's: what the state
// is copied by differs, and it is refused.
static void TestCrafted(void)
{
    Sides(kSword, kBow);
    const Side* a = &s_sides[0];
    maniGraphInstance* b = s_sides[1].instance;
    maniGraphBinding* bound = (maniGraphBinding*)s_sides[1].bindingMemory;
    CHECK(b->binding == bound, "the binding begins its memory");
    uint32_t* const kCounts[5] = {&bound->graph.parameterCount, &bound->graph.nodeCount,
                                  &bound->graph.syncGroupCount, &bound->graph.machineWords,
                                  &bound->graph.skeletonBoneCount};
    for (uint32_t k = 0; k < 5; ++k)
    {
        *kCounts[k] += 1;
        CHECK(maniGraphInstance_Continue(b, a->instance, 0.0f, NULL, 0, NULL) == mani_errorInvalid,
              "one more of something");
        *kCounts[k] -= 1;
    }
    CHECK(maniGraphInstance_Continue(b, a->instance, 0.0f, NULL, 0, NULL) == mani_success,
          "and as it was");
}

static void TestMisuse(void)
{
    static uint8_t saved[2][16384];
    Sides(kSword, kBow);
    Side* a = &s_sides[0];
    Side* b = &s_sides[1];
    Step(a, true, true, 0.5f, 0.3f);
    size_t size = 0;
    CHECK(maniGraphInstance_Save(b->instance, saved[0], sizeof saved[0], &size) == mani_success,
          "saved");
    uint32_t count = 77;
    static const float kSeconds[3] = {-0.1f, NAN, INFINITY};
    for (uint32_t k = 0; k < 3; ++k)
    {
        CHECK(maniGraphInstance_Continue(b->instance, a->instance, kSeconds[k], NULL, 0, &count) ==
                  mani_errorInvalid,
              "seconds below 0 or not finite");
    }
    CHECK(maniGraphInstance_Continue(NULL, a->instance, 0.0f, NULL, 0, &count) ==
                  mani_errorInvalid &&
              maniGraphInstance_Continue(b->instance, NULL, 0.0f, NULL, 0, &count) ==
                  mani_errorInvalid &&
              maniGraphInstance_Continue(b->instance, b->instance, 0.0f, NULL, 0, &count) ==
                  mani_errorInvalid &&
              maniGraphInstance_Continue(b->instance, a->instance, 0.0f, NULL, 1, &count) ==
                  mani_errorInvalid,
          "NULLs, one and the same, a capacity without a buffer");
    CHECK(count == 77 &&
              maniGraphInstance_Save(b->instance, saved[1], sizeof saved[1], NULL) ==
                  mani_success &&
              memcmp(saved[0], saved[1], size) == 0,
          "nothing changed");
}

int main(void)
{
    Open();
    OpenLasting();
    TestRandomPlay();
    TestSameClips();
    TestShot();
    TestShotOfTwo(true);
    TestShotOfTwo(false);
    TestShotBack();
    TestEased();
    TestChosenAgain(false);
    TestChosenAgain(true);
    TestChosenNext();
    TestStructure();
    TestCrafted();
    TestMisuse();
    return s_failures == 0 ? 0 : 1;
}
