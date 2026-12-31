// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Clip events that last, played through a graph: two clips under a blend
// whose weights come and go, one of them sought, over random steps either
// way and across many loops. What an update lists must be, in its order,
// what a clock written here gives: it carries each clip's playhead on in
// ticks of 1/64 second, and at every tick asks of each event's
// occurrences in time (one a loop) which the playhead is in. Times and
// steps are multiples of a tick, so the playheads are exact. The same rule
// says what lasts for a motion matching node that jumps between a looping
// and a clamped entry and is chosen or not. A follower of a sync group
// lists none, one asked for its events keeps them while time stands; an
// event at the end of a clip is not heard at the beginning; and a
// playhead outside its clip is refused in a saved state.

#include "graph_match_fixture.h"

#define REPEATING 1u
#define HELD      5u
#define EVENTS    10u
#define TICKS     64
#define ROOM      4096u

// In the repeating clip of a second: a moment; two that meet at 0.5; one
// over the loop's seam; one as long as the clip; a short one; one that
// ends with the clip; one that starts at its end; a moment at either end.
static const maniEventSource kRepeating[EVENTS] = {
    {0.5f, 1, "moment", 6, 0.0f},   {0.25f, 2, "first", 5, 0.25f},
    {0.5f, 3, "second", 6, 0.25f},  {0.75f, 4, "seam", 4, 0.5f},
    {0.125f, 5, "all", 3, 1.0f},    {0.625f, 6, "short", 5, 0.015625f},
    {0.875f, 7, "tail", 4, 0.125f}, {1.0f, 8, "late", 4, 0.25f},
    {0.0f, 9, "open", 4, 0.0f},     {1.0f, 10, "close", 5, 0.0f},
};
// In the clip of two seconds, played once.
static const maniEventSource kOnce[EVENTS] = {
    {0.0f, 1, "moment", 6, 0.0f}, {0.0f, 2, "whole", 5, 2.0f},   {0.5f, 3, "blow", 4, 1.0f},
    {1.5f, 4, "past", 4, 1.0f},   {2.0f, 5, "never", 5, 1.0f},   {1.0f, 6, "short", 5, 0.015625f},
    {1.5f, 7, "tail", 4, 0.5f},   {0.25f, 8, "early", 5, 0.25f}, {1.5f, 9, "hit", 3, 0.0f},
    {2.0f, 10, "close", 5, 0.0f},
};

static maniGraphEvent s_events[ROOM];
static uint64_t s_random = 0x243F6A8885A308D3ull;

static uint32_t Random(uint32_t below)
{
    s_random ^= s_random << 13;
    s_random ^= s_random >> 7;
    s_random ^= s_random << 17;
    return (uint32_t)(s_random >> 33) % below;
}

static void OpenLasting(void)
{
    static const float kOne[2] = {0.0f, 1.0f};
    static const float kTwo[2] = {0.0f, 2.0f};
    static const float kMove[6] = {0, 1, 0, 1, 1, 0};
    static const maniChannelSource kNone = {NULL, NULL, 0, maniInterpolationLinear};
    const maniBoneTrackSource one = {0, {kOne, kMove, 2, maniInterpolationLinear}, kNone, kNone};
    const maniBoneTrackSource two = {0, {kTwo, kMove, 2, maniInterpolationLinear}, kNone, kNone};
    maniBuilder* builder = NewBuilder();
    OpenClip(builder, REPEATING,
             (maniClipSource){.boneTracks = &one, .events = kRepeating, .eventCount = EVENTS});
    OpenClip(builder, HELD,
             (maniClipSource){.boneTracks = &two, .events = kOnce, .eventCount = EVENTS});
    // The matching database's looping entry: the walk with its travel.
    static const maniRootMotionSource kHips = {0, maniRootAxisX, 0, 0, 0, 0, 0};
    OpenClip(
        builder, 0,
        (maniClipSource){
            .boneTracks = &one, .events = kRepeating, .eventCount = EVENTS, .rootMotion = &kHips});
    maniDestroyBuilder(builder);
}

// A blend of the repeating clip under a seek to 0.375 and of the other,
// held at its end; parameters: the seek's trigger, the two weights.
static maniGraphInstance* MakeLasting(maniGraph* g)
{
    static const uint32_t kBlend[2] = {1, 3};
    static const uint32_t kSeek[1] = {2};
    maniGraphParameterSource parameters[3] = {
        Parameter("go", maniGraphParameterTrigger, Int(0)),
        Parameter("a", maniGraphParameterFloat, Float(1.0f)),
        Parameter("b", maniGraphParameterFloat, Float(1.0f)),
    };
    maniGraphScalar weights[2] = {{1, 0.0f}, {2, 0.0f}};
    maniGraphNodeSource nodes[4] = {
        {maniGraphNodeBlend, 2, kBlend, .blend = {weights, 1}},
        {maniGraphNodeSeek, 1, kSeek, .seek = {0, LITERAL(0.375f)}},
        ClipNode(REPEATING, 1.0f, maniGraphLoopRepeat),
        ClipNode(HELD, 1.0f, maniGraphLoopClamp),
    };
    return Make((maniGraphSource){.parameters = parameters,
                                  .parameterCount = 3,
                                  .nodes = nodes,
                                  .nodeCount = 4,
                                  .output = 0},
                g);
}

#define NEVER INT32_MIN

// The occurrence of an event a playhead is in, by the loop it began in
// counted from the playhead's own; NEVER for none. An occurrence is a
// stretch of time, past its start and to its end; one that is over as
// the loop before ends is over there. half: twice the playhead's ticks, so
// that it may be between two; ticks: the clip's.
static int32_t In(const maniEventSource* e, bool repeats, int32_t ticks, int32_t half)
{
    int32_t start = (int32_t)(e->time * (2.0f * TICKS));
    int32_t lasts = (int32_t)(e->duration * (2.0f * TICKS));
    for (int32_t loop = 0; lasts > 0 && loop >= (repeats ? -1 : 0); --loop)
    {
        int32_t from = start + loop * 2 * ticks;
        if (from < half && half <= from + lasts && from + lasts > 0 && half < 2 * ticks)
        {
            return loop;
        }
        // At the very end of a loop only what goes on in the next is on.
        if (half == 2 * ticks && repeats && from < half && from + lasts > half)
        {
            return loop;
        }
    }
    return NEVER;
}

static bool Lasts(const maniEventSource* e, bool repeats, double d, double at)
{
    return In(e, repeats, (int32_t)(d * TICKS), (int32_t)(at * (2.0 * TICKS))) != NEVER;
}

// The index in the source of an event of the opened clip, by its payload.
static uint32_t Source(uint32_t payload)
{
    CHECK(payload >= 1 && payload <= EVENTS, "a payload of the source");
    return (payload - 1u) % EVENTS;
}

typedef struct Heard
{
    bool on[2][EVENTS];
    // The playheads in ticks.
    int32_t at[2];
    bool heard[2];
} Heard;

static void Look(const maniGraphInstance* instance, const maniGraph* g, Heard* p)
{
    for (uint32_t n = 0; n < maniGraph_GetNodeCount(g); ++n)
    {
        maniGraphNodeView v;
        CHECK(maniGraphInstance_InspectNode(instance, n, &v) == mani_success, "a node");
        if (v.kind == maniGraphNodeClip)
        {
            uint32_t c = maniGraph_GetNodeSourcePlace(g, n) == 2 ? 0 : 1;
            p->at[c] = (int32_t)(v.time * TICKS);
            p->heard[c] = v.weight > MANI_GRAPH_EVENT_THRESHOLD;
        }
    }
}

// What an update should list of a clip: groups in order, any order within
// one (the same moment, the same kind).
typedef struct Expected
{
    uint32_t group;
    uint32_t event;
    maniGraphEventKind kind;
    int32_t direction;
    int32_t at;
} Expected;

typedef struct Script
{
    Expected list[ROOM];
    uint32_t count;
    // The places come by so far; each has four groups.
    uint32_t places;
} Script;

static Script s_script;

// Put into the place's group of a rank, behind what is in it.
static void Say(uint32_t rank, uint32_t event, maniGraphEventKind kind, int32_t direction,
                int32_t at)
{
    CHECK(s_script.count < ROOM, "room for the script");
    uint32_t group = 4 * s_script.places + rank;
    uint32_t k = s_script.count++;
    for (; k > 0 && s_script.list[k - 1].group > group; --k)
    {
        s_script.list[k] = s_script.list[k - 1];
    }
    s_script.list[k] = (Expected){group, event, kind, direction, at};
}

typedef struct Clock
{
    const maniEventSource* events;
    bool repeats;
    int32_t ticks;
    int32_t at;
} Clock;

// The playhead goes from one half tick to the next at a place of the clip:
// an occurrence exchanged for the next of the same event ends first, then
// what begins, the moments when it leaves the place, then what ends; coming
// to a place and leaving it are one place.
static void Pass(const Clock* c, int32_t from, int32_t to, int32_t place, bool leaves,
                 int32_t direction)
{
    for (uint32_t rank = 0; rank < 4; ++rank)
    {
        for (uint32_t k = 0; k < EVENTS; ++k)
        {
            int32_t before = In(&c->events[k], c->repeats, c->ticks, from);
            int32_t after = In(&c->events[k], c->repeats, c->ticks, to);
            bool changes = before != after;
            if (rank == 0 && changes && before != NEVER && after != NEVER)
            {
                Say(rank, k, maniGraphEventEnd, direction, place);
            }
            if (rank == 1 && changes && after != NEVER)
            {
                Say(rank, k, maniGraphEventBegin, direction, place);
            }
            if (rank == 2 && leaves && c->events[k].duration == 0.0f &&
                (int32_t)(c->events[k].time * TICKS) == place)
            {
                Say(rank, k, maniGraphEventPassed, direction, place);
            }
            if (rank == 3 && changes && before != NEVER && after == NEVER)
            {
                Say(rank, k, maniGraphEventEnd, direction, place);
            }
        }
    }
}

// The clock carried on by a number of ticks, either way.
static void Run(Clock* c, int32_t steps)
{
    int32_t direction = steps < 0 ? -1 : 1;
    for (int32_t k = 0; k < steps * direction; ++k)
    {
        int32_t end = direction > 0 ? c->ticks : 0;
        if (c->at == end && !c->repeats)
        {
            return;
        }
        if (c->at == end)
        {
            c->at = c->ticks - end;
            ++s_script.places;
        }
        int32_t half = 2 * c->at;
        Pass(c, half, half + direction, c->at, true, direction);
        c->at += direction;
        ++s_script.places;
        Pass(c, half + direction, half + 2 * direction, c->at, false, direction);
        if (c->at == c->ticks && c->repeats && direction > 0)
        {
            c->at = 0;
            ++s_script.places;
        }
    }
}

// What lasts at one playhead and not at another, told without a direction.
static void Cut(const Clock* c, const int32_t* at, const int32_t* other, maniGraphEventKind kind)
{
    for (uint32_t k = 0; k < EVENTS; ++k)
    {
        if (In(&c->events[k], c->repeats, c->ticks, 2 * *at) != NEVER &&
            (other == NULL || In(&c->events[k], c->repeats, c->ticks, 2 * *other) == NEVER))
        {
            Say(0, k, kind, 0, *at);
        }
    }
    ++s_script.places;
}

// A clip's part of an update: heard or not before and after, sought or
// carried on by steps.
static void Play(const maniEventSource* events, bool repeats, int32_t ticks, int32_t at,
                 bool before, bool after, const int32_t* sought, int32_t steps)
{
    s_script.count = 0;
    s_script.places = 0;
    Clock c = {events, repeats, ticks, at};
    const int32_t* from = sought != NULL ? sought : &at;
    if (before)
    {
        Cut(&c, &at, after ? from : NULL, maniGraphEventEnd);
    }
    if (after)
    {
        Cut(&c, from, before ? &at : NULL, maniGraphEventBegin);
        Run(&c, sought != NULL ? 0 : steps);
    }
}

// The update's events of a clip against the script, in order.
static bool Follows(uint32_t clip, uint32_t count)
{
    static bool taken[ROOM];
    memset(taken, 0, sizeof taken);
    uint32_t next = 0;
    for (uint32_t i = 0; i < count; ++i)
    {
        const maniGraphEvent* e = &s_events[i];
        if (e->clip != clip)
        {
            continue;
        }
        while (next < s_script.count && taken[next])
        {
            ++next;
        }
        uint32_t found = ROOM;
        for (uint32_t k = next; k < s_script.count && found == ROOM &&
                                s_script.list[k].group == s_script.list[next].group;
             ++k)
        {
            const Expected* w = &s_script.list[k];
            found = !taken[k] && w->event == Source((uint32_t)e->payload) && w->kind == e->kind &&
                            w->direction == e->direction && (float)w->at == e->time * (float)TICKS
                        ? k
                        : ROOM;
        }
        if (found == ROOM)
        {
            return false;
        }
        taken[found] = true;
    }
    while (next < s_script.count && taken[next])
    {
        ++next;
    }
    return next == s_script.count;
}

// An event's payload, name and place are its clip's.
static void Whose(uint32_t count)
{
    bool right = true;
    for (uint32_t i = 0; i < count; ++i)
    {
        const maniGraphEvent* e = &s_events[i];
        maniClipEvent held = maniClip_GetEvent(&s_clips[e->clip], e->event);
        right = right && held.payload == e->payload && held.nameHash == e->nameHash;
    }
    CHECK(right, "an event's payload and name");
}

// Whether the instance answers the set for what lasts now.
static bool Answers(const maniGraphInstance* instance, const Heard* p)
{
    uint32_t count = 0;
    bool same =
        maniGraphInstance_GetLastingEvents(instance, s_events, ROOM, &count) == mani_success &&
        count <= 2 * EVENTS;
    uint32_t expected = 0;
    for (uint32_t c = 0; c < 2; ++c)
    {
        for (uint32_t k = 0; k < EVENTS; ++k)
        {
            expected += p->on[c][k] ? 1u : 0u;
        }
    }
    for (uint32_t i = 0; same && i < count; ++i)
    {
        const maniGraphEvent* e = &s_events[i];
        same = p->on[e->clip == REPEATING ? 0 : 1][Source((uint32_t)e->payload)] &&
               e->kind == maniGraphEventBegin && e->direction == 0;
    }
    return same && count == expected;
}

static void TestRandomPlay(void)
{
    maniGraph g;
    maniGraphInstance* instance = MakeLasting(&g);
    Heard p = {0};
    CHECK(Answers(instance, &p), "nothing lasts before the first update");
    static _Alignas(8) uint8_t state[4096];
    static const int32_t kSought = 24;
    bool listed = true;
    bool sets = true;
    bool saved = true;
    for (uint32_t round = 0; round < 6000; ++round)
    {
        static const int32_t kReach[4] = {4, 16, 64, 640};
        int32_t reach = kReach[Random(4)];
        int32_t steps = (int32_t)Random((uint32_t)(2 * reach + 1)) - reach;
        for (uint32_t w = 1; w <= 2; ++w)
        {
            Set(instance, w, maniGraphParameterFloat, Float(Random(4) == 0 ? 0.0f : 1.0f));
        }
        bool sought = Random(8) == 0;
        if (sought)
        {
            Set(instance, 0, maniGraphParameterTrigger, Int(1));
        }
        Heard before = p;
        uint32_t count = 0;
        CHECK(maniGraphInstance_Update(instance, (float)steps / (float)TICKS, s_events, ROOM,
                                       &count, NULL) == mani_success &&
                  count <= ROOM,
              "updates");
        Whose(count);
        Look(instance, &g, &p);
        Play(kRepeating, true, TICKS, before.at[0], before.heard[0], p.heard[0],
             sought ? &kSought : NULL, steps);
        listed = listed && Follows(REPEATING, count);
        Play(kOnce, false, 2 * TICKS, before.at[1], before.heard[1], p.heard[1], NULL, steps);
        listed = listed && Follows(HELD, count);
        for (uint32_t k = 0; k < EVENTS; ++k)
        {
            p.on[0][k] = p.heard[0] && In(&kRepeating[k], true, TICKS, 2 * p.at[0]) != NEVER;
            p.on[1][k] = p.heard[1] && In(&kOnce[k], false, 2 * TICKS, 2 * p.at[1]) != NEVER;
        }
        sets = sets && Answers(instance, &p);
        if (round % 16 == 0)
        {
            size_t size = 0;
            saved = saved &&
                    maniGraphInstance_Save(instance, state, sizeof state, &size) == mani_success;
            instance = MakeLasting(&g);
            saved = saved &&
                    maniGraphInstance_Restore(instance, state, size).result == mani_success &&
                    Answers(instance, &p);
        }
    }
    CHECK(listed, "what an update lists, in the order the playhead comes by it");
    CHECK(sets, "what lasts is what the playheads and weights say");
    CHECK(saved, "a restored instance goes on from what lasts");
}

// A window that ends with its repeating clip is not heard as the clip is
// entered at its beginning, but when the playhead comes to it.
static void TestEntered(void)
{
    maniGraph g;
    maniGraphInstance* instance = MakeLasting(&g);
    Set(instance, 2, maniGraphParameterFloat, Float(0.0f));
    uint32_t heard = 0;
    uint32_t count = 0;
    for (uint32_t k = 0; k < 16; ++k)
    {
        CHECK(maniGraphInstance_Update(instance, 0.0625f, s_events, ROOM, &count, NULL) ==
                  mani_success,
              "updates");
        for (uint32_t i = 0; i < count; ++i)
        {
            const maniGraphEvent* e = &s_events[i];
            bool tail = e->payload == 7;
            heard += tail ? 1u : 0u;
            CHECK(!tail ||
                      (e->direction == 1 &&
                       (heard == 1 ? k == 14 && e->kind == maniGraphEventBegin
                                   : k == 15 && e->kind == maniGraphEventEnd && e->time == 1.0f)),
                  "the tail begins and ends in its time");
        }
    }
    CHECK(heard == 2, "once each");
}

// A buffer too small loses events, not the count, and what lasts is still
// told; a step of a million loops is counted.
static void TestSmallBuffer(void)
{
    maniGraph g;
    maniGraphInstance* instance = MakeLasting(&g);
    uint32_t whole = 0;
    CHECK(maniGraphInstance_Update(instance, 9.75f, s_events, ROOM, &whole, NULL) == mani_success,
          "a long step");
    maniGraphEvent first = s_events[0];
    instance = MakeLasting(&g);
    uint32_t count = 0;
    CHECK(maniGraphInstance_Update(instance, 9.75f, s_events, 1, &count, NULL) == mani_success &&
              count == whole && memcmp(&first, s_events, sizeof first) == 0,
          "the true count, and the first event");
    uint32_t lasting = 0;
    CHECK(maniGraphInstance_GetLastingEvents(instance, NULL, 0, &lasting) == mani_success &&
              lasting >= 1,
          "what lasts is counted without a buffer");
    CHECK(maniGraphInstance_GetLastingEvents(instance, NULL, 1, &lasting) == mani_errorInvalid &&
              maniGraphInstance_GetLastingEvents(NULL, s_events, ROOM, &lasting) ==
                  mani_errorInvalid &&
              maniGraphInstance_GetLastingEvents(instance, s_events, ROOM, NULL) ==
                  mani_errorInvalid,
          "misuse");
    // Every loop passes two moments and begins and ends seven events.
    uint32_t more = 0;
    CHECK(maniGraphInstance_Update(instance, 1048576.0f, NULL, 0, &count, NULL) == mani_success &&
              count == 16u * 1048576u,
          "a million loops");
    CHECK(maniGraphInstance_Update(instance, 1e30f, NULL, 0, &more, NULL) == mani_success &&
              more == UINT32_MAX,
          "a count past 32 bits");
}

// A blow cut off half way through ends, though the playhead never reached
// its end, and the clip played once ends its events where it does.
static void TestCutOff(void)
{
    maniGraph g;
    maniGraphInstance* instance = MakeLasting(&g);
    Set(instance, 1, maniGraphParameterFloat, Float(0.0f));
    uint32_t count = 0;
    CHECK(maniGraphInstance_Update(instance, 1.25f, s_events, ROOM, &count, NULL) == mani_success,
          "into the blow");
    Set(instance, 2, maniGraphParameterFloat, Float(0.0f));
    CHECK(maniGraphInstance_Update(instance, 0.125f, s_events, ROOM, &count, NULL) ==
                  mani_success &&
              count == 2,
          "two events end");
    bool ended = true;
    bool blow = false;
    for (uint32_t i = 0; i < count; ++i)
    {
        ended = ended && s_events[i].kind == maniGraphEventEnd && s_events[i].direction == 0 &&
                s_events[i].time == 1.25f && s_events[i].weight == 0.0f;
        blow = blow || s_events[i].payload == 3;
    }
    CHECK(ended && blow, "cut off where the playhead stood");
    Set(instance, 2, maniGraphParameterFloat, Float(1.0f));
    CHECK(maniGraphInstance_Update(instance, 8.0f, NULL, 0, NULL, NULL) == mani_success &&
              maniGraphInstance_GetLastingEvents(instance, s_events, ROOM, &count) ==
                  mani_success &&
              count == 0,
          "nothing lasts at the end of a clip played once");
}

// A motion matching node under a select, over random steps, searches and
// choices: what lasts follows its entry, its playhead and the choice.
static void TestMatching(void)
{
    MatchParameters();
    static const uint32_t kChoices[2] = {0, 1};
    maniGraphNodeSource nodes[4] = {MatchNode(10.0f),
                                    ClipNode(HELD, 1.0f, maniGraphLoopRepeat),
                                    {maniGraphNodeSelect, 2, kChoices, .select = {2}},
                                    Above(2)};
    maniGraph g;
    maniGraphInstance* instance = MakeMatch((maniGraphSource){.parameters = s_matchParameters,
                                                              .nodes = nodes,
                                                              .parameterCount = 4,
                                                              .nodeCount = 4,
                                                              .output = 3},
                                            &g);
    bool on[2][EVENTS] = {{false}};
    bool other[EVENTS] = {false};
    bool alternate = true;
    bool sets = true;
    uint32_t jumps = 0;
    uint32_t last = MANI_GRAPH_MATCH_NO_ENTRY;
    for (uint32_t round = 0; round < 6000; ++round)
    {
        Ahead(instance, Random(2) == 0 ? 0.5f : 0.0f, 0.0f);
        Set(instance, 2, maniGraphParameterInt, Int(Random(6) == 0 ? 1 : 0));
        if (Random(4) == 0)
        {
            Set(instance, 1, maniGraphParameterTrigger, Int(1));
        }
        float step = (float)Random(Random(8) == 0 ? 256 : 24) / 64.0f;
        uint32_t count = 0;
        CHECK(maniGraphInstance_Update(instance, step, s_events, ROOM, &count, NULL) ==
                      mani_success &&
                  count <= ROOM,
              "updates");
        for (uint32_t i = 0; i < count; ++i)
        {
            const maniGraphEvent* e = &s_events[i];
            bool* set = e->clip == HELD ? other : on[e->clip == REPEATING ? 1 : 0];
            uint32_t k = Source((uint32_t)e->payload);
            if (e->kind != maniGraphEventPassed)
            {
                bool begins = e->kind == maniGraphEventBegin;
                alternate = alternate && set[k] != begins;
                set[k] = begins;
            }
        }
        maniGraphNodeView match = {0};
        maniGraphNodeView clip = {0};
        for (uint32_t n = 0; n < g.nodeCount; ++n)
        {
            maniGraphNodeKind kind = maniGraph_GetNodeKind(&g, n);
            if (kind == maniGraphNodeMatch || kind == maniGraphNodeClip)
            {
                CHECK(maniGraphInstance_InspectNode(
                          instance, n, kind == maniGraphNodeMatch ? &match : &clip) == mani_success,
                      "a node");
            }
        }
        jumps += match.current != last ? 1u : 0u;
        last = match.current;
        for (uint32_t k = 0; k < EVENTS; ++k)
        {
            bool playing = match.weight > 0.0f;
            sets = sets &&
                   on[0][k] == (playing && match.current == 0 &&
                                Lasts(&kRepeating[k], true, 1.0, match.time)) &&
                   on[1][k] == (playing && match.current == 1 &&
                                Lasts(&kRepeating[k], false, 1.0, match.time)) &&
                   other[k] == (clip.weight > 0.0f && Lasts(&kOnce[k], true, 2.0, clip.time));
        }
        uint32_t expected = 0;
        for (uint32_t k = 0; k < EVENTS; ++k)
        {
            expected += (on[0][k] ? 1u : 0u) + (on[1][k] ? 1u : 0u) + (other[k] ? 1u : 0u);
        }
        CHECK(maniGraphInstance_GetLastingEvents(instance, NULL, 0, &count) == mani_success &&
                  count == expected,
              "as many last now");
    }
    CHECK(alternate, "a matching node's begins and ends alternate");
    CHECK(sets, "what lasts follows the entry, the playhead and the choice");
    CHECK(jumps > 500, "entries changed often");
}

// Two clips of one sync group: the follower lists nothing, so nothing of
// it lasts, until it leads.
static void TestFollower(void)
{
    static const uint32_t kInputs[2] = {1, 2};
    maniGraphParameterSource parameters[1] = {Parameter("a", maniGraphParameterFloat, Float(1.0f))};
    maniGraphScalar weights[2] = {{0, 0.0f}, LITERAL(0.5f)};
    maniGraphSyncGroupSource group = {"feet", 4, 0};
    maniGraphNodeSource nodes[3] = {{maniGraphNodeBlend, 2, kInputs, .blend = {weights, 0}},
                                    ClipNode(REPEATING, 1.0f, maniGraphLoopRepeat),
                                    ClipNode(0, 1.0f, maniGraphLoopRepeat)};
    nodes[1].clip.syncGroup = 0;
    nodes[2].clip.syncGroup = 0;
    maniGraph g;
    maniGraphInstance* instance = Make((maniGraphSource){.parameters = parameters,
                                                         .parameterCount = 1,
                                                         .syncGroups = &group,
                                                         .syncGroupCount = 1,
                                                         .nodes = nodes,
                                                         .nodeCount = 3,
                                                         .output = 0},
                                       &g);
    for (uint32_t k = 0; k < 2; ++k)
    {
        // The heavier leads.
        Set(instance, 0, maniGraphParameterFloat, Float(k == 0 ? 1.0f : 0.25f));
        Update(instance, 0.4375f);
        uint32_t count = 0;
        CHECK(maniGraphInstance_GetLastingEvents(instance, s_events, ROOM, &count) ==
                      mani_success &&
                  count >= 1,
              "the leader's last");
        bool leaders = true;
        for (uint32_t i = 0; i < count; ++i)
        {
            leaders = leaders && s_events[i].clip == (k == 0 ? REPEATING : 0);
        }
        CHECK(leaders, "and no follower's");
    }
}

// A follower by markers that its group asks for its events, its markers
// where a fraction of the way between them does not come back exactly:
// with time standing nothing ends and nothing begins again.
static void TestStanding(void)
{
    static const uint32_t kInputs[2] = {1, 2};
    static const float kTimes[2] = {0.0f, 2.0f};
    static const float kMove[6] = {0, 1, 0, 1, 1, 0};
    static const maniChannelSource kNone = {NULL, NULL, 0, maniInterpolationLinear};
    const maniBoneTrackSource track = {
        0, {kTimes, kMove, 2, maniInterpolationLinear}, kNone, kNone};
    const maniEventSource trail = {0.125f, 1, "trail", 5, 1.75f};
    const maniEventSource markers[2][2] = {{{0.25f, 0, "l", 1, 0.0f}, {1.25f, 0, "r", 1, 0.0f}},
                                           {{0.5f, 0, "l", 1, 0.0f}, {1.5f, 0, "r", 1, 0.0f}}};
    maniBuilder* builder = NewBuilder();
    for (int k = 0; k < 2; ++k)
    {
        OpenClip(builder, k == 0 ? REPEATING : HELD,
                 (maniClipSource){.boneTracks = &track,
                                  .events = &trail,
                                  .eventCount = 1,
                                  .markers = markers[k],
                                  .markerCount = 2});
    }
    maniDestroyBuilder(builder);
    maniGraphScalar weights[2] = {LITERAL(1.0f), LITERAL(0.5f)};
    maniGraphSyncGroupSource group = {"feet", 4, 1};
    maniGraphNodeSource nodes[3] = {{maniGraphNodeBlend, 2, kInputs, .blend = {weights, 0}},
                                    ClipNode(REPEATING, 1.1f, maniGraphLoopRepeat),
                                    ClipNode(HELD, 1.0f, maniGraphLoopRepeat)};
    nodes[1].clip.syncGroup = 0;
    nodes[2].clip.syncGroup = 0;
    maniGraph g;
    maniGraphInstance* instance = Make(
        (maniGraphSource){
            .syncGroups = &group, .syncGroupCount = 1, .nodes = nodes, .nodeCount = 3, .output = 0},
        &g);
    Update(instance, 0.3f);
    bool quiet = true;
    uint32_t below = 0;
    for (uint32_t k = 0; k < 400; ++k)
    {
        Update(instance, 0.001f);
        uint32_t count = 0;
        for (uint32_t still = 0; still < 3; ++still)
        {
            CHECK(maniGraphInstance_Update(instance, 0.0f, s_events, ROOM, &count, NULL) ==
                      mani_success,
                  "time stands");
            quiet = quiet && count == 0;
        }
        for (uint32_t n = 0; n < g.nodeCount; ++n)
        {
            below += maniGraph_GetNodeKind(&g, n) == maniGraphNodeClip &&
                             instance->cells[g.parameterCount + n].node.step < 0.0
                         ? 1u
                         : 0u;
        }
        CHECK(maniGraphInstance_GetLastingEvents(instance, NULL, 0, &count) == mani_success &&
                  count == 2,
              "both trails go on");
    }
    CHECK(quiet, "nothing is told while time stands");
    CHECK(below > 10, "steps of 0 that came out below it");
}

// A saved state whose word for a clip node is neither 0 nor 1, or whose
// playhead is outside the clip.
static void TestSavedWord(void)
{
    maniGraph g;
    maniGraphInstance* instance = MakeLasting(&g);
    static _Alignas(8) uint8_t state[4096];
    size_t size = 0;
    CHECK(maniGraphInstance_Save(instance, state, sizeof state, &size) == mani_success, "saves");
    for (uint32_t n = 0; n < g.nodeCount; ++n)
    {
        size_t at = MANI_GRAPH_STATE_HEADER_SIZE +
                    (size_t)(g.parameterCount + n) * MANI_GRAPH_VALUE_SIZE + 4;
        uint8_t was = state[at];
        bool clip = maniGraph_GetNodeKind(&g, n) == maniGraphNodeClip;
        state[at] = 1;
        CHECK((maniGraphInstance_Restore(instance, state, size).result == mani_success) == clip,
              "a clip's word may be 1");
        state[at] = 2;
        CHECK(maniGraphInstance_Restore(instance, state, size).result == mani_errorFormat,
              "no node's word is 2 here");
        state[at] = was;
        // A playhead is finite, and a clip's lies in the clip.
        static const double kTimes[6] = {1e300, -1e300, 2.5, -0.125, 1.0, 0.0};
        for (uint32_t k = 0; k < 6; ++k)
        {
            uint8_t kept[8];
            memcpy(kept, state + at + 4, sizeof kept);
            memcpy(state + at + 4, &kTimes[k], sizeof kept);
            maniFileResult r = maniGraphInstance_Restore(instance, state, size);
            CHECK(clip && k < 4 ? r.result == mani_errorFormat && r.offset == at - 4
                                : r.result == mani_success,
                  "a clip's playhead lies in its clip");
            memcpy(state + at + 4, kept, sizeof kept);
        }
    }
}

// A clip whose events are all of a moment lists them as the playhead comes
// by them too: played backward, the last first.
static void TestMomentsBackward(void)
{
    static const float kTimes[2] = {0.0f, 1.0f};
    static const float kMove[6] = {0, 1, 0, 1, 1, 0};
    static const maniChannelSource kNone = {NULL, NULL, 0, maniInterpolationLinear};
    const maniBoneTrackSource track = {
        0, {kTimes, kMove, 2, maniInterpolationLinear}, kNone, kNone};
    const maniEventSource moments[3] = {
        {0.25f, 1, "a", 1, 0.0f}, {0.5f, 2, "b", 1, 0.0f}, {0.75f, 3, "c", 1, 0.0f}};
    maniBuilder* builder = NewBuilder();
    OpenClip(builder, REPEATING,
             (maniClipSource){.boneTracks = &track, .events = moments, .eventCount = 3});
    maniDestroyBuilder(builder);
    maniGraphNodeSource node = ClipNode(REPEATING, 1.0f, maniGraphLoopRepeat);
    maniGraph g;
    maniGraphInstance* instance =
        Make((maniGraphSource){.nodes = &node, .nodeCount = 1, .output = 0}, &g);
    static const int32_t kWant[2][6] = {{3, 2, 1, 3, 2, 1}, {1, 2, 3, 1, 2, 3}};
    for (uint32_t way = 0; way < 2; ++way)
    {
        uint32_t count = 0;
        CHECK(maniGraphInstance_Update(instance, way == 0 ? -2.0f : 2.0f, s_events, ROOM, &count,
                                       NULL) == mani_success &&
                  count == 6,
              "two loops");
        bool order = true;
        for (uint32_t i = 0; i < 6; ++i)
        {
            order = order && s_events[i].payload == kWant[way][i];
        }
        CHECK(order, "in the order they are passed");
    }
}

int main(void)
{
    Open();
    OpenLasting();
    TestRandomPlay();
    TestEntered();
    TestSmallBuffer();
    TestCutOff();
    OpenDatabase();
    TestMatching();
    TestFollower();
    TestSavedWord();
    TestStanding();
    TestMomentsBackward();
    return s_failures == 0 ? 0 : 1;
}
