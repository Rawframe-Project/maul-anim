// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A spring's swing at step rates from 30 to 240, its values tuned at 60:
// a small one against the step's linear theory worked out in binary64, and
// wide ones, in wind, with a drag that grows, about a center and in a world
// that moves, against the same set at 60, which the other suites hold
// against VRM's own step. Then pictures of uneven length, and a set whose
// rates are far apart.

#include "spring_fixture.h"

static const double kPi = 3.14159265358979323846;
// The head's beats a second.
static const double kBeat = 2.0;

// One part of a swing at the head's beat: how wide, and when.
typedef struct Wave
{
    double c;
    double s;
} Wave;

static double Size(Wave w)
{
    return hypot(w.c, w.s);
}

static double Apart(Wave a, Wave b)
{
    return hypot(a.c - b.c, a.s - b.s);
}

// A set that swings: what a case adds to its Config.
typedef struct Case
{
    const char* name;
    Config c;
    float growth;
    maniVec3 air;
    float beat;
    // What moves: the character's placement, the pose's root, or the turn
    // the pose gives the second bone.
    enum
    {
        kWorld,
        kRoot,
        kPose
    } moves;
    // The farthest the swing may be from that at 60, a share of it: from 45
    // steps a second up, and at 30.
    double near;
    double coarse;
} Case;

// The chain moved for three seconds, then measured for three: how joint's
// bone turns with the beat, in radians.
static Wave Swing(const Case* k, float rate, uint32_t joint)
{
    Config c = k->c;
    c.rate = rate;
    Still();
    s_growth = k->growth;
    MakeSet(&c);
    s_growth = 0.0f;
    s_air = k->air;
    s_airy = true;
    maniSpringState* state = NewState(0);
    maniTransform place = {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {1.0f, 1.0f, 1.0f}};
    Wave w = {0.0, 0.0};
    int frames = (int)rate * 3;
    for (int i = 1; i <= 2 * frames; ++i)
    {
        double beat = 2.0 * kPi * kBeat * (double)i / (double)rate;
        float y = k->beat * (float)sin(beat);
        place.translation.y = k->moves == kWorld ? y : 0.0f;
        s_rootLocal.translation.y = k->moves == kRoot ? y : 0.0f;
        float turn = k->moves == kPose ? y : 0.0f;
        // A center goes its way and sways nothing.
        s_rootLocal.translation.x =
            k->c.center != MANI_NO_BONE ? 0.3f * (float)sin(1.5 * beat) : 0.0f;
        s_b1Rotation = (maniQuat){0.0f, 0.0f, turn, sqrtf(1.0f - turn * turn)};
        CHECK(Frame(state, 1.0f / rate, &place), "a frame");
        if (i > frames)
        {
            maniVec3 head = Position(s_b[joint]);
            maniVec3 tail = Position(s_b[joint + 1]);
            double angle = atan2((double)tail.y - (double)head.y, (double)tail.x - (double)head.x);
            w.c += angle * cos(beat) * 2.0 / frames;
            w.s += angle * sin(beat) * 2.0 / frames;
        }
    }
    Still();
    return w;
}

// The first bone's small swing at 60 steps a second as VRM's step has it:
// with r the share of its way a tail keeps and p the stiffness over the
// bone's length, both a step, tail y and head h in
//   (1 + p) y' = y + r (y - y") + p h'.
static Wave Theory(const Case* k)
{
    double r = 1.0 - (double)k->c.drag;
    double p = (double)k->c.stiffness / 60.0 / 0.5;
    double a = 2.0 * kPi * kBeat / 60.0;
    // y = h p / (1 + p - (1 + r) z^-1 + r z^-2), z a step's turn.
    double re = 1.0 + p - (1.0 + r) * cos(a) + r * cos(2.0 * a);
    double im = (1.0 + r) * sin(a) - r * sin(2.0 * a);
    double n = re * re + im * im;
    double size = (double)k->beat / 0.5;
    // The head is a sine: the real part goes with it, the other before it.
    return (Wave){size * (-p * im / n), size * (p * re / n - 1.0)};
}

static const float kRates[7] = {30.0f, 45.0f, 60.0f, 90.0f, 120.0f, 144.0f, 240.0f};

static void TestTheory(void)
{
    static const float kValues[4][2] = {{5.0f, 0.4f}, {1.0f, 0.1f}, {0.2f, 0.02f}, {20.0f, 0.3f}};
    for (int v = 0; v < 4; ++v)
    {
        Case k = {.c = kSwing, .beat = 0.002f, .moves = kRoot};
        k.c.stiffness = kValues[v][0];
        k.c.gravity = 0.0f;
        k.c.drag = kValues[v][1];
        Wave want = Theory(&k);
        for (int i = 0; i < 7; ++i)
        {
            Wave got = Swing(&k, kRates[i], 0);
            CHECK(Apart(got, want) <= (kRates[i] < 45.0f ? 0.02 : 0.01) * Size(want),
                  "a small swing at any step rate");
        }
    }
}

static void TestWide(void)
{
    const Config hair = {5.0f,      0.0f, 0.4f, maniSpringLimitNone, 0.0f, MANI_NO_BONE, 0,
                         {0, 0, 0}, 0.0f, 0.0f};
    const Config mane = {11.0f,     11.0f, 0.12f, maniSpringLimitNone, 0.0f, MANI_NO_BONE, 0,
                         {0, 0, 0}, 0.0f,  0.0f};
    const Config tail = {0.1f,      8.0f, 0.007f, maniSpringLimitNone, 0.0f, MANI_NO_BONE, 0,
                         {0, 0, 0}, 0.0f, 0.0f};
    Config centered = hair;
    centered.center = s_root;
    const maniVec3 still = {0.0f, 0.0f, 0.0f};
    const maniVec3 trot = {3.5f, 0.0f, 0.0f};
    const maniVec3 gallop = {12.0f, 0.0f, 0.0f};
    const Case kCases[8] = {
        {"hair in the pose's motion", hair, 0.0f, still, 0.15f, kRoot, 0.005, 0.01},
        {"hair in the world's", hair, 0.0f, still, 0.15f, kWorld, 0.005, 0.01},
        {"a soft chain under gravity", kSwing, 0.0f, still, 0.05f, kRoot, 0.005, 0.01},
        {"a mane in a trot", mane, 0.015f, trot, 0.08f, kWorld, 0.01, 0.03},
        {"a tail in a trot", tail, 0.056f, trot, 0.08f, kWorld, 0.03, 0.04},
        {"a tail in a gallop", tail, 0.056f, gallop, 0.16f, kWorld, 0.03, 0.05},
        {"hair that the pose turns", hair, 0.0f, still, 0.1f, kPose, 0.01, 0.03},
        {"the same about a center that moves", centered, 0.0f, still, 0.1f, kPose, 0.01, 0.03}};
    for (int c = 0; c < 8; ++c)
    {
        // The pose's turn swings the second bone alone.
        for (uint32_t joint = kCases[c].moves == kPose ? 1 : 0; joint < 2; ++joint)
        {
            Wave want = Swing(&kCases[c], 60.0f, joint);
            CHECK(Size(want) > 0.003, "it swings");
            for (int i = 0; i < 7; ++i)
            {
                Wave got = Swing(&kCases[c], kRates[i], joint);
                double most = kRates[i] < 45.0f ? kCases[c].coarse : kCases[c].near;
                CHECK(Apart(got, want) <= most * Size(want), kCases[c].name);
            }
        }
    }
}

// The tail's end after two seconds of a swing and a third at rest, in
// pictures of lengths that change (1/30 to 1/240 s) or all of 1/240 s.
static maniVec3 After(float rate, bool uneven)
{
    Config c = kSwing;
    c.rate = rate;
    Still();
    MakeSet(&c);
    maniSpringState* state = NewState(0);
    static const uint32_t kPictures[5] = {1, 8, 2, 4, 1};
    uint32_t at = 0;
    for (uint32_t i = 0; at < 720; ++i)
    {
        uint32_t ticks = uneven ? kPictures[i % 5] : 1;
        ticks = ticks < 720 - at ? ticks : 720 - at;
        at += ticks;
        float time = (float)at / 240.0f;
        s_rootLocal.translation.y = time < 2.0f ? 0.1f * sinf(2.0f * (float)kPi * time) : 0.0f;
        CHECK(Frame(state, (float)ticks / 240.0f, NULL), "a picture");
    }
    Still();
    return Position(s_b[2]);
}

static void TestPictures(void)
{
    for (int i = 0; i < 7; ++i)
    {
        CHECK(Distance(After(kRates[i], true), After(kRates[i], false)) < 2e-3f,
              "the same motion in pictures of uneven length");
    }
}

// Rates a thousand times apart, no drag and nothing but drag, no force and
// one that reaches past the bone: every step finite, the bones' lengths kept
// and a still chain at rest again.
static void TestFarRates(void)
{
    static const float kSteps[4] = {1.0f, 7.5f, 400.0f, 1000.0f};
    static const float kDrags[3] = {0.0f, 0.3f, 1.0f};
    static const float kForces[3] = {0.0f, 1.0f, 500.0f};
    for (int n = 0; n < 4 * 3 * 3; ++n)
    {
        Config c = {.stiffness = kForces[n / 12],
                    .drag = kDrags[n / 4 % 3],
                    .center = MANI_NO_BONE,
                    .rate = kSteps[n % 4]};
        Still();
        MakeSet(&c);
        maniSpringState* state = NewState(0);
        bool kept = true;
        for (int i = 0; i < 400; ++i)
        {
            s_rootLocal.translation.y = i < 200 ? (float)(i % 7) * 0.05f : 0.0f;
            kept = Frame(state, 1.0f / 30.0f, NULL) && kept;
            kept = kept && fabsf(Distance(Position(s_b[0]), Position(s_b[1])) - 0.5f) < 1e-3f &&
                   fabsf(Distance(Position(s_b[1]), Position(s_b[2])) - 0.5f) < 1e-3f;
        }
        CHECK(kept, "a chain at any rate");
        if (c.stiffness > 0.0f && c.drag > 0.0f && c.rate > 1.0f)
        {
            CHECK(fabsf(Position(s_b[2]).y - 1.0f) < 0.05f, "and at rest again");
        }
    }
    Still();
}

// A force that pushes a tail back into its head makes the swing grow in each
// reference step. Over steps of 600 of them it still turns the tail about,
// where the growth leaves binary64's range.
static void TestTurnedAbout(void)
{
    Config c = {.center = MANI_NO_BONE, .rate = 0.1f};
    Still();
    MakeSet(&c);
    maniSpringState* state = NewState(0);
    s_forced = true;
    s_force = (maniVec3){-100.0f, 0.0f, 0.0f};
    CHECK(Frame(state, 10.0f, NULL), "a step");
    CHECK(Position(s_b[1]).x < Position(s_b[0]).x - 0.49f, "turned about in one step");
    Still();
}

// A state saved on its way goes on as it was, and a changed word of what it
// keeps for the other rate is refused.
static void TestSaved(void)
{
    Config c = kSwing;
    c.rate = 90.0f;
    c.center = s_root;
    Still();
    MakeSet(&c);
    maniSpringState* one = NewState(0);
    s_b1Rotation = (maniQuat){0.0f, 0.0f, 0.28f, 0.96f};
    CHECK(Frames(one, 1.0f / 50.0f, 7), "on its way");
    size_t size = SavedSpringSize(one);
    maniSpringState* two = NewState(1);
    CHECK(maniSpringState_Save(one, s_saved[0], size, NULL) == mani_success &&
              maniSpringState_Restore(two, s_saved[0], size).result == mani_success,
          "saved and restored");
    for (int i = 0; i < 20; ++i)
    {
        CHECK(Frame(one, 1.0f / 50.0f, NULL), "the first");
        maniVec3 end = Position(s_b[2]);
        CHECK(Frame(two, 1.0f / 50.0f, NULL) && Distance(Position(s_b[2]), end) == 0.0f,
              "the second the same");
    }
    for (size_t k = 1; k <= 12; ++k)
    {
        uint32_t word = maniLoadU32(s_saved[0] + size - 4 * k);
        maniStoreU32(s_saved[0] + size - 4 * k, 0x7FC00000u);
        maniFileResult r = maniSpringState_Restore(two, s_saved[0], size);
        CHECK(r.result == mani_errorFormat && r.offset == size - 4 * k, "a word not finite");
        maniStoreU32(s_saved[0] + size - 4 * k, word);
    }
    c.rate = 60.0f;
    MakeSet(&c);
    CHECK(SavedSpringSize(NewState(1)) == size - 48, "nothing more kept at the reference rate");
    Still();
}

int main(void)
{
    Setup();
    TestTheory();
    TestWide();
    TestPictures();
    TestFarRates();
    TestTurnedAbout();
    TestSaved();
    maniDestroyBuilder(s_builder);
    return s_failures == 0 ? 0 : 1;
}
