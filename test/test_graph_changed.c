// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A graph's bytes changed after the open: the sweep of
// graph_changed.h over a graph of most kinds, its file a heap block of
// its exact length; then changes with their documented results, and
// with the results an update gives them.

#include "bytes.h"
#include "container.h"
#include "file_tag.h"
#include "graph_changed.h"
#include "graph_file.h"
#include "graph_fixture.h"

#include "maul-anim/pose.h"

#include <stdlib.h>

static _Alignas(32) uint8_t s_scratch[65536];
static _Alignas(32) uint8_t s_poseMemory[2][4096];
static maniPose* s_pose;
static maniPose* s_out;
static maniGraphParameterSource s_parameters[7];

// Parameters: 0 a float (a blend's weight), 1 a pose, 2 an int (the
// select's choice), 3 the one-shot's fire, 4 the machine's jump, 5 a
// float (the other weight), 6 the inertialization's trigger.
static void Parameters(void)
{
    s_parameters[0] = Parameter("weight", maniGraphParameterFloat, Float(0.5f));
    s_parameters[1] = Parameter("ragdoll", maniGraphParameterPose, Int(0));
    s_parameters[2] = Parameter("choice", maniGraphParameterInt, Int(1));
    s_parameters[3] = Parameter("fire", maniGraphParameterTrigger, Int(0));
    s_parameters[4] = Parameter("jump", maniGraphParameterTrigger, Int(0));
    s_parameters[5] = Parameter("speed", maniGraphParameterFloat, Float(1.0f));
    s_parameters[6] = Parameter("settle", maniGraphParameterTrigger, Int(0));
}

// A graph of most kinds: an inertialization over a one-shot whose base
// is a machine (a select of a walk and the pose, and a blend of two
// marked steps; by the jump and back on a left step) and whose shot is
// the run.
static maniGraphSource Source(maniGraphNodeSource* nodes)
{
    static const uint32_t kInertia[1] = {1};
    static const uint32_t kShot[2] = {2, 3};
    static const uint32_t kStates[2] = {4, 5};
    static const uint32_t kChoice[2] = {6, 7};
    static const uint32_t kPair[2] = {8, 9};
    static const maniGraphScalar kWeights[2] = {{0, 0.0f}, {5, 0.0f}};
    static const maniGraphConditionSource kJump[1] = {
        {maniGraphConditionTrigger, 4, 0, 0, {{0}}, NULL}};
    static const maniGraphConditionSource kLeft[1] = {
        {maniGraphConditionEvent, MANI_NO_PARAMETER, 0, 4, {{0}}, "left"}};
    static const maniGraphTransitionSource kTransitions[2] = {
        {0, 1, 0, maniGraphInterruptionNone, maniGraphEntryRestart, maniGraphFadeLinear, 0.2f, 0.0f,
         kJump, 1},
        {1, 0, 1, maniGraphInterruptionAny, maniGraphEntryKeep, maniGraphFadeSmoothstep, 0.1f, 0.0f,
         kLeft, 1}};
    Parameters();
    nodes[0] =
        (maniGraphNodeSource){maniGraphNodeInertialize, 1, kInertia,
                              .inertialize = {6, 0, {MANI_NO_PARAMETER, 0.2f}, 0.0f, 0.0f, 0.0f}};
    nodes[1] = (maniGraphNodeSource){maniGraphNodeOneShot, 2, kShot,
                                     .oneShot = {3, MANI_NO_PARAMETER, MANI_NO_PARAMETER,
                                                 maniGraphFadeLinear, 0.1f, 0.1f, NULL}};
    nodes[2] = (maniGraphNodeSource){maniGraphNodeMachine, 2, kStates,
                                     .machine = {kTransitions, 2, 0, 0, 0, NULL, NULL}};
    nodes[3] = ClipNode(1, 1.0f, maniGraphLoopRepeat);
    nodes[4] = (maniGraphNodeSource){maniGraphNodeSelect, 2, kChoice, .select = {2}};
    nodes[5] = (maniGraphNodeSource){maniGraphNodeBlend, 2, kPair, .blend = {kWeights, 0}};
    nodes[6] = ClipNode(0, 1.0f, maniGraphLoopRepeat);
    nodes[7] = (maniGraphNodeSource){maniGraphNodePose, 0, NULL, .pose = {1}};
    nodes[8] = ClipNode(3, 1.0f, maniGraphLoopRepeat);
    nodes[9] = ClipNode(5, 1.0f, maniGraphLoopRepeat);
    return (maniGraphSource){.parameters = s_parameters,
                             .nodes = nodes,
                             .parameterCount = 7,
                             .nodeCount = 10,
                             .output = 0,
                             .skeleton = &s_skeleton,
                             .clips = kSlots,
                             .clipCount = CLIPS};
}

// The graph built and copied into a heap block of its exact length;
// *blockOut is what to free.
static uint8_t* Built(maniGraphSource source, size_t* sizeOut, uint8_t** blockOut)
{
    maniBuilder* builder = NewBuilder();
    size_t size = 0;
    CHECK(maniBuildGraph(builder, &source).result == mani_success &&
              maniBuilder_CopyBuilt(builder, s_file, sizeof s_file, &size) == mani_success,
          "the graph built");
    maniDestroyBuilder(builder);
    uint8_t* file = TestExactCopy(size, blockOut);
    memcpy(file, s_file, size);
    *sizeOut = size;
    return file;
}

static const maniClip* const* Clips(void)
{
    static const maniClip* clips[CLIPS];
    for (uint32_t c = 0; c < CLIPS; ++c)
    {
        clips[c] = &s_clips[c];
    }
    return clips;
}

static void TestChangedWords(bool target)
{
    static const uint32_t kChoiceParameter[1] = {2};
    maniGraphNodeSource nodes[10];
    size_t size = 0;
    uint8_t* block = NULL;
    maniGraphSource source = Source(nodes);
    nodes[2].machine.target = target ? kChoiceParameter : NULL;
    uint8_t* file = Built(source, &size, &block);
    maniGraph g;
    CHECK(maniOpenGraph(file, size, &g).result == mani_success, "opened");
    maniGraphAssets assets = {&s_skeleton, Clips(), NULL, NULL, NULL, CLIPS, 0,
                              0,           0,       NULL, NULL, 0,    0,     NULL};
    TestChangedGraph(&g, &assets, "every word of a graph of most kinds changed and put back");
    free(block);
}

// Bytes changed after the bind, with the results the documentation gives: a
// pose node whose parameter is no longer a pose parameter gives the
// rest; a parameter made a pose past those bind counted is refused; a
// name past the names is none.
static void TestFound(void)
{
    maniGraphNodeSource nodes[10];
    size_t size = 0;
    uint8_t* block = NULL;
    uint8_t* file = Built(Source(nodes), &size, &block);
    maniGraph g;
    CHECK(maniOpenGraph(file, size, &g).result == mani_success, "opened");
    maniGraphBinding* binding = NULL;
    maniGraphInstance* instance = NULL;
    maniGraphAssets assets = {&s_skeleton, Clips(), NULL, NULL, NULL, CLIPS, 0,
                              0,           0,       NULL, NULL, 0,    0,     NULL};
    CHECK(maniBindGraph(&g, &assets, s_bindingMemory, sizeof s_bindingMemory, &binding, NULL) ==
                  mani_success &&
              maniInitGraphInstance(binding, s_instanceMemory, sizeof s_instanceMemory,
                                    &instance) == mani_success,
          "bound");
    uint8_t* type = (uint8_t*)(uintptr_t)g.parameters + 5 * (size_t)MANI_GRAPH_PARAMETER_SIZE;
    maniStoreU32(type, maniGraphParameterPose);
    CHECK(maniGraphInstance_SetPose(instance, 5, s_pose) == mani_errorInvalid &&
              maniGraphInstance_GetPose(instance, 5, s_out) == mani_errorInvalid,
          "a parameter made a pose past those bind counted is refused");
    maniStoreU32(type, maniGraphParameterFloat);
    uint8_t* name = (uint8_t*)(uintptr_t)g.parameters + 8;
    uint32_t kept = maniLoadU32(name + 4);
    maniStoreU32(name + 4, 0xFFFFFFFFu);
    size_t length = 1;
    CHECK(maniGraph_GetParameterName(&g, 0, &length) == NULL && length == 0 &&
              maniGraph_FindParameter(&g, "weight", 6) == MANI_NO_PARAMETER,
          "a name past the names is none");
    // Its hash made the empty name's: still none, not the empty name.
    uint8_t* hash = (uint8_t*)(uintptr_t)g.parameters + 16;
    uint64_t keptHash = maniLoadU64(hash);
    maniStoreU64(hash, maniHashBytes(MANI_HASH_INIT, NULL, 0));
    CHECK(maniGraph_FindParameter(&g, "", 0) == MANI_NO_PARAMETER,
          "a name past the names is not the empty name");
    maniStoreU64(hash, keptHash);
    maniStoreU32(name + 4, kept);
    // The pose node's parameter made the int's: the pose node gives the
    // rest, and the select (choice 1) passes it on.
    for (uint32_t p = 0; p < g.nodeCount; ++p)
    {
        const uint8_t* record = g.nodes + (size_t)p * MANI_GRAPH_NODE_SIZE;
        if (maniLoadU16(record) == maniGraphNodePose)
        {
            maniStoreU32((uint8_t*)(uintptr_t)g.data + 4 * (size_t)maniLoadU32(record + 12), 2);
        }
    }
    for (uint32_t b = 0; b < 3; ++b)
    {
        maniPose_SetLocal(
            s_pose, b,
            (maniTransform){{1.0f, 2.0f, 3.0f}, {0.0f, 0.6f, 0.0f, 0.8f}, {1.0f, 1.0f, 1.0f}});
    }
    CHECK(maniGraphInstance_SetPose(instance, 1, s_pose) == mani_success, "the pose set");
    Update(instance, 0.1f);
    CHECK(maniGraphInstance_Evaluate(instance, s_scratch, sizeof s_scratch, s_out) == mani_success,
          "evaluated");
    bool rest = true;
    for (uint32_t b = 0; b < 3; ++b)
    {
        maniTransform t = maniPose_GetLocal(s_out, b);
        maniTransform r = maniSkeleton_GetRest(&s_skeleton, b);
        rest = rest && memcmp(&t, &r, sizeof t) == 0;
    }
    CHECK(rest, "a pose node whose parameter is not a pose gives the rest");
    free(block);
}

// A graph opened from a heap block of its exact length into *g, bound
// and an instance made; *blockOut is what to free.
static maniGraphInstance* Made(maniGraphSource source, maniGraph* g, uint8_t** blockOut)
{
    size_t size = 0;
    uint8_t* file = Built(source, &size, blockOut);
    maniGraphBinding* binding = NULL;
    maniGraphInstance* instance = NULL;
    maniGraphAssets assets = {&s_skeleton, Clips(), NULL, NULL, NULL, CLIPS, 0,
                              0,           0,       NULL, NULL, 0,    0,     NULL};
    CHECK(maniOpenGraph(file, size, g).result == mani_success &&
              maniBindGraph(g, &assets, s_bindingMemory, sizeof s_bindingMemory, &binding, NULL) ==
                  mani_success &&
              maniInitGraphInstance(binding, s_instanceMemory, sizeof s_instanceMemory,
                                    &instance) == mani_success,
          "bound");
    return instance;
}

// The graph of Source, as Made makes it.
static maniGraphInstance* Instance(maniGraph* g, uint8_t** blockOut)
{
    maniGraphNodeSource nodes[10];
    return Made(Source(nodes), g, blockOut);
}

static maniGraphNodeView View(const maniGraphInstance* instance, uint32_t node)
{
    maniGraphNodeView view;
    CHECK(maniGraphInstance_InspectNode(instance, node, &view) == mani_success, "inspected");
    return view;
}

// The first node of a kind in the file, which orders every input before
// its reader.
static uint32_t Find(const maniGraph* g, uint32_t kind)
{
    uint32_t p = 0;
    while (p < g->nodeCount && maniLoadU16(g->nodes + (size_t)p * MANI_GRAPH_NODE_SIZE) != kind)
    {
        ++p;
    }
    CHECK(p < g->nodeCount, "the kind found");
    return p;
}

static uint8_t* DataWord(const maniGraph* g, uint32_t node, uint32_t k)
{
    uint32_t data = maniLoadU32(g->nodes + (size_t)node * MANI_GRAPH_NODE_SIZE + 12);
    return (uint8_t*)(uintptr_t)g->data + 4 * ((size_t)data + k);
}

static uint8_t* InputWord(const maniGraph* g, uint32_t node, uint32_t k)
{
    uint32_t first = maniLoadU32(g->nodes + (size_t)node * MANI_GRAPH_NODE_SIZE + 4);
    return (uint8_t*)(uintptr_t)g->inputs + 4 * ((size_t)first + k);
}

// Bytes changed after the bind, as an update takes them: an input past
// the nodes takes no share; a select whose parameter is past the count
// chooses its first input; a machine's transition into a state past its
// states never fires.
static void TestUpdated(void)
{
    maniGraph g;
    uint8_t* block = NULL;
    maniGraphInstance* instance = Instance(&g, &block);
    uint32_t output = g.nodeCount - 1;
    maniStoreU32(InputWord(&g, output, 0), 1000);
    Update(instance, 0.1f);
    bool none = View(instance, output).weight == 1.0f;
    for (uint32_t p = 0; p < output; ++p)
    {
        none = none && View(instance, p).weight == 0.0f;
    }
    CHECK(none, "an input past the nodes takes no share");
    free(block);

    instance = Instance(&g, &block);
    uint32_t select = Find(&g, maniGraphNodeSelect);
    uint32_t walk = maniLoadU32(InputWord(&g, select, 0));
    uint32_t pose = maniLoadU32(InputWord(&g, select, 1));
    Update(instance, 0.1f);
    CHECK(View(instance, select).current == 1 && View(instance, pose).weight == 1.0f &&
              View(instance, walk).weight == 0.0f,
          "the select chooses the pose by its parameter");
    maniStoreU32(DataWord(&g, select, 0), 1000);
    Update(instance, 0.1f);
    CHECK(View(instance, select).current == 0 && View(instance, walk).weight == 1.0f &&
              View(instance, pose).weight == 0.0f,
          "a select whose parameter is past the count chooses its first input");
    free(block);

    instance = Instance(&g, &block);
    uint32_t machine = Find(&g, maniGraphNodeMachine);
    select = Find(&g, maniGraphNodeSelect);
    maniStoreU32(DataWord(&g, machine, MANI_GRAPH_MACHINE_WORDS + 1), 7);
    Set(instance, 4, maniGraphParameterTrigger, (maniGraphValue){.b = 1});
    Update(instance, 0.1f);
    CHECK(View(instance, machine).current == 0 && View(instance, select).weight == 1.0f,
          "a transition into a state past the machine's never fires");
    free(block);
}

// A machine of two states whose transitions both ways hold while a bool
// is set and fade in no time, so each fire completes at once and the
// machine looks again: after the bind its chain limit made 1001, past
// the most (MANI_MAX_GRAPH_CHAIN, even), so an update fires that many
// and ends where it began.
static void TestChain(void)
{
    static const maniGraphConditionSource kGo[1] = {
        {maniGraphConditionParameter, 0, maniGraphCompareEqual, 0, {.b = 1}, NULL}};
    static const maniGraphTransitionSource kBoth[2] = {
        {0, 1, 0, maniGraphInterruptionNone, maniGraphEntryRestart, maniGraphFadeLinear, 0.0f, 0.0f,
         kGo, 1},
        {1, 0, 1, maniGraphInterruptionNone, maniGraphEntryRestart, maniGraphFadeLinear, 0.0f, 0.0f,
         kGo, 1}};
    static const uint32_t kStates[2] = {1, 2};
    static maniGraphParameterSource go;
    go = Parameter("go", maniGraphParameterBool, Int(0));
    maniGraphNodeSource nodes[3] = {
        {maniGraphNodeMachine, 2, kStates, .machine = {kBoth, 2, 0, 1, 0, NULL, NULL}},
        ClipNode(0, 1.0f, maniGraphLoopRepeat),
        ClipNode(1, 1.0f, maniGraphLoopRepeat)};
    maniGraphSource source = {.parameters = &go,
                              .nodes = nodes,
                              .parameterCount = 1,
                              .nodeCount = 3,
                              .output = 0,
                              .skeleton = &s_skeleton,
                              .clips = kSlots,
                              .clipCount = CLIPS};
    maniGraph g;
    uint8_t* block = NULL;
    maniGraphInstance* instance = Made(source, &g, &block);
    uint32_t machine = Find(&g, maniGraphNodeMachine);
    Set(instance, 0, maniGraphParameterBool, (maniGraphValue){.b = 1});
    Update(instance, 0.1f);
    CHECK(View(instance, machine).current == 1, "the chain limit of 1 fires once");
    maniStoreU32(DataWord(&g, machine, 1), MANI_MAX_GRAPH_CHAIN * 62u + 9u);
    Update(instance, 0.1f);
    CHECK(View(instance, machine).current == 1,
          "a chain limit past the most fires at most MANI_MAX_GRAPH_CHAIN times");
    free(block);
}

// A graph without clips (a time scale over a pose node) swept: a node
// changed into a clip node finds no clip and stays.
static void TestNoClips(void)
{
    static const uint32_t kPose[1] = {1};
    static maniGraphParameterSource pose;
    pose = Parameter("ragdoll", maniGraphParameterPose, Int(0));
    maniGraphNodeSource nodes[2] = {
        {maniGraphNodeTimeScale, 1, kPose, .timeScale = {LITERAL(2.0f)}},
        {maniGraphNodePose, 0, NULL, .pose = {0}}};
    maniGraphSource source = {.parameters = &pose,
                              .nodes = nodes,
                              .parameterCount = 1,
                              .nodeCount = 2,
                              .output = 0,
                              .skeleton = &s_skeleton};
    size_t size = 0;
    uint8_t* block = NULL;
    uint8_t* file = Built(source, &size, &block);
    maniGraph g;
    CHECK(maniOpenGraph(file, size, &g).result == mani_success && g.clipCount == 0, "opened");
    maniGraphAssets assets = {&s_skeleton, NULL, NULL, NULL, NULL, 0, 0,
                              0,           0,    NULL, NULL, 0,    0, NULL};
    TestChangedGraph(&g, &assets, "every word of a graph without clips changed and put back");
    free(block);
}

// A graph of the nodes that hand times and weights down: a time scale of
// an additive node, whose base is a mask of the clamped run under a seek
// and of the walk under a time scale, and whose layer is the wave.
static maniGraphSource TimeSource(maniGraphNodeSource* nodes)
{
    static const uint32_t kAll[1] = {1};
    static const uint32_t kLayers[2] = {2, 3};
    static const uint32_t kSides[2] = {4, 5};
    static const uint32_t kRun[1] = {6};
    static const uint32_t kWalk[1] = {7};
    static const maniGraphScalar kWave[1] = {LITERAL(0.5f)};
    static const maniMaskChain kSpine = {1, 1.0f, false};
    static maniGraphParameterSource go;
    go = Parameter("go", maniGraphParameterTrigger, Int(0));
    nodes[0] = (maniGraphNodeSource){maniGraphNodeTimeScale, 1, kAll, .timeScale = {LITERAL(1.0f)}};
    nodes[1] = (maniGraphNodeSource){maniGraphNodeAdditive, 2, kLayers, .additive = {kWave}};
    nodes[2] = (maniGraphNodeSource){maniGraphNodeMask, 2, kSides, .mask = {&kSpine, 1, 0.0f}};
    nodes[3] = ClipNode(2, 1.0f, maniGraphLoopRepeat);
    nodes[4] = (maniGraphNodeSource){maniGraphNodeSeek, 1, kRun, .seek = {0, LITERAL(0.5f)}};
    nodes[5] =
        (maniGraphNodeSource){maniGraphNodeTimeScale, 1, kWalk, .timeScale = {LITERAL(2.0f)}};
    nodes[6] = ClipNode(1, 1.0f, maniGraphLoopClamp);
    nodes[7] = ClipNode(0, 1.0f, maniGraphLoopRepeat);
    return (maniGraphSource){.parameters = &go,
                             .nodes = nodes,
                             .parameterCount = 1,
                             .nodeCount = 8,
                             .output = 0,
                             .skeleton = &s_skeleton,
                             .clips = kSlots,
                             .clipCount = CLIPS};
}

static void TestTimesSwept(void)
{
    maniGraphNodeSource nodes[8];
    size_t size = 0;
    uint8_t* block = NULL;
    uint8_t* file = Built(TimeSource(nodes), &size, &block);
    maniGraph g;
    CHECK(maniOpenGraph(file, size, &g).result == mani_success, "opened");
    maniGraphAssets assets = {&s_skeleton, Clips(), NULL, NULL, NULL, CLIPS, 0,
                              0,           0,       NULL, NULL, 0,    0,     NULL};
    TestChangedGraph(&g, &assets, "every word of a graph of times and weights changed and back");
    free(block);
}

// After the bind, a seek's time made infinite or NaN: the clip starts at
// 0, evaluates, and its state saves and restores; put back, it seeks to
// its time again.
static void TestSeekChanged(void)
{
    static const uint32_t kBad[] = {0x7F800000u, 0xFF800000u, 0x7FC00000u};
    maniGraphNodeSource nodes[8];
    maniGraph g;
    uint8_t* block = NULL;
    maniGraphInstance* instance = Made(TimeSource(nodes), &g, &block);
    uint32_t seek = Find(&g, maniGraphNodeSeek);
    uint32_t run = maniLoadU32(InputWord(&g, seek, 0));
    uint8_t* time = DataWord(&g, seek, 2);
    uint32_t kept = maniLoadU32(time);
    for (size_t k = 0; k < sizeof kBad / sizeof kBad[0]; ++k)
    {
        Update(instance, 0.25f);
        maniStoreU32(time, kBad[k]);
        Set(instance, 0, maniGraphParameterTrigger, Int(1));
        Update(instance, 0.1f);
        CHECK(View(instance, run).time == 0.0 && Restores(instance) &&
                  maniGraphInstance_Evaluate(instance, s_scratch, sizeof s_scratch, s_out) ==
                      mani_success,
              "a seek to no finite time starts the clip, and its state restores");
        maniStoreU32(time, kept);
    }
    Set(instance, 0, maniGraphParameterTrigger, Int(1));
    Update(instance, 0.1f);
    CHECK(View(instance, run).time == 0.5, "put back, it seeks to its time");
    free(block);
}

// size bytes at a MANI_GRAPH_SCRATCH_ALIGNMENT address that end where
// their heap block ends, so AddressSanitizer sees an evaluation write
// past its scratch. malloc gives 16-byte aligned blocks on the desktop
// targets: a block of size bytes when it is so aligned, else one of 16
// bytes more used from its 16th byte when that is; else (rarely) that
// block from its start, 16 bytes short of its end. Where malloc aligns
// to less (Emscripten's 8), a static block, as no sanitizer runs there.
// *blockOut is what to free.
static uint8_t* ExactScratch(size_t size, uint8_t** blockOut)
{
    static _Alignas(32) uint8_t fallback[1 << 16];
    const uintptr_t align = MANI_GRAPH_SCRATCH_ALIGNMENT;
    uint8_t* block = (uint8_t*)malloc(size);
    if (block != NULL && (uintptr_t)block % align == 0)
    {
        *blockOut = block;
        return block;
    }
    free(block);
    block = (uint8_t*)malloc(size + 16);
    if (block != NULL && (uintptr_t)block % 16 == 0)
    {
        *blockOut = block;
        return (uintptr_t)block % align == 16 ? block + 16 : block;
    }
    free(block);
    CHECK(!TEST_ADDRESS_SANITIZER && size <= sizeof fallback, "a scratch");
    *blockOut = NULL;
    return fallback;
}

// A chain of 40 blends of two inputs each over clips, so the scratch
// holds two layers: after the bind the deepest blend's input count made
// every input from its first on, which the inputs section holds; an
// evaluation blends at most the layers the scratch holds, in a scratch
// of its exact size.
static void TestLayers(void)
{
    enum
    {
        BLENDS = 40,
        NODES = 2 * BLENDS + 1
    };
    static uint32_t inputs[BLENDS][2];
    static const maniGraphScalar kWeights[2] = {LITERAL(1.0f), LITERAL(1.0f)};
    static maniGraphNodeSource nodes[NODES];
    for (uint32_t i = 0; i < BLENDS; ++i)
    {
        inputs[i][0] = i + 1;
        inputs[i][1] = BLENDS + 1 + i;
        nodes[i] = (maniGraphNodeSource){maniGraphNodeBlend, 2, inputs[i], .blend = {kWeights, 0}};
    }
    for (uint32_t i = BLENDS; i < NODES; ++i)
    {
        nodes[i] = ClipNode((i % 2) * 3, 1.0f, maniGraphLoopRepeat);
    }
    maniGraphSource source = {.nodes = nodes,
                              .nodeCount = NODES,
                              .output = 0,
                              .skeleton = &s_skeleton,
                              .clips = kSlots,
                              .clipCount = CLIPS};
    size_t size = 0;
    uint8_t* fileBlock = NULL;
    uint8_t* file = Built(source, &size, &fileBlock);
    maniGraph g;
    maniGraphBinding* binding = NULL;
    maniGraphAssets assets = {&s_skeleton, Clips(), NULL, NULL, NULL, CLIPS, 0,
                              0,           0,       NULL, NULL, 0,    0,     NULL};
    CHECK(maniOpenGraph(file, size, &g).result == mani_success &&
              maniBindGraph(&g, &assets, s_bindingMemory, sizeof s_bindingMemory, &binding, NULL) ==
                  mani_success,
          "bound");
    size_t instanceSize = maniGraphBinding_GetInstanceSize(binding);
    uint8_t* instanceBlock = NULL;
    uint8_t* memory = TestExactCopy(instanceSize, &instanceBlock);
    maniGraphInstance* instance = NULL;
    CHECK(maniInitGraphInstance(binding, memory, instanceSize, &instance) == mani_success, "made");
    uint32_t deepest = 0;
    while (deepest < g.nodeCount &&
           !(maniLoadU16(g.nodes + (size_t)deepest * MANI_GRAPH_NODE_SIZE) == maniGraphNodeBlend &&
             maniLoadU32(g.nodes + (size_t)deepest * MANI_GRAPH_NODE_SIZE + 4) == 0))
    {
        ++deepest;
    }
    CHECK(deepest < g.nodeCount, "the deepest blend's inputs first");
    Update(instance, 0.1f);
    uint8_t* count = (uint8_t*)(uintptr_t)g.nodes + (size_t)deepest * MANI_GRAPH_NODE_SIZE + 8;
    maniStoreU32(count, g.inputCount);
    uint8_t* scratchBlock = NULL;
    size_t scratchSize = maniGraphBinding_GetScratchSize(binding);
    uint8_t* scratch = ExactScratch(scratchSize, &scratchBlock);
    CHECK(maniGraphInstance_Evaluate(instance, scratch, scratchSize, s_out) == mani_success,
          "a blend of more inputs than the scratch's layers blends the layers it holds");
    maniStoreU32(count, 2);
    free(scratchBlock);
    free(instanceBlock);
    free(fileBlock);
}

int main(void)
{
    Open();
    CHECK(maniInitPose(&s_skeleton, s_poseMemory[0], sizeof s_poseMemory[0], &s_pose) ==
                  mani_success &&
              maniInitPose(&s_skeleton, s_poseMemory[1], sizeof s_poseMemory[1], &s_out) ==
                  mani_success,
          "poses");
    TestChangedWords(false);
    TestChangedWords(true);
    TestFound();
    TestUpdated();
    TestChain();
    TestNoClips();
    TestTimesSwept();
    TestSeekChanged();
    TestLayers();
    return s_failures == 0 ? 0 : 1;
}
