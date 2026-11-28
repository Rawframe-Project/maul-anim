// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Opening a learned model, and on success reading its
// records and evaluating every network once (a projection of zeros, a
// step and a decompression of its state); then the same bytes with the
// payload's hash made right, and then the identity too, so that
// mutations reach the checks behind them. Run as fuzz_learned <corpus
// dir>; the seed comes from test_learned --seed <file>. After each open,
// up to 16 of the file's bytes change and every channel and name is read
// again, and every network evaluated: within the file, the state and the
// scratch, whatever it gives.

#include "container.h"
#include "learned_file.h"
#include "match_file.h"

#include "maul-anim/learned.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size);

// Evaluations of models past this many weights are skipped, so a run
// stays fast; opening is still checked in full.
#define MANI_FUZZ_WEIGHTS 65536u

static void Records(const maniLearnedModel* m)
{
    for (uint32_t c = 0; c < m->channelCount; ++c)
    {
        maniMatchChannel ch;
        if (maniLearnedModel_GetChannel(m, c, &ch) != 0 ||
            ch.firstFeature + ch.featureCount > m->featureCount)
        {
            abort();
        }
    }
    for (uint32_t p = 0; p < m->projectorCount; ++p)
    {
        if (maniLearnedModel_GetProjector(m, p, NULL, NULL) != 0)
        {
            abort();
        }
    }
    for (uint32_t k = 0; k < m->floatTrackCount + m->eventCount; ++k)
    {
        size_t length = 0;
        const char* name = k < m->floatTrackCount
                               ? maniLearnedModel_GetFloatTrackName(m, k, &length)
                               : maniLearnedModel_GetEventName(m, k - m->floatTrackCount, &length);
        if (name == NULL || length == 0)
        {
            abort();
        }
    }
}

static void Evaluate(const maniLearnedModel* m)
{
    if (m->weightCount > MANI_FUZZ_WEIGHTS)
    {
        return;
    }
    size_t scratchSize = maniLearnedModel_GetScratchSize(m);
    size_t stateSize = sizeof(float) * ((size_t)m->featureCount + m->latentCount);
    float* scratch = malloc(scratchSize);
    float* state = calloc(1, stateSize);
    float* query = calloc(m->featureCount, sizeof(float));
    if (scratch != NULL && state != NULL && query != NULL)
    {
        maniLearnedOutput out = {NULL, NULL, 0, NULL, 0, {0, 0, 0}, {0, 0, 0}};
        // A model's values may overflow to infinities: refusals then are
        // answers, not faults.
        (void)maniLearnedModel_Project(m, 0, query, state, (m->featureCount + m->latentCount), NULL,
                                       scratch, scratchSize);
        (void)maniLearnedModel_Step(m, state, scratch, scratchSize);
        (void)maniLearnedModel_Decompress(m, state, &out, scratch, scratchSize);
    }
    free(scratch);
    free(state);
    free(query);
}

// Up to 16 bytes inside an opened file changed, picked from its own
// bytes, as a host's memory may change after the open. Restore puts them
// back.
typedef struct Changed
{
    uint64_t at[16];
    uint8_t kept[16];
} Changed;

static Changed Change(uint8_t* bytes, uint64_t size)
{
    Changed c;
    uint64_t state = size * 0x9E3779B97F4A7C15u;
    for (uint64_t i = 0; i < size && i < 64; ++i)
    {
        state = (state ^ bytes[i]) * 0x100000001B3u;
    }
    for (int i = 0; i < 16; ++i)
    {
        state ^= state >> 29;
        state *= 0xBF58476D1CE4E5B9u;
        c.at[i] = state % size;
        c.kept[i] = bytes[c.at[i]];
        bytes[c.at[i]] ^= (uint8_t)(state >> 56) | 1u;
    }
    return c;
}

static void Restore(uint8_t* bytes, const Changed* c)
{
    for (int i = 15; i >= 0; --i)
    {
        bytes[c->at[i]] = c->kept[i];
    }
}

// Every channel and name of bytes changed since the open read within the
// model's.
static void Changes(const maniLearnedModel* m)
{
    for (uint32_t c = 0; c < m->channelCount; ++c)
    {
        maniMatchChannel ch;
        if (maniLearnedModel_GetChannel(m, c, &ch) != 0 ||
            ch.firstFeature + (uint64_t)ch.featureCount > m->featureCount ||
            (uint64_t)maniMatchChannelWidth(ch.kind) * ch.timeCount > ch.featureCount)
        {
            abort();
        }
    }
    const char* bytes = (const char*)m->base + m->sections[9];
    for (uint32_t k = 0; k < m->floatTrackCount + m->eventCount; ++k)
    {
        size_t length = 0;
        const char* name = k < m->floatTrackCount
                               ? maniLearnedModel_GetFloatTrackName(m, k, &length)
                               : maniLearnedModel_GetEventName(m, k - m->floatTrackCount, &length);
        if (name == NULL || name < bytes || length > m->nameBytesSize ||
            (uint64_t)(name - bytes) > m->nameBytesSize - length)
        {
            abort();
        }
    }
}

static void Exercise(uint8_t* bytes, size_t size)
{
    maniLearnedModel m;
    if (maniOpenLearnedModel(bytes, size, &m).result != 0)
    {
        return;
    }
    Changed changed = Change(bytes, m.size);
    Changes(&m);
    Evaluate(&m);
    Restore(bytes, &changed);
    Records(&m);
    Evaluate(&m);
}

// The identity the sections give, written where the header keeps it.
static void FixIdentity(uint8_t* bytes, size_t size)
{
    maniContainer c;
    if (maniOpenContainer(bytes, size, maniKindLearnedModel, MANI_LEARNED_FORMAT_VERSION,
                          MANI_LEARNED_SECTIONS, &c)
            .result != 0)
    {
        return;
    }
    static const uint8_t kEmpty = 0;
    const uint8_t* sections[MANI_LEARNED_SECTIONS];
    uint64_t sizes[MANI_LEARNED_SECTIONS];
    for (uint32_t t = 1; t <= MANI_LEARNED_SECTIONS; ++t)
    {
        uint64_t at = 0;
        sections[t - 1] = &kEmpty;
        sizes[t - 1] = 0;
        (void)maniContainerSection(&c, t, &sections[t - 1], &sizes[t - 1], &at);
    }
    uint64_t identity = maniLearnedComputeIdentity(sections, sizes);
    memcpy(bytes + 40, &identity, sizeof identity);
}

int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size)
{
    // The file is opened from a 16-byte aligned copy, as a host would;
    // aligned by hand, as aligned_alloc is not everywhere.
    uint8_t* block = malloc(size + 16);
    if (block == NULL)
    {
        return 0;
    }
    uint8_t* copy = block + (16 - (uintptr_t)block % 16) % 16;
    if (size > 0)
    {
        memcpy(copy, data, size);
    }
    Exercise(copy, size);
    uint64_t fileSize = 0;
    if (size >= MANI_CONTAINER_HEADER_SIZE)
    {
        memcpy(&fileSize, copy + 24, sizeof fileSize);
    }
    if (fileSize >= MANI_CONTAINER_HEADER_SIZE && fileSize <= size)
    {
        uint64_t hash = maniHash64(MANI_HASH_INIT, copy + MANI_CONTAINER_HEADER_SIZE,
                                   (int64_t)(fileSize - MANI_CONTAINER_HEADER_SIZE));
        memcpy(copy + 32, &hash, sizeof hash);
        Exercise(copy, size);
        FixIdentity(copy, size);
        Exercise(copy, size);
    }
    free(block);
    return 0;
}
