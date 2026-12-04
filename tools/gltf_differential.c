// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The cgltf differential: the time and instructions of opening glTF
// files (#37). Every file is read into memory and opened once by both
// sides; a file either side refuses, or one with a buffer outside it
// (which cgltf would read from disk), is named and left out. Each file
// left in is then opened reps times by maniOpenGltf (a builder made once
// a file, the document closed after each open) and by cgltf_parse,
// cgltf_load_buffers and cgltf_validate (the data freed after each).
// Prints each side's time a file and a megabyte over those files. side
// 0 runs Maul Anim alone, 1 cgltf alone, 2 both, so a side's
// instructions an open of every file are the difference of two runs
// with different reps.
//
// Built only with MAUL_ANIM_DIFFERENTIAL, against cgltf at its pinned
// commit; never part of the library.
//
// usage: gltf_differential REPS SIDE FILE...

#include "bench_clock.h"
#include "cgltf.h"

#include "maul-anim/base.h"
#include "maul-anim/build.h"
#include "maul-anim/import.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void* ReadAll(const char* path, size_t* size)
{
    FILE* f = fopen(path, "rb");
    if (f == NULL)
    {
        return NULL;
    }
    (void)fseek(f, 0, SEEK_END);
    long n = ftell(f);
    (void)fseek(f, 0, SEEK_SET);
    void* bytes = n >= 0 ? malloc((size_t)n + 1) : NULL;
    if (bytes != NULL && fread(bytes, 1, (size_t)n, f) != (size_t)n)
    {
        free(bytes);
        bytes = NULL;
    }
    (void)fclose(f);
    *size = n >= 0 ? (size_t)n : 0;
    return bytes;
}

// Whether maniOpenGltf opens the bytes; *external whether a buffer
// waits for maniGltf_SupplyBuffer.
static bool OursOpens(maniBuilder* builder, const void* bytes, size_t size, bool* external)
{
    maniGltf* gltf = NULL;
    bool opened = maniOpenGltf(builder, bytes, size, &gltf).result == mani_success;
    uint32_t n = opened ? maniGltf_GetBufferCount(gltf) : 0;
    for (uint32_t b = 0; external != NULL && b < n; ++b)
    {
        size_t length = 0;
        *external = *external || maniGltf_GetBufferUri(gltf, b, &length) != NULL;
    }
    maniCloseGltf(gltf);
    return opened;
}

// Whether cgltf parses, loads and validates the bytes; *external whether
// a buffer's URI is not a data: URI. path is the file's, for
// cgltf_load_buffers, which reads no file when every buffer is inside.
static bool TheirsOpens(const void* bytes, size_t size, const char* path, bool* external)
{
    cgltf_options options;
    memset(&options, 0, sizeof options);
    cgltf_data* data = NULL;
    bool opened = cgltf_parse(&options, bytes, size, &data) == cgltf_result_success;
    for (cgltf_size b = 0; opened && external != NULL && b < data->buffers_count; ++b)
    {
        const char* uri = data->buffers[b].uri;
        *external = *external || (uri != NULL && strncmp(uri, "data:", 5) != 0);
    }
    opened = opened && (external == NULL || !*external) &&
             cgltf_load_buffers(&options, data, path) == cgltf_result_success &&
             cgltf_validate(data) == cgltf_result_success;
    cgltf_free(data);
    return opened;
}

// Seconds for reps opens of one side.
static double Opens(int side, long reps, maniBuilder* builder, const void* bytes, size_t size,
                    const char* path)
{
    double start = BenchSeconds();
    for (long r = 0; r < reps; ++r)
    {
        bool opened = side == 0 ? OursOpens(builder, bytes, size, NULL)
                                : TheirsOpens(bytes, size, path, NULL);
        (void)opened;
    }
    return BenchSeconds() - start;
}

int main(int argc, char** argv)
{
    if (argc < 4)
    {
        fprintf(stderr, "usage: gltf_differential REPS SIDE FILE...\n");
        return 2;
    }
    long reps = strtol(argv[1], NULL, 10);
    int side = (int)strtol(argv[2], NULL, 10);
    double seconds[2] = {0.0, 0.0};
    double megabytes = 0.0;
    int timed = 0;
    for (int i = 3; i < argc; ++i)
    {
        size_t size = 0;
        void* bytes = ReadAll(argv[i], &size);
        maniBuilderDef def = maniDefaultBuilderDef();
        maniBuilder* builder = NULL;
        if (bytes == NULL || maniCreateBuilder(&def, &builder) != mani_success)
        {
            fprintf(stderr, "%s: the file or a builder\n", argv[i]);
            free(bytes);
            return 2;
        }
        bool oursOutside = false;
        bool theirsOutside = false;
        bool ours = OursOpens(builder, bytes, size, &oursOutside);
        bool theirs = TheirsOpens(bytes, size, argv[i], &theirsOutside);
        bool external = oursOutside || theirsOutside;
        if (ours && theirs && !external)
        {
            ++timed;
            megabytes += (double)size / 1e6;
            for (int s = 0; s < 2; ++s)
            {
                if (side == s || side == 2)
                {
                    seconds[s] += Opens(s, reps, builder, bytes, size, argv[i]);
                }
            }
        }
        else
        {
            printf("left out %s: ours %s, cgltf %s%s\n", argv[i], ours ? "opens" : "refuses",
                   theirs ? "opens" : "refuses", external ? ", a buffer outside the file" : "");
        }
        maniDestroyBuilder(builder);
        free(bytes);
    }
    printf("%d of %d files opened by both, %.3f MB\n", timed, argc - 3, megabytes);
    static const char* const kSide[2] = {"Maul Anim's maniOpenGltf",
                                         "cgltf's parse, load_buffers and validate"};
    for (int s = 0; s < 2; ++s)
    {
        if ((side == s || side == 2) && timed > 0 && reps > 0)
        {
            double opens = (double)reps;
            printf("%s: %.1f us a file, %.1f us a megabyte\n", kSide[s],
                   seconds[s] / opens / (double)timed * 1e6, seconds[s] / opens / megabytes * 1e6);
        }
    }
    return timed > 0 ? 0 : 1;
}
