// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The ufbx differential's opening times (#38): every file both
// open, opened reps times by maniOpenFbx (a builder made once a file,
// the document closed after each open) and by ufbx_load_memory with the
// comparison's options (the scene freed after each load), the bytes
// read into memory first. Prints each side's time a file and a
// megabyte over the files both open; a file one side refuses is named
// and left out. side 0 runs Maul Anim alone, 1 ufbx alone, 2 both, so
// a side's instructions an open of every file are the difference of
// two runs with different reps.

#include "bench_clock.h"
#include "fbx_differential.h"
#include "ufbx.h"

#include "maul-anim/base.h"
#include "maul-anim/build.h"
#include "maul-anim/import.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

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

static bool OursOpens(maniBuilder* builder, const void* bytes, size_t size)
{
    maniFbx* fbx = NULL;
    bool opened = maniOpenFbx(builder, bytes, size, &fbx).result == mani_success;
    maniCloseFbx(fbx);
    return opened;
}

static bool TheirsOpens(const void* bytes, size_t size)
{
    ufbx_load_opts options = {0};
    ufbx_error error;
    ufbx_scene* scene = ufbx_load_memory(bytes, size, &options, &error);
    ufbx_free_scene(scene);
    return scene != NULL;
}

// Seconds for reps opens of one side.
static double Opens(int side, long reps, maniBuilder* builder, const void* bytes, size_t size)
{
    double start = BenchSeconds();
    for (long r = 0; r < reps; ++r)
    {
        bool opened = side == 0 ? OursOpens(builder, bytes, size) : TheirsOpens(bytes, size);
        (void)opened;
    }
    return BenchSeconds() - start;
}

int FbxOpenTimes(long reps, int side, char** paths, int count)
{
    double seconds[2] = {0.0, 0.0};
    double megabytes = 0.0;
    int timed = 0;
    for (int i = 0; i < count; ++i)
    {
        size_t size = 0;
        void* bytes = ReadAll(paths[i], &size);
        maniBuilderDef def = maniDefaultBuilderDef();
        maniBuilder* builder = NULL;
        if (bytes == NULL || maniCreateBuilder(&def, &builder) != mani_success)
        {
            fprintf(stderr, "%s: the file or a builder\n", paths[i]);
            free(bytes);
            return 2;
        }
        bool ours = OursOpens(builder, bytes, size);
        bool theirs = TheirsOpens(bytes, size);
        if (ours && theirs)
        {
            ++timed;
            megabytes += (double)size / 1e6;
            for (int s = 0; s < 2; ++s)
            {
                if (side == s || side == 2)
                {
                    seconds[s] += Opens(s, reps, builder, bytes, size);
                }
            }
        }
        else
        {
            printf("left out %s: ours %s, ufbx %s\n", paths[i], ours ? "opens" : "refuses",
                   theirs ? "opens" : "refuses");
        }
        maniDestroyBuilder(builder);
        free(bytes);
    }
    printf("%d of %d files opened by both, %.3f MB\n", timed, count, megabytes);
    static const char* const kSide[2] = {"Maul Anim's maniOpenFbx", "ufbx's ufbx_load_memory"};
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
