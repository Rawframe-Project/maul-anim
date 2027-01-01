// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Laws that hold for any graph (graph_laws.h), on a graph and a play made
// from the input: a graph in a mirrored world is its mirror image, and a
// part that no update reaches changes nothing. So it finds results that
// are wrong and finite. test_graph_laws tries the same on a generator's
// bytes. Run as fuzz_graph_laws <corpus dir>.

#include "graph_laws.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size);

int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size)
{
    if (s_law.builder == NULL && !LawSetup())
    {
        abort();
    }
    const char* broken = LawTry(data, size);
    if (broken != NULL)
    {
        fprintf(stderr, "%s\n", broken);
        abort();
    }
    return 0;
}
