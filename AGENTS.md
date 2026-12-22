# Maul Anim

A C library of skeletal animation: clip sampling and compression, blending, graphs, motion matching, IK, spring bones, ragdolls, retargeting and skinning, with glTF and FBX import. [overview.md](docs/internals/overview.md) explains how the parts fit, and [maul-conventions.md](docs/internals/maul-conventions.md) has the Maul family's rules. Tests, documentation and pull requests follow the [repository standard](https://github.com/Rawframe-Project/.github/blob/main/docs/repository-standard.md).

It never compromises on:

1. **Same bits everywhere,** on every platform, compiler and SIMD backend ([determinism.md](docs/internals/determinism.md)). Hosts pin results by hash.
2. **No allocation at run time.** Assets are views over the caller's bytes. Only builders, importers and the trainer allocate.
3. **Hostile input.** Every file, text, saved state and argument is refused with a status and a location, in every build. Opening a file checks every byte once.
4. **Measured against the best open rivals,** never asserted ([size-and-performance.md](docs/internals/size-and-performance.md)).

## Commands

```sh
tools/check.sh quick                                     # what the pre-push hook runs; builds nothing
tools/check.sh changed                                   # adds the ASan suites
tools/check.sh pr                                        # what the pull request check runs; full goes further
cmake --preset linux-clang-20-asan && cmake --build --preset linux-clang-20-asan
ctest --preset linux-clang-20-asan -L '^clip$'           # one suite: test/test_<label>.c
tools/fuzz.sh run out/linux-fuzz 60                      # every fuzz target for a minute (preset linux-fuzz)
```

CI is the full check: before a push, run the tests the change reaches, not a whole tier.

## What to know before a change

- **Results are pinned by hosts.** A new arithmetic order, constant or quaternion hemisphere changes bits; a deliberate change names its effect in the pull request.
- **Files.** Every kind uses the container in `src/container.h`; a change to its bytes raises that kind's format version. A file built for a skeleton records its identity, and every pairing compares it.
- **Offline split.** Builders, importers, the compressor, the JSON forms and the trainer build only with `MAUL_ANIM_OFFLINE`. Runtime code never includes a builder.
- **Float environment.** A public function that computes floats does its work in a `MANI_NOINLINE` worker inside the library's environment ([determinism.md](docs/internals/determinism.md#the-floating-point-environment)).
- **Host code** (the allocator and the task hooks) is called only through `src/host_code.h`, in the host's floating-point environment.
- **SIMD kernels** use the header's separate multiply and add, no estimates, and match their scalar code bit for bit.
- **Generated files** come from the generators in `tools/` ([development.md](docs/operations/development.md#generated-sources-and-test-data)).
- **Shared family files.** A file that also exists under `maul/files/` in the organization's `.github` repository, or that `maul/libraries.txt` there names for this library, is synced from it. Change it there first.

## Testing

- References are written in the test, in binary64, from the method's description. Do not compare the library with its own earlier output beyond a few golden scenes.
- Every opener has tests that change a file at each byte a check reads, and a fuzz target.
- A field added to a source struct gets its line in the padding table (`test/source_padding.h` or `test/graph_padding.h`).
- Input that could be read past its end goes in a heap allocation of exactly its length, so AddressSanitizer sees an overread.
- A comparison with another library builds both sides with the same compiler, architecture and flags.

## Pull requests

Scopes: `math`, `skeleton`, `pose`, `clip`, `compress`, `blend`, `rootmotion`, `graph`, `match`, `learned`, `ik`, `spring`, `ragdoll`, `retarget`, `mirror`, `skin`, `morph`, `format`, `import`, `gltf`, `fbx`, `build`, `bench`, `tools`, `family`.

A change of results (a pose's bits, a clip's bytes, a format version) says so. A change meant for speed or size gives instruction counts before and after from one machine.
