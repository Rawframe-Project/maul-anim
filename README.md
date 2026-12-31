<h1 align="center">Maul Anim</h1>

<p align="center"><b>Character animation in C, the same to the last bit on every machine.</b><br>
Clips, graphs, motion matching, inverse kinematics, retargeting and skinning, with glTF and FBX import.<br>
No dependencies. No allocation at run time. MIT.</p>

<p align="center">
<a href="https://github.com/Rawframe-Project/maul-anim/actions/workflows/ci.yml"><img src="https://github.com/Rawframe-Project/maul-anim/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
<a href="https://github.com/Rawframe-Project/maul-anim/releases"><img src="https://img.shields.io/github/v/release/Rawframe-Project/maul-anim?color=ff7a1a" alt="Release"></a>
<a href="LICENSE"><img src="https://img.shields.io/github/license/Rawframe-Project/maul-anim?color=565d65" alt="License: MIT"></a>
<a href="https://scorecard.dev/viewer/?uri=github.com/Rawframe-Project/maul-anim"><img src="https://api.scorecard.dev/projects/github.com/Rawframe-Project/maul-anim/badge" alt="OpenSSF Scorecard"></a>
</p>

<p align="center"><img src="docs/media/run.webp" width="100%" alt="A crash test dummy with its skeleton drawn over it walks across broken concrete slabs and breaks into a run. Three bars at the left show how much of the pose comes from the walk, the jog and the sprint."></p>

<p align="center"><b>Clips go in, one pose comes out, and it fits the world.</b></p>

<p align="center"><a href="docs/user/getting-started.md">Get started</a> · <a href="docs/user/graphs.md">Animation graphs</a> · <a href="https://rawframe-project.github.io/maul-anim/">Documentation</a> · <a href="https://rawframe-project.github.io/maul-anim/api.html">API reference</a></p>

Maul Anim read a walk, a jog and a sprint from glTF files. One graph blends them by speed, keeps the strides in step and sets the feet on the slabs. The program gave it the speed and the height of the ground, and got back the bones drawn in white. POSE is a hash of every bone in every frame so far. The dummy, the floor and the light are drawn in Blender; the flat figure further down is drawn by a small script.

## See it move

<table>
<tr>
<td width="50%"><img src="docs/media/feet.webp" width="100%" alt="The same steps twice, close to the ground. With the clips alone the shoes sink into the concrete slabs. Placed and locked, they stand on them."><br><b>Feet that stand.</b> Set on the ground the program names, and held there.</td>
<td width="50%"><img src="docs/media/look.webp" width="100%" alt="A lamp moves around a standing dummy. Its back, neck and head turn to follow it."><br><b>Eyes on a target.</b> Back, neck and head share the turn.</td>
</tr>
<tr>
<td><img src="docs/media/bodies.webp" width="100%" alt="A short and broad dummy, a middle one and one with long legs walk side by side with the same movement."><br><b>One walk, three bodies.</b> Each keeps its own bones and its own stride. Retargeting alone does not set the feet; foot placement does.</td>
<td><img src="docs/media/blend.webp" width="100%" alt="Three dummies move in place: a walk at the left, a sprint at the right, and between them one that changes from the first to the second and back."><br><b>Blending.</b> Any pose between two clips.</td>
</tr>
<tr>
<td><img src="docs/media/flat.webp" width="100%" alt="A flat cut-out runner with its bones drawn over it goes from a walk to a run, reaches for a hanging lantern, closes its hand on it and carries it on."><br><b>2D characters.</b> Flat parts hang from the bones, and a track in a clip swaps the open hand for a closed one.</td>
<td><img src="docs/media/springs.webp" width="100%" alt="The same flat runner twice. With the clip alone its scarf stays stiff; with spring bones it swings behind the run."><br><b>Spring bones.</b> Scarves, hair and tails follow the motion.</td>
</tr>
</table>

There is no separate 2D skeleton: [a 2D character](docs/user/2d-characters.md) is a skeleton whose bones lie in one plane, so blending, inverse kinematics and spring bones work on it as they are. Its rig comes from glTF, FBX or the program's own code; Spine's files are not read.

## Feet that stand

The clips were made for a flat floor. On the slabs their feet go up to 34 cm into the concrete, and slide up to 10 cm while they stand. Two nodes of the graph change that: one sets each foot on its ground and lowers the hips to reach, the other holds a standing foot where it landed. On the slabs the feet then go in by 1.4 cm at most, and a standing foot slides less than 0.3 cm.

```json
{"kind": "footPlacement", "inputs": [0], "pelvis": "pelvis", "drop": 0.35, "tilt": 0.4,
 "feet": [{"hip": "thigh_l", "knee": "calf_l", "ankle": "foot_l", "ground": "groundL", "normal": "normalL"},
          {"hip": "thigh_r", "knee": "calf_r", "ankle": "foot_r", "ground": "groundR", "normal": "normalR"}]}
```

The ground is the program's own: a ray down from each foot, from any physics engine. [Inverse kinematics and physics](docs/user/ik-and-physics.md) has the solvers, from two bones to the whole body, spring bones for hair and tails, and the seam to ragdolls.

## The same pose everywhere

Every result is the same bits on every platform, compiler and vector backend. A server can test a hit against the pose the player saw, a replay needs only the parameters, and a character's whole state saves to bytes and restores. [How determinism works](docs/internals/determinism.md) explains what holds that promise.

## What is inside

- **Clips**: sampled at any time at the same cost, and compressed within an error measured on the skeleton.
- **Graphs**: blend spaces, state machines, one-shots, masks, additive layers, sync by phase or by markers, events and root motion. Written as JSON or built from structs, and shared by any number of characters.
- **Motion matching**: an exact search over a database of clips, and learned motion matching with a trainer in the library.
- **Inverse kinematics**: two-bone, aim, CCD, FABRIK and full-body solvers, foot placement and foot lock.
- **Retargeting and mirroring**: between rigs of other proportions and rests.
- **Skinning**: linear, dual quaternion, blended and centers of rotation, morph targets, and palettes for graphics cards.
- **Import**: glTF 2.0 with meshopt and Draco compression, VRM spring bones and physics bodies, and FBX, binary and ASCII.
- **Careful with files**: every file is checked before it is used, and a bad one is refused with a reason.

## How fast is it?

<img src="docs/media/benchmark.svg" width="100%" alt="Maul Anim against ACL 3ee5685, clips: compress 46 clips 0.15 to 1 s, play a clip forward 183 to 541 ns, jump anywhere in a clip 617 to 521 ns. Maul Anim against ozz-animation 0.17.0, poses: pose to model space 154 to 231 ns, two-bone IK, four at once 99 to 124 ns, blend two poses 83 to 102 ns, aim IK, four at once 76 to 72 ns, two-bone IK, one alone 250 to 124 ns, aim IK, one alone 196 to 72 ns. Maul Anim against cgltf 1.15, files: open a glTF of 3.2 MB 234 to 563 µs, open a glTF of 5 KB 14.7 to 14 µs.">

Each heading is one match. The bar runs to the side of the winner, orange for Maul Anim and grey for the rival, and the two times stand on the right. The bars are on a logarithmic scale: read the factors, not the lengths.

- **Ahead:** compressing clips, playing them, blending poses and opening large files.
- **Behind:** jumping to any moment of a clip, since every call first checks the clip it is given, and solving a single IK chain, which takes two to three times ozz's time. Only four at once are level or faster. ozz's times include the model pass that a program with a pose in local space needs first.
- **Size:** the compressed clips are 10% larger than ACL's, with a third of its largest error: 0.10 against 0.31 mm.
- **Not in the chart:** Draco and meshoptimizer, where two targets are not met yet, and the comparisons with Godot and ufbx.

The times were taken while other jobs ran, so take a small factor as even. ACL is measured at its commit [3ee5685](https://github.com/nfrechette/acl/tree/3ee568542eca4428e1041908b4a644b98e7885bd) of September 2025. The [size and performance page](docs/internals/size-and-performance.md) has the method, every number and the open targets.

## Quick start

You need CMake 3.25 and a C23 compiler: GCC 14, Clang 19 or newer, Apple Clang, or `clang-cl` on Windows. Your own code can be C17 or C++17.

```sh
git clone https://github.com/Rawframe-Project/maul-anim.git
cd maul-anim
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
cmake --install build --prefix /path/to/prefix
```

On Windows, add `-T ClangCL` to the first `cmake` line and `--config Release` to the other two. Visual Studio needs its component "C++ Clang tools for Windows" for that.

On Ubuntu 24.04, whose default compiler is older, install `gcc-14` and add `-DCMAKE_C_COMPILER=gcc-14` to the first `cmake` line, in a fresh build directory. Then, in your project:

```cmake
find_package(maul-anim REQUIRED CONFIG)
target_link_libraries(game PRIVATE maul-anim::maul-anim)
```

`pkg-config maul-anim` works too.

**Platforms:** Linux on x86-64 and arm64, macOS, Windows, and the web through Emscripten. x86-64 builds use AVX2 and FMA: a program calls `maniCheckCpu` first, and `-DMAUL_ANIM_SIMD=scalar` builds for older processors, with the same results. Web builds use WebAssembly's 128-bit vectors, which every major browser has; the same option builds without them.

## What to know first

- **Below 1.0.** A minor release may change the API, the results or the file formats; the [changelog](CHANGELOG.md) says which. Files are built again from their sources.
- **It is a library, not an editor.** Clips come from the tools artists already use, graphs from JSON or from code.
- **Memory and threads are the program's.** The runtime allocates nothing and starts no thread. The importers, builders and the compressor can be left out of a shipping build.

## Learn more

[Skeletons and clips](docs/user/skeletons-and-clips.md) · [Importing](docs/user/importing.md) · [Animation graphs](docs/user/graphs.md) · [Motion matching](docs/user/motion-matching.md) · [Retargeting](docs/user/retargeting-and-mirroring.md) · [Skinning](docs/user/skinning.md) · [2D characters](docs/user/2d-characters.md) · [All pages](docs/README.md)

Maul Anim is one of the Maul libraries, standalone C libraries that share one set of conventions. For the ground under the feet there is [Maul3D](https://github.com/Rawframe-Project/maul3d), a physics engine.

## Contributing

Bug reports and questions are welcome. Pull requests are accepted for issues a maintainer has approved; see [CONTRIBUTING.md](https://github.com/Rawframe-Project/.github/blob/main/CONTRIBUTING.md). Maul Anim is developed with AI coding agents, directed and reviewed by its maintainers; outside contributions follow the [AI policy](https://github.com/Rawframe-Project/.github/blob/main/AI_POLICY.md).

## License

Maul Anim is under the [MIT license](LICENSE). Some of its source files follow other projects' code and stay under those projects' licenses too. Each says at its top what is theirs and what is ours, and the [overview](docs/internals/overview.md#where-the-code-comes-from) lists them:

- The Draco decoder follows Google's [Draco](https://github.com/google/draco), under the [Apache License 2.0](LICENSES/Apache-2.0-draco.txt), whose entropy decoder is based on [libvpx](https://chromium.googlesource.com/webm/libvpx)'s, under a [BSD license](LICENSES/BSD-3-Clause-libvpx.txt). The triangle decoder of the other mesh codec follows [meshoptimizer](https://github.com/zeux/meshoptimizer), under the [MIT license](LICENSES/MIT-meshoptimizer.txt).
- Much of the FBX importer follows [ufbx](https://github.com/ufbx/ufbx), under the [MIT license](LICENSES/MIT-ufbx.txt).
- The trajectory springs, the learned model's evaluation and training, and the cost of a match follow Daniel Holden's [Motion-Matching](https://github.com/orangeduck/Motion-Matching), under the [MIT license](LICENSES/MIT-motion-matching.txt).
- The training step is [PyTorch](https://github.com/pytorch/pytorch)'s AdamW, under a [BSD license](LICENSES/BSD-3-Clause-pytorch.txt).
- The two-bone and aim solvers follow [ozz-animation](https://github.com/guillaumeblanc/ozz-animation), under the [MIT license](LICENSES/MIT-ozz-animation.txt), and the compressor's search [ACL](https://github.com/nfrechette/acl), under the [MIT license](LICENSES/MIT-acl.txt).
- The step of the least squares full-body solver follows [Samuel R. Buss's code](https://mathweb.ucsd.edu/~sbuss/ResearchWeb/ikmethods/index.html), under a [zlib-style license](LICENSES/Zlib-buss-ik.txt), and a triangulated blend space outside its triangles [Godot](https://github.com/godotengine/godot), under the [MIT license](LICENSES/MIT-godot.txt).
- A spring bone's step follows the [VRM specification](https://github.com/vrm-c/vrm-specification) as [UniVRM](https://github.com/vrm-c/UniVRM) runs it, under the [MIT license](LICENSES/MIT-univrm.txt).
- The decimal reader follows [fast_float](https://github.com/fastfloat/fast_float), under the [MIT license](LICENSES/MIT-fast_float.txt), and [Go](https://go.dev)'s strconv, under a [BSD license](LICENSES/BSD-3-Clause-go.txt).
- The inflate follows Mark Adler's puff from [zlib](https://github.com/madler/zlib), under the [zlib license](LICENSES/Zlib-puff.txt), and the sine, cosine and logarithm follow or take constants from [fdlibm](https://www.netlib.org/fdlibm), under [Sun's notice](LICENSES/SunPro-fdlibm.txt).

If you pass the library on, as source or inside a program, pass on `LICENSE` and the texts in [LICENSES/](LICENSES) with it. An installed package has them all in `share/licenses/maul-anim/`.

The test files under `test/data/` carry their own licenses, named in each folder's `README.md`. The clips in the pictures come from [Mesh2Motion](https://github.com/Mesh2Motion/mesh2motion-app), CC0.
