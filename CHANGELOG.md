# Changelog

All notable changes to this project are recorded here, grouped as
Added, Changed, Fixed, Removed and Security. The project uses
[Semantic Versioning](https://semver.org/). Before 1.0.0, any release
may change the API, the ABI and every data format.

## [0.18.0](https://github.com/Rawframe-Project/maul-anim/compare/v0.17.0...v0.18.0) (2027-01-01)


### ⚠ BREAKING CHANGES

* **format:** the bytes of every built file change once more, at offsets 16 to 21 of the header. Files of earlier releases with the same format version open as before.

### Added

* **skin:** write a pose's palette as a shader's rows in one call ([#435](https://github.com/Rawframe-Project/maul-anim/issues/435)) ([69064f5](https://github.com/Rawframe-Project/maul-anim/commit/69064f5c192895ead32a6f6d379d66116799d29b))


### Fixed

* **format:** leave the library's version out of built files ([#430](https://github.com/Rawframe-Project/maul-anim/issues/430)) ([5b5b1bc](https://github.com/Rawframe-Project/maul-anim/commit/5b5b1bc4c63bed8cdee6ded83857a740ef61baf8))


### Changed

* **clip:** read a compressed pose's channels eight at a time ([#429](https://github.com/Rawframe-Project/maul-anim/issues/429)) ([7568d1e](https://github.com/Rawframe-Project/maul-anim/commit/7568d1e377a0185ef7216107d52b7853438e945f))

## [0.17.0](https://github.com/Rawframe-Project/maul-anim/compare/v0.16.0...v0.17.0) (2027-01-01)

### Changed

- **Breaking:** an FBX clip is refused, with `maniImportReasonBuild` and
  `maniBuildReasonTiming`, when it takes more steps to read and sample than
  it may. A step is a model or a channel at a sample, or a key, property or
  connection read. A clip may take 67,108,864, one for each byte of the
  document, and at each sample 16 for each bone and 4 for each float track.
  A character of 300 bones with all three channels on ten layers still
  fits for eight minutes at 30 samples a second. A lower sample
  rate may take a clip that is refused. Before, a file of less than 100 KB
  could keep the importer busy for hours
  ([#422](https://github.com/Rawframe-Project/maul-anim/pull/422),
  [#426](https://github.com/Rawframe-Project/maul-anim/pull/426)).
- **Breaking, may change results:** `maniBuildFbxSkeleton` looks at the
  document's clips for bones that need a helper within the same bound, over
  all of them together. Past it, each model that ignores its parent's scale
  gets its helper unseen. Such a skeleton plays the same, but may have more
  bones than in 0.16.0. Then its identity changes, and its clips are built
  again. The 89 skeletons and 96 clips of ufbx's 690 test files are byte
  for byte the same
  ([#422](https://github.com/Rawframe-Project/maul-anim/pull/422)).
- `maniCompressClip` is 3.0 times as fast as in 0.16.0 with AVX2, 1.9 times
  with SSE2 and 1.5 times on an Apple M5, for a person of 66 bones in
  smooth motion at 120 samples a second, and gives the same bytes. Motion
  that is mostly noise gains less, and with SSE2 a single such clip can
  take up to 19 % more instructions. At its peak a call for such a person
  takes 1.3 MB from the allocator, where it took 0.8
  ([#423](https://github.com/Rawframe-Project/maul-anim/pull/423)).
- A clip cursor costs no more than sampling without one when each pose
  passes both samples of the last, as a clip of 120 samples a second played
  60 times a second does. Before, such a pose took up to half as long
  again. A cursor takes 4 bytes more
  ([#424](https://github.com/Rawframe-Project/maul-anim/pull/424)).
- No file format changed: what 0.16.0 built opens as before. States saved
  by 0.16.0 are refused, as every release refuses those of another.
- The guide says when a cursor pays and when to leave it out, and what an
  import from an untrusted file may cost with and without a memory budget
  ([#424](https://github.com/Rawframe-Project/maul-anim/pull/424),
  [#426](https://github.com/Rawframe-Project/maul-anim/pull/426)).

## [0.16.0](https://github.com/Rawframe-Project/maul-anim/compare/v0.15.0...v0.16.0) (2027-01-01)

### Added

- A glTF clip takes its sample rate from its keys. With a rate of 0 it
  gets the rate every key lies on, such as 24 for an animation made at 24,
  and for keys that lie on none the first of 30, 60, 120 and 240 at which
  no bone strays by more than 1 mm. Before, it was always 30, and a jog
  keyed at 24 had a foot 52 mm off
  ([#412](https://github.com/Rawframe-Project/maul-anim/pull/412)).
- `maniGltfClipReport` tells what an imported clip has become: its
  channels, its rate, and how far its bones stray from the document's
  curves, in meters as the scene shows them, with the time and the bone
  ([#412](https://github.com/Rawframe-Project/maul-anim/pull/412)).

### Changed

- **Breaking, changes results:** a glTF clip imported with a sample rate
  of 0 has the rate of its keys, so its samples, its size and its identity
  change unless every key lies on a 30th of a second. A program that wants
  30 asks for it
  ([#412](https://github.com/Rawframe-Project/maul-anim/pull/412)).
- **Breaking:** `maniBuildGltfClip` takes a `maniGltfClipReport*` as its
  last argument, where it took a `uint32_t*` for the number of channels.
  That number is the report's `channelCount`
  ([#412](https://github.com/Rawframe-Project/maul-anim/pull/412)).
- **Breaking, changes the format:** spring set files have format version 5
  and are built again from their sources
  ([#415](https://github.com/Rawframe-Project/maul-anim/pull/415)).
- No other file format changed: what 0.15.0 built opens as before. States
  saved by 0.15.0 are refused, as every release refuses those of another.

### Fixed

- **Breaking, changes results:** a spring set that steps at another rate
  than the one its values were tuned at swings as it does at that rate.
  Before, hair with VRM's usual values swung 22 % less at 30 steps a second
  than at 60, and 24 % more at 240. Now the swing lies within 3 % of that
  at 60 from 45 to 240 steps, and within 5 % at 30. A step at another rate
  takes 19 % more instructions than in 0.15.0, and one at the reference
  rate 2 %. A set that steps at its reference rate, which is the default,
  gives the same bits
  ([#415](https://github.com/Rawframe-Project/maul-anim/pull/415),
  [#420](https://github.com/Rawframe-Project/maul-anim/pull/420)).
- **Breaking, changes results:** where a state machine, a motion matching
  node or a learned node is read by several parents, the inertialize node
  that gives it the most weight eases its jumps, and none does where it
  has no weight. Before, it was the first one's in the file's order, also
  at weight 0, and the jump was seen
  ([#410](https://github.com/Rawframe-Project/maul-anim/pull/410)).
- **Breaking, changes results:** `maniBuilder_MeasureClip` gives the whole
  angle of a rotation error, where it gave half, and looks three times
  between two samples, where it may find larger errors than before
  ([#412](https://github.com/Rawframe-Project/maul-anim/pull/412)).
- **Breaking:** a glTF clip with its placement folded is refused, with
  `maniBuildReasonTiming`, when the nodes from the outermost that moves to
  the root, times the samples, pass 16,777,216. Such a file of a few
  hundred kilobytes could keep the importer busy for hours. The nodes
  above the root are now read once: a chain of 302 over 100 s takes 0.5 s
  where it took 3.9
  ([#417](https://github.com/Rawframe-Project/maul-anim/pull/417)).
- An instance's clip cursors are aligned to 8 on 32-bit x86, where they
  were refused and the graph did not play. No supported platform was
  touched ([#416](https://github.com/Rawframe-Project/maul-anim/pull/416)).

## [0.15.0](https://github.com/Rawframe-Project/maul-anim/compare/v0.14.0...v0.15.0) (2027-01-01)

### Changed

- **Breaking, changes results:** beneath a mirror node IK, full-body and
  foot placement nodes take their goals, grounds, normals and poles as
  the character is drawn. Before, a hand sent to a handle on the right
  reached to the left. Each is for the bone that is drawn in the named
  one's place: the node's left foot takes the ground under the right foot
  that is drawn, and a rotation goal is that bone's too. The poles of a
  foot lock node follow. A program that mirrored these values itself for
  such a node no longer does
  ([#403](https://github.com/Rawframe-Project/maul-anim/pull/403)).
- **Breaking, changes results:** beneath a mirror node a pose parameter
  is the pose that is drawn, as a physics engine has it. Before, a
  ragdoll that fell to its left was drawn falling to its right. A mask
  over it beneath the mirror names the bones of the other side. A program
  that mirrored the pose itself no longer does
  ([#406](https://github.com/Rawframe-Project/maul-anim/pull/406)).
- **Breaking, changes results:** a node that several parents read at
  different speeds plays at their average by weight. Before, it took the
  speed of the first in the file's order, also of one that gave it no
  weight, and its speed jumped in a fade between two states that share a
  clip ([#407](https://github.com/Rawframe-Project/maul-anim/pull/407)).
- No file format changed: graphs and other files built with 0.14.0 open as
  before, and give the new results. States saved by 0.14.0 are refused, as
  every release refuses those of another.
- The page on graphs says how to keep a footstep from sounding twice as
  one clip fades into another: a marker at each step, at the same time as
  its event
  ([#407](https://github.com/Rawframe-Project/maul-anim/pull/407)).

## [0.14.0](https://github.com/Rawframe-Project/maul-anim/compare/v0.13.0...v0.14.0) (2027-01-01)

### Added

- Events that last. An event can have a duration, for a weapon's trail or
  a hit window, and an update lists a begin and an end for it. Every
  begin gets its end, also when the clip is left, sought or loses its
  weight. `maniGraphInstance_GetLastingEvents` lists what is under way
  ([#376](https://github.com/Rawframe-Project/maul-anim/pull/376)).
- A state machine goes where the program says. Its `target` names an int
  parameter that holds the state to be in; the machine takes the way of
  the fewest transitions there and stays
  ([#378](https://github.com/Rawframe-Project/maul-anim/pull/378)).
- The same graph with other clips. `maniGraphInstance_Continue` lets an
  instance go on where another stands whose graph differs only in its
  clips, at once or eased, as when a character draws a sword.
  `maniGraphBinding_GetGaps` lists what a graph waits for and its clips
  do not have
  ([#379](https://github.com/Rawframe-Project/maul-anim/pull/379)).
- Wind on spring bones as the air's velocity. Each joint's drag slows its
  tail against the air, so one wind is right for a light mane and a heavy
  tail in the same set. `maniSpringState_Step` takes it, and a graph's
  spring node has an `air` parameter
  ([#389](https://github.com/Rawframe-Project/maul-anim/pull/389)).
- Drag that grows with the speed. With `dragGrowth` one tail hangs heavy
  in a breeze, streams in a gallop and still swings after a stop. The
  page on physics gives the angle a tail hangs at, to choose the values
  by. It is 0 by default, which keeps VRM's constant drag to the bit
  ([#394](https://github.com/Rawframe-Project/maul-anim/pull/394)).

### Changed

- **Breaking:** build clips, graphs and spring sets again, and with them
  the motion databases and learned models that name a clip by its
  identity. The clip format is version 7, the graph format version 12 and
  the spring set format version 4; files of earlier versions are refused
  ([#376](https://github.com/Rawframe-Project/maul-anim/pull/376),
  [#378](https://github.com/Rawframe-Project/maul-anim/pull/378),
  [#394](https://github.com/Rawframe-Project/maul-anim/pull/394)).
- **Breaking:** states saved by an earlier version are refused, both a
  graph instance's (`maniGraphInstance_Save`) and a spring state's
  (`maniSpringState_Save`). Instances and spring states take more
  memory: ask `maniGraphBinding_GetInstanceSize` and
  `maniSpringSet_GetStateSize` again
  ([#376](https://github.com/Rawframe-Project/maul-anim/pull/376),
  [#380](https://github.com/Rawframe-Project/maul-anim/pull/380),
  [#389](https://github.com/Rawframe-Project/maul-anim/pull/389)).
- **Breaking:** `maniSpringState_Step` takes the air's velocity after the
  force. Pass NULL to keep the results as they were
  ([#389](https://github.com/Rawframe-Project/maul-anim/pull/389)).
- **Breaking:** structs have a field more at their end.
  `maniGraphSpringNodeSource` has `air`: set it to `MANI_NO_PARAMETER`
  where a graph gives none, since 0 names the first parameter.
  `maniEventSource`, `maniClipEvent`, `maniGraphEvent`,
  `maniGraphMachineNodeSource` and `maniSpringJointSource` have one that
  is right at 0 or NULL
  ([#376](https://github.com/Rawframe-Project/maul-anim/pull/376),
  [#378](https://github.com/Rawframe-Project/maul-anim/pull/378),
  [#389](https://github.com/Rawframe-Project/maul-anim/pull/389),
  [#394](https://github.com/Rawframe-Project/maul-anim/pull/394)).
- **Breaking, changes results:** an update that plays a clip backward
  lists its events last first, where it listed them by index
  ([#376](https://github.com/Rawframe-Project/maul-anim/pull/376)).
- **Breaking, changes results:** an inertialize node that an update gives
  no weight is cleared. An easing that was asked for or under way does
  not wait for the node to be weighed again; the node then gives its
  input as it is. Before, it could show a pose long past
  ([#379](https://github.com/Rawframe-Project/maul-anim/pull/379)).

### Fixed

- **Breaking, changes results:** a bone that dead blending eases stays on
  the side chosen at the jump until the way round passes five sixths of a
  turn. Before, it changed sides at half a turn and jumped
  ([#380](https://github.com/Rawframe-Project/maul-anim/pull/380)).
- **Breaking, changes results:** a spring joint's limit holds in the pose
  that is drawn. Between two steps, and beside a collider, a tail could
  be drawn outside it: a limit of 0.4 radians was passed by 0.22 at 250
  frames a second and by 0.44 with a ball in the limit's middle. A tail
  whose collider fills its limit stays in the collider
  ([#382](https://github.com/Rawframe-Project/maul-anim/pull/382)).
- **Breaking, changes results:** nodes that do not play no longer act on
  what lies beneath them. Where no parent reached a blend, mask,
  additive, blend space, select, time scale or seek node, as in a
  select's input that is not chosen or a machine's state without weight
  ([#384](https://github.com/Rawframe-Project/maul-anim/pull/384)):
  - a clip that is also read elsewhere could stand still, and now keeps
    the speed and the seek of the place that plays;
  - triggers were used up unseen, and now wait until the node that reads
    them is reached. A program that no longer wants one sets it back to
    0;
  - turn limit and foot lock nodes beneath now drop what they hold;
  - `maniGraphInstance_InspectNode` gives for such a select the input it
    chose last.
- **Breaking, changes results:** only a clip that a parent reached leads
  its sync group: the first declared leader among those, else the one
  weighed most. A group whose declared leader does not play no longer
  stands still, nor does one without a declared leader where every clip
  that plays has a weight of 0 and another came first. In a group of
  which no clip is reached every playhead stays where it is
  ([#387](https://github.com/Rawframe-Project/maul-anim/pull/387)).
- **Breaking, changes results:** spring and foot lock nodes beneath a
  mirror node work in the world as it is drawn. Before, a character drawn
  mirrored had its hair blown against the wind, and a planted foot slid
  as the character moved to the side. A program that mirrored the place,
  the wind or the force itself for such a node no longer does
  ([#391](https://github.com/Rawframe-Project/maul-anim/pull/391)).
- **Breaking, changes results:** motion matching and learned nodes beneath
  a mirror node take the path asked for as the character that is drawn is
  to walk it. Before, one asked to go right walked left. A program that
  mirrored the path itself for such a node no longer does
  ([#392](https://github.com/Rawframe-Project/maul-anim/pull/392)).

## [0.13.0](https://github.com/Rawframe-Project/maul-anim/compare/v0.12.0...v0.13.0) (2027-01-01)

### Fixed

- Easing after an evaluation of some bones only
  (`maniGraphInstance_EvaluateSubset`) on a graph with an inertialize
  node. A bone left out of a plan now starts the next jump from where it
  was last evaluated, without speed; before, it could start from an older
  output, from scale 0 when it had never been evaluated, or from what
  stood in the scratch. A state saved from such an instance no longer
  depends on the scratch, which could also make it one that
  `maniGraphInstance_Restore` refuses. **Changes results:** jumps after a
  change of plan start elsewhere than in 0.12.0, and states of such
  instances hold other values, so renew hashes pinned on them. Instances
  that are only evaluated whole keep every bit
  ([#372](https://github.com/Rawframe-Project/maul-anim/pull/372)).
- A clip cursor starts over when it meets a clip with another number of
  animated float tracks at the same address and with the same identity.
  Only a crafted file can have both. This guards the new layout of the
  cursor below; no release had the fault
  ([#369](https://github.com/Rawframe-Project/maul-anim/pull/369)).

### Changed

- **Breaking:** a WebAssembly build uses the fixed 128-bit vectors by
  default, with the same bits in every result. It needs Chrome 91,
  Firefox 89, Safari 16.4 or Node 16.4; an older engine refuses the
  whole module. To run there, build with `-DMAUL_ANIM_SIMD=scalar`, and
  choose the module before loading it. `maniGetSimdBackend` answers
  `simd128`. Under Node 22 on one x86-64 machine a graph's frame of two
  compressed clips on 64 bones takes 2.7 microseconds instead of 6.8. A
  search of a motion database takes 5% longer
  ([#368](https://github.com/Rawframe-Project/maul-anim/pull/368)).
- **Breaking:** on the web a full clip cursor takes more memory than
  before, since it holds its samples as the other vector builds do:
  5,936 bytes instead of 1,544 for a clip of 64 bones. A graph instance
  holds one for each clip node. Ask `maniClip_GetCursorSize` and
  `maniGraphBinding_GetInstanceSize` again. A cursor given
  `maniClip_GetCursorCompactSize` bytes stays as small as it was
  ([#368](https://github.com/Rawframe-Project/maul-anim/pull/368)).
- Playing and blending are faster, with the same bits in every result.
  Nanoseconds against 0.12.0, measured side by side with GCC 14 on an
  AMD EPYC 9V74 (AVX2) and an Arm Neoverse N2:

  | 64 bones | x86-64 | arm64 |
  |---|---:|---:|
  | A graph's frame of two compressed clips, blended | 2,528 to 1,825 | 3,322 to 2,348 |
  | A compressed clip played forward by a cursor | 797 to 494 | 1,048 to 645 |
  | Two additive layers onto a pose | 1,496 to 512 | 2,094 to 948 |
  | The skinning palette | 438 to 301 | 855 to 316 |

  The cursor and the additive layers gain nothing in a build without
  AVX2, NEON or WebAssembly's vectors. Not every processor gains the
  same: on an EPYC 9V45 with GCC 14 the last of these changes to the
  graph saved instructions but no time
  ([#357](https://github.com/Rawframe-Project/maul-anim/pull/357),
  [#359](https://github.com/Rawframe-Project/maul-anim/pull/359),
  [#360](https://github.com/Rawframe-Project/maul-anim/pull/360),
  [#362](https://github.com/Rawframe-Project/maul-anim/pull/362),
  [#375](https://github.com/Rawframe-Project/maul-anim/pull/375)).
- Skinning on the processor, morph targets and the chain solvers are
  faster, with the same bits in every result. Microseconds on the same
  two machines:

  | | x86-64 | arm64 |
  |---|---:|---:|
  | Linear skinning, 20,000 vertices | 917 to 329 | 831 to 397 |
  | Dual quaternion skinning, 20,000 vertices | 1,543 to 678 | 1,497 to 664 |
  | 32 morph targets, 20,000 vertices | 432 to 266 | 377 to 328 |
  | A CCD chain | 16.6 to 12.0 | 33.9 to 16.8 |
  | A FABRIK chain | 17.4 to 12.5 | 36.2 to 17.6 |

  The gain in morph targets depends on the processor: on an Intel Xeon
  6975P-C it was 8%. Skinning pays with code: with AVX2 its part grows
  from 13,141 to 17,577 bytes at `-O2`, and from 15,901 to 30,057 at
  `-O3`
  ([#355](https://github.com/Rawframe-Project/maul-anim/pull/355)).
- On AVX2 and NEON a full clip cursor takes a fifth less memory, 5,936
  bytes instead of 7,432 for a clip of 64 bones, and a graph instance
  with clips takes less too. Memory of the old size still works
  ([#364](https://github.com/Rawframe-Project/maul-anim/pull/364)).
- The getting-started page names the engines a web build needs and what
  to do for older ones
  ([#368](https://github.com/Rawframe-Project/maul-anim/pull/368)).

## [0.12.0](https://github.com/Rawframe-Project/maul-anim/compare/v0.11.1...v0.12.0) (2026-12-27)

### Fixed

- Dead blending no longer flashes after a jump. When a bone's scale or
  turn jumped in the update just before a transition, as a scale key
  that pops to show a prop does, an inertialize node with the method
  `deadBlending` carried that speed on. A scale that doubled within one
  update at 60 Hz grew to more than 30 times the size, and one that
  doubled within half a millisecond gave a pose that is not a number.
  Every release up to 0.11.1 has this fault. A scale that changes faster
  than by a factor of e^10 a second, and a bone that turns faster than
  80 radians a second, now carry no speed into the blend. That includes
  a fast wheel, whose spin stops when a transition starts. For a bone
  that teleports, set the node's new `maxSpeed` (see Added).
  Inertialization, the default method, never had the flash
  ([#352](https://github.com/Rawframe-Project/maul-anim/pull/352)).
- A graph or a motion database whose bytes are changed after the open no
  longer gives a playhead, a weight or a timer that is not finite, and
  no longer makes one search step through billions of frames
  ([#348](https://github.com/Rawframe-Project/maul-anim/pull/348),
  [#352](https://github.com/Rawframe-Project/maul-anim/pull/352)).
- `maniGraphInstance_Restore` refuses a saved state whose dead blending
  speeds are past the limits, which only changed bytes hold, and takes
  one saved by an inertialize node after an update shorter than about
  1e-38 seconds
  ([#352](https://github.com/Rawframe-Project/maul-anim/pull/352),
  [#354](https://github.com/Rawframe-Project/maul-anim/pull/354)).

### Added

- `maxSpeed` on an inertialize node that uses dead blending: a bone that
  moves faster, as a prop that teleports does, has jumped and carries no
  speed into the blend. Set it: left out it means no limit, since only
  the program knows its units. It is compared with the bone's own speed,
  relative to its parent and in the parent's units a second. 15 suits a
  character whose bones are in meters, 1500 one whose bones are in
  centimeters, also under a root scaled by 0.01
  ([#354](https://github.com/Rawframe-Project/maul-anim/pull/354)).
- The source files that follow another project's code name it, with its
  copyright, and the license texts are in `LICENSES/`. The CMake install
  now copies that folder beside `LICENSE`. A program that passes the
  library on passes these texts on with it
  ([#349](https://github.com/Rawframe-Project/maul-anim/pull/349)).

### Changed

- **Breaking:** dead blending is a new function, written anew. An
  inertialize node that uses it has `stopTime` (0.01 to 1 second) and
  `glideTime` (0 to 1) in place of `halfLifeScale`, `halfLifeMin` and
  `halfLifeMax`, in the source struct and in the JSON form. The old
  motion's speed now falls evenly to rest, so it runs past the new pose
  less, and all of dead blending's poses change. The old values have no
  exact counterpart: start from a `stopTime` of 0.1 and a `glideTime` of
  0.3. The JSON form takes these when they are left out; a program that
  builds the node from structs has to set both, since a `stopTime` of 0
  is refused. Inertialization gives the same poses as before
  ([#350](https://github.com/Rawframe-Project/maul-anim/pull/350)).
- **Breaking:** the graph format goes from version 10 to 11. Build every
  graph again; earlier files are refused with `mani_errorVersion`
  ([#350](https://github.com/Rawframe-Project/maul-anim/pull/350)).

## [0.11.1](https://github.com/Rawframe-Project/maul-anim/compare/v0.11.0...v0.11.1) (2026-12-22)

No API, file format or pose changes in this release.

### Changed

- Forward playback of a full-precision clip takes about a third of the
  instructions it took in 0.11.0: 6,654 a pose against 18,558 on
  ozz-animation's Quaternius clips (Clang 20, x86-64), with the same
  bits
  ([#332](https://github.com/Rawframe-Project/maul-anim/pull/332)).
- glTF files open in about 30% fewer instructions: 1.66 million for nine
  small test files together against 2.35 million in 0.11.0, and 3.75
  against 5.41 million for a 3.2 MB character. The
  reader now goes over the JSON once, so a malformed file can take
  memory before its fault is found, and gives it back; if that memory
  is refused first, the open returns `mani_errorCapacity` where it
  returned `mani_errorFormat`. The graph and map JSON forms share the
  reader
  ([#335](https://github.com/Rawframe-Project/maul-anim/pull/335)).
- glTF files with meshopt compression decode faster: triangle indices in
  about 1.3 to 1.8 times fewer instructions than in 0.11.0, and the
  octahedral, quaternion, exponential and color filters in 4.5, 1.2, 3.4
  and 9.1 times fewer, with the same bytes
  ([#342](https://github.com/Rawframe-Project/maul-anim/pull/342)).

## [0.11.0](https://github.com/Rawframe-Project/maul-anim/compare/v0.10.0...v0.11.0) (2026-12-05)

### Added

- Foot placement on uneven ground: `maniPose_PlaceFeet` drops the
  pelvis, bends each leg onto its ground point and tilts each ankle
  toward the ground's normal, within limits, for up to `MANI_MAX_FEET`
  feet, and the graph node `maniGraphNodeFeet` (JSON `footPlacement`)
  runs it as a stage
  ([#310](https://github.com/Rawframe-Project/maul-anim/pull/310)).
- A foot lock node, `maniGraphNodeFootLock` (JSON `footLock`): a foot
  that plants is held at its place and rotation in the world, through
  the character's placement the program sets each frame, and released
  over a time as it lifts. The holds are saved and restored with the
  instance
  ([#315](https://github.com/Rawframe-Project/maul-anim/pull/315)).
- Bone modifiers: `maniPose_ApplyModifiers` runs a list of copies (a
  bone's rotation, translation or scale onto another, in local or model
  space), twist spreads and limits on a pose, each by its weight, and
  the graph node `maniGraphNodeModify` (JSON `modify`) runs them as a
  stage ([#311](https://github.com/Rawframe-Project/maul-anim/pull/311),
  [#314](https://github.com/Rawframe-Project/maul-anim/pull/314)).
- Batched IK: `maniPose_SolveTwoBones` and `maniPose_SolveAims` solve
  several chains or aims of one pose, four at a time, each with the bits
  the single solve gives it. A chain or aim that would turn a bone on
  another's path to the root is refused, so their order never matters
  ([#292](https://github.com/Rawframe-Project/maul-anim/pull/292),
  [#312](https://github.com/Rawframe-Project/maul-anim/pull/312)).
- A graph's float tracks: `maniPlanGraphCurves` finds named float tracks
  in every clip a binding binds, and `maniGraphInstance_EvaluateCurves`
  mixes their values as the graph mixes its poses, without changing the
  instance
  ([#303](https://github.com/Rawframe-Project/maul-anim/pull/303)).
- Cubic Bezier keys for float tracks, `maniInterpolationBezier`, each
  key with its in and out handles, resampled onto the clip's grid when
  it is built. Existing clips and their format do not change
  ([#305](https://github.com/Rawframe-Project/maul-anim/pull/305)).
- A retargeting map built from humanoid roles:
  `maniBuildRetargetMapFromRoles` takes each skeleton's bone for VRM
  1.0's 55 humanoid roles, pairs what both rigs have and spans what only
  one has with interpolated chains. `maniFindHumanoidRole` and
  `maniHumanoidRole_GetName` convert between a role and its VRM name
  ([#306](https://github.com/Rawframe-Project/maul-anim/pull/306)).

### Changed

- **Breaking: clips are format version 6; compress or build them
  again.** A compressed clip stores its constants as a sample holds them
  and lists each channel's bone, so its bytes change. A clip file of
  version 5 or earlier, compressed or full precision, is refused with
  `mani_errorVersion`; there is no reader for older versions. Sampled
  poses keep their bits. Random access on a compressed clip takes 8,483
  instructions a pose on the reference clips, against 11,201 before this
  and the skeleton's format change (ACL takes 7,779), and the cursor
  3,368 against 3,885; the compressed size is 1.096 times ACL's
  ([#325](https://github.com/Rawframe-Project/maul-anim/pull/325)).
- **Breaking: skeletons are format version 3; build them again.** A
  skeleton stores its rests in the pose's layout, 320 bytes more for
  each group of eight bones, so sampling copies them whole. A version 2
  file is refused with `mani_errorVersion`. `maniSkeleton` holds eight
  section offsets, so `sizeof(maniSkeleton)` grows by 8 bytes: rebuild
  code that stores the view. Poses keep their bits
  ([#323](https://github.com/Rawframe-Project/maul-anim/pull/323)).
- **Breaking: graphs are format version 10; build them again.** The
  foot placement, modify and foot lock nodes are new node kinds (26, 27
  and 28), so graph files built by 0.10.0 are refused with
  `mani_errorVersion`
  ([#310](https://github.com/Rawframe-Project/maul-anim/pull/310),
  [#314](https://github.com/Rawframe-Project/maul-anim/pull/314),
  [#315](https://github.com/Rawframe-Project/maul-anim/pull/315)).
- **Breaking: the views of motion databases, learned models, spring sets
  and ragdoll profiles change their fields, and every call checks
  them**, as 0.10.0 did for the other kinds. `maniMotionDatabase`,
  `maniLearnedModel`, `maniSpringSet` and `maniRagdoll` hold the file's
  base and size, each section's offset and a cookie, in place of section
  pointers; read them through their functions. Every call refuses a view
  no open wrote, or one whose counts do not fit its file, with
  `mani_errorInvalid`, 0 or the getter's documented none. Bytes changed
  after the open give some result, read only within the file:
  - a motion database's channels and entries are cut or replaced where
    they fall out of range, and the learned model builder and trainer
    refuse a database whose view fails;
  - a learned model's evaluation gives `mani_errorFormat` when its
    networks need more values or weights than the file holds;
  - a spring's joints and links past the set's are cut, and a link's
    collider past the colliders is skipped;
  - `maniRagdoll_GetBody` gives `MANI_NO_BONE`, the root body, a sphere
    or an empty name for a bone, parent, shape or name out of range;
  - a graph whose bound database, model or set no longer checks holds
    its matching or learned nodes, or passes its spring nodes' input
    through.

  Results for files as they were opened do not change
  ([#278](https://github.com/Rawframe-Project/maul-anim/pull/278),
  [#280](https://github.com/Rawframe-Project/maul-anim/pull/280),
  [#281](https://github.com/Rawframe-Project/maul-anim/pull/281),
  [#282](https://github.com/Rawframe-Project/maul-anim/pull/282)).
- **IK results change by rounding.** The IK lengths and normalizes are
  taken in binary32 with a correctly rounded square root, and a bone's
  model frame is composed from the root down, as the model pass does.
  Every two-bone, aim, CCD, FABRIK, XPBD and SDLS solve, and their graph
  nodes, gives locals that differ in their last bits. A chain scaled by
  a power of two keeps its bits
  ([#290](https://github.com/Rawframe-Project/maul-anim/pull/290)).
- Faster, with the same results:
  - a two-pose blend takes 0.90 of ozz-animation's instructions
    ([#302](https://github.com/Rawframe-Project/maul-anim/pull/302));
  - the model pass composes four bones at once, 4,340 instructions
    against ozz-animation's 5,238
    ([#313](https://github.com/Rawframe-Project/maul-anim/pull/313));
  - the two-bone and aim solves use four-lane quaternion maths, and the
    aim batch composes its parent frames on four lanes
    ([#287](https://github.com/Rawframe-Project/maul-anim/pull/287),
    [#289](https://github.com/Rawframe-Project/maul-anim/pull/289),
    [#294](https://github.com/Rawframe-Project/maul-anim/pull/294),
    [#316](https://github.com/Rawframe-Project/maul-anim/pull/316));
  - opening a glTF file finds JSON members without decoding keys that
    hold no escape
    ([#322](https://github.com/Rawframe-Project/maul-anim/pull/322));
  - the clip's track and event getters share their code, keeping the
    runtime's size
    ([#283](https://github.com/Rawframe-Project/maul-anim/pull/283)).
- A new guide covers 2D characters, with their bones in a plane and what
  keeps an aim in it. The graph, IK, motion matching and retargeting
  guides cover the new nodes, modifiers and roles.

Results change for IK solves (by rounding), and for clips, skeletons
and graphs (new format versions: rebuild them). Every other pose,
sample, skinned vertex, motion and file byte is the same. As with every
release before 1.0.0, a graph instance, spring state or trainer
checkpoint saved by 0.10.0 is refused with `mani_errorVersion`: keep
assets, not saved states, across the upgrade.

## [0.10.0](https://github.com/Rawframe-Project/maul-anim/compare/v0.9.0...v0.10.0) (2026-11-28)

### Changed

- **Breaking: the views of skeletons, clips, skins, influences, morph
  targets, mirror maps and retargeting maps change their fields, and
  every call checks them.** `maniSkeleton`, `maniClip`, `maniSkin`,
  `maniInfluences`, `maniMorphTargets`, `maniMirrorMap` and
  `maniRetargetMap` hold the file's base and size, each section's offset
  from the base and a cookie, in place of section pointers. Their fields
  are the library's: read a view through its functions, and code that
  read a section pointer or a count field directly moves to the getters.
  A view stays immutable and copyable, and its base and size must stay
  the bytes the open was given. Every call refuses a view no open wrote,
  or one whose counts do not fit its file, with `mani_errorInvalid` or
  the getter's documented none, where it read the fields unchecked
  before. Bytes changed after the open give some result, read only
  within the file ([#248](https://github.com/Rawframe-Project/maul-anim/pull/248),
  [#249](https://github.com/Rawframe-Project/maul-anim/pull/249),
  [#251](https://github.com/Rawframe-Project/maul-anim/pull/251),
  [#252](https://github.com/Rawframe-Project/maul-anim/pull/252),
  [#272](https://github.com/Rawframe-Project/maul-anim/pull/272),
  [#273](https://github.com/Rawframe-Project/maul-anim/pull/273)). Also:
  - `maniPose_ComputeModel`, `maniPose_SetRest` and `maniInitPose` give
    `mani_errorFormat` for a parent in the skeleton's bytes that is not
    a lower index.
  - `maniClip_GetEventRange` writes an empty range for a view that does
    not check.
  - `maniMorphTargets_GetChannelTargets` gives 0 targets for a range
    that falls outside the targets.
- **Breaking: four file formats move to a new version; rebuild those
  files.** Each kind's header loses a field it held at its default
  nearly always, which becomes an optional section written only off
  its default. Files of the old version are refused with
  `mani_errorVersion`; build, compress or train them again from their
  source. The bytes and identity of every such file change.
  - Clips are format version 5: the loop policy (tag 17) and the
    additive basis (tag 18) leave the header, as does the form word. The
    bytes of a graph that names a clip change with it
    ([#221](https://github.com/Rawframe-Project/maul-anim/pull/221)).
  - Motion databases are format version 5: the leaf size is section 14,
    and the node count moves to +48
    ([#225](https://github.com/Rawframe-Project/maul-anim/pull/225)).
  - Retargeting maps are format version 4: the header holds only the
    skeletons' identities and bone counts, and the pelvis block is
    section 5
    ([#223](https://github.com/Rawframe-Project/maul-anim/pull/223)).
  - Learned models are format version 3: the weight format is section
    12, written only for 16-bit weights, and the step rate and axes move
    4 bytes earlier
    ([#227](https://github.com/Rawframe-Project/maul-anim/pull/227)).
- **Breaking: opening a file is stricter.** Every opener refuses, with
  `mani_errorFormat`, a section not placed where the writer puts it, a
  nonzero byte between sections, bytes past the last section, an empty
  section and a tag of 0. Every asset opener refuses a section tag past
  its kind's last with `mani_errorVersion`, where it gave
  `mani_errorFormat`, or ignored the section for retargeting maps,
  mirror maps, ragdoll profiles and spring sets. No file the library
  writes is refused
  ([#218](https://github.com/Rawframe-Project/maul-anim/pull/218)).
- **Breaking: the JSON readers refuse what they do not know with
  `mani_errorVersion`.** `maniBuildGraphJson`, `maniBuildRetargetMapJson`
  and `maniBuildMirrorMapJson` refuse a key they do not know, and an
  integer `version` other than 1, with `mani_errorVersion` (reason
  `maniBuildReasonForm`, `maniGraphFormMember` or
  `maniGraphFormVersion`, and the byte offset), where they gave
  `mani_errorInvalid`
  ([#229](https://github.com/Rawframe-Project/maul-anim/pull/229)).
- The JSON writers leave out every key at the value its reader gives an
  absent one, so `maniWriteGraphJson`, `maniWriteRetargetMapJson` and
  `maniWriteMirrorMapJson` write shorter texts. Every text the readers
  took before still builds the same file
  ([#231](https://github.com/Rawframe-Project/maul-anim/pull/231),
  [#233](https://github.com/Rawframe-Project/maul-anim/pull/233)).
- `maniSpringSet_GetStateSize` grows by the size of the two views a
  spring state now keeps a copy of
  ([#276](https://github.com/Rawframe-Project/maul-anim/pull/276)), and
  a graph's evaluation needs 64 bytes less scratch
  ([#262](https://github.com/Rawframe-Project/maul-anim/pull/262)).
- Sampling a clip reads its sections and counts once a call, winning
  back part of what the checked view costs
  ([#254](https://github.com/Rawframe-Project/maul-anim/pull/254)).
- The graph guide and the retargeting and mirroring guide list every
  optional JSON key and what it reads as.

### Fixed

- A graph's evaluation trusted the caller's scratch between calls. It
  kept a head there and, finding it again, skipped making its slot
  poses, so a host that used the scratch for other work in between could
  make the next evaluation read hundreds of gigabytes past it in
  Release, or trap in Debug. Each evaluation now makes its poses'
  headers again
  ([#262](https://github.com/Rawframe-Project/maul-anim/pull/262)).
- A graph's bytes changed after the open or the bind could make the
  binding, an instance, its update, its evaluation, saving, restoring
  and planning a subset read or write outside the caller's memory, trap
  in Debug, or loop for a very long time. Every index read from the
  bytes is now bounded where it is read, and the instance keeps the
  layout its bind recorded
  ([#263](https://github.com/Rawframe-Project/maul-anim/pull/263),
  [#269](https://github.com/Rawframe-Project/maul-anim/pull/269),
  [#274](https://github.com/Rawframe-Project/maul-anim/pull/274)).
- A spring state is checked by every call. Memory no init wrote is
  refused with `mani_errorInvalid` by step, apply, save and restore,
  where step read through a null pointer. The state keeps copies of the
  set's and skeleton's views as its init saw them, so a view changed
  after the init no longer makes a step write past the state; only the
  views' bytes must outlive it
  ([#276](https://github.com/Rawframe-Project/maul-anim/pull/276)).
- `MANI_NODISCARD` was empty under GCC 14 in C23, which reports
  `__STDC_VERSION__` as `202000L`, so a program built with GCC could
  drop any status from the library without a warning. Any C dialect
  after C17 whose compiler has the attribute now gets it
  ([#256](https://github.com/Rawframe-Project/maul-anim/pull/256)).
- IK solvers handle vectors far from unit length and scaled frames.
  These change results only for the inputs named:
  - `maniPose_SolveTwoBone` turns a chain whose bones' largest
    component is past 2^24 or below 2^-24 the same as at unit size,
    where it turned wrongly from about 2^32 and 2^-32 on. Every solver
    gives different turns under a mirrored parent whose determinant
    underflowed to zero in binary32, such as a uniform scale below about
    2^-50 ([#235](https://github.com/Rawframe-Project/maul-anim/pull/235)).
  - `maniPose_SolveAim` aims where its goal or offset is longer than
    about 2^64 or shorter than about 2^-75, which it aimed wrongly or not
    at all. `maniPose_SolveCcd` and `maniPose_SolveFabrik` turn chains
    whose bones are shorter than about 2^-75, which they left as they
    were. A FABRIK pole, a two-bone hinge, or an aim's up or pole shorter
    than about 2^-75 acts as given instead of as none
    ([#239](https://github.com/Rawframe-Project/maul-anim/pull/239)).
  - `maniPose_SolveAim` carries `offset`
    ([#240](https://github.com/Rawframe-Project/maul-anim/pull/240)),
    and `forward` and `up`
    ([#242](https://github.com/Rawframe-Project/maul-anim/pull/242)),
    by the aiming bone's whole model frame. Under a bone whose model
    frame holds a scale other than 1 or a mirror, the turns change: the
    bone's real forward now points at the goal, and the offset moves
    with the scale and mirror.
  - `maniPose_SolveBodySdls` and `maniPose_SolveBodyXpbd` solve a part
    whose offsets' largest component is past 2^24 or below 2^-24, which
    they solved wrongly from about 2^64 and 2^-70 on
    ([#243](https://github.com/Rawframe-Project/maul-anim/pull/243)).

Results change for the IK inputs above, for clips, motion databases,
retargeting maps and learned models (new format versions: rebuild
them), and for graphs that name clips. Every other pose, sample, skinned
vertex, motion, file byte and format version is the same. As with every
release before 1.0.0, a graph instance, spring state or trainer
checkpoint saved by 0.9.0 is refused with `mani_errorVersion`: keep
assets, not saved states, across the upgrade.

## [0.9.0](https://github.com/Rawframe-Project/maul-anim/compare/v0.8.0...v0.9.0) (2026-11-02)

### Changed

- **Breaking: `maniSkeleton_BlendPoses` refuses a threshold below
  `FLT_MIN`.** The threshold must be at least `FLT_MIN` (2^-126) and at
  most 1. A subnormal threshold, which 0.8.0 accepted and which could
  blend translations and scales to infinity or NaN, now returns
  `mani_errorInvalid` and leaves the output pose as it was. Graphs blend
  at `MANI_BLEND_THRESHOLD` (1e-5) and are not affected
  ([#216](https://github.com/Rawframe-Project/maul-anim/pull/216)).

### Fixed

- Sampling a clip between two rotation samples in opposite hemispheres
  could give the identity rotation. A clip file may hold such samples,
  for example (1, 0, 0, 2^-80) and (-1, 0, 2^-80, 0); halfway between
  them, the interpolated rotation is too short for its squared length to
  be a normal binary32. It is now scaled by a power of two before it is
  normalized, so it keeps its direction. The builder keeps consecutive
  samples in one hemisphere, so built clips do not reach this case
  ([#211](https://github.com/Rawframe-Project/maul-anim/pull/211)).
- The skinning jobs gave a zero normal or tangent for a direction that
  had not collapsed when the palette's scale was far from 1: a uniform
  scale of about 2^-40 or 2^40 for normals, and 2^-70 or 2^70 for
  tangents. They now keep its direction. Only a zero direction, or one
  that is not finite, still comes out zero
  ([#214](https://github.com/Rawframe-Project/maul-anim/pull/214)).

Results change only for the inputs above, which gave the identity or a
zero direction before. Every other pose, sample, skinned vertex, file
byte and format version is the same, and no pinned hash moves. As with
every release before 1.0.0, a graph instance, spring state or trainer
checkpoint saved by 0.8.0 is refused with `mani_errorVersion`: keep
assets, not saved states, across the upgrade.

## [0.8.0](https://github.com/Rawframe-Project/maul-anim/compare/v0.7.0...v0.8.0) (2026-10-31)

### Changed

- **Breaking: kinds, modes and choices are `int32_t`, and flag sets have
  `uint32_t` typedefs.** All 33 kind, mode and choice typedefs, such as
  `maniLoopPolicy`, are `int32_t`; a negative value is refused like one
  past the last value. New flag-set typedefs are `maniGraphSyncFlags`,
  `maniGraphClipFlags`, `maniRootAxes` and `maniMatchEntryFlags`, and the
  fields that hold them take them, as does `maniClipSource.loop`, now a
  `maniLoopPolicy`. Rename `MANI_MATCH_LOOP`, `MANI_MATCH_NO_JUMP` and
  `MANI_MATCH_MIRRORED` to `maniMatchEntryLoop`, `maniMatchEntryNoJump`
  and `maniMatchEntryMirrored`. `maniMorphTargets_GetAttribute` returns
  -1 past the count, where it returned `UINT32_MAX`. Code that keeps a
  kind in a `uint32_t` variable or compares it with an unsigned value
  updates its types
  ([#199](https://github.com/Rawframe-Project/maul-anim/pull/199)).
- **Breaking: two names follow the family's naming rules.**
  `maniLearnedTrainerReport.iteration` is `iterationCount`, and
  `maniRootMoveIdentity` is `maniMakeRootMoveIdentity`
  ([#198](https://github.com/Rawframe-Project/maul-anim/pull/198)).
- **Breaking: the CPU checks return `bool`, and `maniHash64` takes an
  `int64_t` count.** `maniIsCpuBackendSupported` and `maniCheckCpu`
  return `bool` instead of an `int32_t` 1 or 0, so a caller comparing
  the result with 1 tests it as a `bool`. `maniHash64` hashes any byte
  count up to `INT64_MAX`; pass the count without narrowing it. Hash
  values are unchanged
  ([#176](https://github.com/Rawframe-Project/maul-anim/pull/176)).
- **Breaking: a refused call or a "no" clears its outputs.** A call on a
  builder, a glTF or FBX document or a trainer clears its sizes, counts,
  reports, structs and handles before any check, so a failed call never
  leaves an earlier call's value to be read as its answer.
  `maniBuilder_CopyBuilt`, `maniBuilder_CopySkeletonOrder`,
  `maniGltf_GetMorphWeights`, `maniFbx_GetMorphWeights` and
  `maniLearnedTrainer_SaveCheckpoint` also zero the caller's array up to
  its capacity; a short skeleton order is no longer filled as far as it
  goes. A too-small buffer still reports the size or count it needed.
  `maniBuildGltfClip` and `maniBuildFbxClip` write `boundOut` only when
  the clip builds. `maniClip_GetRootMotionSource` and
  `maniInfluences_GetCenter` clear their output when they return false,
  and the name getters of learned models and motion databases clear
  `lengthOut` when they return NULL. The headers say what each output
  holds after a failure
  ([#165](https://github.com/Rawframe-Project/maul-anim/pull/165),
  [#174](https://github.com/Rawframe-Project/maul-anim/pull/174)).
- **Breaking: a call refused as busy leaves its outputs.** A builder or
  trainer call that its own allocator or task hook made is refused with
  `mani_errorBusy` and writes none of its outputs, since they may be the
  ones the call in progress is filling. `maniOpenGltf` and
  `maniOpenFbx` still set their handle to NULL
  ([#173](https://github.com/Rawframe-Project/maul-anim/pull/173)).
- **Breaking: more calls back in from host code are refused as busy.**
  `maniGltf_SupplyBuffer`, `maniGltf_ReadSprings` and
  `maniGltf_ReadRagdoll` return `mani_errorBusy` when called from the
  builder's allocator. `maniLearnedTrainer_SaveCheckpoint` and
  `maniBuildLearnedModelFromTrainer` return it when called from the
  trainer's allocator or task hooks. While a model is built from a
  trainer, `maniLearnedTrainer_Train`,
  `maniLearnedTrainer_RestoreCheckpoint` and
  `maniDestroyLearnedTrainer` on that trainer return it too. Each
  refusal counts one misuse
  ([#187](https://github.com/Rawframe-Project/maul-anim/pull/187),
  [#197](https://github.com/Rawframe-Project/maul-anim/pull/197)).
- The headers say which outputs may be their input:
  `maniBlendRootMotion`'s `moveOut` may be one of `moves`,
  `maniLearnedModel_Project`'s `stateOut` may be `query`, and
  `maniMorphTargets_ComputeTargetWeights`' `targetWeightsOut` may be
  `channelWeights`
  ([#195](https://github.com/Rawframe-Project/maul-anim/pull/195)).

### Fixed

- `maniMorphTargets_ComputeTargetWeights` gave wrong weights when its
  output was its own channel weights. It now computes them in place with
  the same bits as apart
  ([#193](https://github.com/Rawframe-Project/maul-anim/pull/193)).
- `maniRetargetMap_RetargetPose` gave a wrong pose when the target pose
  was the source pose, or shared memory with it. It now refuses any
  overlap of the two poses with `mani_errorInvalid` and writes nothing
  ([#194](https://github.com/Rawframe-Project/maul-anim/pull/194)).
- Destroying a builder or a trainer, or closing a glTF or FBX document,
  let the host's free hook call back into the object: a hook could
  build on a builder being destroyed, free it twice, or read a closing
  document's freed names. Every call from those frees is now refused
  with `mani_errorBusy`, and a closing document reads as empty
  ([#187](https://github.com/Rawframe-Project/maul-anim/pull/187)).
- Host code running while a model was built from a trainer could
  destroy or retrain the trainer under the build, which then read freed
  memory. The trainer is now marked busy for the whole build
  ([#197](https://github.com/Rawframe-Project/maul-anim/pull/197)).

Poses, samples, file bytes and format versions do not change. As with
every release before 1.0.0, a graph instance, spring state or trainer
checkpoint saved by 0.7.0 is refused with `mani_errorVersion`: keep
assets, not saved states, across the upgrade.

## [0.7.0](https://github.com/Rawframe-Project/maul-anim/compare/v0.6.0...v0.7.0) (2026-10-29)

### Changed

- **Breaking: every call is named by the Maul family's naming rule.** A
  call on one object is named `maniObject_Verb`: a getter
  `maniObject_GetThing`, a predicate `maniObject_IsThing`. The object is
  the library object the call takes first, such as a clip, a pose, a
  skeleton, a graph instance, a builder or a glTF document, even where
  the call only reads it: `maniSampleClip` is `maniClip_Sample`,
  `maniClipDuration` is `maniClip_GetDuration`, `maniPoseIsDifference`
  is `maniPose_IsDifference` and `maniBlendPoses` is
  `maniSkeleton_BlendPoses`. Creation, destruction and calls with no
  object keep a verb first: every `maniOpen...`, `maniInit...`,
  `maniCreate...` and `maniBuild...` keeps its name, and the importers'
  builds take that shape (`maniGltfBuildClip` is `maniBuildGltfClip`).
  The misuse counts are `maniBuilder_GetMisuse` and
  `maniLearnedTrainer_GetMisuse`, `maniResultName` is
  `maniGetResultName`, the CPU check is `maniIsCpuBackendSupported`, and
  the task hook types end in `Function`. Math on plain values keeps its
  name (`maniRootMoveIdentity`, `maniComposeRootMotion`,
  `maniDecomposeAffine`, `maniHash64`). Rename every call in the table
  below; the parameters stay the same, except for `maniPose_AddLayers`
  ([#156](https://github.com/Rawframe-Project/maul-anim/pull/156)).
- **Breaking: `maniPose_AddLayers` takes the pose first.** A pose a call
  changes in place is its object, so `maniAddPoses(skeleton, pose,
  layers, count)` is `maniPose_AddLayers(pose, skeleton, layers,
  count)`. Swap the first two arguments; a compiler refuses or warns
  about the old order, since the two pointers have different types. The
  IK solvers already took the pose first and keep their order as
  `maniPose_SolveTwoBone` and the others
  ([#156](https://github.com/Rawframe-Project/maul-anim/pull/156)).
- The user guides and the API reference use the new names
  ([#156](https://github.com/Rawframe-Project/maul-anim/pull/156)).

Poses, samples and file bytes do not change; only the names do. As
with every release before 1.0.0, a graph instance, spring state or
trainer checkpoint saved by 0.6.0 is refused with `mani_errorVersion`:
keep assets, not saved states, across the upgrade.

| Before | After |
|---|---|
| `maniResultName` | `maniGetResultName` |
| `maniTaskFn` | `maniTaskFunction` |
| `maniEnqueueTaskFn` | `maniEnqueueTaskFunction` |
| `maniFinishTaskFn` | `maniFinishTaskFunction` |
| `maniPoseDifference` | `maniSkeleton_ComputePoseDifference` |
| `maniBlendPoses` | `maniSkeleton_BlendPoses` |
| `maniBuildMask` | `maniSkeleton_BuildMask` |
| `maniAddPoses` | `maniPose_AddLayers` |
| `maniBodyIkScratchSize` | `maniSkeleton_GetBodyIkScratchSize` |
| `maniSolveBodyXpbd` | `maniPose_SolveBodyXpbd` |
| `maniSolveBodySdls` | `maniPose_SolveBodySdls` |
| `maniBuilderMisuses` | `maniBuilder_GetMisuse` |
| `maniMeasureClip` | `maniBuilder_MeasureClip` |
| `maniCopyBuilt` | `maniBuilder_CopyBuilt` |
| `maniCopySkeletonOrder` | `maniBuilder_CopySkeletonOrder` |
| `maniClipCompressed` | `maniClip_IsCompressed` |
| `maniClipDuration` | `maniClip_GetDuration` |
| `maniClipSampleRate` | `maniClip_GetSampleRate` |
| `maniClipSampleCount` | `maniClip_GetSampleCount` |
| `maniClipLoopPolicy` | `maniClip_GetLoopPolicy` |
| `maniClipAdditiveBasis` | `maniClip_GetAdditiveBasis` |
| `maniClipIdentity` | `maniClip_GetIdentity` |
| `maniClipSkeletonIdentity` | `maniClip_GetSkeletonIdentity` |
| `maniSampleClip` | `maniClip_Sample` |
| `maniClipFloatTrackCount` | `maniClip_GetFloatTrackCount` |
| `maniClipFloatTrackName` | `maniClip_GetFloatTrackName` |
| `maniSampleClipBones` | `maniClip_SampleBones` |
| `maniClipCursorSize` | `maniClip_GetCursorSize` |
| `maniClipCursorCompactSize` | `maniClip_GetCursorCompactSize` |
| `maniSampleClipCursor` | `maniClipCursor_Sample` |
| `maniSampleClipFloatsCursor` | `maniClipCursor_SampleFloats` |
| `maniClipFindFloatTrack` | `maniClip_FindFloatTrack` |
| `maniSampleClipFloats` | `maniClip_SampleFloats` |
| `maniClipDiscreteTrackCount` | `maniClip_GetDiscreteTrackCount` |
| `maniClipDiscreteTrackName` | `maniClip_GetDiscreteTrackName` |
| `maniClipFindDiscreteTrack` | `maniClip_FindDiscreteTrack` |
| `maniClipDiscreteValue` | `maniClip_GetDiscreteValue` |
| `maniClipEventCount` | `maniClip_GetEventCount` |
| `maniClipEventAt` | `maniClip_GetEvent` |
| `maniClipEventRange` | `maniClip_GetEventRange` |
| `maniClipMarkerCount` | `maniClip_GetMarkerCount` |
| `maniClipMarkerAt` | `maniClip_GetMarker` |
| `maniGraphIdentity` | `maniGraph_GetIdentity` |
| `maniGraphSkeletonIdentity` | `maniGraph_GetSkeletonIdentity` |
| `maniGraphNodeCount` | `maniGraph_GetNodeCount` |
| `maniGraphParameterCount` | `maniGraph_GetParameterCount` |
| `maniGraphFindParameter` | `maniGraph_FindParameter` |
| `maniGraphParameterTypeOf` | `maniGraph_GetParameterType` |
| `maniGraphParameterName` | `maniGraph_GetParameterName` |
| `maniGraphClipCount` | `maniGraph_GetClipCount` |
| `maniGraphClipIdentity` | `maniGraph_GetClipIdentity` |
| `maniGraphClipName` | `maniGraph_GetClipName` |
| `maniGraphDatabaseCount` | `maniGraph_GetDatabaseCount` |
| `maniGraphDatabaseIdentity` | `maniGraph_GetDatabaseIdentity` |
| `maniGraphDatabaseName` | `maniGraph_GetDatabaseName` |
| `maniGraphModelCount` | `maniGraph_GetModelCount` |
| `maniGraphModelIdentity` | `maniGraph_GetModelIdentity` |
| `maniGraphModelName` | `maniGraph_GetModelName` |
| `maniGraphSpringSetCount` | `maniGraph_GetSpringSetCount` |
| `maniGraphSpringSetIdentity` | `maniGraph_GetSpringSetIdentity` |
| `maniGraphSpringSetName` | `maniGraph_GetSpringSetName` |
| `maniGraphRetargetMapCount` | `maniGraph_GetRetargetMapCount` |
| `maniGraphRetargetMapIdentity` | `maniGraph_GetRetargetMapIdentity` |
| `maniGraphMirrorMapIdentity` | `maniGraph_GetMirrorMapIdentity` |
| `maniGraphRetargetMapSourceIdentity` | `maniGraph_GetRetargetMapSourceIdentity` |
| `maniGraphClipRetargetMap` | `maniGraph_GetClipRetargetMap` |
| `maniGraphNodeKindOf` | `maniGraph_GetNodeKind` |
| `maniGraphNodeInputCount` | `maniGraph_GetNodeInputCount` |
| `maniGraphNodeInput` | `maniGraph_GetNodeInput` |
| `maniGraphOutputNode` | `maniGraph_GetOutputNode` |
| `maniGraphNodeSourcePlace` | `maniGraph_GetNodeSourcePlace` |
| `maniGraphBindingSize` | `maniGraph_GetBindingSize` |
| `maniGraphInstanceSize` | `maniGraphBinding_GetInstanceSize` |
| `maniSetGraphParameter` | `maniGraphInstance_SetParameter` |
| `maniSetGraphPose` | `maniGraphInstance_SetPose` |
| `maniGetGraphPose` | `maniGraphInstance_GetPose` |
| `maniGetGraphParameter` | `maniGraphInstance_GetParameter` |
| `maniInspectGraphNode` | `maniGraphInstance_InspectNode` |
| `maniSaveGraphInstance` | `maniGraphInstance_Save` |
| `maniRestoreGraphInstance` | `maniGraphInstance_Restore` |
| `maniUpdateGraph` | `maniGraphInstance_Update` |
| `maniGraphScratchSize` | `maniGraphBinding_GetScratchSize` |
| `maniEvaluateGraph` | `maniGraphInstance_Evaluate` |
| `maniGraphSubsetSize` | `maniGraphBinding_GetSubsetSize` |
| `maniGraphSubsetBones` | `maniGraphSubset_GetBones` |
| `maniEvaluateGraphSubset` | `maniGraphInstance_EvaluateSubset` |
| `maniSolveTwoBone` | `maniPose_SolveTwoBone` |
| `maniSolveAim` | `maniPose_SolveAim` |
| `maniSolveCcd` | `maniPose_SolveCcd` |
| `maniSolveFabrik` | `maniPose_SolveFabrik` |
| `maniGltfBufferCount` | `maniGltf_GetBufferCount` |
| `maniGltfBufferUri` | `maniGltf_GetBufferUri` |
| `maniGltfSupplyBuffer` | `maniGltf_SupplyBuffer` |
| `maniGltfSkeletonCount` | `maniGltf_GetSkeletonCount` |
| `maniGltfSkinCount` | `maniGltf_GetSkinCount` |
| `maniGltfSkinSkeleton` | `maniGltf_GetSkinSkeleton` |
| `maniGltfNodeCount` | `maniGltf_GetNodeCount` |
| `maniGltfBuildSkeleton` | `maniBuildGltfSkeleton` |
| `maniGltfBuildNodeSkeleton` | `maniBuildGltfNodeSkeleton` |
| `maniGltfSkeletonPlacement` | `maniGltf_GetSkeletonPlacement` |
| `maniGltfBuildSkin` | `maniBuildGltfSkin` |
| `maniGltfNodeBoneName` | `maniGltf_GetNodeBoneName` |
| `maniGltfRenamedCount` | `maniGltf_GetRenamedCount` |
| `maniGltfRenamedNode` | `maniGltf_GetRenamedNode` |
| `maniGltfAnimationCount` | `maniGltf_GetAnimationCount` |
| `maniGltfAnimationName` | `maniGltf_GetAnimationName` |
| `maniGltfBuildClip` | `maniBuildGltfClip` |
| `maniGltfReadSprings` | `maniGltf_ReadSprings` |
| `maniGltfReadRagdoll` | `maniGltf_ReadRagdoll` |
| `maniGltfMeshCount` | `maniGltf_GetMeshCount` |
| `maniGltfPrimitiveCount` | `maniGltf_GetPrimitiveCount` |
| `maniGltfPrimitiveTargetCount` | `maniGltf_GetPrimitiveTargetCount` |
| `maniGltfNodeMesh` | `maniGltf_GetNodeMesh` |
| `maniGltfNodeSkin` | `maniGltf_GetNodeSkin` |
| `maniGltfMorphWeights` | `maniGltf_GetMorphWeights` |
| `maniGltfBuildInfluences` | `maniBuildGltfInfluences` |
| `maniGltfBuildMorphTargets` | `maniBuildGltfMorphTargets` |
| `maniFbxVersion` | `maniFbx_GetVersion` |
| `maniFbxModelCount` | `maniFbx_GetModelCount` |
| `maniFbxModelBoneName` | `maniFbx_GetModelBoneName` |
| `maniFbxRenamedCount` | `maniFbx_GetRenamedCount` |
| `maniFbxRenamedModel` | `maniFbx_GetRenamedModel` |
| `maniFbxSkeletonCount` | `maniFbx_GetSkeletonCount` |
| `maniFbxSkinCount` | `maniFbx_GetSkinCount` |
| `maniFbxSkinSkeleton` | `maniFbx_GetSkinSkeleton` |
| `maniFbxSkinModel` | `maniFbx_GetSkinModel` |
| `maniFbxReadSettings` | `maniFbx_ReadSettings` |
| `maniFbxBuildSkeleton` | `maniBuildFbxSkeleton` |
| `maniFbxBuildModelSkeleton` | `maniBuildFbxModelSkeleton` |
| `maniFbxSkeletonPlacement` | `maniFbx_GetSkeletonPlacement` |
| `maniFbxBuildSkin` | `maniBuildFbxSkin` |
| `maniFbxSkinMethod` | `maniFbx_GetSkinMethod` |
| `maniFbxBuildInfluences` | `maniBuildFbxInfluences` |
| `maniFbxMorphCount` | `maniFbx_GetMorphCount` |
| `maniFbxMorphModel` | `maniFbx_GetMorphModel` |
| `maniFbxMorphTargetCount` | `maniFbx_GetMorphTargetCount` |
| `maniFbxBuildMorphTargets` | `maniBuildFbxMorphTargets` |
| `maniFbxMorphWeights` | `maniFbx_GetMorphWeights` |
| `maniFbxClipCount` | `maniFbx_GetClipCount` |
| `maniFbxClipName` | `maniFbx_GetClipName` |
| `maniFbxBuildClip` | `maniBuildFbxClip` |
| `maniFbxModelPlacement` | `maniFbx_GetModelPlacement` |
| `maniLearnedModelIdentity` | `maniLearnedModel_GetIdentity` |
| `maniLearnedModelSkeletonIdentity` | `maniLearnedModel_GetSkeletonIdentity` |
| `maniLearnedModelDatabaseIdentity` | `maniLearnedModel_GetDatabaseIdentity` |
| `maniLearnedModelChannel` | `maniLearnedModel_GetChannel` |
| `maniLearnedModelNormalization` | `maniLearnedModel_GetNormalization` |
| `maniLearnedModelProjector` | `maniLearnedModel_GetProjector` |
| `maniLearnedModelFloatTrackCount` | `maniLearnedModel_GetFloatTrackCount` |
| `maniLearnedModelEventCount` | `maniLearnedModel_GetEventCount` |
| `maniLearnedModelFloatTrackName` | `maniLearnedModel_GetFloatTrackName` |
| `maniLearnedModelEventName` | `maniLearnedModel_GetEventName` |
| `maniLearnedScratchSize` | `maniLearnedModel_GetScratchSize` |
| `maniLearnedProject` | `maniLearnedModel_Project` |
| `maniLearnedStep` | `maniLearnedModel_Step` |
| `maniLearnedDecompress` | `maniLearnedModel_Decompress` |
| `maniLearnedTrainerMisuses` | `maniLearnedTrainer_GetMisuse` |
| `maniTrainLearned` | `maniLearnedTrainer_Train` |
| `maniSaveLearnedCheckpoint` | `maniLearnedTrainer_SaveCheckpoint` |
| `maniRestoreLearnedCheckpoint` | `maniLearnedTrainer_RestoreCheckpoint` |
| `maniMotionDatabaseIdentity` | `maniMotionDatabase_GetIdentity` |
| `maniMotionDatabaseMirrorMapIdentity` | `maniMotionDatabase_GetMirrorMapIdentity` |
| `maniMotionDatabaseSkeletonIdentity` | `maniMotionDatabase_GetSkeletonIdentity` |
| `maniMotionDatabaseClipIdentity` | `maniMotionDatabase_GetClipIdentity` |
| `maniMotionDatabaseChannel` | `maniMotionDatabase_GetChannel` |
| `maniMotionDatabaseChannelName` | `maniMotionDatabase_GetChannelName` |
| `maniMotionDatabaseEntry` | `maniMotionDatabase_GetEntry` |
| `maniMotionDatabaseFrame` | `maniMotionDatabase_GetFrame` |
| `maniMotionDatabaseFeatures` | `maniMotionDatabase_GetFeatures` |
| `maniMotionDatabaseNormalization` | `maniMotionDatabase_GetNormalization` |
| `maniSearchMotionDatabase` | `maniMotionDatabase_Search` |
| `maniMirrorMapIdentity` | `maniMirrorMap_GetIdentity` |
| `maniMirrorMapSkeletonIdentity` | `maniMirrorMap_GetSkeletonIdentity` |
| `maniMirrorMapAxis` | `maniMirrorMap_GetAxis` |
| `maniMirrorPartner` | `maniMirrorMap_GetPartner` |
| `maniMirrorBoneFlags` | `maniMirrorMap_GetBoneFlags` |
| `maniMirrorMapUnmatchedBone` | `maniMirrorMap_GetUnmatchedBone` |
| `maniMirrorName` | `maniMirrorMap_MirrorName` |
| `maniMirrorNameHash` | `maniMirrorMap_MirrorNameHash` |
| `maniMirrorPose` | `maniMirrorMap_MirrorPose` |
| `maniMirrorRootMotion` | `maniMirrorMap_MirrorRootMotion` |
| `maniMorphVertexCount` | `maniMorphTargets_GetVertexCount` |
| `maniMorphChannelCount` | `maniMorphTargets_GetChannelCount` |
| `maniMorphTargetCount` | `maniMorphTargets_GetTargetCount` |
| `maniMorphAttributeCount` | `maniMorphTargets_GetAttributeCount` |
| `maniMorphAttribute` | `maniMorphTargets_GetAttribute` |
| `maniMorphChannelName` | `maniMorphTargets_GetChannelName` |
| `maniMorphFindChannel` | `maniMorphTargets_FindChannel` |
| `maniMorphTargetName` | `maniMorphTargets_GetTargetName` |
| `maniMorphFindTarget` | `maniMorphTargets_FindTarget` |
| `maniMorphChannelTargets` | `maniMorphTargets_GetChannelTargets` |
| `maniMorphTargetFullWeight` | `maniMorphTargets_GetTargetFullWeight` |
| `maniMorphTargetWeights` | `maniMorphTargets_ComputeTargetWeights` |
| `maniPoseSize` | `maniSkeleton_GetPoseSize` |
| `maniPoseBoneCount` | `maniPose_GetBoneCount` |
| `maniPoseLocal` | `maniPose_GetLocal` |
| `maniPoseSetLocal` | `maniPose_SetLocal` |
| `maniPoseReadLocals` | `maniPose_ReadLocals` |
| `maniPoseWriteLocals` | `maniPose_WriteLocals` |
| `maniPoseSetRest` | `maniPose_SetRest` |
| `maniComputeModel` | `maniPose_ComputeModel` |
| `maniPoseModelCurrent` | `maniPose_IsModelCurrent` |
| `maniPoseIsDifference` | `maniPose_IsDifference` |
| `maniPoseModel` | `maniPose_GetModel` |
| `maniPoseReadModels` | `maniPose_ReadModels` |
| `maniPoseModelTransform` | `maniPose_GetModelTransform` |
| `maniRagdollIdentity` | `maniRagdoll_GetIdentity` |
| `maniRagdollSkeletonIdentity` | `maniRagdoll_GetSkeletonIdentity` |
| `maniRagdollBodyCount` | `maniRagdoll_GetBodyCount` |
| `maniRagdollReadBody` | `maniRagdoll_GetBody` |
| `maniRagdollBodiesFromPose` | `maniRagdoll_ComputeBodiesFromPose` |
| `maniRagdollJointTargets` | `maniRagdoll_ComputeJointTargets` |
| `maniRagdollPoseFromBodies` | `maniRagdoll_ComputePoseFromBodies` |
| `maniRagdollGetUpPlacement` | `maniRagdoll_ComputeGetUpPlacement` |
| `maniRetargetMapIdentity` | `maniRetargetMap_GetIdentity` |
| `maniRetargetMapSourceIdentity` | `maniRetargetMap_GetSourceIdentity` |
| `maniRetargetMapTargetIdentity` | `maniRetargetMap_GetTargetIdentity` |
| `maniRetargetScratchSize` | `maniRetargetMap_GetScratchSize` |
| `maniRetargetPose` | `maniRetargetMap_RetargetPose` |
| `maniRetargetRootMotion` | `maniRetargetMap_RetargetRootMotion` |
| `maniClipRootMotion` | `maniClip_GetRootMotion` |
| `maniRestoreRootMotion` | `maniClip_RestoreRootMotion` |
| `maniClipRootMotionSource` | `maniClip_GetRootMotionSource` |
| `maniSkeletonBoneCount` | `maniSkeleton_GetBoneCount` |
| `maniSkeletonIdentity` | `maniSkeleton_GetIdentity` |
| `maniSkeletonParent` | `maniSkeleton_GetParent` |
| `maniSkeletonSubtreeEnd` | `maniSkeleton_GetSubtreeEnd` |
| `maniSkeletonRest` | `maniSkeleton_GetRest` |
| `maniSkeletonBoneName` | `maniSkeleton_GetBoneName` |
| `maniSkeletonFindBone` | `maniSkeleton_FindBone` |
| `maniSkinJointCount` | `maniSkin_GetJointCount` |
| `maniSkinSkeletonIdentity` | `maniSkin_GetSkeletonIdentity` |
| `maniSkinIdentity` | `maniSkin_GetIdentity` |
| `maniSkinJoint` | `maniSkin_GetJoint` |
| `maniSkinInverseBind` | `maniSkin_GetInverseBind` |
| `maniComputePalette` | `maniPose_ComputePalette` |
| `maniInfluencesVertexCount` | `maniInfluences_GetVertexCount` |
| `maniInfluencesPerVertex` | `maniInfluences_GetPerVertex` |
| `maniInfluencesFitSkin` | `maniInfluences_IsSkinFit` |
| `maniInfluence` | `maniInfluences_GetInfluence` |
| `maniInfluencesDualQuaternionWeight` | `maniInfluences_GetDualQuaternionWeight` |
| `maniInfluencesCenter` | `maniInfluences_GetCenter` |
| `maniPaletteDualQuaternions` | `maniConvertPaletteToDualQuaternions` |
| `maniPaletteRows` | `maniConvertPaletteToRows` |
| `maniSpringSetIdentity` | `maniSpringSet_GetIdentity` |
| `maniSpringSetSkeletonIdentity` | `maniSpringSet_GetSkeletonIdentity` |
| `maniSpringSetSpringCount` | `maniSpringSet_GetSpringCount` |
| `maniSpringSetSpringName` | `maniSpringSet_GetSpringName` |
| `maniSpringSetStepRate` | `maniSpringSet_GetStepRate` |
| `maniSpringStateSize` | `maniSpringSet_GetStateSize` |
| `maniStepSprings` | `maniSpringState_Step` |
| `maniApplySprings` | `maniSpringState_Apply` |
| `maniResetSprings` | `maniSpringState_Reset` |
| `maniSaveSpringState` | `maniSpringState_Save` |
| `maniRestoreSpringState` | `maniSpringState_Restore` |
| `maniTrajectoryFeatures` | `maniMotionDatabase_ComputeTrajectoryFeatures` |
| `maniCpuSupportsBackend` | `maniIsCpuBackendSupported` |

## [0.6.0](https://github.com/Rawframe-Project/maul-anim/releases/tag/v0.6.0) (2026-10-29)

### Changed

- **Breaking: a saved state is read only by the release that wrote
  it.** A saved graph instance and a saved spring state start with the
  Maul family's 16-byte state prefix (magic, `MANI_ABI_VERSION`, format
  version, header size), so their headers are 32 bytes and every saved
  state's bytes change. `maniRestoreGraphInstance`,
  `maniRestoreSpringState` and `maniRestoreLearnedCheckpoint` refuse a
  state written by a release of another ABI version with
  `mani_errorVersion`: before 1.0.0 that is any other release, from
  1.0.0 another minor release. A state saved by 0.5.0 or earlier is
  refused. Keep assets, not saved states, across an upgrade. Poses,
  samples and file bytes do not change
  ([#134](https://github.com/Rawframe-Project/maul-anim/pull/134)).
- **Breaking: each save call reports the saved size.**
  `maniSaveGraphInstance`, `maniSaveSpringState` and
  `maniSaveLearnedCheckpoint` take a `sizeOut` after the capacity, and a
  NULL buffer with capacity 0 measures. `maniGraphStateSize`,
  `maniSpringSavedSize` and `maniLearnedCheckpointSize` are removed:
  call the save with a NULL buffer instead
  ([#129](https://github.com/Rawframe-Project/maul-anim/pull/129)).
- **Breaking: every call that fills an array takes its capacity and
  reports the count.** `maniMotionDatabaseFeatures`,
  `maniMotionDatabaseNormalization`, `maniLearnedModelNormalization`,
  `maniMorphTargetWeights` and `maniLearnedProject` take a capacity and
  a `countOut` after the array; `maniGltfMorphWeights` and
  `maniFbxMorphWeights` take a capacity in place of the exact count, and
  a `countOut`; `maniRagdollBodiesFromPose`, `maniRagdollJointTargets`
  and `maniBuildMask` take a `countOut` after the capacity.
  `maniLearnedOutput` gains `floatTrackCapacity` and `eventCapacity`
  after its arrays. A NULL array with capacity 0 measures
  ([#133](https://github.com/Rawframe-Project/maul-anim/pull/133)).
- **Breaking: name lengths are `size_t`.** Every name getter (the
  skeleton's bones, a clip's tracks, the graph's slots and parameters, a
  motion database's channels, a learned model's tracks and events, morph
  channels and targets, a spring set's springs, and the glTF and FBX
  importers' names) reports a length through `size_t*`, and every name
  length a public struct carries is `size_t`, so a name read from one
  call passes into a source unchanged. A builder refuses a name longer
  than the new `MANI_MAX_NAME_BYTES` (2^31 - 1 bytes) with
  `mani_errorLimit`, at the reason and item it gives that name
  otherwise; before, a morph channel name past it was refused with
  `mani_errorInvalid`, and a graph event name past it was hashed as if
  empty
  ([#135](https://github.com/Rawframe-Project/maul-anim/pull/135),
  [#138](https://github.com/Rawframe-Project/maul-anim/pull/138)).
- **Breaking: the graph's retargeting maps are named as such.**
  `maniGraphMapCount`, `maniGraphMapIdentity`,
  `maniGraphMapSourceIdentity` and `maniGraphClipMap` are
  `maniGraphRetargetMapCount`, `maniGraphRetargetMapIdentity`,
  `maniGraphRetargetMapSourceIdentity` and `maniGraphClipRetargetMap`;
  `MANI_MAX_GRAPH_MAPS` is `MANI_MAX_GRAPH_RETARGET_MAPS`;
  `maniGraphClipSource.map` is `retargetMap`, and `maniGraphAssets.maps`
  and `mapCount` are `retargetMaps` and `retargetMapCount`
  ([#136](https://github.com/Rawframe-Project/maul-anim/pull/136)).
- Every builder's reference names the `MANI_MAX_NAME_BYTES` refusal, and
  the getting-started guide gives the bound as an example of a fixed one
  ([#155](https://github.com/Rawframe-Project/maul-anim/pull/155)).

### Fixed

- **The motion database builder no longer writes past its names.**
  Channels may name one track, and their names' total was kept in 32
  bits: two channels naming one track of 2^31 + 1 bytes wrapped it, and
  copying the names wrote past the block it sized. Names past 4 GiB in
  all are refused with `mani_errorInvalid` and `maniBuildReasonCount`,
  before any name is read, and where `size_t` has 32 bits, sections past
  what one allocation holds are refused with `mani_errorCapacity`
  ([#143](https://github.com/Rawframe-Project/maul-anim/pull/143)).
- **The mirror map builder sizes its working memory in 64 bits.** Where
  `size_t` has 32 bits (WebAssembly), listed names totalling 4 GiB wrapped
  the room for their partners, which were then written past it; such a
  source is refused with `mani_errorCapacity`
  ([#142](https://github.com/Rawframe-Project/maul-anim/pull/142)).
- **The graph and mirror map builders refuse names past their files'
  32-bit offsets.** Names or partners past 4 GiB in all were laid out
  with wrapped offsets, so the file built pointed at other bytes; they
  are refused with `mani_errorInvalid` and `maniBuildReasonCount`, and
  the mirror map's sections past `size_t` with `mani_errorCapacity`
  ([#144](https://github.com/Rawframe-Project/maul-anim/pull/144),
  [#151](https://github.com/Rawframe-Project/maul-anim/pull/151)).
- **An imported name past 4 GiB is refused, not cut short.** The glTF
  and FBX importers cut a name's decoded length to 32 bits, handing the
  builder the first bytes of the real name; the whole name now reaches
  the builder, which refuses it with `mani_errorLimit`
  ([#153](https://github.com/Rawframe-Project/maul-anim/pull/153)).

## [0.5.0](https://github.com/Rawframe-Project/maul-anim/releases/tag/v0.5.0) (2026-10-28)

### Changed

- **Breaking: every file kind's layout and format version change, and
  an opener reads only its own version.** The reserved words are gone
  from the files: the container header is 48 bytes, not 64, and the
  clip, retargeting map, influences, learned model, learned checkpoint,
  spring set, ragdoll profile and mirror map lose their zero words.
  Every kind's format version goes up by one: skeleton 2, clip 4, graph
  7, retargeting map 3, skin 2, influences 2, morph targets 2, motion
  database 4, learned model 2, learned checkpoint 2, spring set 3,
  ragdoll profile 2, mirror map 3. An opener now refuses any format
  version but its own with `mani_errorVersion`, an earlier one included;
  it used to accept an earlier version and read it with the current
  layout. Build every stored file again from its source. Poses, samples
  and other outputs do not change; only hashes of file bytes move
  ([#113](https://github.com/Rawframe-Project/maul-anim/pull/113)).
- **Breaking: results take the Maul family's values.**
  `mani_errorVersion` is -7 (was -4) and `mani_errorFormat` is -8 (was
  -3). `mani_errorState` is removed: a call from an object's own host
  code (its allocator or task hooks) is refused with the new
  `mani_errorBusy` (-10) in its place, and still counts one misuse. Code
  that compares results by name only renames `mani_errorState` to
  `mani_errorBusy`
  ([#115](https://github.com/Rawframe-Project/maul-anim/pull/115)).
- **Breaking: a fixed bound passed returns `mani_errorLimit` (-9).** An
  argument, or a builder's or the trainer's source, past a bound the
  library publishes returns `mani_errorLimit` in place of
  `mani_errorInvalid`, with the same reason and item. This covers the
  aim, CCD, FABRIK and full-body IK solvers, the motion database search,
  and the skeleton, skin, influences, clip, morph targets, spring set,
  retargeting map, motion database, learned model, trainer and graph
  builders. A bound checked while opening a file is still
  `mani_errorFormat`, and a range of a parameter's meaning (a weight in
  [0, 1], a cone up to pi) is still `mani_errorInvalid`. Full-body IK
  scratch that is too small returns `mani_errorCapacity`, not
  `mani_errorInvalid`
  ([#117](https://github.com/Rawframe-Project/maul-anim/pull/117)).
- **Breaking: the bound constants are named `MANI_MAX_*`.**
  `MANI_AIM_MAX_BONES` is `MANI_MAX_AIM_BONES`, `MANI_IK_CHAIN_MAX_BONES`
  is `MANI_MAX_IK_CHAIN_BONES`, `MANI_IK_MAX_ITERATIONS` is
  `MANI_MAX_IK_ITERATIONS`, `MANI_SPRING_MAX_RATE` is
  `MANI_MAX_SPRING_RATE`, `MANI_MORPH_MAX_ATTRIBUTES` is
  `MANI_MAX_MORPH_ATTRIBUTES`, and the `MANI_BODY_IK_MAX_*`,
  `MANI_MATCH_MAX_*`, `MANI_LEARNED_MAX_*` and `MANI_GRAPH_MAX_*` names
  are `MANI_MAX_BODY_IK_*`, `MANI_MAX_MATCH_*`, `MANI_MAX_LEARNED_*` and
  `MANI_MAX_GRAPH_*`. A name that keeps the old form (`MANI_AIM_MAX_CONE`,
  `MANI_SPRING_MAX_STEPS`, `MANI_GRAPH_LEARNED_MAX_STEPS`) is a range or
  an internal cap, not a bound refused with `mani_errorLimit`
  ([#117](https://github.com/Rawframe-Project/maul-anim/pull/117)).
- **Breaking: public structs have no `reserved` field.** The field is
  removed from every public struct, and builders no longer refuse a
  source for a nonzero one. Remove it from initializers.
  `maniFileResult` is `{result, tag, offset}`: `tag` names the section
  the first wrong byte lies in, 0 in the header and table, so positional
  initializers take the tag second
  ([#109](https://github.com/Rawframe-Project/maul-anim/pull/109)).
- **Breaking: a root graph's slots are checked against the root's own
  lists.** `maniBuildGraph` refuses, with `maniBuildReasonNode` at the
  node's place, a root node that names a clip, sync group, database,
  model or spring set slot past the root's own list. In a graph with a
  subgraph such a node used to build with the subgraph's slot of that
  number: with 1 clip in the root and 1 in the subgraph, a root clip
  node naming slot 1 played the subgraph's clip. Only a host's own
  `maniGraphSource` structs reach this; the JSON form resolves each name
  within its own graph. Every other graph builds to the same bytes. To
  migrate, list in the root every asset and sync group its nodes name
  ([#93](https://github.com/Rawframe-Project/maul-anim/pull/93)).
- `MANI_MAX_INFLUENCES` (64 weighted influences on a vertex) and
  `MANI_MAX_GRAPH_DEPTH` (16 levels of subgraphs) are public
  ([#117](https://github.com/Rawframe-Project/maul-anim/pull/117)).
- On WebAssembly, the public calls no longer go through the
  floating-point environment's out-of-line entries, which have nothing
  to switch there, so the static library is about 14.7 KB smaller.
  Results do not change
  ([#101](https://github.com/Rawframe-Project/maul-anim/pull/101)).
- The user guide's getting started page explains `mani_errorLimit`,
  `mani_errorBusy` and the one format version a release reads, and its
  examples drop the `reserved` field and use the new constant names.

### Fixed

- The FBX importer bounds a file's property count. A file with 2^32 - 1
  properties or more wrapped the count, and the importer wrote past the
  property array it had allocated from it. Such a file is now refused
  at the property past the bound; every file under it reads as before
  ([#105](https://github.com/Rawframe-Project/maul-anim/pull/105)).
- A motion database file whose entry is too long for a frame count and
  stores `0xFFFFFFFF` as its count is refused at that entry's count. It
  was still refused, but at a later, wrong place. Valid databases open
  and build as before
  ([#107](https://github.com/Rawframe-Project/maul-anim/pull/107)).

## [0.4.0](https://github.com/Rawframe-Project/maul-anim/releases/tag/v0.4.0) (2026-10-25)

### Changed

- **Breaking: a subgraph's lists and slots are checked like the
  root's.** `maniBuildGraph` refuses with `maniBuildReasonNode`, at the
  node's place, a node inside a subgraph that names a clip, sync group,
  database, model or spring set slot past the subgraph's own list. Such
  a graph used to build when the root had a slot of that number, which
  the node then named: with 2 clips in the subgraph and 9 in the root,
  a clip node naming slot 3 played the root's clip 3. It also refuses
  with `maniBuildReasonCount` a subgraph with a list whose count is not
  zero and whose pointer is NULL; its clip, sync group, database, model
  and spring set lists used to be read through that pointer when a node
  named one of their slots. Only a host's own `maniGraphSource` structs
  reach either case; the JSON form resolves and checks its lists. Every
  other graph builds to the same bytes. To migrate, list in each
  subgraph every asset and sync group its nodes name
  ([#77](https://github.com/Rawframe-Project/maul-anim/pull/77)).
- On 32-bit x86 the library is built with SSE2 math
  (`-msse2 -mfpmath=sse`), so it needs a processor with SSE2, and every
  build now leaves trapping math at the compiler's default, from the
  family's compiler flags. 64-bit builds' tests and pinned hashes pass
  unchanged
  ([#73](https://github.com/Rawframe-Project/maul-anim/pull/73)).

### Fixed

- `maniBuildGraph` refuses a subgraph's sync group whose name is NULL
  with `maniBuildReasonCount` at item 0, before anything is laid out, as
  it refuses a subgraph's list that is not given. A root's own nameless
  group is still refused by the check with the sync group list's Name
  reason. Only a host's own `maniGraphSource` structs reach this; the
  JSON form always gives a name. Every graph that built before builds to
  the same bytes
  ([#81](https://github.com/Rawframe-Project/maul-anim/pull/81)).

## [0.3.0](https://github.com/Rawframe-Project/maul-anim/releases/tag/v0.3.0) (2026-10-25)

### Changed

- **Breaking: a graph's time scales are bounded.** On any path from the
  output, the product of the time scales' sizes must be at most
  `MANI_GRAPH_MAX_TIME_FACTOR` (1e6), which is far past any playback
  rate a graph needs. A scale that reads a parameter counts at the
  larger size of the parameter's bounds, and a time scale may read only
  a parameter with bounds. Scales on parallel branches never multiply.
  `maniBuildGraph` refuses a source past either rule with
  `maniBuildReasonScalar`, and `maniOpenGraph` refuses such a file with
  `mani_errorFormat`. Each node record now holds its time factor, so
  the graph format goes from 5 to 6, and `maniOpenGraph` refuses an
  earlier format with `mani_errorVersion`. To migrate, give bounds to
  each parameter a time scale reads, and build every graph file again.
  Results do not change for any graph still taken.
  ([#66](https://github.com/Rawframe-Project/maul-anim/pull/66))

### Fixed

- A clip node's step that is not finite moves nothing, and the marker
  walk's count is bounded by two loops of markers. Results do not
  change for steps shorter than about 2^53 clip lengths.
  ([#64](https://github.com/Rawframe-Project/maul-anim/pull/64))
- A graph's binary32 timers saturate at `FLT_MAX`: the fade time of a
  machine and of a one-shot, and an inertialize node's step and elapsed
  time. Every timer value below `FLT_MAX` gives the same bits as
  before.
  ([#67](https://github.com/Rawframe-Project/maul-anim/pull/67))

## [0.2.1](https://github.com/Rawframe-Project/maul-anim/releases/tag/v0.2.1) (2026-10-24)

### Changed

- The runtime's core (sampling, blending, the model pass, skeletons and
  root motion) is about 1.0 KB smaller at `-O2` with GCC: 68,562 bytes,
  against ozz-animation's 69,698. The skeleton's opener and the file
  checks are compiled for size under GCC and Clang. With GCC, opening a
  skeleton takes about 7% more instructions and opening a compressed
  clip about 9% more. Opening a full clip or a motion database does not
  change, and neither does any call made every frame. Results do not
  change.
  ([#29](https://github.com/Rawframe-Project/maul-anim/pull/29))

### Fixed

- The host's allocator and task hooks run in the host's own
  floating-point setting, like the rest of the host's code. In 0.2.0
  they ran in the library's setting while a public call was in
  progress.
  ([#27](https://github.com/Rawframe-Project/maul-anim/pull/27))

## [0.2.0](https://github.com/Rawframe-Project/maul-anim/releases/tag/v0.2.0) (2026-10-24)

### Changed

- **Breaking:** motion matching searches a motion database through an
  exact k-d tree, in place of bounds over runs of frames. Every search
  returns the same frame and cost as before. On large databases a search
  takes far fewer instructions: about 6 times fewer at 100,000 frames
  and up to 16 times fewer at 300,000 frames with the default leaf. On
  small databases with many features (around 5,000 frames and 45
  features) it can be slightly slower. The index takes about 49 bytes a
  frame at the default leaf, up from about 17.
  The motion database format version is 3, and
  `maniOpenMotionDatabase` refuses any other format version with
  `mani_errorVersion`. Build databases again from their sources, along
  with the graphs that name them, since a database's identity changes.
  A learned trainer's checkpoint does not resume against a rebuilt
  database.
  `maniMotionDatabaseSource` gains `leafFrames` (8, 16 or 32 frames a
  leaf, 0 for 16) and a reserved word that must be 0, so positional
  initializers must name them.
  ([#24](https://github.com/Rawframe-Project/maul-anim/pull/24))

### Fixed

- A host that runs its threads with flush-to-zero, denormals-are-zero
  or another rounding mode now gets the same bits as every other host.
  Every public call that computes switches to the library's
  floating-point setting and restores the host's on return, and so do
  the learned trainer's tasks on the host's worker threads. Results in
  the default setting do not change.
  ([#26](https://github.com/Rawframe-Project/maul-anim/pull/26))

## [0.1.0](https://github.com/Rawframe-Project/maul-anim/releases/tag/v0.1.0) (2026-10-24)

### Changed

- Compressed clips keep each kind of sub-track together and decode
  several sub-tracks at once: sampling at a random time takes about 28%
  fewer instructions and a forward cursor about 15% fewer, and poses and
  float tracks are the same bits as before.
  The clip format version is 3, and `maniOpenClip` refuses a clip of
  any other format version, compressed or full precision, with
  `mani_errorVersion`. Build stored clips again from their sources, or
  compress them again from full-precision clips made with this release.

### Fixed

- A learned motion matching node whose model gives a value past the
  float range, or whose root velocity moves past it over the step, no
  longer passes it on: `maniUpdateGraph`, `maniEvaluateGraph` and
  `maniEvaluateGraphSubset` complete the call with valid, finite
  outputs and return `mani_errorFormat`, and `maniLearnedStep`,
  `maniLearnedProject` and `maniLearnedDecompress` return
  `mani_errorFormat` instead of success. `maniGraphNodeView`'s reserved
  word is now `failed`.

## [0.0.1](https://github.com/Rawframe-Project/maul-anim/releases/tag/v0.0.1) (2026-10-24)

The first release: skeletal animation from import to the skinned
vertex, with the same results on every platform, compiler and SIMD
backend, and no allocation at run time.

### Added

- Skeletons, poses in local and model space composed as glTF composes
  nodes, and the polar decomposition of model matrices.
- Clips on a uniform grid sampled at the same cost at any time, with
  float and discrete tracks, events and sync markers; a forward cursor
  with the same results, in a faster form and a compact one.
- Clip compression within an error measured on a shell around each
  bone, close to ACL's sizes at a third of its error.
- Blending with per-bone masks, pose differences and additive layers
  and clips, and root motion taken out at build and read as moves
  across any number of loops, forward or backward.
- Animation graphs: clip, blend, mask, additive, select, time scale
  and seek nodes; 1D, triangulated and banded blend spaces; state
  machines with conditions on parameters, time, a clip's phase, end or
  events; one-shots; inertialization and dead blending; sync groups by
  phase or markers; subgraphs; a JSON form; saved and restored
  instances; node inspection for debuggers; evaluation of a subset of
  bones.
- Motion matching: motion databases with weighted feature channels, an
  exact pruned search, a trajectory predictor and a graph node;
  learned motion matching with a model format, a graph node and an
  in-library trainer whose results are the same on every platform and
  with any number of threads.
- Inverse kinematics: two-bone, aim and look-at over a chain, CCD and
  FABRIK chains with cone, twist and hinge limits, full-body XPBD and
  SDLS solvers, a turn limit node, each also a graph node.
- Spring bones as `VRMC_springBone` 1.0 defines them, with its extended
  colliders and limits, the same motion at any frame rate.
- Ragdoll profiles mapping bones to a physics engine's bodies and
  joints, bodies and motor targets from poses, poses from bodies, and
  get-up placement; a pose input for graphs.
- Retargeting between skeletons with different names, chain lengths,
  rests and proportions, and mirroring on rigs whose sides do not have
  mirrored axes, for poses, baked clips, graphs and motion databases;
  JSON forms for both maps.
- Skinning: skins, palettes, linear, dual quaternion and blended
  skinning and centers of rotation over one influence format, as jobs
  over strided vertex streams; morph targets with in-betweens.
- glTF 2.0 import (JSON and GLB, `EXT_meshopt_compression`,
  `KHR_meshopt_compression`, `KHR_draco_mesh_compression`,
  `KHR_animation_pointer`, `VRMC_springBone` and the `OMI_physics_*`
  extensions) and FBX import (binary and ASCII, versions 3000 to 7700):
  skeletons, skins, influences, morph targets and clips.
- Validation of every file, JSON text and saved state as it is opened,
  in every build: bad data is refused with a status and the offset of
  the first wrong byte, and counts no misuse on the builder; a misuse
  count reports only calls a correct program never makes.
- A CPU check for the AVX2 build, a portable scalar build with the same
  results, a CMake package and a pkg-config module.
- Support for Linux on x86-64 and arm64, macOS, Windows with
  `clang-cl`, and WebAssembly.
