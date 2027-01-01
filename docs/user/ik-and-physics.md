# Inverse kinematics and physics

Inverse kinematics adjusts a pose so bones reach goals: feet on the ground, a hand on a rail, a head following a target. Spring bones sway hair and tails behind the motion. Ragdolls hand the body to the program's physics engine and back. Each solver is a function of a pose and works the same as a graph node.

## Solvers

The solvers work on a pose's locals: they compose the model frames they need themselves, write the locals of the bones they turn and leave the model stale. Goals and poles are in the pose's model space.

```c
// The hips, spine and head as a chain bending about the spine's z axis,
// its end onto a goal in model space.
const maniTwoBoneSolve reach = {.start = 0,
                                .middle = 1,
                                .end = 2,
                                .goal = {0.3f, 1.5f, 0.0f},
                                .hinge = {0.0f, 0.0f, 1.0f},
                                .soften = 1.0f,
                                .weight = 1.0f};
bool reached = false;
maniResult solved = maniPose_SolveTwoBone(pose, &skeleton, &reach, &reached);
```

| Solver | For |
|---|---|
| `maniPose_SolveTwoBone` | legs and arms: a two-bone chain bent toward a goal, its knee or elbow toward a pole |
| `maniPose_SolveTwoBones` | a character's limbs at once: several two-bone chains of one pose, each with the single solve's result, in fewer instructions a chain; no chain may turn a bone on another's root path |
| `maniPose_PlaceFeet` | slopes, steps and stairs: each foot raised or lowered by the ground's height below it (from the program's rays), the pelvis dropped so the lowest foot reaches, the legs solved, each foot keeping the rotation the animation gave it and turned toward the ground's normal within a tilt |
| `maniPose_SolveAim` | heads, eyes, weapons: a bone, or a chain of up to `MANI_MAX_AIM_BONES` sharing the turn, aimed at a goal, within an optional cone |
| `maniPose_SolveAims` | many look-ats at once: several aims of one pose (heads, eyes, a crowd's turrets), each with the single aim's result, aims at one bone without a cone in fewer instructions each; no aim may turn a bone on another's root path |
| `maniPose_SolveCcd`, `maniPose_SolveFabrik` | tails, spines, tentacles: chains of up to 32 bones, with cone, twist and hinge limits per bone |
| `maniPose_SolveBodyXpbd` | a whole body: several effectors with goals at once, bones with stiffness and limits, the top pinned or free; fast enough for every frame |
| `maniPose_SolveBodySdls` | the same description solved by damped least squares; for small parts, few iterations or work off the frame |

A pole never makes the chain flip as it crosses the goal line, and a solve on its own reached result changes nothing. Each solver takes a weight that blends its correction from the input.

Full-body solves take a description (`maniBodySolve`: a top bone, effectors with goals, weights and strengths, per-bone settings) and scratch memory of `maniSkeleton_GetBodyIkScratchSize` bytes. A 22-bone humanoid with hands, feet and head as effectors takes about 36 microseconds at 8 XPBD iterations on a desktop core; the same with SDLS takes over a millisecond.

The graph's IK nodes read their goals from vec3 and quat parameters the program sets from its world each frame. A turn limit node above them bounds how fast bones may turn, which hides the snap when a pole or goal jumps.

A foot placement node (`footPlacement`) does what `maniPose_PlaceFeet` does on its input: each foot's ground point and normal are vec3 parameters the program fills from a ray down from the foot, a normal left unset or of length 0 reads as flat ground, and its drop, tilt, soften and each foot's weight are numbers or float parameters, clamped to their ranges. Fading a foot's weight to 0 as it lifts keeps a swinging foot where the animation has it.

A foot lock node (`footLock`) stops planted feet from sliding. Each foot names its leg and a float parameter that says it is planted at 0.5 or above, which the program feeds from a clip's curve through `maniGraphInstance_EvaluateCurves` or from its own contact test. As a foot plants, the node keeps its ankle's place and rotation in the world, through the character's placement (a vec3 `position` and a quat `rotation` parameter the program sets each frame), and solves the leg back onto it as the character moves; as it lifts, the hold fades over `release` seconds, and a foot planted again while fading is held where the fade had it. Its reset trigger, a seek above it and an update that does not reach it drop every hold, and the holds are part of the instance's saved state. Place it after a foot placement node, so a foot lands on the ground before it is held there.

## Bone modifiers

`maniPose_ApplyModifiers` (`maul-anim/modify.h`) runs a list of modifiers on a pose in order, each by its own weight and each seeing the pose the ones before it left:

| Modifier | For |
|---|---|
| `maniModifierCopy` | a bone following another: its rotation, translation or scale copied in local space, or its rotation and translation in model space, then an offset (a prop on a hand, a helper bone tracking a limb) |
| `maniModifierTwist` | forearm and thigh twist bones: one bone's twist about an axis, measured from its rest, spread over up to `MANI_MAX_TWIST_BONES` bones at shares; a share of -1 on the source takes its twist out |
| `maniModifierLimit` | a bone's rotation held within a cone, twist range or hinge (the chain solvers' `maniJointLimit`) and its translation within a box |

Like the solvers they read the locals, compose the model frames they need and leave the model stale. Every modifier is checked before any runs, so a refused list leaves the pose as it was.

A graph's modify node (`modify`) applies up to `MANI_MAX_GRAPH_MODIFIERS` modifiers to its input, each weight a number or a float parameter clamped to [0, 1], so a curve evaluated alongside the graph, or the program, fades a modifier in and out. In its JSON form each modifier is an object naming its kind under `"modifier"` (`"copy"`, `"twist"` or `"limit"`), bones by name and a copy's channels as a list of `"rotation"`, `"translation"` and `"scale"`.

## Spring bones

Spring bones (hair, tails, cloth strips, the bones VRM avatars carry as `VRMC_springBone`) are a spring set built for a skeleton (`maniBuildSpringSet`, or read from a glTF file with `maniGltf_ReadSprings`) and a state in the program's memory (`maniSpringSet_GetStateSize`, `maniInitSpringState`). Each frame `maniSpringState_Step` moves them against the pose's model and the character's placement in the world, and `maniSpringState_Apply` writes them into the pose; a graph's spring node does both.

The set steps at a fixed rate, so the motion is the same at any frame rate of the program; a set's reference rate (60 Hz by default) is the rate its content was tuned at. Leave `stepRate` at 0 and the set steps at that rate. Another step rate keeps the swing within a few percent, for a program that wants finer steps against thin colliders or fewer for a distant crowd. Each call can take a force and the air's velocity. Give wind as the air's velocity, in lengths a second: each joint's drag slows its tail against the air, so a light mane with much drag streams where a heavy tail with little drag only leans, and a character that runs with the wind feels none. A joint's `dragGrowth` makes its drag grow with the speed, as a real air's does, so that one tail hangs heavy in a breeze, streams in a gallop and still swings after a stop. Without stiffness it hangs in an air of speed v at the angle from straight down whose tangent is `(drag + dragGrowth * v) * v / gravityPower`, the gravity power times the head's scale where that is not 1; for hair in meters start from a drag of 0.01 and a growth of 0.05. That angle is the same at any step rate, and how far a tail swings is so within a few percent, so choose the values at the reference rate. `maniGltf_ReadSprings` leaves it at 0, as VRM has no such value, so copy the joints and set it there before you build the set. The force is for the rest, such as a blast or a magic pull, and moves every joint alike. In a graph they are the spring node's `force` and `air` parameters. The state saves and restores (`maniSpringState_Save`, `maniSpringState_Restore`); `maniSpringState_Reset` drops the motion after a teleport. Without it the jump counts as motion, with or without wind: every tail points back to where the character came from and then swings out.

## Ragdolls

A ragdoll profile maps bones to the bodies and joints of the program's physics engine: shapes, masses, swing-twist limits and drives. The library does no physics; it converts between poses and bodies.

- `maniRagdoll_ComputeBodiesFromPose` gives the bodies' placements, and with the previous pose their velocities, so an engine's kinematic bodies follow the animation.
- `maniRagdoll_ComputeJointTargets` gives powered joints an animation to follow.
- `maniRagdoll_ComputePoseFromBodies` reads the pose back from the simulated bodies.
- `maniRagdoll_ComputeGetUpPlacement` places a get-up animation where the body fell, facing the right way.

A graph blends the physics pose with animation through a pose parameter (`maniGraphInstance_SetPose`) feeding a blend (full ragdoll) or a mask node (a partial ragdoll, such as an arm hit). Profiles are built from a source (`maniBuildRagdoll`) or read from glTF's `OMI_physics_*` extensions (`maniGltf_ReadRagdoll`).

## Not obvious

- Solvers leave the model stale; call `maniPose_ComputeModel` before reading model matrices or computing a palette.
- Masses and drive strengths pass through in the engine's own units; lengths are the skeleton's.
- Spring set views are checked by every call that takes them, as skeleton views are ([Skeletons and clips](skeletons-and-clips.md)); a spring state keeps copies of its set's and skeleton's views, so only their bytes must outlive it. A set's bytes changed after the open give some motion, read only within the file, the state and the pose.
- A spring joint's limit holds in every pose drawn, at any frame rate. It comes before the colliders: where a collider fills the whole limit, the tail stays within the limit and in the collider. Widen the limit or move the collider when that shows.
- On a teleport or a camera cut, pass the current placement as the previous one to `maniRagdoll_ComputeBodiesFromPose` (no velocity spike) and reset the springs.
- Ragdoll profile views are checked by every call that takes them, as skeleton views are ([Skeletons and clips](skeletons-and-clips.md)). Their bytes changed after the open give some bodies and joint targets, read only within the file and the caller's arrays.
