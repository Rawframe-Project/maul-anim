# Animation graphs

A graph chooses and mixes a character's animation from named parameters the program sets each frame. It is a tree of nodes: clips, blends, masks, additive layers, blend spaces, state machines, one-shots, inertialization, IK, springs, motion matching and more. It is written as JSON or built from a source struct, refers to its clips and other assets by name, and is checked node by node when built.

## Building a graph

```c
static const char graphText[] =
    "{\"format\": \"maul-anim graph\", \"version\": 1,"
    " \"parameters\": [{\"name\": \"go\", \"type\": \"trigger\"}],"
    " \"clips\": [\"turn\"],"
    " \"nodes\": [{\"kind\": \"machine\", \"inputs\": [1, 2], \"transitions\":"
    " [{\"from\": 0, \"to\": 1, \"duration\": 0.25, \"conditions\": [{\"trigger\": \"go\"}]}]},"
    " {\"kind\": \"clip\", \"clip\": \"turn\"}, {\"kind\": \"clip\", \"clip\": \"turn\"}],"
    " \"output\": 0}";
const maniGraphClipSource graphClips[1] = {{&clip, "turn", 4, NULL}};
maniGraphNamedAssets named = {&skeleton, graphClips, NULL, NULL, NULL, 1, 0, 0, 0, NULL};
maniBuildResult graphBuilt = maniBuildGraphJson(builder, graphText, sizeof graphText - 1, &named);
size_t graphSize = 0;
maniResult graphCopied = maniBuilder_CopyBuilt(builder, graphFile, graphCapacity, &graphSize);
maniGraph graph;
maniFileResult graphOpened = maniOpenGraph(graphFile, graphSize, &graph);
```

The JSON form names everything (parameters, clip slots, bones), so the text survives a reimport that reorders bones, and each list item is one line, so a change reviews as a one-line diff. `maniWriteGraphJson` writes a source as text. A text that is not JSON, or not the graph form, is refused with the byte offset and what was wrong. A key the reader does not know, or a version other than 1, is a later form's and is refused with `mani_errorVersion`; the same holds for both map forms.

### Keys left out

A key the graph form marks as optional may be left out, and reads as the value below. `maniWriteGraphJson` leaves out every key that holds that value, so a node at its defaults is written with only what it needs.

| Object | Key left out reads as |
|---|---|
| Graph | `parameters`, `clips`, `syncGroups`, `databases`, `models`, `springSets`: empty |
| Parameter | `default`: false, 0, zeros, or the identity rotation for a quaternion |
| Sync group | `allEvents`: false |
| `clip` | `syncGroup`: none; `speed`: 1; `loop`: `"clip"`; `leader`: false |
| `blend` | `direct`: false |
| `mask`, and the `mask` of a `oneShot` or `turnLimit` | `chains`: none; `defaultWeight`: 0; a chain's `subtree`: false |
| `seek` | `time`: 0 |
| `blendSpace1D`, `blendSpaceTriangles`, `blendSpaceBands` | the position's `y`: 0; `period`: 0; `triangles`: a Delaunay triangulation; `polar`: false |
| `machine` | `entry`, `chainLimit`: 0; `transitions`, `finals`, `target`: none |
| Transition | `priority`: 0; `interruption`: `"none"`; `entry`: `"restart"`; `fade`: `"linear"`; `duration`, `cooldown`: 0; `conditions`: none |
| `oneShot` | `fadeOutTrigger`, `abort`: none; `curve`: `"linear"`; `fadeIn`, `fadeOut`: 0; `mask`: the whole body |
| `inertialize` | `trigger`: none; `method`: `"inertialization"`; `duration`: 0; for dead blending, `stopTime` 0.1, `glideTime` 0.3, `maxSpeed` 0 (no limit; [set it](#not-obvious)) |
| `match` | `trigger`: none; `query`: empty; `period`: 0.1; `jumpThreshold`, `endExclusion`, `historyTime`, `continuingBias`, `transitionCost`, `historyCount`: 0; `requiredTags`, `excludedTags`: 0; `duration`: 0 |
| `learned` | `trigger`: none; `query`: empty; `period`: 0.1; `transitionCost`: 0; `requiredTags`, `excludedTags`: 0; `duration`: 0 |
| `spring` | `position`, `rotation`, `reset`, `force`, `air`: none |
| `twoBone` | `pole`: none; `hinge`: [0, 0, 0]; `twist`: 0; `soften`, `weight`: 1 |
| `aim` | `shares`: equal; `pole`: none; `offset`, `up`: [0, 0, 0]; `twist`, `cone`: 0; `weight`: 1 |
| `ccd`, `fabrik` | `step` (`ccd`): 0; `pole` (`fabrik`), `rotation`: none; `tolerance`: 0; `rotationWeight`, `weight`: 1; `limits`: none; a cone limit's `twist`: [-π, π] |
| `bodyXpbd`, `bodySdls` | `topMode`: `"pinned"`; `bones`: none; `stretch`: false; `tolerance`: 0; `weight`: 1 |
| Effector | `rotation`: none; `positionWeight`: 1; `rotationWeight`: 1 with a rotation; `strength`: 1; `pullChain`: 0 |
| Bone setting | `limit`: `{"kind": "none"}`; `preferred`: [0, 0, 0]; `rotationStiffness`, `positionStiffness`: 0 |
| `turnLimit` | `reset`: none; `mask`: every bone |
| `footPlacement` | `up`: [0, 1, 0]; `drop`, `tilt`: 0; `soften`: 1 |
| Foot | `normal`: none (flat ground); `pole`: none; `hinge`: [0, 0, 0]; `weight`: 1 |
| `footLock` | `release`: 0.2; `reset`, `position`, `rotation`: none |
| Locked foot | `pole`: none; `hinge`: [0, 0, 0] |
| Modifier | `weight`: 1; a copy's `model`: false, `translation`: [0, 0, 0], `rotation`: [0, 0, 0, 1], `scale`: [1, 1, 1]; a limit's `axis`: [0, 0, 0], `limit`: none, `low` and `high`: no box |
| `subgraph` | `parameters`: none, for a subgraph without parameters |

## Playing a graph

An opened graph is bound to the assets it names once, and each character gets an instance: its parameters, playheads and state, in the program's memory. Copying an instance's bytes copies the character's state, and `maniGraphInstance_Save` writes it to bytes for saving or rollback; called with no buffer, it reports the size it needs.

```c
const maniClip* clips[1] = {&clip};
maniGraphAssets assets = {.skeleton = &skeleton, .clips = clips, .clipCount = 1};
maniGraphBinding* binding = NULL;
maniResult bound =
    maniBindGraph(&graph, &assets, bindingMemory, maniGraph_GetBindingSize(&graph), &binding, NULL);
maniGraphInstance* instance = NULL;
maniResult started =
    maniInitGraphInstance(binding, instanceMemory, maniGraphBinding_GetInstanceSize(binding), &instance);
```

Each frame: set parameters, update by the frame's time (which fires transitions and events and gives the root motion), then evaluate the pose.

```c
uint32_t go = maniGraph_FindParameter(&graph, "go", 2);
maniResult fired =
    maniGraphInstance_SetParameter(instance, go, maniGraphParameterTrigger, (maniGraphValue){.b = 1});
maniGraphEvent events[8];
uint32_t eventCount = 0;
maniRootMove move;
maniResult updated = maniGraphInstance_Update(instance, 1.0f / 60.0f, events, 8, &eventCount, &move);
maniResult evaluated = maniGraphInstance_Evaluate(instance, scratch, maniGraphBinding_GetScratchSize(binding), pose);
```

The update is cheap and gives what game logic needs (events, root motion, machine states); the evaluation writes the pose and may run on another thread or be skipped for a character off screen. One scratch per thread serves every instance.

Both return `mani_errorFormat` when a learned node's model gives a value past the float range, though every weight in it is finite (the update also when a root velocity's move over a long step passes it): the call still completes, and what it writes (events, root motion, the pose) is valid and finite. The failing node holds its last finite state, adds no root motion or events and gives the neutral pose, and `maniGraphInstance_InspectNode` names it with `failed`. The model is untrusted data, so this counts no misuse; a program can keep playing, replace the model, or report it.

## Events that last

An event with a duration gives two entries, a begin and an end (`kind`); one of a moment gives a single `maniGraphEventPassed`.

```c
for (uint32_t i = 0; i < eventCount && i < 8; ++i)
{
    if (events[i].kind == maniGraphEventBegin)
    {
        ++trails; // start what the event stands for
    }
    else if (events[i].kind == maniGraphEventEnd)
    {
        --trails; // and stop it
    }
}
```

Every begin gets its end, whatever becomes of the clip. When its node loses its weight, when a machine or a select leaves it, when a seek, a sync group or motion matching moves its playhead out of the event, the update lists the end, with `direction` 0 since the playhead did not pass it. A clip entered or sought into the middle of an event lists the begin the same way. So a trail or a hit window tied to an event never stays on by itself. During a cross-fade both clips list their events, each with its weight.

- The event lasts from just after its start to its end, whichever way the clip plays. Backward, it begins at its end.
- A node lists its events in the order its playhead comes by them. At one place begins come first, then moments, then ends, so a hit inside a window is told between the window's begin and its end. Played backward, a moment exactly on a window's start is told one update after the window's end if the playhead stops there.
- An event as long as its repeating clip ends and begins anew each loop, so a sound tied to it starts anew. One that ends where the clip does is over there and is not heard as the clip starts.
- `direction` 0 says that the event was cut, or entered in the middle. One exception: where a looping motion matching entry covers only a part of its clip, its wrap gives direction 0 too.
- Give the update room for all its events. The count tells when some did not fit. After such an update, and after `maniGraphInstance_Restore`, `maniGraphInstance_GetLastingEvents` lists what is under way.
- An instance that is no longer updated lists nothing more. A program that drops one ends what it started, for which the same call names the events.
- In a sync group only the leader lists its events, unless the group has `allEvents`. When another member takes the lead, the events of the old leader end and those the new one stands in begin.
- A transition's condition on an event is met when the playhead passes the event's start, as for a moment.

## A machine's target

Game logic often knows the state a character should be in: aiming, crouched, on a ladder. Conditions that lead there from every other state, and the parameters that drive them, are then a second copy of that logic. A machine's `target` names an int parameter instead, and the program sets it to the state, by its place among the machine's inputs, or to -1 for none.

```json
{"kind": "machine", "inputs": [1, 2, 3], "target": "stance", "transitions":
 [{"from": 0, "to": 1, "duration": 0.2}, {"from": 1, "to": 2, "duration": 0.3, "conditions": [{"finished": true}]},
  {"from": 2, "to": 0, "duration": 0.2}]}
```

While the target names a state, the machine goes there by the fewest transitions, each with its fade, and stays. From state 0 with target 2 it raises the weapon (state 1), waits for that clip to finish, and aims.

- The target stands for what the program would have said: the parameter, trigger and event conditions on the way count as met. A trigger that is set is used up on the way. A phase, a finished clip and a time in the state are still waited for, as are cooldowns and a fade that may not be interrupted.
- When several transitions lead closer, the first by priority whose conditions hold is taken.
- The shortest way is taken even where a condition on it can no longer come, such as `finished` on a clip that repeats, and the machine then waits there though a longer way is open.
- Where no way leads to the target from the state the machine is in, the machine moves by its conditions, as without a target.
- A machine that starts, or is started over, begins in its target when a way leads there from its entry, without playing the way.
- Give the parameter the default -1, or the machine goes to state 0. A machine with a target has at most 255 states (`MANI_MAX_GRAPH_TARGET_STATES`).

## Other clips in the same graph

A character with a sword and one with a bow walk, aim and strike by the same states, with other clips. Build one graph text twice, each time with the other clips in its slots, and bind both. When the character changes weapons, an instance of the one graph goes on from an instance of the other:

```c
uint32_t gaps = 0;
maniResult paired = maniGraphBinding_GetGaps(bowBinding, NULL, 0, &gaps); // when the clips are paired: 0 is well
maniGraphEvent ended[8];
uint32_t endedCount = 0;
maniResult drawn = maniGraphInstance_Continue(bow, instance, 0.2f, ended, 8, &endedCount); // update bow from here on
```

- Parameters, states, a transition under way, one-shots, springs and pose parameters stay. A clip that both graphs hold plays on. Another one stands as far through as the old one stood, by its share of the length, so half a step stays half a step.
- The events that last in a clip left are listed as ended, with `direction` 0. Those the new clip stands in begin with the next update.
- The third argument lets the graph's inertialize nodes that have weight ease the change over so many seconds. With 0, or without such a node, the pose changes at once.
- Everything but the clips must be the same: nodes, parameters, names, the skeleton, motion databases, learned models. `maniGraph_GetStructureIdentity` is equal for graphs that fit. A clip of another skeleton takes part through its retargeting map, as in any graph.
- `maniGraphBinding_GetGaps` lists what a graph waits for and its clips do not have: a transition on an event that no clip of the state holds, or on `finished` where every clip repeats, which can never fire as written and, where no other transition leaves the state, keeps the character there, and a sync group whose clips share no marker, which then keeps step by phase. Ask it when the clips are paired, in a tool or while loading. It is worth asking of a single graph too.
- Give a machine's times by a clip's `phase` or `finished` rather than by `timeInState` where they stand for a place in the clip, as clips of other lengths keep the place.

## Curves

Clips carry float tracks besides bones: a face's expression weights, a material's or a light's value, any field a program animates. A curves plan (`maniPlanGraphCurves`) names the tracks a program wants, finds each in every clip the binding binds once, and `maniGraphInstance_EvaluateCurves` gives their values as the graph mixes its clips: a blend, blend space or machine by the weights its pose takes, a one-shot by its fade, an additive node adding its layers' values at their weights, a mask taking its inside input's, a select its chosen input's. A clip without a track of a name gives 0 for it. The evaluation reads what the last update left and changes nothing, so it may run before or after the pose's, or on another thread between updates. Feed them to a morph job (`maniMorphTargets_ComputeTargetWeights`, `maniApplyMorphTargets`) or to the fields they name.

## Node kinds

| Kind | What it does |
|---|---|
| clip | plays a clip slot, with a speed, a loop override and an optional sync group |
| blend, mask, additive | mixes its inputs by weights, per-bone weights, or as additive layers |
| select, time scale, seek | picks an input by a parameter, scales time below it, jumps playheads on a trigger |
| blend space (1D, triangles, bands) | weighs its inputs by a position among points: a speed, a direction, a 2D stick |
| machine | states with transitions on conditions (parameters, triggers, time in state, a clip's phase, end or event) and cross-fades, or sent to a state by [its target](#a-machines-target) |
| one-shot | plays a shot (an attack, an emote) over a base, fading in and out |
| inertialize | eases jumps from inertial transitions and matching (inertialization or dead blending; dead blending carries on the speed bones had, so [set its `maxSpeed`](#not-obvious)) |
| match, learned | motion matching from a database, or a learned model ([Motion matching](motion-matching.md)) |
| two-bone, aim, CCD, FABRIK, full-body | IK on the pose ([Inverse kinematics and physics](ik-and-physics.md)) |
| foot placement | feet on slopes and steps: the pelvis lowered, each leg solved onto its ground, each foot turned toward its normal |
| foot lock | planted feet held where they were planted in the world while the character moves, faded out as they lift ([Inverse kinematics and physics](ik-and-physics.md)) |
| modify | bone modifiers in order, each by a weight: a copy of a bone onto another, a twist spread over twist bones, a bone held within limits ([Inverse kinematics and physics](ik-and-physics.md#bone-modifiers)) |
| spring, pose | spring bones; a pose the program sets, such as a ragdoll's |
| mirror, turn limit | mirrors the pose; bounds how fast bones may turn |
| subgraph | a graph inside a graph, inlined when built |

## Debugging and level of detail

`maniGraphInstance_InspectNode` reads what each node did in the last update (its share of the output, a playhead, a machine's state and how far its transition has come), for a debugger, without the runtime keeping any names; `maniGraph_GetNodeSourcePlace` maps a node back to its place in the JSON. A subset plan (`maniPlanGraphSubset`, `maniGraphInstance_EvaluateSubset`) evaluates only some bones, bit for bit as a full evaluation, for hit tests on a server or a distant crowd.

## Not obvious

- Machines and one-shots decide at the start of an update from what the previous update left, so a transition on a clip's event fires on the update after the event.
- A node fed by several parents plays once; its playhead serves them all. Where they ask for different speeds, as a walk read straight and under a time scale, it plays at the speeds' average by the weights, so a parent without weight has no say. Forward and backward at equal weights stand still.
- A time scale that reads a parameter needs the parameter's bounds. The product of the time scales on any path from the output is at most `MANI_MAX_GRAPH_TIME_FACTOR` (1e6) in size, a parameter's counted at the larger size of its bounds; the builder refuses a graph past it with `mani_errorLimit`, and the opener a file past it with `mani_errorFormat`. Scales on parallel branches do not multiply.
- Sync groups keep clips of different lengths in step by phase, or by marker names when every member has them, so a run that starts on the other foot stays in step with a walk. A `leader` leads whatever its weight while its part of the graph plays; while it does not, the member with the most weight leads. Put a marker at each footstep of clips whose steps are heard, at the same time as the event. Only the leader lists its events, unless the group has `allEvents`. By phase alone the same step may stand at 0.50 of one clip and at 0.48 of the other, and an update in which the lead changes between the two lists it twice or not at all. Clips that share markers pass each marker together, and so the step that stands on it.
- Set `maxSpeed` on an inertialize node that uses dead blending. Dead blending carries each bone on by the speed it had in the last update, so a prop that teleports just before a transition flies on past its new place: by 2.6 times the jump at 60 updates a second, by more at higher rates. A bone that moves faster than `maxSpeed` has jumped and carries no speed. The program has to choose the value, since only it knows its units; left out it means no limit. It is compared with the bone's own speed, relative to its parent and in the parent's units a second, so under a scaled bone divide the number by that scale. For a character whose bones are in meters 15 is a good start. For bones in centimeters it is 1500, also when a root scaled by 0.01 makes the character meters tall, as many exports do; there 15 would take every step of the hips for a jump. The reason for 15: a sprinter reaches about 12, and the fastest run in the motion capture we measured 5. A bone that carries a vehicle or a projectile needs more. Scales and turns have fixed limits that need no setting: a factor of e^10 and 80 radians a second.
- A mirror node may stand above any node that takes a place, a goal or a path from the program, or beneath it. Give the character's place, the wind and the force as they are in the world, goals, grounds, normals and poles in the model space of the character that is drawn, and the path ahead as that character is to take it. A node beneath a mirror takes them mirrored back, so hair blows with the wind, planted feet hold, a hand comes to the handle, and a character asked to go right goes right. The bones a node names stay those of the pose it gets: beneath a mirror a node for the left hand brings the right hand that is drawn to the goal, and to the rotation given for it, and a node's left foot takes the ground and the normal under the right foot that is drawn. A foot lock's `planted` names the feet of the pose the node gets, so beneath a mirror a program that looks at the drawn feet swaps left and right. Numbers that belong to the limb, such as a twist, turn with the pose.
- A pose parameter (`maniGraphInstance_SetPose`) copies the pose in; the program may reuse its pose afterwards. It is the pose that is drawn, also beneath a mirror node, so a ragdoll's pose goes in as the physics engine has it. A mask beneath the mirror names the bones of the other side then.
