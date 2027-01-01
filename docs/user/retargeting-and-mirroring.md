# Retargeting and mirroring

A retargeting map plays one skeleton's animation on another; a mirror map plays a skeleton's animation mirrored, left for right. Both are built offline for their skeletons and work on poses, whole clips, graphs and motion databases.

## Retargeting

A map carries poses from a source skeleton to a target: bones paired by name or explicitly, chains of different lengths (a three-bone spine onto a five-bone one), the pelvis's motion scaled by the two rigs' heights, and each target bone keeping its own lengths. Rigs whose bones rest in different orientations retarget correctly, since each bone's turn is carried through both rigs' reference poses.

```c
maniRetargetMapSource retargetSource = {.source = &skeleton, .target = &tall, .matchNames = true};
maniBuildResult mapBuilt = maniBuildRetargetMap(builder, &retargetSource);
size_t mapSize = 0;
maniResult mapCopied = maniBuilder_CopyBuilt(builder, mapFile, mapCapacity, &mapSize);
maniRetargetMap map;
maniFileResult mapOpened = maniOpenRetargetMap(mapFile, mapSize, &map);
maniResult carried = maniRetargetMap_RetargetPose(&map, &skeleton, pose, &tall, tallPose, retargetScratch,
                                      maniRetargetMap_GetScratchSize(&map));
```

When the rigs' rest poses differ in a way that matters (an A pose against a T pose), the map's source takes a reference pose for either side; the transfer then carries each bone's turn from that reference.

Two humanoids whose bones are named differently map from their roles alone. `maniBuildRetargetMapFromRoles` takes each skeleton's bone for each of the 55 humanoid roles of VRM 1.0 (`maniRoleHips` to `maniRoleRightLittleDistal`, `MANI_NO_BONE` for a role a rig lacks) and builds the map any map is: the hips become the pelvis, scaled along the given up; along the spine, each leg, each arm and each finger, the roles both rigs have are paired where both go from one to the next in a single step, and joined into one interpolated chain where either has bones between them (a spine with no upper chest onto one with an upper chest and two neck bones); the eyes and the jaw pair alone. A role only one rig has is left out, and `matchNames` still pairs what the roles leave. `maniHumanoidRole_GetName` and `maniFindHumanoidRole` give a role's VRM name and back, for reading a role table from a file. A bone given two roles, a role outside the skeleton, or a run whose roles are not each below the one before is refused with `maniBuildReasonRetargetRole`, the role in `item` and the side (0 for the source, 1 for the target) in `other`.

`maniBuildRetargetedClip` bakes a whole clip for the target, root motion, events and tracks included. A graph's clip slot may also name a map and play the source's clip live; that costs about three native clip samples more a frame, so a crowd that shares clips bakes them. `maniRetargetMap_RetargetRootMotion` scales a move the same way.

## Mirroring

Whatever a program hands a graph that has a place, a direction or a pose is taken as it is drawn, also by a node beneath a mirror node: where the character stands, wind, goals, the path ahead, a ragdoll's pose. [Graphs](graphs.md) says what that means for each node.

A mirror map pairs left and right bones, by rules on their names or explicitly, and folds in the rest pose's corrections, so rigs whose left and right bones do not have mirrored axes mirror correctly:

```c
const maniMirrorRuleSource sides[2] = {{"L", 1, maniMirrorSuffix, "R", 1},
                                       {"R", 1, maniMirrorSuffix, "L", 1}};
maniMirrorMapSource mirrorSource = {
    .skeleton = &skeleton, .rules = sides, .ruleCount = 2, .axis = maniMirrorAxisX};
maniBuildResult mirrorBuilt = maniBuildMirrorMap(builder, &mirrorSource);
size_t mirrorSize = 0;
maniResult mirrorCopied = maniBuilder_CopyBuilt(builder, mirrorFile, mirrorCapacity, &mirrorSize);
maniMirrorMap mirror;
maniFileResult mirrorOpened = maniOpenMirrorMap(mirrorFile, mirrorSize, &mirror);
maniResult mirrored = maniMirrorMap_MirrorPose(&mirror, &skeleton, pose, pose);   // in place
```

Rules run one way, so both directions are given. Names of float tracks, events and markers are paired the same way, so a mirrored clip's `left_foot_down` event becomes `right_foot_down`. Mirrored clips (`maniBuildMirroredClip`), a graph's mirror node and mirrored motion database entries use the same map.

## As text

Both maps have a JSON form (`maniWriteRetargetMapJson`, `maniBuildRetargetMapJson`, `maniWriteMirrorMapJson`, `maniBuildMirrorMapJson`) that names bones rather than numbering them, so a map lives in version control and survives a reimport that reorders bones.

A key may be left out where it reads as the value below, and the writers leave out every key at that value.

| Form | Key left out reads as |
|---|---|
| Both | a reference (`sourceReference`, `targetReference`, `reference`): the rest pose; in a reference entry, `translation`, `rotation`, `scale`: the bone's rest |
| Retargeting map | `pairs`, `chains`: none; `pelvis`: none; `matchNames`: false; in a pair or chain, `translation`: `"own"` and `scale`: false; in the pelvis, `absolute` and `toSource`: [0, 0, 0] |
| Mirror map | `pairs`, `rules`, `namePairs`, `names`: none |

## Not obvious

- A bone that breaks the rig's left-right symmetry (a prop under one hand) is mirrored as well as it can be and flagged; `maniMirrorMap_GetBoneFlags` and `maniMirrorMap_GetUnmatchedBone` find such bones.
- A rig retargeted to itself comes out bit for bit as it went in.
- Mirror map views are checked by every call that takes them, as skeleton views are ([Skeletons and clips](skeletons-and-clips.md)). Their bytes changed after the open give some mirrored pose and names, read only within the file.
- Retargeting map views are checked by every call that takes them, as skeleton views are ([Skeletons and clips](skeletons-and-clips.md)). Their bytes changed after the open give some target pose and root motion, read only within the file.
- A map is tied to both skeletons by identity; reimporting either with a changed rest or bone set means rebuilding the map, from its JSON text if it was written as one.
