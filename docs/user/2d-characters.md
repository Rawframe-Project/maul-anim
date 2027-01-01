# 2D characters

Maul Anim has no separate 2D skeleton. A 2D character is a skeleton whose bones lie in the plane z = 0 and turn only about z, so every part of the library works on it as it is: clips and compression, blending, graphs, IK, spring bones, mirroring and skinning. This page says how to set such a character up and how to read its bones back as positions and angles.

## Bones in the plane

Give each bone a rest translation with z = 0 and a rest rotation about z. A turn by an angle θ (radians, counterclockwise) is the quaternion (0, 0, sin(θ/2), cos(θ/2)). A scale of (sx, sy, 1) stretches a bone's sprite. Keys in a clip follow the same rules: translations with z = 0, rotations about z. A clip built that way keeps every pose in the plane, and blending two such poses stays in the plane, since the blend of rotations about z is a rotation about z.

The importers read glTF and FBX files, so a 2D tool that exports its rig to glTF gives a skeleton and clips directly. The builders take bones and keys from any other source, such as a tool's own JSON.

## Placing sprites

For a cut-out character, each sprite hangs from a bone. After the pose is final, the model pass gives each bone's place in the character's space. Its translation's x and y are where the sprite goes, the angle comes from the rotation's z and w, and the scale's x and y stretch the sprite:

```c
// A bone turned in the plane: the spine by 0.3 radians about z.
maniTransform spine = maniPose_GetLocal(pose, 1);
spine.rotation = (maniQuat){0.0f, 0.0f, sinf(0.15f), cosf(0.15f)};
maniPose_SetLocal(pose, 1, spine);

maniResult placed = maniPose_ComputeModel(pose, &skeleton);
maniTransform head = maniPose_GetModelTransform(pose, 2);   // where the head's sprite goes
float x = head.translation.x;
float y = head.translation.y;
float angle = 2.0f * atan2f(head.rotation.z, head.rotation.w);   // radians, counterclockwise
float scaleX = head.scale.x;
float scaleY = head.scale.y;
```

The character's own place in the scene (its position, facing and layer) stays with the program, which multiplies it onto these. Draw order belongs to the program too, but a clip can drive it: a discrete track (`maniDiscreteTrackSource`, read with `maniClip_GetDiscreteValue`) holds a whole number from each key to the next, which suits a layer index or the frame of a swapped sprite (a hand open or closed, a mouth shape).

## Weighted deformation

A sprite drawn as a mesh can bend with several bones, as a 3D mesh does ([Skinning and morph targets](skinning.md)). Build a skin from the bones the mesh follows, with each bone's inverse bind in the plane, and influences from the mesh's vertices. Each frame, `maniPose_ComputePaletteRows` writes the palette as a shader takes it, three rows of four floats a joint. Or `maniPose_ComputePalette` gives it to the skinning jobs, which move the vertices on the CPU with z = 0. A palette of bones in the plane keeps every vertex in the plane.

## Graphs, IK and mirroring

Graphs need nothing extra: a blend space by a 2D stick, a state machine and a one-shot drive a 2D character as they drive a 3D one.

- **IK.** For a two-bone limb, give the middle bone's hinge as (0, 0, 1) in its local frame, so the limb bends in the plane, and the goal with z = 0. For an aim, give the goal with z = 0, the twist as 0, and the pole or the up as zero, or else the pole and the up both along +z: the aim turns the bone about the aim line until its up lies in the plane of the line and the pole, so a pole along z turns an up in the plane onto z, and an up turned toward a pole on its other side turns the bone over; either way its rotation leaves the z axis. CCD and FABRIK with goals in the plane keep their chains in it.
- **Mirroring.** A mirror map with `maniMirrorAxisX` flips a character left to right. Facing is usually the program's own flip of the drawn result, so a mirror map is for a rig whose left and right parts differ.
- **Spring bones.** Spring bones for hair, tails and cloth strips swing in 3D. Keep gravity and the external force in the plane, so the chains stay in it.
