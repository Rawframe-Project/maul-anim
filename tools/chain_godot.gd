# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Sirac Ozmen
#
# The Godot side of tools/chain_godot.c: reads its in.txt, builds one
# skeleton of its chains and a CCDIK3D or FABRIK3D with a setting for each
# chain, solves them all once and writes each bone's model position to
# out.txt, then solves them all again reps times and prints the time a
# solve. Every solve starts from the rest pose (deterministic) and may
# turn a joint by any angle an iteration. With "none" for the solver a
# CCDIK3D runs no iteration, which leaves the modifier's own cost: reading
# the pose, finding the targets and writing the joints back.
#
# usage: godot --headless --script chain_godot.gd -- <in.txt> <out.txt>
#            ccd|fabrik|none <reps>
#
# Godot's release template, which a game ships with, runs no script given
# to it, only a project's own main loop from a package beside it, so
# "pack" writes that package from the editor:
#
#        godot --headless --script chain_godot.gd -- pack <template>.pck
#        <template> --headless -- <in.txt> <out.txt> ccd|fabrik|none <reps>

class_name ChainGodot
extends SceneTree

# tools/chain_godot.c's ITERATIONS and TOLERANCE.
const ITERATIONS := 16
const TOLERANCE := 0.001

var skeleton: Skeleton3D
var modifier: IterateIK3D
var chains := 0
var bones := 0
var args: PackedStringArray


func numbers(line: String) -> PackedFloat64Array:
	return line.split_floats(" ", false)


# A package of this script as a project's main loop, with the scene a
# project must name.
func pack(path: String) -> void:
	var project := "config_version=5\n[application]\nrun/main_loop_type=\"ChainGodot\"\n" + \
			"run/main_scene=\"res://empty.tscn\"\n"
	var scene := "[gd_scene format=3]\n[node name=\"Empty\" type=\"Node\"]\n"
	var classes := [{
		"base": &"SceneTree", "class": &"ChainGodot", "icon": "", "is_abstract": false,
		"is_tool": false, "language": &"GDScript", "path": "res://chain_godot.gd",
	}]
	var packer := PCKPacker.new()
	var bad := packer.pck_start(path)
	bad += packer.add_file_from_buffer("res://project.godot", project.to_utf8_buffer())
	bad += packer.add_file_from_buffer("res://.godot/global_script_class_cache.cfg",
			("list=" + var_to_str(classes)).to_utf8_buffer())
	bad += packer.add_file_from_buffer("res://empty.tscn", scene.to_utf8_buffer())
	bad += packer.add_file("res://chain_godot.gd", get_script().resource_path)
	bad += packer.flush()
	print("chain_godot.gd: ", "no package written" if bad else "package written")


func _init() -> void:
	args = OS.get_cmdline_user_args()
	if args[0] == "pack":
		pack(args[1])
		return
	var lines := FileAccess.get_file_as_string(args[0]).split("\n", false)
	var head := lines[0].split(" ", false)
	chains = int(head[1])
	bones = int(head[2])
	skeleton = Skeleton3D.new()
	skeleton.modifier_callback_mode_process = Skeleton3D.MODIFIER_CALLBACK_MODE_PROCESS_MANUAL
	skeleton.add_bone("root")
	modifier = FABRIK3D.new() if args[2] == "fabrik" else CCDIK3D.new()
	modifier.max_iterations = 0 if args[2] == "none" else ITERATIONS
	modifier.min_distance = TOLERANCE
	modifier.angular_delta_limit = PI
	modifier.deterministic = true
	var goals: Array[Vector3] = []
	var at := 1
	for c in range(chains):
		for b in range(bones):
			var v := numbers(lines[at])
			at += 1
			var bone := skeleton.add_bone("c%d_%d" % [c, b])
			skeleton.set_bone_parent(bone, 0 if b == 0 else bone - 1)
			var turn := Basis(Quaternion(v[3], v[4], v[5], v[6]).normalized())
			skeleton.set_bone_rest(bone, Transform3D(turn, Vector3(v[0], v[1], v[2])))
		var g := numbers(lines[at])
		at += 1
		goals.append(Vector3(g[0], g[1], g[2]))
	skeleton.reset_bone_poses()
	root.add_child(skeleton)
	skeleton.add_child(modifier)
	modifier.setting_count = chains
	for c in range(chains):
		var target := Node3D.new()
		target.name = "goal%d" % c
		skeleton.add_child(target)
		target.position = goals[c]
		modifier.set_root_bone_name(c, "c%d_0" % c)
		modifier.set_end_bone_name(c, "c%d_%d" % [c, bones - 1])
		modifier.set_target_node(c, NodePath("../goal%d" % c))


# The skeleton's update, run now instead of at the frame's end.
func solve() -> void:
	skeleton.advance(0.0)
	skeleton.notification(Skeleton3D.NOTIFICATION_UPDATE_SKELETON)


# The solved pose is there only while the modifier's signal runs.
func write_places() -> void:
	var out := FileAccess.open(args[1], FileAccess.WRITE)
	for bone in range(1, skeleton.get_bone_count()):
		var p := skeleton.get_bone_global_pose(bone).origin
		out.store_line("%.9f %.9f %.9f" % [p.x, p.y, p.z])
	out.close()


func _process(_delta: float) -> bool:
	if modifier == null:
		return true
	modifier.modification_processed.connect(write_places)
	solve()
	modifier.modification_processed.disconnect(write_places)
	var reps := int(args[3])
	var start := Time.get_ticks_usec()
	for r in range(reps):
		solve()
	if reps > 0:
		var each := float(Time.get_ticks_usec() - start) * 1000.0 / float(reps * chains)
		print("Godot's %s of %d bones: %.0f ns a solve" % [args[2], bones, each])
	return true
