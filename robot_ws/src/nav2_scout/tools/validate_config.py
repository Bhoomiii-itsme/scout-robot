#!/usr/bin/env python3
"""Check the Nav2 config/launch/BT against the real Nav2 + depthimage_to_laserscan source.

A misspelled ROS parameter is silently ignored (the node just uses its default), so this is the
cheapest way to catch typos before they cost an afternoon on the robot.

usage:
  git clone --depth 1 -b 1.1.9 https://github.com/ros-navigation/navigation2.git
  git clone --depth 1 -b ros2  https://github.com/ros-perception/depthimage_to_laserscan.git
  python3 tools/validate_config.py --nav2 ./navigation2 --d2l ./depthimage_to_laserscan
"""
import argparse
import glob
import os
import re
import sys
import xml.etree.ElementTree as ET

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# BehaviorTree.CPP built-in control nodes (not registered by Nav2)
BT_BUILTIN = {
    "root", "BehaviorTree", "Sequence", "ReactiveSequence", "SequenceStar", "Fallback",
    "ReactiveFallback", "Parallel", "IfThenElse", "Inverter", "ForceSuccess", "ForceFailure",
    "RetryUntilSuccessful", "Repeat", "SubTree", "AlwaysSuccess", "AlwaysFailure", "Delay",
    "Timeout", "KeepRunningUntilFailure",
}
FRAMEWORK_KEYS = {"use_sim_time", "plugin", "ros__parameters"}

problems, checks = [], 0


def ok(cond, msg):
    global checks
    checks += 1
    if not cond:
        problems.append(msg)


def read(path):
    with open(path, errors="ignore") as f:
        return f.read()


def string_literals(root):
    """Every "string literal" in the C++ sources, with leading dots stripped and dotted names split."""
    lits = set()
    pat = re.compile(r'"([A-Za-z_][A-Za-z0-9_./:\-]*)"|"\.([A-Za-z_][A-Za-z0-9_]*)"')
    for ext in ("cpp", "hpp", "h"):
        for p in glob.glob(os.path.join(root, "**", f"*.{ext}"), recursive=True):
            for m in pat.finditer(read(p)):
                s = m.group(1) or m.group(2)
                lits.add(s)
                for part in re.split(r"[./]", s):
                    if part:
                        lits.add(part)
    return lits


def leaf_keys(d, path=()):
    """Yield (path, key) for every non-namespace key (a namespace is a key whose value is a dict)."""
    for k, v in d.items():
        if isinstance(v, dict):
            yield from leaf_keys(v, path + (k,))
        else:
            yield path, k


def check_param_names(name, cfg, lits):
    for node, body in cfg.items():
        for path, key in leaf_keys(body):
            if key in FRAMEWORK_KEYS:
                continue
            ok(key in lits, f"[{name}] {node}.{'.'.join(p for p in path if p != 'ros__parameters')}: "
                            f"parameter '{key}' is not declared anywhere in the Nav2 source (typo?)")


def pluginlib_names(root):
    names = set()
    for p in glob.glob(os.path.join(root, "**", "*.xml"), recursive=True):
        if "package.xml" in p:
            continue
        txt = read(p)
        for m in re.finditer(r'<class\s+([^>]*)>', txt):
            attrs = dict(re.findall(r'(\w+)\s*=\s*"([^"]*)"', m.group(1)))
            for k in ("name", "type"):
                if k in attrs:
                    names.add(attrs[k])
    return names


def bt_registry(nav2):
    """tag -> library name, and the set of all BT libraries, from nav2_behavior_tree."""
    cmake = read(os.path.join(nav2, "nav2_behavior_tree", "CMakeLists.txt"))
    lib_src = {}
    for m in re.finditer(r"add_library\(\s*(nav2_\w+)\s+SHARED\s+([^)]*)\)", cmake):
        lib_src[m.group(1)] = [s for s in m.group(2).split() if s.endswith(".cpp")]
    tag_lib = {}
    for lib, srcs in lib_src.items():
        for s in srcs:
            path = os.path.join(nav2, "nav2_behavior_tree", s)
            if not os.path.exists(path):
                continue
            for m in re.finditer(r'register(?:NodeType|Builder)<[^>]*>\(\s*"(\w+)"|\(\s*"(\w+)"\s*,\s*builder', read(path)):
                tag_lib[m.group(1) or m.group(2)] = lib
            for m in re.finditer(r'registerBuilder<[^>]*>\(\s*"(\w+)"', read(path)):
                tag_lib[m.group(1)] = lib
            for m in re.finditer(r'registerNodeType<[^>]*>\(\s*"(\w+)"', read(path)):
                tag_lib[m.group(1)] = lib
    return tag_lib, set(lib_src)


def semantic_checks(mode, cfg, plug, all_libs):
    rp = lambda n: cfg[n]["ros__parameters"]
    # ---- plugin class names exist -----------------------------------------------------
    for n in ("progress_checker", "general_goal_checker", "FollowPath"):
        ok(rp("controller_server")[n]["plugin"] in plug or n == "FollowPath" and False,
           f"[{mode}] controller plugin {rp('controller_server')[n]['plugin']} not in any plugin xml")
    ok(rp("planner_server")["GridBased"]["plugin"] in plug, f"[{mode}] planner plugin unknown")
    for b in ("spin", "wait"):
        ok(rp("behavior_server")[b]["plugin"] in plug, f"[{mode}] behavior plugin {b} unknown")
    for scope in ("local_costmap", "global_costmap"):
        c = cfg[scope][scope]["ros__parameters"]
        for layer in c["plugins"]:
            ok(c[layer]["plugin"] in plug, f"[{mode}] {scope}.{layer}: plugin {c[layer]['plugin']} unknown")
            ok(layer in c, f"[{mode}] {scope}: layer '{layer}' listed in plugins but has no block")
        ok(isinstance(c.get("width", 1), int) and isinstance(c.get("height", 1), int),
           f"[{mode}] {scope}: width/height must be integers")
        ok(isinstance(c["resolution"], float), f"[{mode}] {scope}: resolution must be a float")
        fp = yaml.safe_load(c["footprint"])
        ok(len(fp) >= 3 and all(len(p) == 2 for p in fp), f"[{mode}] {scope}: bad footprint")
    # ---- consistency ------------------------------------------------------------------
    l, g = (cfg[s][s]["ros__parameters"] for s in ("local_costmap", "global_costmap"))
    ok(l["footprint"] == g["footprint"], f"[{mode}] local/global footprint differ")
    ok(l["global_frame"] == "odom", f"[{mode}] local costmap must stay in odom")
    ok(rp("bt_navigator")["global_frame"] == g["global_frame"],
       f"[{mode}] bt_navigator.global_frame != global_costmap.global_frame")
    ok(rp("behavior_server")["global_frame"] == "odom", f"[{mode}] behavior_server must use odom")
    ok(rp("bt_navigator")["odom_topic"] == rp("velocity_smoother")["odom_topic"],
       f"[{mode}] odom topics differ")
    # robot limits: the firmware stalls below ~0.09 m/s per wheel
    rpp = rp("controller_server")["FollowPath"]
    track = 0.32
    wheel_rot = rpp["rotate_to_heading_angular_vel"] * track / 2
    ok(wheel_rot >= 0.09, f"[{mode}] rotate_to_heading_angular_vel gives {wheel_rot:.3f} m/s per wheel (< 0.09 stall limit)")
    ok(rpp["regulated_linear_scaling_min_speed"] >= 0.09, f"[{mode}] min speed below the 0.09 m/s stall limit")
    ok(rpp["desired_linear_vel"] <= 0.27, f"[{mode}] desired_linear_vel above firmware V_MAX 0.27")
    ok(rpp["allow_reversing"] is False, f"[{mode}] reversing must stay off (camera blind behind)")
    vmax = rp("velocity_smoother")["max_velocity"]
    worst = vmax[0] + vmax[2] * track / 2   # outer wheel when driving at max v AND max w
    ok(worst <= 0.27, f"[{mode}] smoother max linear+angular needs {worst:.3f} m/s on the outer wheel (> firmware V_MAX 0.27)")
    ok(set(rp("behavior_server")["behavior_plugins"]) == {"spin", "wait"}, f"[{mode}] unexpected behavior plugins")
    ok("odom" not in (g["global_frame"],) or g.get("rolling_window") is True,
       f"[{mode}] global costmap in odom must be rolling")
    ok(g["global_frame"] != "map" or g.get("rolling_window") is False, f"[{mode}] map mode needs a non-rolling global costmap")
    # ---- BT libs ------------------------------------------------------------------------
    libs = rp("bt_navigator")["plugin_lib_names"]
    for lib in libs:
        ok(lib in all_libs, f"[{mode}] bt library '{lib}' does not exist in nav2_behavior_tree")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--nav2", required=True)
    ap.add_argument("--d2l", required=True)
    a = ap.parse_args()

    lits = string_literals(a.nav2)
    d2l_lits = string_literals(a.d2l)
    plug = pluginlib_names(a.nav2)
    tag_lib, all_libs = bt_registry(a.nav2)
    ok(len(lits) > 500 and len(tag_lib) > 10 and len(plug) > 20,
       f"source scan looks wrong (literals={len(lits)}, bt tags={len(tag_lib)}, plugins={len(plug)})")

    cfgs = {}
    for mode in ("odom", "map"):
        path = os.path.join(ROOT, "config", f"nav2_params_{mode}.yaml")
        cfgs[mode] = yaml.safe_load(read(path))
        check_param_names(mode, cfgs[mode], lits)

    for mode, cfg in cfgs.items():
        try:
            semantic_checks(mode, cfg, plug, all_libs)
        except KeyError as exc:
            ok(False, f"[{mode}] a required key is missing from the YAML: {exc}")

    # ---- behavior tree ---------------------------------------------------------------------
    bt_path = os.path.join(ROOT, "behavior_trees", "navigate_no_backup.xml")
    root = ET.parse(bt_path).getroot()
    tags = {e.tag for e in root.iter()} - BT_BUILTIN
    libs = set(cfgs["odom"]["bt_navigator"]["ros__parameters"]["plugin_lib_names"])
    for t in sorted(tags):
        ok(t in tag_lib, f"[BT] node '{t}' is not registered by any nav2_behavior_tree plugin")
        if t in tag_lib:
            ok(tag_lib[t] in libs, f"[BT] node '{t}' needs library {tag_lib[t]} which is missing from plugin_lib_names")
    ok("BackUp" not in tags, "[BT] BackUp must not be in the tree")
    ok(root.attrib.get("main_tree_to_execute") == root.find("BehaviorTree").attrib.get("ID"), "[BT] main tree id mismatch")

    # ---- launch ------------------------------------------------------------------------------
    launch_src = read(os.path.join(ROOT, "launch", "nav2_scout.launch.py"))
    compile(launch_src, "nav2_scout.launch.py", "exec")
    for pkg, exe in (("nav2_controller", "controller_server"), ("nav2_planner", "planner_server"),
                     ("nav2_behaviors", "behavior_server"), ("nav2_bt_navigator", "bt_navigator"),
                     ("nav2_velocity_smoother", "velocity_smoother"), ("nav2_lifecycle_manager", "lifecycle_manager")):
        cm = read(os.path.join(a.nav2, pkg, "CMakeLists.txt"))
        declared_exe = re.search(rf"set\(\s*executable_name\s+{exe}\s*\)", cm) or re.search(rf"add_executable\(\s*{exe}\b", cm)
        ok(declared_exe is not None, f"[launch] {pkg} has no executable '{exe}'")
        launched = (re.search(rf'server\(\s*"{pkg}"\s*,\s*"{exe}"', launch_src)
                    or (f'package="{pkg}"' in launch_src and f'executable="{exe}"' in launch_src))
        ok(launched, f"[launch] {exe} ({pkg}) is not launched")
    ok("depthimage_to_laserscan_node" in read(os.path.join(a.d2l, "CMakeLists.txt")), "[launch] d2l executable name wrong")
    for p in ("scan_time", "range_min", "range_max", "scan_height", "output_frame"):
        ok(p in d2l_lits, f"[launch] depthimage_to_laserscan has no parameter '{p}'")
    for remap in ("depth", "depth_camera_info", "scan"):
        ok(f'"{remap}"' in read(os.path.join(a.d2l, "src", "DepthImageToLaserScanROS.cpp")),
           f"[launch] d2l has no topic '{remap}' to remap")
    declared = set(re.findall(r'"([a-z_]+)"', re.search(r"LIFECYCLE_NODES = \[(.*?)\]", launch_src, re.S).group(1)))
    ok(declared == {"controller_server", "planner_server", "behavior_server", "bt_navigator", "velocity_smoother"},
       f"[launch] lifecycle node list unexpected: {declared}")
    ok(re.search(r'"bond_timeout"', launch_src) and "bond_timeout" in lits, "[launch] bond_timeout")

    print(f"{checks} checks run, {len(problems)} problem(s)")
    for p in problems:
        print("  PROBLEM:", p)
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
