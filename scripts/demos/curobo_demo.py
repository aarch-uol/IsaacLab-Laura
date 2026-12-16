"""Isaac Lab pick & place that asks an out-of-process cuRobo server (curobo_server.py) to plan.

1) In a separate shell, start the server with the cuRobo venv's python (see curobo_server.py).
2) Then run:
    ./isaaclab.sh -p scripts/demos/curobo_place_demo_client.py --task Dev-IK-Rel-Place-v2 --enable_cameras

cuRobo never gets imported into Isaac Sim's Python, so there is no Warp version clash.
Assumptions (printed at startup so you can check them):
  * franka.yml's tool frame is rigidly attached to panda_hand (offset is measured, not assumed).
  * Gripper action: float < 0 = close, >= 0 = open.
  * Hand orientation for grasp/place = hand orientation at reset (pointing down).
"""

import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description="cuRobo (remote) pick & place in Isaac Lab")
parser.add_argument("--task", type=str, required=True, help="Registered gym id of your env.")
parser.add_argument("--port", type=int, default=6000, help="Port of curobo_server.py")
parser.add_argument(
    "--obstacles",
    nargs="*",
    default=["table2", "Table3", "stirplate", "scale"],
    help="Scene entity names to turn into cuboid obstacles (axis-aligned USD bounds).",
)
parser.add_argument("--margin", type=float, default=0.02, help="Inflate every obstacle by this much (m).")
parser.add_argument("--margin_override", nargs="*", default=["stirplate=0.0"],
                    help="Per-obstacle margins, e.g. stirplate=0.0 scale=0.005 (the gripper has to get close to these).")
parser.add_argument("--approach_offset", type=float, default=-0.12,
                    help="Pre-grasp / lift offset along the tool z axis (negative = back off).")
parser.add_argument("--tcp_offset", type=float, default=0.1034, help="panda_hand -> TCP distance (m).")
parser.add_argument("--grasp_z_offset", type=float, default=-0.015,
                    help="TCP height relative to the cube centre when grasping (m). The TCP is the fingertip end, "
                         "so a negative value puts the finger pads around the cube's middle. Try -0.01 .. -0.02.")
parser.add_argument("--place_offset", nargs=3, type=float, default=[0.0, 0.0, 0.0],
                    help="dx dy dz added to the scale's top-centre to get the place point.")
parser.add_argument("--no_goal_viz", action="store_true",
                    help="Do not draw the green goal-gripper ghost (it would also show up in camera images).")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
args.enable_cameras = True  # the env has cameras
simulation_app = AppLauncher(args).app

# ----------------------------------------------------------------------------------------------
import math  # noqa: E402
import time  # noqa: E402
from multiprocessing.connection import Client  # noqa: E402

import gymnasium as gym  # noqa: E402
import omni.usd  # noqa: E402
import torch  # noqa: E402
from pxr import Usd, UsdGeom  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
import isaaclab_tasks  # noqa: F401, E402  (make sure your task package is imported/registered)
from isaaclab.markers import VisualizationMarkers, VisualizationMarkersCfg  # noqa: E402
from isaaclab.markers.config import FRAME_MARKER_CFG  # noqa: E402
from isaaclab.utils.math import (  # noqa: E402
    combine_frame_transforms,
    quat_apply,
    quat_from_euler_xyz,
    quat_inv,
    quat_mul,
    subtract_frame_transforms,
)
from isaaclab_tasks.utils import parse_env_cfg  # noqa: E402

AUTHKEY = b"curobo-local"
OPEN, CLOSE = 1.0, -1.0


# ---------------------------------------------------------------------------- RPC to the planner
class Remote:
    def __init__(self, port: int, timeout: float = 30.0):
        t0 = time.time()
        while True:
            try:
                self.conn = Client(("127.0.0.1", port), authkey=AUTHKEY)
                break
            except (ConnectionRefusedError, OSError):
                if time.time() - t0 > timeout:
                    raise RuntimeError(
                        f"Could not reach curobo_server.py on port {port}. Start it first (see this file's docstring)."
                    )
                time.sleep(0.5)

    def call(self, cmd: str, **kw):
        self.conn.send({"cmd": cmd, **kw})
        reply = self.conn.recv()
        if isinstance(reply, dict) and "error" in reply:
            raise RuntimeError("curobo server error:\n" + reply["error"])
        return reply


# ---------------------------------------------------------------------------- USD helpers
def usd_aabb_world(prim_path: str, device) -> tuple[torch.Tensor, torch.Tensor]:
    """World-space axis-aligned (min, max) of a prim and its children."""
    stage = omni.usd.get_context().get_stage()
    prim = stage.GetPrimAtPath(prim_path)
    if not prim.IsValid():
        raise RuntimeError(f"Prim not found: {prim_path}")
    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy]
    )
    r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    lo = torch.tensor(list(r.GetMin()), dtype=torch.float32, device=device)
    hi = torch.tensor(list(r.GetMax()), dtype=torch.float32, device=device)
    return lo, hi


def entity_prim_path(env, name: str) -> str:
    """Prim path of env_0's copy of a scene entity, read from the scene *config*.

    (Entries added with AssetBaseCfg, like your tables, are plain prim views at runtime and have no .cfg.)
    """
    cfg = getattr(env.scene.cfg, name)
    return cfg.prim_path.replace("{ENV_REGEX_NS}", "/World/envs/env_0").replace("env_.*", "env_0")


def current_world_aabb(env, name: str, device):
    """World AABB of an entity at its CURRENT simulated pose.

    The USD stage keeps the authored (initial) poses while Isaac Lab simulates with Fabric, so the raw USD bounds
    are stale for anything that moves or is re-placed by a reset event. For rigid objects we take the USD bounds,
    express them relative to the default pose, and re-apply the current pose. Static AssetBase entries
    (tables, ...) are returned as they are.
    Returns (lo, hi, shift) where shift is how far the entity moved from its default position (or None).
    """
    lo, hi = usd_aabb_world(entity_prim_path(env, name), device)
    data = getattr(env.scene[name], "data", None)
    if data is None or not hasattr(data, "default_root_state"):
        return lo, hi, None
    p0 = data.default_root_state[0, :3] + env.scene.env_origins[0]
    q0 = data.default_root_state[0, 3:7]
    p1, q1 = data.root_link_pos_w[0], data.root_link_quat_w[0]
    corners = torch.stack(
        [torch.stack([x, y, z]) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
    )
    local = quat_apply(quat_inv(q0.unsqueeze(0).repeat(8, 1)), corners - p0)
    world = p1 + quat_apply(q1.unsqueeze(0).repeat(8, 1), local)
    return world.min(0).values, world.max(0).values, (p1 - p0)


# ---------------------------------------------------------------------------- goal visualisation
class GoalViz:
    """Translucent green Franka-hand ghost + RGB axes drawn at a world-frame hand pose.

    The ghost is three boxes (palm + two fingers) placed in the panda_hand frame, so it is only an approximation of
    the real mesh, but it shows exactly where cuRobo wants the hand to end up.
    """

    # (marker name, centre of the box in the panda_hand frame [m]); z points from the palm towards the fingertips
    PARTS = [("palm", (0.0, 0.0, 0.029)), ("finger", (0.0, 0.05, 0.081)), ("finger", (0.0, -0.05, 0.081))]

    def __init__(self, device, tcp_offset: float):
        self.tcp_offset = tcp_offset
        green = sim_utils.PreviewSurfaceCfg(diffuse_color=(0.1, 1.0, 0.2), opacity=0.35)
        markers = {
            "palm": sim_utils.CuboidCfg(size=(0.065, 0.20, 0.058), visual_material=green),
            "finger": sim_utils.CuboidCfg(size=(0.02, 0.02, 0.045), visual_material=green),
        }
        self.ghost = VisualizationMarkers(VisualizationMarkersCfg(prim_path="/Visuals/curobo_goal_ghost", markers=markers))
        frame_cfg = FRAME_MARKER_CFG.copy()
        frame_cfg.markers["frame"].scale = (0.08, 0.08, 0.08)
        frame_cfg.prim_path = "/Visuals/curobo_goal_frame"
        self.frame = VisualizationMarkers(frame_cfg)
        names = list(markers.keys())
        self.idx = [names.index(n) for n, _ in self.PARTS]
        self.offsets = torch.tensor([o for _, o in self.PARTS], device=device)
        self.tcp = torch.tensor([[0.0, 0.0, tcp_offset]], device=device)
        self.hide()

    def show(self, hand_pos_w: torch.Tensor, hand_quat_w: torch.Tensor):
        """hand_pos_w (1,3), hand_quat_w (1,4) wxyz, both in the world frame."""
        n = len(self.idx)
        q = hand_quat_w.repeat(n, 1)
        self.ghost.set_visibility(True)
        self.ghost.visualize(
            translations=hand_pos_w.repeat(n, 1) + quat_apply(q, self.offsets), orientations=q, marker_indices=self.idx
        )
        self.frame.set_visibility(True)  # axes at the TCP (fingertip centre)
        self.frame.visualize(translations=hand_pos_w + quat_apply(hand_quat_w, self.tcp), orientations=hand_quat_w)

    def hide(self):
        self.ghost.set_visibility(False)
        self.frame.set_visibility(False)


# ---------------------------------------------------------------------------- action plumbing
class ActionMap:
    """Finds the arm / gripper slices of the flat action vector."""

    def __init__(self, env):
        am = env.action_manager
        names, dims = am.active_terms, am.action_term_dim
        self.dim = am.total_action_dim
        i = names.index("arm_action")
        self.arm = slice(sum(dims[:i]), sum(dims[: i + 1]))
        self.arm_joint_names = list(am.get_term("arm_action")._joint_names)  # private, but stable
        others = [n for n in names if n != "arm_action"]
        self.grip = None
        if others:
            j = names.index(others[0])
            self.grip = slice(sum(dims[:j]), sum(dims[: j + 1]))
        print(f"[action] terms={names} dims={dims} arm={self.arm} grip={self.grip}")


def main():
    import faulthandler
    import sys

    # if the script sits idle for >60 s, print the Python stack of every thread (shows where it is stuck)
    faulthandler.dump_traceback_later(60, repeat=True, file=sys.stderr)

    remote = Remote(args.port)

    env_cfg = parse_env_cfg(args.task, device=args.device, num_envs=1)
    # keep the episode alive for the whole demo (otherwise time-out / drop terminations reset the env)
    env_cfg.episode_length_s = 1.0e4
    if getattr(env_cfg, "terminations", None) is not None:
        for k in list(vars(env_cfg.terminations)):
            setattr(env_cfg.terminations, k, None)

    env = gym.make(args.task, cfg=env_cfg).unwrapped
    env.reset()
    dev = env.device
    robot = env.scene["robot"]
    amap = ActionMap(env)
    print("[scene] entities:", list(env.scene.keys()))

    # let everything settle after the reset, so obstacle poses are measured where things really are
    _ids = robot.find_joints(amap.arm_joint_names, preserve_order=True)[0]
    _q = robot.data.joint_pos[:1, _ids].clone()
    for _ in range(max(1, int(1.0 / env.step_dt))):
        _a = torch.zeros(1, amap.dim, device=dev)
        _a[:, amap.arm] = _q
        if amap.grip is not None:
            _a[:, amap.grip] = OPEN
        env.step(_a)

    # ---------------- planner (remote) ----------------
    root_p, root_q = robot.data.root_link_pos_w[:1], robot.data.root_link_quat_w[:1]
    ident = torch.tensor([[1.0, 0.0, 0.0, 0.0]], device=dev)
    cuboids = []
    obstacle_boxes = {}  # name -> (lo, hi) in world, inflated by the margin (what cuRobo actually sees)
    margins = {k: float(v) for k, v in (kv.split("=") for kv in args.margin_override)}
    for name in args.obstacles:
        lo, hi, shift = current_world_aabb(env, name, dev)
        m = margins.get(name, args.margin)
        moved = "" if shift is None else f"  (moved {shift.tolist()} from its default pose)"
        print(f"[obstacle] {name}: min={lo.tolist()} max={hi.tolist()} margin={m}{moved}")
        centre_b, quat_b = subtract_frame_transforms(root_p, root_q, ((lo + hi) / 2).unsqueeze(0), ident)
        dims = (hi - lo + 2 * m).tolist()
        cuboids.append({"name": name, "dims": dims, "pose": centre_b[0].tolist() + quat_b[0].tolist()})
        obstacle_boxes[name] = (lo - m, hi + m)
    if not cuboids:  # run with `--obstacles` and no names to test reachability with an empty world
        cuboids.append({"name": "dummy_far_away", "dims": [0.01, 0.01, 0.01], "pose": [9.0, 9.0, 9.0, 1.0, 0.0, 0.0, 0.0]})

    def overlapping(lo, hi):
        return [n for n, (olo, ohi) in obstacle_boxes.items() if bool(((lo < ohi) & (hi > olo)).all())]

    # preflight: does any robot link already sit inside an (inflated) obstacle box at the start pose?
    robot_path = entity_prim_path(env, "robot")
    for body in robot.body_names:
        blo, bhi = usd_aabb_world(f"{robot_path}/{body}", dev)
        hits = overlapping(blo, bhi)
        if hits:
            print(f"[preflight] robot link '{body}' overlaps obstacle(s) {hits} at the start pose "
                  f"(AABBs are loose, but a big overlap here makes EVERY plan fail)")

    print("[curobo] asking server to build + warm up the planner (first run can take minutes)...", flush=True)
    info = remote.call("init", cuboids=cuboids, max_goalset=4)
    faulthandler.cancel_dump_traceback_later()
    planner_joints = info["joint_names"]
    print("[curobo] joints:", planner_joints, "tool frames:", info["tool_frames"])

    plan_ids = robot.find_joints(planner_joints, preserve_order=True)[0]  # sim ids, planner order
    act_ids = robot.find_joints(amap.arm_joint_names, preserve_order=True)[0]  # sim ids, action order
    perm = [planner_joints.index(n) for n in amap.arm_joint_names]  # planner col -> action col

    def sim_q() -> list:
        return robot.data.joint_pos[0, plan_ids].tolist()

    # ---------------- stepping ----------------
    def step(q_act: torch.Tensor, grip: float):
        a = torch.zeros(1, amap.dim, device=dev)
        a[:, amap.arm] = q_act
        if amap.grip is not None:
            a[:, amap.grip] = grip
        env.step(a)

    def hold(seconds: float, grip: float):
        q = robot.data.joint_pos[:1, act_ids].clone()
        for _ in range(max(1, int(seconds / env.step_dt))):
            step(q, grip)

    def play(q_traj: torch.Tensor, traj_dt: float, grip: float):
        """Resample a cuRobo trajectory to the env step and stream it as absolute joint targets."""
        q_traj = q_traj[:, perm]
        T = q_traj.shape[0]
        n = max(1, int(round((T - 1) * traj_dt / env.step_dt)))
        for k in range(1, n + 1):
            f = k / n * (T - 1)
            i0 = int(math.floor(f))
            i1 = min(i0 + 1, T - 1)
            w = f - i0
            step((1 - w) * q_traj[i0] + w * q_traj[i1], grip)
        hold(0.2, grip)

    # ---------------- frame bookkeeping ----------------
    hand_idx = robot.find_bodies("panda_hand")[0][0]

    def hand_pose_b():
        return subtract_frame_transforms(
            root_p, root_q, robot.data.body_link_pos_w[:1, hand_idx], robot.data.body_link_quat_w[:1, hand_idx]
        )

    # settle, then measure the fixed transform hand -> cuRobo tool frame
    hold(0.5, OPEN)
    hp_b, hq_b = hand_pose_b()
    fk = remote.call("fk", q=sim_q())
    tool_p = torch.tensor([fk["pos"]], device=dev)
    tool_q = torch.tensor([fk["quat"]], device=dev)
    p_ht, q_ht = subtract_frame_transforms(hp_b, hq_b, tool_p, tool_q)
    print(f"[frames] hand->tool offset: pos={p_ht[0].tolist()} quat={q_ht[0].tolist()}")
    if p_ht.norm() > 0.25:
        print("[frames] WARNING: tool frame is far from panda_hand; check franka.yml tool frame")

    hand_quat_w0 = robot.data.body_link_quat_w[:1, hand_idx].clone()  # hand orientation at reset
    z_axis = quat_apply(hand_quat_w0, torch.tensor([[0.0, 0.0, 1.0]], device=dev))[0]
    print(f"[frames] hand z axis (approach direction) in world at reset: {z_axis.tolist()}  (want ~[0, 0, -1])")
    print(f"[frames] robot base pose in world: pos={root_p[0].tolist()} quat={root_q[0].tolist()}")

    # ---------------- goal visualisation ----------------
    viz = None if args.no_goal_viz else GoalViz(dev, args.tcp_offset)
    q_th = quat_inv(q_ht)  # inverse of the (hand -> tool) transform, to get back from tool pose to hand pose
    p_th = -quat_apply(q_th, p_ht)

    def show_goal(res):
        """Draw the pose cuRobo actually selected: forward kinematics of the last waypoint of the grasp phase."""
        if viz is None:
            return
        last = phase(res, "grasp") or phase(res, "approach")
        f = remote.call("fk", q=last[0][-1].tolist())
        tool_p_b = torch.tensor([f["pos"]], device=dev)
        tool_q_b = torch.tensor([f["quat"]], device=dev)
        hand_p_b, hand_q_b = combine_frame_transforms(tool_p_b, tool_q_b, p_th, q_th)
        hand_p_w, hand_q_w = combine_frame_transforms(root_p, root_q, hand_p_b, hand_q_b)
        viz.show(hand_p_w, hand_q_w)

    def hide_goal():
        if viz is not None:
            viz.hide()

    def goalset_for_tcp(tcp_w: torch.Tensor, yaws=(0.0, math.pi / 2, math.pi, -math.pi / 2)):
        """TCP target in world -> (positions, quaternions) of the cuRobo tool frame in the base frame."""
        off = torch.tensor([[0.0, 0.0, args.tcp_offset]], device=dev)
        pos, quat = [], []
        for yaw in yaws:
            z = torch.tensor([yaw], device=dev)
            zero = torch.zeros_like(z)
            hq_w = quat_mul(quat_from_euler_xyz(zero, zero, z), hand_quat_w0)
            hp_w = tcp_w.view(1, 3) - quat_apply(hq_w, off)
            hp, hq = subtract_frame_transforms(root_p, root_q, hp_w, hq_w)
            tp, tq = combine_frame_transforms(hp, hq, p_ht, q_ht)
            pos.append(tp[0].tolist())
            quat.append(tq[0].tolist())
        return pos, quat

    def plan_grasp(goalset, lift: bool = True, tries: int = 3):
        pos, quat = goalset
        for k in range(tries):  # a known cuRobo issue can make the first plan_grasp call fail
            res = remote.call(
                "plan_grasp", q=sim_q(), goal_pos=pos, goal_quat=quat,
                approach_offset=args.approach_offset, lift=lift,
            )
            if res["success"]:
                return res
            print(f"[plan] attempt {k + 1}/{tries} failed: {res['status']}")
        return None

    def phase(res, name):
        """One trajectory phase as ([T, 7] joint positions in planner order, dt).

        cuRobo's trajectories carry all 9 joints (7 arm + 2 locked fingers); keep only the active ones.
        """
        ph = res["phases"].get(name)
        if ph is None:
            return None
        q = torch.tensor(ph["q"], dtype=torch.float32, device=dev)
        names = ph.get("joint_names") or []
        if names and all(n in names for n in planner_joints):
            cols = [names.index(n) for n in planner_joints]
        else:
            cols = list(range(len(planner_joints)))  # arm joints come first
        return q[:, cols], ph["dt"]

    # ---------------- task geometry ----------------
    obj = env.scene["object"]
    o_lo, o_hi, _ = current_world_aabb(env, "object", dev)  # bounds at the object's CURRENT pose
    obj_h = float(o_hi[2] - o_lo[2])
    obj_c = ((o_lo + o_hi) / 2).clone()  # geometric centre (the prim origin is not always the centre)
    print(f"[task] object prim origin={obj.data.root_link_pos_w[0].tolist()}  geometric centre={obj_c.tolist()}")
    s_lo, s_hi, _ = current_world_aabb(env, "scale", dev)
    print(f"[task] scale AABB (current pose): min={s_lo.tolist()} max={s_hi.tolist()}")
    place_obj_c = torch.stack([(s_lo[0] + s_hi[0]) / 2, (s_lo[1] + s_hi[1]) / 2, s_hi[2] + obj_h / 2 + 0.003])
    place_obj_c = place_obj_c + torch.tensor(args.place_offset, device=dev)
    z_off = torch.tensor([0.0, 0.0, args.grasp_z_offset], device=dev)
    print(f"[task] cube centre={obj_c.tolist()} height={obj_h:.4f}  place centre={place_obj_c.tolist()}")
    print(f"[task] cube AABB min={o_lo.tolist()} max={o_hi.tolist()}")
    for label, c in (("cube", obj_c), ("place target", place_obj_c)):
        half = torch.tensor([0.03, 0.03, obj_h / 2], device=dev)  # roughly the space the gripper needs around it
        hits = overlapping(c - half, c + half)
        if hits:
            print(f"[preflight] {label} region overlaps obstacle box(es) {hits} (inflated by --margin)")

    # grasp yaws: the fingers open along the hand's y axis, so close them across the object's short side
    ext = (o_hi - o_lo)[:2]
    hand_y = quat_apply(hand_quat_w0, torch.tensor([[0.0, 1.0, 0.0]], device=dev))[0, :2]
    hand_y = hand_y / hand_y.norm()
    print(f"[task] object footprint x={ext[0]:.3f} y={ext[1]:.3f} m; hand y axis (finger opening) in world xy={hand_y.tolist()}")
    if abs(float(ext[0] - ext[1])) < 0.01:  # roughly square: any of the four works
        yaws = (0.0, math.pi / 2, math.pi, -math.pi / 2)
    else:
        short = torch.tensor([0.0, 1.0] if ext[1] < ext[0] else [1.0, 0.0], device=dev)
        aligned = abs(float(hand_y @ short)) > 0.7  # fingers already open along the short side at yaw 0
        yaws = (0.0, math.pi) if aligned else (math.pi / 2, -math.pi / 2)
    print(f"[task] grasp yaw candidates (deg): {[round(math.degrees(y)) for y in yaws]}")

    # ---------------- 1) pick ----------------
    res = plan_grasp(goalset_for_tcp(obj_c + z_off, yaws), lift=True)
    if res is None:
        raise SystemExit("Pick planning failed (check obstacles / start state / printed AABBs).")
    show_goal(res)
    for name in ("approach", "grasp"):
        p = phase(res, name)
        if p is not None:
            print(f"[pick] {name}: {p[0].shape[0]} waypoints")
            play(*p, OPEN)
    hold(1.0, CLOSE)  # close the gripper
    hide_goal()
    fids = robot.find_joints("panda_finger_joint.*")[0]
    gap = float(robot.data.joint_pos[0, fids].sum())
    print(f"[pick] finger gap after closing: {gap * 1000:.1f} mm (cube is {obj_h * 1000:.0f} mm wide; "
          f"~0 mm means the fingers closed on nothing)")
    p = phase(res, "lift")
    if p is not None:
        play(*p, CLOSE)

    # ---------------- 2) place ----------------
    res = plan_grasp(goalset_for_tcp(place_obj_c + z_off, yaws), lift=True)
    if res is None:
        raise SystemExit("Place planning failed.")
    show_goal(res)
    for name in ("approach", "grasp"):
        p = phase(res, name)
        if p is not None:
            print(f"[place] {name}: {p[0].shape[0]} waypoints")
            play(*p, CLOSE)
    hold(1.0, OPEN)  # release
    hide_goal()
    p = phase(res, "lift")
    if p is not None:
        play(*p, OPEN)

    hold(2.0, OPEN)
    print("[done] final cube position:", obj.data.root_link_pos_w[0].tolist(), "target:", place_obj_c.tolist())
    env.close()


if __name__ == "__main__":
    import os
    import sys
    import traceback

    try:
        main()
    except BaseException:
        # print the real error BEFORE touching app shutdown (simulation_app.close() can hang after a failure
        # and would hide it), then leave without the graceful close
        traceback.print_exc()
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(1)
    simulation_app.close()