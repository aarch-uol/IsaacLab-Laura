"""Record cuRobo-planned pick & place demonstrations (HDF5) inside the fumehood box.

Same recorder machinery as your RMPflow script (ActionStateRecorderManagerCfg, EXPORT_SUCCEEDED_ONLY, the env's
`success` term evaluated by hand), but the motions come from cuRobo through curobo_server.py.

1) Start the server in its own shell (cuRobo venv, NOT Isaac Sim's python):
    env -u PYTHONPATH -u LD_LIBRARY_PATH \
        /workspace/isaaclab/data_storage/curobo-venv/bin/python scripts/demos/curobo_server.py
2) Record:
    ./isaaclab.sh -p scripts/demos/curobo_record_demos.py --task Dev-IK-Rel-Place-v2 \
        --dataset_file docs/datasets/curobo_dataset.hdf5 --num_demos 10 --enable_cameras

Each episode: reset -> move the (moved) stirplate/scale obstacles in the planner -> plan + run the pick -> plan + run the
place from the REAL joint state -> check the env's success term -> export (or discard).

Grasp/place geometry is the same as curobo_place_demo_client.py (--tcp_offset, --grasp_z_offset, --place_offset);
the RMPflow script's --grasp_offset / --place_offset / TCP offset are not used.
"""

import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description="Record cuRobo pick & place demonstrations.")
parser.add_argument("--task", type=str, required=True, help="Registered gym id of your env.")
parser.add_argument("--port", type=int, default=6000, help="Port of curobo_server.py")
parser.add_argument("--dataset_file", type=str, default="docs/datasets/curobo_dataset.hdf5", help="HDF5 output path.")
parser.add_argument("--num_demos", type=int, default=1, help="Number of successful demos to record.")
parser.add_argument("--max_episodes", type=int, default=0, help="Give up after this many episodes (0 = 5 x num_demos).")
parser.add_argument("--num_success_steps", type=int, default=10, help="Consecutive success steps needed at the end.")
parser.add_argument("--step_hz", type=int, default=0, help="Real-time rate limit in Hz (0 = as fast as possible).")
# --- scene ---------------------------------------------------------------------------------------------------------
parser.add_argument("--object_asset", type=str, default="object", help="Scene entity that is picked.")
parser.add_argument("--goal_asset", type=str, default="scale", help="Scene entity the object is placed on.")
parser.add_argument("--obstacles", nargs="*", default=["table2", "Table3", "stirplate", "scale"],
                    help="Scene entities turned into cuboid obstacles (oriented boxes from their USD bounds).")
parser.add_argument("--margin", type=float, default=0.02, help="Inflate every obstacle by this much (m).")
parser.add_argument("--margin_override", nargs="*", default=["stirplate=0.0"],
                    help="Per-obstacle margins, e.g. stirplate=0.0 scale=0.005.")
# --- fumehood box (relative to the robot base, same numbers as your RMPflow script) ------------------------------
parser.add_argument("--box", nargs=6, type=float, default=[-0.25, 0.40, -0.73, 0.73, 0.0, 0.9],
                    metavar=("XMIN", "XMAX", "YMIN", "YMAX", "ZMIN", "ZMAX"),
                    help="Inner faces of the fumehood box in the robot base frame [m].")
parser.add_argument("--no_box", action="store_true", help="Open tabletop: do not add the box walls.")
parser.add_argument("--wall_thickness", type=float, default=0.10, help="Thickness of the wall cuboids (m).")
parser.add_argument("--draw_box", action="store_true", help="Draw the box as a debug wireframe in the viewport.")
# --- grasp / place (same meaning as curobo_place_demo_client.py) ---------------------------------------------------
parser.add_argument("--approach_offset", type=float, default=-0.12,
                    help="Pre-grasp / lift offset along the tool z axis (negative = back off).")
parser.add_argument("--tcp_offset", type=float, default=0.1034, help="panda_hand -> TCP distance (m).")
parser.add_argument("--grasp_z_offset", type=float, default=-0.02,
                    help="TCP height relative to the object's centre when grasping (m). More negative = lower. "
                         "Watch the '[pick] fingertips' line: it shows how far the tips end up above the object's bottom.")
parser.add_argument("--place_offset", nargs=3, type=float, default=[0.0, 0.0, 0.0],
                    help="dx dy dz added to the place point (object centre target on top of the goal asset).")
parser.add_argument("--place_xy", choices=["aabb", "root"], default="aabb",
                    help="Horizontal place point: centre of the goal asset's bounds, or its root position.")
parser.add_argument("--speed_scale", type=float, default=1.0,
                    help="Playback speed of the planned motions: 1.0 = as planned, 0.5 = half speed, 0.25 = quarter.")
parser.add_argument("--carry_speed_scale", type=float, default=None,
                    help="Speed while the object is carried (default: same as --speed_scale). Handy to go slower with "
                         "a beaker of liquid than with the empty gripper.")
parser.add_argument("--no_tilt", action="store_true",
                    help="Reject plans that tilt the gripper more than --max_tilt_deg away from vertical while it is "
                         "carrying the object (e.g. a beaker of liquid).")
parser.add_argument("--max_tilt_deg", type=float, default=30.0, help="Tilt limit used with --no_tilt (degrees).")
parser.add_argument("--hard_reset", action="store_true",
                    help="Also call env.sim.reset() between episodes (what the RMPflow script does). Leaks GPU memory.")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
args.enable_cameras = True  # the env has cameras
simulation_app = AppLauncher(args).app

# ----------------------------------------------------------------------------------------------
import math  # noqa: E402
import os  # noqa: E402
import sys  # noqa: E402
import time  # noqa: E402
import traceback  # noqa: E402
from multiprocessing.connection import Client  # noqa: E402

import gymnasium as gym  # noqa: E402
import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
import torch  # noqa: E402
from pxr import Usd, UsdGeom  # noqa: E402

import isaaclab_tasks  # noqa: F401, E402  (make sure your task package is imported/registered)
from isaaclab.envs.mdp.recorders.recorders_cfg import ActionStateRecorderManagerCfg  # noqa: E402
from isaaclab.managers import DatasetExportMode  # noqa: E402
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


class EpisodeAborted(Exception):
    """The episode cannot produce a demo (plan failed, missed grasp, env terminated, ...)."""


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


class RateLimiter:
    def __init__(self, hz: int):
        self.last_time = time.time()
        self.sleep_duration = 1.0 / hz
        self.render_period = min(0.033, self.sleep_duration)

    def sleep(self, env):
        next_wakeup_time = self.last_time + self.sleep_duration
        while time.time() < next_wakeup_time:
            time.sleep(self.render_period)
            env.sim.render()
        self.last_time = self.last_time + self.sleep_duration
        if self.last_time < time.time():
            while self.last_time < time.time():
                self.last_time += self.sleep_duration


# ---------------------------------------------------------------------------- USD / pose helpers
def usd_aabb_world(prim_path: str, device) -> tuple[torch.Tensor, torch.Tensor]:
    """World-space axis-aligned (min, max) of a prim and its children, at its AUTHORED (initial) pose."""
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
    cfg = getattr(env.scene.cfg, name)  # AssetBase entries have no runtime .cfg, so read the scene config
    return cfg.prim_path.replace("{ENV_REGEX_NS}", "/World/envs/env_0").replace("env_.*", "env_0")


def _default_and_current_pose(env, name: str):
    """(p0, q0, p1, q1) default and current root pose of a rigid entity, or None for static entries."""
    data = getattr(env.scene[name], "data", None)
    if data is None or not hasattr(data, "default_root_state"):
        return None
    p0 = data.default_root_state[0, :3] + env.scene.env_origins[0]
    return p0, data.default_root_state[0, 3:7], data.root_link_pos_w[0], data.root_link_quat_w[0]


def current_world_aabb(env, name: str, device):
    """World AABB at the entity's CURRENT pose (USD keeps the initial pose while Fabric simulates)."""
    lo, hi = usd_aabb_world(entity_prim_path(env, name), device)
    poses = _default_and_current_pose(env, name)
    if poses is None:
        return lo, hi
    p0, q0, p1, q1 = poses
    corners = torch.stack(
        [torch.stack([x, y, z]) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
    )
    local = quat_apply(quat_inv(q0.unsqueeze(0).repeat(8, 1)), corners - p0)
    world = p1 + quat_apply(q1.unsqueeze(0).repeat(8, 1), local)
    return world.min(0).values, world.max(0).values


def current_obb(env, name: str, device):
    """Oriented box of an entity at its current pose: (centre_w, quat_w, dims). Dims never change between episodes."""
    lo, hi = usd_aabb_world(entity_prim_path(env, name), device)
    centre, dims = (lo + hi) / 2, hi - lo
    poses = _default_and_current_pose(env, name)
    if poses is None:
        return centre, torch.tensor([1.0, 0.0, 0.0, 0.0], device=device), dims, False
    p0, q0, p1, q1 = poses
    local = quat_apply(quat_inv(q0.unsqueeze(0)), (centre - p0).unsqueeze(0))
    c_w = p1 + quat_apply(q1.unsqueeze(0), local)[0]
    q_w = quat_mul(q1.unsqueeze(0), quat_inv(q0.unsqueeze(0)))[0]
    return c_w, q_w, dims, True


def wall_cuboids(box, t: float) -> list[dict]:
    """The five fumehood walls as cuboids in the ROBOT BASE frame (box = inner faces, same layout as your RMP script)."""
    x0, x1, y0, y1, z0, z1 = box
    sx, sy, sz = x1 - x0, y1 - y0, z1 - z0
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    zc = z0 + (sz + t) / 2
    ident = [1.0, 0.0, 0.0, 0.0]
    specs = {
        "wall_back": ((x0 - t / 2, cy, zc), (t, sy + 2 * t, sz + t)),
        "wall_front": ((x1 + t / 2, cy, zc), (t, sy + 2 * t, sz + t)),
        "wall_left": ((cx, y0 - t / 2, zc), (sx, t, sz + t)),
        "wall_right": ((cx, y1 + t / 2, zc), (sx, t, sz + t)),
        "ceiling": ((cx, cy, z1 + t / 2), (sx + 2 * t, sy + 2 * t, t)),
    }
    return [{"name": n, "dims": list(d), "pose": list(p) + ident} for n, (p, d) in specs.items()]


def draw_walls(origin: np.ndarray, box, colour=(0.0, 1.0, 0.0, 1.0)):
    from isaacsim.util.debug_draw import _debug_draw

    x0, x1, y0, y1, z0, z1 = box
    draw = _debug_draw.acquire_debug_draw_interface()
    c = [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0], [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]]
    c = [list(np.array(p) + origin) for p in c]
    edges = [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)]
    draw.clear_lines()
    draw.draw_lines([c[a] for a, _ in edges], [c[b] for _, b in edges], [colour] * 12, [2.0] * 12)


# ---------------------------------------------------------------------------- action plumbing
class ActionMap:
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


# ---------------------------------------------------------------------------- recorder environment (as in your script)
def setup_output_directories() -> tuple[str, str]:
    output_dir = os.path.dirname(args.dataset_file)
    output_file_name = os.path.splitext(os.path.basename(args.dataset_file))[0]
    if output_dir and not os.path.exists(output_dir):
        os.makedirs(output_dir, exist_ok=True)
        print(f"[INFO] Created output directory: {output_dir}")
    return output_dir, output_file_name


def create_environment_config(output_dir: str, output_file_name: str):
    env_cfg = parse_env_cfg(args.task, device=args.device, num_envs=1)
    env_cfg.env_name = args.task.split(":")[-1]

    success_term = None
    if hasattr(env_cfg.terminations, "success"):
        success_term = env_cfg.terminations.success
        env_cfg.terminations.success = None  # evaluated by hand at the end of each episode instead
    else:
        print("[WARN] No success termination term found in the environment - nothing can be exported!")

    env_cfg.terminations.time_out = None
    env_cfg.observations.policy.concatenate_terms = False

    env_cfg.recorders = ActionStateRecorderManagerCfg()
    env_cfg.recorders.dataset_export_dir_path = output_dir
    env_cfg.recorders.dataset_filename = output_file_name
    env_cfg.recorders.dataset_export_mode = DatasetExportMode.EXPORT_SUCCEEDED_ONLY
    return env_cfg, success_term


# ---------------------------------------------------------------------------- the collection loop
def run_collection(env, success_term, rate_limiter):
    dev = env.device
    robot = env.scene["robot"]
    remote = Remote(args.port)
    amap = ActionMap(env)
    st = {"succ": 0}  # consecutive steps for which the env's success term was true

    # ---------------- stepping (every env.step is recorded by the recorder manager) ----------------
    def step(q_act: torch.Tensor, grip: float):
        a = torch.zeros(1, amap.dim, device=dev)
        a[:, amap.arm] = q_act
        if amap.grip is not None:
            a[:, amap.grip] = grip
        _, _, terminated, truncated, _ = env.step(a)
        if bool(terminated.any() or truncated.any()):
            raise EpisodeAborted("the environment terminated the episode (object dropped / tipped?)")
        if success_term is not None and bool(success_term.func(env, **success_term.params)[0]):
            st["succ"] += 1
        else:
            st["succ"] = 0
        if rate_limiter:
            rate_limiter.sleep(env)

    act_ids = robot.find_joints(amap.arm_joint_names, preserve_order=True)[0]  # sim ids, action order

    def hold(seconds: float, grip: float):
        q = robot.data.joint_pos[:1, act_ids].clone()
        for _ in range(max(1, int(seconds / env.step_dt))):
            step(q, grip)

    def reset_episode():
        # NOTE: no env.sim.reset() here. It re-initialises PhysX every episode and allocates new GPU contact buffers
        # (~0.7 GB each), which ran the GPU out of memory after two demos. env.reset() already puts the robot, the
        # object and the re-placed assets back (reset_scene_to_default + your reset events).
        if args.hard_reset:
            env.sim.reset()
        env.recorder_manager.reset()  # throws away whatever was buffered for the previous (unexported) episode
        env.reset()
        st["succ"] = 0

    def settle():
        hold(0.5, OPEN)  # let the re-placed objects come to rest before measuring anything

    # ---------------- obstacles ----------------
    margins = {k: float(v) for k, v in (kv.split("=") for kv in args.margin_override)}

    def entity_cuboids() -> dict:
        """name -> cuboid dict (robot base frame) for every requested scene entity, at its CURRENT pose."""
        root_p, root_q = robot.data.root_link_pos_w[:1], robot.data.root_link_quat_w[:1]
        out = {}
        for name in args.obstacles:
            c, q, dims, _ = current_obb(env, name, dev)
            m = margins.get(name, args.margin)
            pb, qb = subtract_frame_transforms(root_p, root_q, c.unsqueeze(0), q.unsqueeze(0))
            out[name] = {"name": name, "dims": (dims + 2 * m).tolist(), "pose": pb[0].tolist() + qb[0].tolist()}
        return out

    walls = [] if args.no_box else wall_cuboids(args.box, args.wall_thickness)

    # ---------------- first reset, then build + warm up the planner ----------------
    reset_episode()
    settle()
    root_p, root_q = robot.data.root_link_pos_w[:1], robot.data.root_link_quat_w[:1]
    origin = root_p[0].cpu().numpy().astype(np.float64)
    if args.draw_box and not args.no_box:
        draw_walls(origin, args.box)

    cuboids = entity_cuboids()
    dynamic = [n for n in args.obstacles if current_obb(env, n, dev)[3]]  # entities that can move between episodes
    print("[obstacles] dynamic (updated every episode):", dynamic)
    print("[obstacles] walls:", [w["name"] for w in walls])
    if not cuboids and not walls:
        cuboids = {"dummy": {"name": "dummy_far_away", "dims": [0.01] * 3, "pose": [9.0, 9.0, 9.0, 1.0, 0.0, 0.0, 0.0]}}

    # preflight: sanity-check the geometry against the box before wasting a planner warm-up
    if not args.no_box:
        if float(root_q[0, 0]) < 0.999:
            print("[preflight] WARNING: the robot base is rotated; the box checks below assume an unrotated base")
        bx0, bx1, by0, by1, bz0, bz1 = args.box
        blo = torch.tensor([bx0, by0, bz0], device=dev) + root_p[0]
        bhi = torch.tensor([bx1, by1, bz1], device=dev) + root_p[0]
        for name in dict.fromkeys([*args.obstacles, args.object_asset, args.goal_asset]):
            lo, hi = current_world_aabb(env, name, dev)
            if name in ("table2", "Table3", "table"):
                continue  # the tables are meant to extend beyond the box
            if bool((lo < blo).any() or (hi > bhi).any()):
                print(f"[preflight] WARNING: '{name}' sticks out of the box: min={lo.tolist()} max={hi.tolist()} "
                      f"vs box min={blo.tolist()} max={bhi.tolist()} (planning will likely fail)")

    print("[curobo] asking server to build + warm up the planner (first run can take minutes)...", flush=True)
    info = remote.call("init", cuboids=list(cuboids.values()) + walls, max_goalset=4)
    planner_joints = info["joint_names"]
    print("[curobo] joints:", planner_joints, "tool frames:", info["tool_frames"])
    plan_ids = robot.find_joints(planner_joints, preserve_order=True)[0]  # sim ids, planner order
    perm = [planner_joints.index(n) for n in amap.arm_joint_names]  # planner col -> action col
    fast_update = {"ok": True}

    def update_obstacles():
        """Tell the planner where the moved stirplate / scale are now."""
        cur = entity_cuboids()
        if fast_update["ok"] and dynamic:
            try:
                remote.call("update_poses", poses={n: cur[n]["pose"] for n in dynamic})
                return
            except RuntimeError as e:
                print(f"[curobo] in-place obstacle update failed ({str(e).strip().splitlines()[-1]}); "
                      f"falling back to re-initialising the planner each episode")
                fast_update["ok"] = False
        remote.call("init", cuboids=list(cur.values()) + walls, max_goalset=4)

    def sim_q() -> list:
        return robot.data.joint_pos[0, plan_ids].tolist()

    free_speed = args.speed_scale
    carry_speed = args.carry_speed_scale if args.carry_speed_scale is not None else args.speed_scale
    if min(free_speed, carry_speed) <= 0:
        raise SystemExit("--speed_scale / --carry_speed_scale must be > 0")
    print(f"[speed] empty gripper x{free_speed:g}, carrying x{carry_speed:g} (1.0 = as planned by cuRobo)")

    def play(q_traj: torch.Tensor, traj_dt: float, grip: float, speed: float = 1.0):
        """Resample a cuRobo trajectory to the env step and stream it as absolute joint targets.

        speed < 1 stretches the same path over more env steps (the path is unchanged, only its timing).
        """
        q_traj = q_traj[:, perm]
        T = q_traj.shape[0]
        n = max(1, int(round((T - 1) * traj_dt / (env.step_dt * speed))))
        for k in range(1, n + 1):
            f = k / n * (T - 1)
            i0 = int(math.floor(f))
            i1 = min(i0 + 1, T - 1)
            w = f - i0
            step((1 - w) * q_traj[i0] + w * q_traj[i1], grip)
        hold(0.2, grip)

    def phase(res, name):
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

    # ---------------- frames: measured once (hand -> cuRobo tool frame) ----------------
    hand_idx = robot.find_bodies("panda_hand")[0][0]

    def hand_pose_b():
        return subtract_frame_transforms(
            root_p, root_q, robot.data.body_link_pos_w[:1, hand_idx], robot.data.body_link_quat_w[:1, hand_idx]
        )

    hp_b, hq_b = hand_pose_b()
    f0 = remote.call("fk", q=sim_q())
    p_ht, q_ht = subtract_frame_transforms(
        hp_b, hq_b, torch.tensor([f0["pos"]], device=dev), torch.tensor([f0["quat"]], device=dev)
    )
    print(f"[frames] hand->tool offset: pos={p_ht[0].tolist()} quat={q_ht[0].tolist()}")

    def goalset_for_tcp(tcp_w: torch.Tensor, hand_quat_w0: torch.Tensor, yaws):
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

    # "down" expressed in the robot base frame (the server measures tilt there)
    down_b = quat_apply(quat_inv(root_q), torch.tensor([[0.0, 0.0, -1.0]], device=dev))[0].tolist()
    tilt_limit = args.max_tilt_deg if args.no_tilt else None

    def plan_grasp(goalset, lift: bool = True, tilt_phases=(), tries: int | None = None):
        """tilt_phases: the phases during which the object is carried (the tilt limit applies only to these)."""
        pos, quat = goalset
        tries = tries or (5 if tilt_limit is not None else 3)  # a plan can fail on its first call or on the tilt check
        for k in range(tries):
            res = remote.call("plan_grasp", q=sim_q(), goal_pos=pos, goal_quat=quat,
                              approach_offset=args.approach_offset, lift=lift,
                              max_tilt_deg=tilt_limit, tilt_phases=list(tilt_phases), down=down_b)
            if res["success"]:
                if res.get("max_tilt_deg") is not None:
                    print(f"[plan] max tool tilt while carrying: {res['max_tilt_deg']:.1f} deg (limit {tilt_limit:.0f})")
                return res
            print(f"[plan] attempt {k + 1}/{tries} failed: {res['status']}")
        return None

    fids = robot.find_joints("panda_finger_joint.*")[0]
    tip_ids = robot.find_bodies(["panda_leftfinger", "panda_rightfinger"])[0]
    tip_off = torch.tensor([[0.0, 0.0, 0.046]], device=dev)

    # ---------------- one episode ----------------
    def run_episode() -> bool:
        obj = env.scene[args.object_asset]
        o_lo, o_hi = current_world_aabb(env, args.object_asset, dev)
        obj_h = float(o_hi[2] - o_lo[2])
        obj_c = (o_lo + o_hi) / 2  # geometric centre of the object
        s_lo, s_hi = current_world_aabb(env, args.goal_asset, dev)
        if args.place_xy == "root":
            xy = env.scene[args.goal_asset].data.root_link_pos_w[0, :2]
        else:
            xy = (s_lo[:2] + s_hi[:2]) / 2
        place_obj_c = torch.cat([xy, (s_hi[2] + obj_h / 2 + 0.003).unsqueeze(0)])
        place_obj_c = place_obj_c + torch.tensor(args.place_offset, device=dev)
        z_off = torch.tensor([0.0, 0.0, args.grasp_z_offset], device=dev)

        hand_quat_w0 = robot.data.body_link_quat_w[:1, hand_idx].clone()  # hand orientation at reset
        ext = (o_hi - o_lo)[:2]
        grip_width = float(ext.min())
        hand_y = quat_apply(hand_quat_w0, torch.tensor([[0.0, 1.0, 0.0]], device=dev))[0, :2]
        hand_y = hand_y / hand_y.norm()
        if abs(float(ext[0] - ext[1])) < 0.01:  # roughly square footprint: any of the four yaws works
            yaws = (0.0, math.pi / 2, math.pi, -math.pi / 2)
        else:  # close the fingers across the short side
            short = torch.tensor([0.0, 1.0] if ext[1] < ext[0] else [1.0, 0.0], device=dev)
            yaws = (0.0, math.pi) if abs(float(hand_y @ short)) > 0.7 else (math.pi / 2, -math.pi / 2)
        print(f"[episode] object centre={np.round(obj_c.tolist(), 3)} footprint={np.round(ext.tolist(), 3)} "
              f"place={np.round(place_obj_c.tolist(), 3)} yaws(deg)={[round(math.degrees(y)) for y in yaws]}")

        # ---- pick ----
        res = plan_grasp(goalset_for_tcp(obj_c + z_off, hand_quat_w0, yaws), lift=True, tilt_phases=("lift",))
        if res is None:
            raise EpisodeAborted("pick planning failed")
        for name in ("approach", "grasp"):
            p = phase(res, name)
            if p is not None:
                play(*p, OPEN, speed=free_speed)
        tips = []
        for i in tip_ids:  # fingertip centre = finger link origin + 0.046 m along its z (same offset as your ee_frame cfg)
            pos = robot.data.body_link_pos_w[0, i] + quat_apply(robot.data.body_link_quat_w[0:1, i], tip_off)[0]
            tips.append(float(pos[2]))
        print(f"[pick] fingertips: {(min(tips) - float(o_lo[2])) * 1000:+.1f} mm above the object's bottom "
              f"(object is {obj_h * 1000:.0f} mm tall; negative = below its bottom face)")
        hold(1.0, CLOSE)
        gap = float(robot.data.joint_pos[0, fids].sum())
        print(f"[pick] finger gap after closing: {gap * 1000:.1f} mm (object short side {grip_width * 1000:.0f} mm)")
        if gap < 0.5 * grip_width:
            raise EpisodeAborted("the fingers closed on nothing (missed grasp)")
        p = phase(res, "lift")
        if p is not None:
            play(*p, CLOSE, speed=carry_speed)

        # ---- place (planned from the real joint state) ----
        res = plan_grasp(goalset_for_tcp(place_obj_c + z_off, hand_quat_w0, yaws), lift=True,
                         tilt_phases=("approach", "grasp"))
        if res is None:
            raise EpisodeAborted("place planning failed" + (" (tilt limit or no collision-free path)" if tilt_limit else ""))
        for name in ("approach", "grasp"):
            p = phase(res, name)
            if p is not None:
                play(*p, CLOSE, speed=carry_speed)
        hold(1.0, OPEN)
        p = phase(res, "lift")
        if p is not None:
            play(*p, OPEN, speed=free_speed)
        hold(1.0, OPEN)  # long enough for num_success_steps consecutive success steps

        final = obj.data.root_link_pos_w[0].tolist()
        print(f"[episode] final object pos={np.round(final, 3)}  success steps={st['succ']}/{args.num_success_steps}")
        return success_term is not None and st["succ"] >= args.num_success_steps

    # ---------------- loop over episodes ----------------
    max_episodes = args.max_episodes if args.max_episodes > 0 else 5 * args.num_demos
    print("\n" + "=" * 70)
    print(f"CuRobo DEMO RECORDER | target demos: {args.num_demos} | max episodes: {max_episodes}")
    print("=" * 70 + "\n")

    attempts, demos = 0, 0
    reasons: dict[str, int] = {}
    need_reset = False  # the first episode reuses the reset that was done to build the planner
    while simulation_app.is_running() and demos < args.num_demos and attempts < max_episodes:
        attempts += 1
        t0 = time.time()
        try:
            if need_reset:
                reset_episode()
                settle()
                update_obstacles()
            need_reset = True
            ok = run_episode()
        except EpisodeAborted as e:
            print(f"[WARN] episode {attempts} discarded: {e}")
            reasons[str(e)] = reasons.get(str(e), 0) + 1
            continue
        if ok:
            env.recorder_manager.record_pre_reset([0], force_export_or_skip=False)
            env.recorder_manager.set_success_to_episodes([0], torch.tensor([[True]], dtype=torch.bool, device=dev))
            env.recorder_manager.export_episodes([0])
            demos += 1
            print(f"[INFO] Demo exported ({demos}/{args.num_demos}) after {attempts} attempts, {time.time() - t0:.0f}s")
        else:
            print(f"[WARN] episode {attempts} finished without the success condition - discarded")
            key = "ran to the end but the success condition was not met"
            reasons[key] = reasons.get(key, 0) + 1

    print("\n" + "=" * 70)
    print("[DONE] Collection summary")
    print(f"  Attempts   : {attempts}")
    print(f"  Exported   : {demos}")
    print(f"  Success    : {demos / attempts * 100:.1f}%" if attempts else "  Success    : n/a")
    for why, n in sorted(reasons.items(), key=lambda kv: -kv[1]):
        print(f"  Discarded  : {n} x {why}")
    print("=" * 70 + "\n")


def main():
    output_dir, output_file_name = setup_output_directories()
    env_cfg, success_term = create_environment_config(output_dir, output_file_name)
    env = gym.make(args.task, cfg=env_cfg).unwrapped
    rate_limiter = RateLimiter(args.step_hz) if args.step_hz > 0 else None
    try:
        run_collection(env, success_term, rate_limiter)
    finally:
        env.close()
    print(f"[INFO] HDF5 dataset written to: {os.path.abspath(args.dataset_file)}")


if __name__ == "__main__":
    try:
        main()
    except BaseException:
        # print the real error BEFORE touching app shutdown (simulation_app.close() can hang after a failure)
        traceback.print_exc()
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(1)
    simulation_app.close()