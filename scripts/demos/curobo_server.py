"""cuRobo planning server. Run it with the cuRobo venv's python, NOT Isaac Sim's python:

    env -u PYTHONPATH -u LD_LIBRARY_PATH \
        /workspace/isaaclab/data_storage/curobo-venv/bin/python scripts/demos/curobo_server.py

It listens on localhost and answers requests from curobo_place_demo_client.py.
Only plain Python types (lists, floats, strings) cross the socket, so the two sides can use
different numpy/torch versions without pickle incompatibilities.
"""

import argparse
import time
import traceback
from multiprocessing.connection import Listener

import torch

from curobo.motion_planner import MotionPlanner, MotionPlannerCfg
from curobo.scene import Cuboid, Scene
from curobo.types import GoalToolPose, JointState

AUTHKEY = b"curobo-local"

"""cuRobo planning server. Run it with the cuRobo venv's python, NOT Isaac Sim's python:

    env -u PYTHONPATH -u LD_LIBRARY_PATH \
        /workspace/isaaclab/data_storage/curobo-venv/bin/python scripts/demos/curobo_server.py

It listens on localhost and answers requests from curobo_place_demo_client.py.
Only plain Python types (lists, floats, strings) cross the socket, so the two sides can use
different numpy/torch versions without pickle incompatibilities.
"""

import argparse
import time
import traceback
from multiprocessing.connection import Listener

import torch

from curobo.motion_planner import MotionPlanner, MotionPlannerCfg
from curobo.scene import Cuboid, Scene
from curobo.types import GoalToolPose, JointState

AUTHKEY = b"curobo-local"


def valid_positions(traj: JointState, last_tstep=None):
    """Interpolated trajectory -> ([T, dof] positions, dt), same logic as cuRobo's own example."""
    pos = traj.position
    if pos.ndim == 4:
        pos = pos[:, 0]
    elif pos.ndim == 2:
        pos = pos.unsqueeze(0)
    n = pos.shape[-2]
    if last_tstep is not None:
        v = int(last_tstep.reshape(-1)[0].item())
        if 0 < v <= n:
            n = v
    dt = float(traj.dt.reshape(-1)[0].item()) if traj.dt is not None else 0.02
    return pos[0, :n], dt


class PlannerService:
    def __init__(self):
        self.planner = None

    def _js(self, q):
        t = torch.tensor(q, dtype=torch.float32, device="cuda").unsqueeze(0)
        return JointState.from_position(t, joint_names=self.planner.joint_names)

    def init(self, cuboids, max_goalset=4, robot="franka.yml"):
        scene = Scene(cuboid=[Cuboid(name=c["name"], dims=c["dims"], pose=c["pose"]) for c in cuboids])
        cfg = MotionPlannerCfg.create(
            robot=robot, scene_model=scene, max_goalset=max_goalset, graph_planner_algorithm="rrt"
        )
        self.planner = MotionPlanner(cfg)
        self.planner.warmup(enable_graph=True, num_warmup_iterations=5)
        return {"joint_names": list(self.planner.joint_names), "tool_frames": list(self.planner.tool_frames)}

    def fk(self, q):
        p = self.planner
        pose = p.compute_kinematics(self._js(q)).tool_poses.get_link_pose(p.tool_frames[0])
        return {"pos": pose.position.reshape(3).tolist(), "quat": pose.quaternion.reshape(4).tolist()}

    def update_poses(self, poses):
        """Move existing cuboids in place. poses: {name: [x, y, z, qw, qx, qy, qz]} in the robot base frame.

        Dimensions can't change this way, so the client keeps them fixed (oriented boxes, not world AABBs).
        If this raises, the client falls back to a full `init`.
        """
        from curobo.types import Pose

        checker = self.planner.scene_collision_checker
        for name, pose in poses.items():
            t = torch.tensor(pose, dtype=torch.float32, device="cuda")
            err = None
            for make in (
                lambda: Pose(position=t[:3], quaternion=t[3:]),
                lambda: Pose(position=t[:3].unsqueeze(0), quaternion=t[3:].unsqueeze(0)),
            ):
                try:
                    checker.update_obstacle_pose(name, make())
                    err = None
                    break
                except Exception as e:  # try the next shape convention
                    err = e
            if err is not None:
                raise err
        return {"ok": True}

    def _max_tilt(self, q, names, down):
        """Largest angle (deg) between the tool z axis and `down` (base-frame vector) along a joint trajectory."""
        p = self.planner
        if names and all(n in names for n in p.joint_names):
            cols = [names.index(n) for n in p.joint_names]
        else:
            cols = list(range(len(p.joint_names)))
        t = torch.tensor(q, dtype=torch.float32, device="cuda")[:, cols]

        def tool_quat(js_pos):
            js = JointState.from_position(js_pos, joint_names=p.joint_names)
            return p.compute_kinematics(js).tool_poses.get_link_pose(p.tool_frames[0]).quaternion

        try:  # one batched forward-kinematics call
            quats = tool_quat(t).reshape(-1, 4)
        except Exception:  # fall back to one call per waypoint
            quats = torch.stack([tool_quat(row.unsqueeze(0)).reshape(4) for row in t])
        w, x, y, z = quats.unbind(-1)  # wxyz
        z_axis = torch.stack([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)], dim=-1)
        d = torch.tensor(down, dtype=torch.float32, device="cuda")
        d = d / d.norm()
        cos = (z_axis * d).sum(-1).clamp(-1.0, 1.0)
        return float(torch.rad2deg(torch.acos(cos)).max())

    def plan_grasp(self, q, goal_pos, goal_quat, approach_offset, lift=True,
                   max_tilt_deg=None, tilt_phases=(), down=(0.0, 0.0, -1.0)):
        """cuRobo plan_grasp, optionally rejecting plans whose tool tilts more than max_tilt_deg in `tilt_phases`.

        The tilt limit is a CHECK on the finished plan (the client retries), not a constraint inside the optimiser.
        """
        p = self.planner
        G = len(goal_pos)
        goals = GoalToolPose(
            tool_frames=p.tool_frames,
            position=torch.tensor(goal_pos, dtype=torch.float32, device="cuda").view(1, 1, 1, G, 3),
            quaternion=torch.tensor(goal_quat, dtype=torch.float32, device="cuda").view(1, 1, 1, G, 4),
        )
        res = p.plan_grasp(
            grasp_poses=goals,
            current_state=self._js(q),
            grasp_approach_offset=approach_offset,
            grasp_lift_offset=approach_offset,
            plan_approach_to_grasp=True,
            plan_grasp_to_lift=lift,
            grasp_lift_in_tool_frame=True,
        )
        ok = res is not None and res.success is not None and bool(res.success.any())
        out = {"success": ok, "status": str(getattr(res, "status", "unknown")), "phases": {}}
        if ok:
            for name in ("approach", "grasp", "lift"):
                traj = getattr(res, f"{name}_interpolated_trajectory")
                if traj is None:
                    continue
                pos, dt = valid_positions(traj, getattr(res, f"{name}_interpolated_last_tstep"))
                out["phases"][name] = {
                    "q": pos.cpu().tolist(),
                    "dt": dt,
                    "joint_names": list(getattr(traj, "joint_names", None) or []),
                }
            if max_tilt_deg is not None:
                worst = 0.0
                for name in tilt_phases:
                    ph = out["phases"].get(name)
                    if ph is not None:
                        worst = max(worst, self._max_tilt(ph["q"], ph["joint_names"], down))
                out["max_tilt_deg"] = worst
                if worst > max_tilt_deg:
                    out["success"] = False
                    out["status"] = f"tilt limit exceeded: {worst:.1f} deg > {max_tilt_deg:.1f} deg"
        return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=6000)
    args = ap.parse_args()

    svc = PlannerService()
    with Listener(("127.0.0.1", args.port), authkey=AUTHKEY) as listener:
        print(f"[curobo-server] listening on 127.0.0.1:{args.port}", flush=True)
        while True:
            conn = listener.accept()
            print("[curobo-server] client connected", flush=True)
            try:
                while True:
                    msg = conn.recv()
                    cmd = msg.pop("cmd")
                    print(f"[curobo-server] -> {cmd}", flush=True)
                    t0 = time.time()
                    try:
                        reply = getattr(svc, cmd)(**msg)
                    except Exception:
                        reply = {"error": traceback.format_exc()}
                        print(reply["error"], flush=True)
                    conn.send(reply)
                    print(f"[curobo-server] <- {cmd} done in {time.time() - t0:.1f}s", flush=True)
            except EOFError:
                print("[curobo-server] client disconnected", flush=True)


if __name__ == "__main__":
    main()
def valid_positions(traj: JointState, last_tstep=None):
    """Interpolated trajectory -> ([T, dof] positions, dt), same logic as cuRobo's own example."""
    pos = traj.position
    if pos.ndim == 4:
        pos = pos[:, 0]
    elif pos.ndim == 2:
        pos = pos.unsqueeze(0)
    n = pos.shape[-2]
    if last_tstep is not None:
        v = int(last_tstep.reshape(-1)[0].item())
        if 0 < v <= n:
            n = v
    dt = float(traj.dt.reshape(-1)[0].item()) if traj.dt is not None else 0.02
    return pos[0, :n], dt


class PlannerService:
    def __init__(self):
        self.planner = None

    def _js(self, q):
        t = torch.tensor(q, dtype=torch.float32, device="cuda").unsqueeze(0)
        return JointState.from_position(t, joint_names=self.planner.joint_names)

    def init(self, cuboids, max_goalset=4, robot="franka.yml"):
        scene = Scene(cuboid=[Cuboid(name=c["name"], dims=c["dims"], pose=c["pose"]) for c in cuboids])
        cfg = MotionPlannerCfg.create(
            robot=robot, scene_model=scene, max_goalset=max_goalset, graph_planner_algorithm="rrt"
        )
        self.planner = MotionPlanner(cfg)
        self.planner.warmup(enable_graph=True, num_warmup_iterations=5)
        return {"joint_names": list(self.planner.joint_names), "tool_frames": list(self.planner.tool_frames)}

    def fk(self, q):
        p = self.planner
        pose = p.compute_kinematics(self._js(q)).tool_poses.get_link_pose(p.tool_frames[0])
        return {"pos": pose.position.reshape(3).tolist(), "quat": pose.quaternion.reshape(4).tolist()}

    def update_poses(self, poses):
        """Move existing cuboids in place. poses: {name: [x, y, z, qw, qx, qy, qz]} in the robot base frame.

        Dimensions can't change this way, so the client keeps them fixed (oriented boxes, not world AABBs).
        If this raises, the client falls back to a full `init`.
        """
        from curobo.types import Pose

        checker = self.planner.scene_collision_checker
        for name, pose in poses.items():
            t = torch.tensor(pose, dtype=torch.float32, device="cuda")
            err = None
            for make in (
                lambda: Pose(position=t[:3], quaternion=t[3:]),
                lambda: Pose(position=t[:3].unsqueeze(0), quaternion=t[3:].unsqueeze(0)),
            ):
                try:
                    checker.update_obstacle_pose(name, make())
                    err = None
                    break
                except Exception as e:  # try the next shape convention
                    err = e
            if err is not None:
                raise err
        return {"ok": True}

    def plan_grasp(self, q, goal_pos, goal_quat, approach_offset, lift=True):
        p = self.planner
        G = len(goal_pos)
        goals = GoalToolPose(
            tool_frames=p.tool_frames,
            position=torch.tensor(goal_pos, dtype=torch.float32, device="cuda").view(1, 1, 1, G, 3),
            quaternion=torch.tensor(goal_quat, dtype=torch.float32, device="cuda").view(1, 1, 1, G, 4),
        )
        res = p.plan_grasp(
            grasp_poses=goals,
            current_state=self._js(q),
            grasp_approach_offset=approach_offset,
            grasp_lift_offset=approach_offset,
            plan_approach_to_grasp=True,
            plan_grasp_to_lift=lift,
            grasp_lift_in_tool_frame=True,
        )
        ok = res is not None and res.success is not None and bool(res.success.any())
        out = {"success": ok, "status": str(getattr(res, "status", "unknown")), "phases": {}}
        if ok:
            for name in ("approach", "grasp", "lift"):
                traj = getattr(res, f"{name}_interpolated_trajectory")
                if traj is None:
                    continue
                pos, dt = valid_positions(traj, getattr(res, f"{name}_interpolated_last_tstep"))
                out["phases"][name] = {
                    "q": pos.cpu().tolist(),
                    "dt": dt,
                    "joint_names": list(getattr(traj, "joint_names", None) or []),
                }
        return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=6000)
    args = ap.parse_args()

    svc = PlannerService()
    with Listener(("127.0.0.1", args.port), authkey=AUTHKEY) as listener:
        print(f"[curobo-server] listening on 127.0.0.1:{args.port}", flush=True)
        while True:
            conn = listener.accept()
            print("[curobo-server] client connected", flush=True)
            try:
                while True:
                    msg = conn.recv()
                    cmd = msg.pop("cmd")
                    print(f"[curobo-server] -> {cmd}", flush=True)
                    t0 = time.time()
                    try:
                        reply = getattr(svc, cmd)(**msg)
                    except Exception:
                        reply = {"error": traceback.format_exc()}
                        print(reply["error"], flush=True)
                    conn.send(reply)
                    print(f"[curobo-server] <- {cmd} done in {time.time() - t0:.1f}s", flush=True)
            except EOFError:
                print("[curobo-server] client disconnected", flush=True)


if __name__ == "__main__":
    main()