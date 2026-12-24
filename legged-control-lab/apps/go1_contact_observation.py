"""Week 15 fixed-target Go1 contact observation, implemented by Codex (G)."""

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import subprocess

import mujoco
import numpy as np


def take_snapshot(model, data):
    # Recompute contacts and forces at the recorded state after integration.
    mujoco.mj_forward(model, data)
    contacts = []
    for index in range(data.ncon):
        contact = data.contact[index]
        force = np.zeros(6)
        mujoco.mj_contactForce(model, data, index, force)
        contacts.append({
            "geom1": model.geom(contact.geom1).name,
            "geom2": model.geom(contact.geom2).name,
            "dimension": int(contact.dim),
            "distance_m": float(contact.dist),
            "position_world_m": contact.pos.tolist(),
            "normal_world": contact.frame[:3].tolist(),
            "force_contact_N": force[:3].tolist(),
            "torque_contact_Nm": force[3:].tolist(),
            "friction_coefficients": contact.friction.tolist(),
        })

    return {
        "time_s": float(data.time),
        "base_position_world_m": data.qpos[:3].tolist(),
        "base_quaternion_wxyz": data.qpos[3:7].tolist(),
        "joint_positions_rad": data.qpos[7:].tolist(),
        "joint_velocities_radps": data.qvel[6:].tolist(),
        "position_targets_rad": data.ctrl.tolist(),
        "actuator_torques_Nm": data.actuator_force.tolist(),
        "feet_world_m": {
            leg: data.site(leg).xpos.tolist() for leg in ("FR", "FL", "RR", "RL")
        },
        "contacts": contacts,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--scene", type=Path,
        default=Path.home() / ".local/share/legged-control-lab/mujoco_menagerie/unitree_go1/scene.xml",
    )
    parser.add_argument("--report-json", type=Path)
    args = parser.parse_args()
    scene = args.scene.expanduser().resolve()
    model = mujoco.MjModel.from_xml_path(str(scene))
    data = mujoco.MjData(model)
    home = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "home")
    if home < 0 or (model.nq, model.nv, model.nu) != (19, 18, 12):
        raise ValueError("expected Go1 with a home keyframe and dimensions 19/18/12")

    mujoco.mj_resetDataKeyframe(model, data, home)
    position_targets = data.ctrl.copy()
    steps = round(0.5 / model.opt.timestep)
    if not math.isclose(steps * model.opt.timestep, 0.5, abs_tol=1e-12):
        raise ValueError("model timestep must divide the 0.5-second observation")
    record_steps = {0, round(0.05 / model.opt.timestep),
                    round(0.1 / model.opt.timestep), steps // 2, steps}
    snapshots = []
    min_height = max_height = float(data.qpos[2])
    max_tilt_rad = 0.0
    for step in range(steps + 1):
        if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all():
            raise RuntimeError("non-finite state during observation")
        if not np.array_equal(data.ctrl, position_targets):
            raise RuntimeError("position targets changed during observation")
        min_height = min(min_height, float(data.qpos[2]))
        max_height = max(max_height, float(data.qpos[2]))
        quaternion = data.qpos[3:7]
        cosine_tilt = 1 - 2 * (quaternion[1]**2 + quaternion[2]**2)
        max_tilt_rad = max(max_tilt_rad, math.acos(float(np.clip(cosine_tilt, -1, 1))))
        if step in record_steps:
            snapshots.append(take_snapshot(model, data))
        if step < steps:
            mujoco.mj_step(model, data)

    model_commit = subprocess.check_output(
        ["git", "-C", str(scene.parent), "rev-parse", "HEAD"], text=True,
    ).strip()
    report = {
        "generated_at_utc": datetime.now(timezone.utc).isoformat(),
        "executor": "Codex (G)",
        "mujoco_version": mujoco.__version__,
        "model_commit": model_commit,
        "scene": str(scene),
        "integration_steps": steps,
        "timestep_s": float(model.opt.timestep),
        "total_mass_kg": float(model.body_mass.sum()),
        "gravity_world_mps2": model.opt.gravity.tolist(),
        "actuator_order": [model.actuator(i).name for i in range(model.nu)],
        "force_components": "contact frame [normal, tangent1, tangent2]",
        "minimum_base_height_m": min_height,
        "maximum_base_height_m": max_height,
        "maximum_base_tilt_deg": math.degrees(max_tilt_rad),
        "snapshots": snapshots,
    }
    encoded = json.dumps(report, ensure_ascii=False, indent=2) + "\n"
    if args.report_json:
        args.report_json.parent.mkdir(parents=True, exist_ok=True)
        args.report_json.write_text(encoded, encoding="utf-8")
        print(f"Saved {len(snapshots)} snapshots to {args.report_json}")
        print(f"Final height {data.qpos[2]:.8f} m, contacts {data.ncon}")
    else:
        print(encoded, end="")


if __name__ == "__main__":
    main()
