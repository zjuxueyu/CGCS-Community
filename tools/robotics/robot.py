"""CGCS robot workbench. Optional offline MJCF/URDF backend. All inputs in SI."""

import argparse
import csv
import json
import math
import sys
from pathlib import Path
from xml.etree.ElementTree import SubElement, tostring

import mujoco as mj
import numpy as np
from defusedxml.ElementTree import fromstring

HERE = Path(__file__).resolve().parent

# Free vertical translation, passive spring in parallel with a bounded prismatic drive.
HOPPER = """<mujoco model="spring leg">
<option timestep="0.001"/>
<worldbody>
 <geom type="plane" size="5 5 .1"/>
 <body name="payload" pos="0 0 .43">
  <joint name="lift" type="slide" axis="0 0 1"/>
  <geom type="box" size=".08 .08 .055" mass="3"/>
  <body name="foot" pos="0 0 -.39">
   <joint name="leg" type="slide" axis="0 0 -1" range="-.18 .15"
          stiffness="360" damping="3"/>
   <geom type="sphere" size=".04" mass=".28"/>
  </body>
 </body>
</worldbody>
<actuator><motor joint="leg" ctrlrange="-210 210"/></actuator>
</mujoco>"""

DOUBLE = """<mujoco model="double pendulum"><option integrator="RK4"/>
<worldbody><body name="arm" pos="0 0 1.5">
 <joint axis="0 1 0" name="shoulder"/>
 <geom type="capsule" fromto="0 0 0 .5 0 0" size=".024" mass="1"/>
 <body name="tip" pos=".5 0 0">
 <joint axis="0 1 0" name="elbow"/>
 <geom type="capsule" fromto="0 0 0 .4 0 0" size=".022" mass=".7"/>
 </body></body></worldbody></mujoco>"""


def load_xml(path, *, floor=True, floating=False):
    """Only local, self-contained models. Never resolve includes or load plugins."""
    path = Path(path).resolve()
    if path.stat().st_size > 12_000_000:
        raise ValueError("XML file is too large")
    root = fromstring(path.read_bytes())
    if root.tag not in ("robot", "mujoco"):
        raise ValueError("Expected URDF or MJCF")
    if any(
        e.tag in ("extension", "plugin", "include", "attach", "model")
        for e in root.iter()
    ):
        raise ValueError("Export a standalone XML file without plugins or includes")
    if root.tag == "robot":
        # Fixed-base URDF by default. Import collision shapes and link inertia.
        compiler = root.find("mujoco/compiler")
        if compiler is None:
            extra = root.find("mujoco")
            if extra is None:
                extra = SubElement(root, "mujoco")
            compiler = SubElement(extra, "compiler")
        compiler.set("discardvisual", "true")
        compiler.set("fusestatic", "false")
        for link in root.findall("link"):
            for visual in link.findall("visual"):
                link.remove(visual)
        for element in root.iter():
            if element.tag in ("mesh", "texture"):
                raise ValueError(
                    "URDF needs primitive collision shapes. Export collision mesh as MJCF first."
                )
        spec = mj.MjSpec.from_string(tostring(root, encoding="unicode"))
        if floating:
            bodies = list(spec.worldbody.bodies)
            if len(bodies) != 1 or len(bodies[0].joints):
                raise ValueError("Expected one unjointed URDF root")
            bodies[0].add_freejoint()
        if floor:
            spec.worldbody.add_geom(type=mj.mjtGeom.mjGEOM_PLANE, size=[5, 5, 0.1])
        return spec.compile()
    # Strip visual-only meshes, preserving collision and mass properties.
    # This also allows a single official Go2 XML without the optional OBJ directory.
    compiler = root.find("compiler")
    meshdir = (
        ""
        if compiler is None
        else compiler.get("meshdir", compiler.get("assetdir", ""))
    )
    assets = {}
    for parent in root.iter():
        for e in list(parent):
            if (
                e.tag == "geom"
                and e.get("mesh")
                and (
                    e.get("class") == "visual"
                    or (e.get("contype") == "0" and e.get("conaffinity") == "0")
                )
            ):
                if parent.tag == "body" and parent.find("inertial") is None:
                    raise ValueError(
                        "Explicit body inertia required to omit visual meshes"
                    )
                parent.remove(e)
    used = {e.get("mesh") for e in root.iter("geom")}
    for container in root.findall("asset"):
        for e in list(container):
            if e.tag == "mesh":
                if e.get("name", Path(e.get("file", "")).stem) not in used:
                    container.remove(e)
                    continue
                if "file" in e.attrib:
                    asset = (path.parent / meshdir / e.get("file")).resolve()
                    if not asset.is_relative_to(
                        path.parent
                    ) or asset.suffix.lower() not in (".stl", ".obj", ".msh"):
                        raise ValueError("Expected a local collision mesh")
                    key = asset.name
                    if key in assets or asset.stat().st_size > 32_000_000:
                        raise ValueError("Duplicate or oversized mesh")
                    assets[key] = asset.read_bytes()
                    e.set("file", key)
            elif e.tag in ("texture", "material"):
                container.remove(e)
    if compiler is not None:
        for k in ("assetdir", "meshdir", "texturedir"):
            compiler.attrib.pop(k, None)
    for e in root.iter():
        e.attrib.pop("material", None)
        if "file" in e.attrib and (e.tag != "mesh" or e.get("file") not in assets):
            raise ValueError("Unsupported external file")
    world = root.find("worldbody")
    if world is None:
        raise ValueError("MJCF has no worldbody")
    if floor and not any(e.get("type") == "plane" for e in world.findall("geom")):
        SubElement(world, "geom", type="plane", size="5 5 .1")
    return mj.MjModel.from_xml_string(tostring(root, encoding="unicode"), assets)


def ramp(t, a, b):
    u = min(1.0, max(0.0, (t - a) / (b - a)))
    return u * u * (3 - 2 * u)


def get_model(spec):
    if spec["model"] == "hopper":
        return mj.MjModel.from_xml_string(HOPPER)
    if spec["model"] == "pendulum":
        return mj.MjModel.from_xml_string(DOUBLE)
    return load_xml(
        spec["model"],
        floor=spec.get("floor", True),
        floating=spec.get("floating", False),
    )


def control_table(model, config):
    """Time, position, velocity, feedforward. Force applied via joint virtual work."""
    table = []
    for name, servo in config.get("servos", {}).items():
        j = model.joint(name).id
        if model.jnt_type[j] not in (2, 3):
            raise ValueError("Use a hinge or slider")
        data = np.asarray(servo["points"], dtype=float)
        if (
            data.ndim != 2
            or data.shape[0] < 1
            or data.shape[1] != 4
            or not np.isfinite(data).all()
            or np.any(np.diff(data[:, 0]) <= 0)
        ):
            raise ValueError("Expected increasing [t,q,v,feedforward] rows")
        kp, kd, limit, power, speed = (
            float(servo[k]) for k in ("kp", "kd", "limit", "power", "speed")
        )
        if (
            min(limit, power, speed) <= 0
            or min(kp, kd) < 0
            or not all(map(math.isfinite, (limit, power, speed, kp, kd)))
        ):
            raise ValueError("Invalid PD parameters")
        table.append(
            (
                model.jnt_qposadr[j],
                model.jnt_dofadr[j],
                data.T,
                kp,
                kd,
                limit,
                power,
                speed,
            )
        )
    return table


def go2_indices(m):
    names = [
        f"{leg}_{link}_joint"
        for leg in ("FR", "FL", "RR", "RL")
        for link in ("hip", "thigh", "calf")
    ]
    try:
        ids = np.array([m.joint(n).id for n in names])
    except KeyError as err:
        raise ValueError("Go2 controller requires the twelve Go2 leg joints") from err
    motors = np.array([np.flatnonzero(m.actuator_trnid[:, 0] == i)[0] for i in ids])
    if m.jnt_type[0] != 0 or not np.all(m.actuator_ctrllimited[motors]):
        raise ValueError("Expected floating Go2 with bounded motors")
    return m.jnt_qposadr[ids], m.jnt_dofadr[ids], motors


# Go2, individual motor torque and speed limits only. No external base force.
# The second stance extends the rear legs after the front impulse.
FLIP = [
    0.11296503,
    41.90953253,
    23.43014016,
    0.09925514,
    0.10091679,
    0.5036997,
    2.36479317,
    0.2657824,
    0.09213208,
    0.90462434,
]


def flip_cmd(d, t, p, qi, vi):
    delay, front, rear, reartime, fronttime, hf, hr, bias, ttuck, reach = p
    kp = np.tile([55.0, 80.0, 100.0], 4)
    kd = np.tile([2.0, 2.5, 2.2], 4)
    home = np.tile([0.0, 0.9, -1.8], 4)
    crouch = np.tile([0.0, 1.2, -2.4], 4)
    fold = np.tile([0.0, 1.27, -2.56], 4)
    ff = np.zeros(12)
    target = home + (crouch - home) * ramp(t, 0.14, 0.37)
    target[1::3] += bias * ramp(t, 0.15, 0.4)
    for sl, h, force, st, tm in [
        (slice(0, 6), hf, front, 0.4, fronttime),
        (slice(6, 12), hr, rear, 0.4 + delay, reartime),
    ]:
        z = t - st
        if z > 0:
            ext = np.tile([0.0, h, -0.87], 2)
            target[sl] += (ext - target[sl]) * ramp(z, 0, tm)
            ff[sl][2::3] = force * (ramp(z, 0, 0.013) - ramp(z, tm, tm + 0.012))
            target[sl] += (fold[sl] - target[sl]) * ramp(
                z, tm + 0.005, tm + 0.005 + ttuck
            )
    target += (home - target) * ramp(t, reach, reach + 0.1)
    return kp * (target - d.qpos[qi]) - kd * d.qvel[vi] + ff


def simulate(m, spec, params, record=False):
    d = mj.MjData(m)
    dt = float(spec.get("dt", 0.001))
    duration = float(spec.get("duration", 2.2))
    if not (
        1.0e-5 <= dt <= 0.01 and 0.01 <= duration <= 30 and duration / dt <= 100000
    ):
        raise ValueError("Check time step and duration")
    m.opt.timestep = dt
    profile = spec.get("profile", "passive")
    if m.nkey:
        mj.mj_resetDataKeyframe(m, d, 0)
    d.ctrl[:] = 0
    go = profile in ("go2", "flip")
    leg = spec["model"] == "hopper"
    if go:
        qi, vi, ui = go2_indices(m)
        d.qpos[qi] = np.tile([0, 0.9, -1.8], 4)
        d.qpos[2] = 0.287
        q0 = np.tile([0.0, 0.90, -1.80], 4)
        crouch = np.tile([0.0, 1.17, -2.34], 4)
        extend = np.tile([0.0, 0.43, -0.86], 4)
        kp = np.tile([55.0, 70.0, 80.0], 4)
        kd = np.tile([2.0, 2.5, 2.2], 4)
    if leg:
        m.jnt_stiffness[m.joint("leg").id] = params[2]
    if "qpos" in spec:
        if len(spec["qpos"]) != m.nq:
            raise ValueError("Wrong initial qpos length")
        d.qpos[:] = spec["qpos"]
    if "qvel" in spec:
        if len(spec["qvel"]) != m.nv:
            raise ValueError("Wrong initial qvel length")
        d.qvel[:] = spec["qvel"]
    drives = control_table(m, spec)
    mj.mj_forward(m, d)
    initial = d.subtree_com[0].copy()
    frames = []
    trace = []
    peak = -np.inf
    min_z = np.inf
    peak_effort = 0.0
    peak_power = 0.0
    work = 0.0
    angle = 0.0
    supported = False
    longest = 0.0
    clear = 0.0
    airborne = False
    landed = False
    launch = None
    landed_at = None
    start_air = None
    energy0 = None
    drift = 0.0
    rotation = 0.0
    pitch0 = 0.0
    pitch = 0.0
    final_tilt = 0.0
    skip = max(1, round(0.01 / dt))
    # Only contacts with the world count as support, not self-contact.
    for i in range(round(duration / dt) + 1):
        t = d.time
        if leg:
            dip = ramp(t, 0.15, 0.38)
            kick = ramp(t, 0.42, 0.42 + params[1])
            fold = ramp(t, 0.54, 0.70)
            reset = ramp(t, 0.8, 1.05)
            q = -0.115 * dip + (0.115 + params[0]) * kick - params[0] * fold
            q -= 0.04 * (fold - reset)
            d.ctrl[0] = np.clip(
                1300 * (q - d.qpos[1]) - (20 if t < 0.59 else 75) * d.qvel[1],
                -210.0,
                210.0,
            )
        if go:
            dip = ramp(t, 0.14, 0.37)
            kick = ramp(t, 0.405, 0.405 + params[1])
            fold = ramp(t, 0.54, 0.71)
            land = ramp(t, 0.71, 0.87)
            target = (
                q0
                + (crouch - q0) * dip
                + (extend - crouch) * kick
                + (crouch - extend) * fold
                + (q0 - crouch) * land
            )
            ff = params[0] * (ramp(t, 0.4, 0.42) - ramp(t, 0.475, 0.505))
            cmd = kp * (target - d.qpos[qi]) - kd * d.qvel[vi]
            cmd[2::3] += ff * np.repeat([1.0 + params[2], 1.0 - params[2]], 2)
            if profile == "flip":
                cmd = flip_cmd(d, t, params, qi, vi)
            bounds = m.actuator_ctrlrange[ui]
            speed = d.qvel[vi]
            capacity = 550.0 / np.maximum(np.abs(speed), 1.0e-6)
            cmd[(np.abs(speed) >= 30.0) & (cmd * speed > 0.0)] = 0.0
            d.ctrl[ui] = np.clip(
                cmd,
                np.maximum(-capacity, bounds[:, 0]),
                np.minimum(capacity, bounds[:, 1]),
            )
        for q, v, table, kp0, kd0, lim, pwr, vmax in drives:
            pos, vel, feed = (np.interp(t, table[0], c) for c in table[1:])
            speed = d.qvel[v]
            effort = feed + kp0 * (pos - d.qpos[q]) + kd0 * (vel - speed)
            bound = min(lim, pwr / max(1e-9, abs(speed)))
            if abs(speed) >= vmax and effort * speed > 0:
                effort = 0.0
            d.qfrc_applied[v] = np.clip(effort, -bound, bound)
        # Sample forces and positions at the same state (mj_step updates qpos last).
        mj.mj_forward(m, d)
        z = float(d.subtree_com[0, 2] - initial[2])
        touching = any(
            c.efc_address >= 0
            and (m.geom_bodyid[c.geom1] == 0 or m.geom_bodyid[c.geom2] == 0)
            for c in d.contact
        )
        if touching:
            supported = True
            if start_air is not None and clear > longest:
                longest = clear
                launch = start_air
                landed_at = t
            if airborne:
                landed = True
            start_air = None
            clear = 0.0
        elif supported:
            clear += dt
            if clear >= 0.01 and start_air is None:
                start_air = t - clear + dt
            airborne |= clear >= 0.01
        if t > 0.4 or not (leg or go):
            peak = max(peak, z)
        min_z = min(min_z, z)
        effort = d.qfrc_actuator + d.qfrc_applied
        power = effort * d.qvel
        if i < round(duration / dt):
            work += float(np.abs(power).sum()) * dt
        peak_effort = max(peak_effort, float(np.max(np.abs(effort), initial=0.0)))
        peak_power = max(peak_power, float(np.max(np.abs(power), initial=0.0)))
        if go:
            final_tilt = math.acos(float(np.clip(d.xmat[1, 8], -1.0, 1.0)))
            angle = max(angle, final_tilt)
            pitch = math.atan2(-d.xmat[1, 6], d.xmat[1, 0])
            rotation += math.remainder(pitch - pitch0, 2 * math.pi)
            pitch0 = pitch
        if profile == "pendulum":
            mj.mj_energyPos(m, d)
            mj.mj_energyVel(m, d)
            if energy0 is None:
                energy0 = d.energy.sum()
            drift = max(drift, abs(float(d.energy.sum() - energy0)))
        if record and (i % skip == 0 or i == round(duration / dt)):
            frames.append(
                [
                    round(t, 7),
                    d.xpos.tolist(),
                    d.geom_xpos.tolist(),
                    d.geom_xmat.tolist(),
                    d.subtree_com[0].tolist(),
                    int(touching),
                ]
            )
            trace.append([t, z, int(touching), work, *d.qpos, *d.qvel, *effort])
        if i < round(duration / dt):
            mj.mj_step(m, d)
            if (
                d.time < t
                or not np.isfinite(d.qpos).all()
                or any(w.number for w in d.warning)
            ):
                raise RuntimeError(
                    "Unstable dynamics or solver warning; reduce time step"
                )
    if clear > longest and start_air is not None:
        longest = clear
        launch = start_air
        landed_at = None
        landed = False
    rest = float(np.linalg.norm(d.qvel))
    score = (
        (peak if peak > -np.inf else z) - 0.00015 * work - 0.008 * rest - 0.25 * angle
    )
    if not landed:
        score -= 0.5
    if go and (angle > 0.8 or z < -0.07):
        score -= 1.0
    metrics = {
        "peakRise": peak if peak > -np.inf else z,
        "flight": longest,
        "landing": landed,
        "takeoff": launch,
        "touchdown": landed_at,
        "finalVelocityNorm": rest,
        "peakEffort": peak_effort,
        "maxPower": peak_power,
        "absWork": work,
        "tilt": angle,
        "finalTilt": final_tilt,
        "pitchTurns": rotation / (2 * math.pi),
        "score": score,
        "minRise": min_z,
        "energyDrift": drift,
        "finalRise": z,
    }
    return metrics, frames, trace


def optimize(model, spec, budget):
    """Bounded central differences of the complete feedback rollout.
    A filter accepts only feasible improvements, including after contact switches.
    """
    go = spec["profile"] == "go2"
    if not go and spec["model"] != "hopper":
        raise ValueError("Optimization requires the spring leg or Go2 controller")
    # Go2: push torque, extension duration, front/rear allocation.
    # Spring leg: stroke, extension duration, physical parallel spring stiffness.
    lo, hi = (
        np.array([[5.0, 0.108, 0.15], [20.0, 0.16, 0.98]])
        if go
        else np.array([[0.03, 0.04, 130.0], [0.125, 0.11, 790.0]])
    )
    base = np.asarray(spec["parameters"], float)
    if base.shape != (3,) or np.any(base < lo) or np.any(base > hi):
        raise ValueError("Initial parameters are outside the optimization bounds")
    cache = {}

    def evaluate(u):
        point = lo + (hi - lo) * np.clip(u, 0, 1)
        key = tuple(point)
        if key not in cache:
            val = simulate(model, spec, point)[0]
            if not val["landing"] or val["finalVelocityNorm"] > 0.5:
                val["score"] -= 1.0
            cache[key] = val
        return cache[key]

    x = (base - lo) / (hi - lo)
    history = []
    step = 0.18
    for k in range(budget + 1):
        result = evaluate(x)
        history.append(
            dict(iteration=k, parameters=(lo + (hi - lo) * x).tolist(), **result)
        )
        print(
            f"Iteration {k}   peak {result['peakRise']:.4f} m    score {result['score']:.5f}",
            flush=True,
        )
        if k == budget:
            break
        # Differentiate in scaled design coordinates, using one-sided differences at bounds.
        grad = np.empty(3)
        neighbors = []
        for j, v in enumerate(np.eye(3) * 0.008):
            plus = np.clip(x + v, 0, 1)
            minus = np.clip(x - v, 0, 1)
            grad[j] = (evaluate(plus)["score"] - evaluate(minus)["score"]) / (
                plus[j] - minus[j]
            )
            neighbors.extend([plus, minus])
        history[-1]["scaledGradient"] = grad.tolist()
        direction = grad / max(np.linalg.norm(grad), 1.0e-12)
        candidates = [np.clip(x + step * s * direction, 0, 1) for s in (1.0, 0.4)]
        # A coordinate poll handles nonsmooth changes of the active contact set.
        next_x = max([x, *neighbors, *candidates], key=lambda u: evaluate(u)["score"])
        if np.array_equal(next_x, x):
            step *= 0.4
            if step < 0.002:
                break
        x = next_x
    return (lo + (hi - lo) * x).tolist(), history


def run(spec, out):
    out = Path(out)
    if out.exists() and any(out.iterdir()):
        raise ValueError("Select an empty results folder")
    out.mkdir(parents=True, exist_ok=True)
    spec = dict(spec)
    if spec.get("model") == "hopper":
        spec.update(profile="hopper")
    elif spec.get("model") == "pendulum":
        spec.update(profile="pendulum")
    model = get_model(spec)
    profile = spec.get("profile", "passive")
    if profile not in ("passive", "pendulum", "go2", "hopper", "flip"):
        raise ValueError("Unknown controller")
    params = spec.setdefault(
        "parameters",
        FLIP
        if profile == "flip"
        else [12.0, 0.14, 0.90]
        if profile == "go2"
        else [0.08, 0.065, 360.0],
    )
    if (
        len(params) != (10 if profile == "flip" else 3)
        or not np.isfinite(params).all()
        or params[1] <= 0.0
    ):
        raise ValueError("Invalid parameters")
    if profile == "flip" and min(params[3], params[4], params[8]) <= 0:
        raise ValueError("Drive times must be positive")
    if profile == "hopper" and (params[2] < 0 or abs(params[0]) > 0.15):
        raise ValueError("Invalid stiffness or leg stroke")
    history = []
    steps = int(spec.get("iterations", 0))
    if not 0 <= steps <= 32:
        raise ValueError("Iterations must be 0 to 32")
    if steps:
        params, history = optimize(model, spec, steps)
    met, frames, trace = simulate(model, spec, params, True)
    if profile in ("go2", "hopper", "flip") and (
        not met["landing"]
        or met["finalVelocityNorm"] > 0.5
        or met["finalRise"] < -0.07
        or met["finalTilt"] > 0.25
        or (profile == "flip" and abs(met["pitchTurns"] + 1) > 0.08)
    ):
        print("Warning: landing, pitch or settling check failed", flush=True)
    geometry = []
    for j in range(model.ngeom):
        model.geom(j)
        geometry.append(
            [
                int(model.geom_type[j]),
                model.geom_size[j].tolist(),
                int(model.geom_bodyid[j]),
                float(model.geom_rbound[j]),
            ]
        )
    result = {
        "metrics": met,
        "parameters": params,
        "iterations": history,
        "bodyNames": [model.body(i).name for i in range(model.nbody)],
        "qpos": {
            model.joint(i).name or str(i): int(model.jnt_qposadr[i])
            for i in range(model.njnt)
        },
        "qvel": {
            model.joint(i).name or str(i): int(model.jnt_dofadr[i])
            for i in range(model.njnt)
        },
    }

    def encode(data):
        return json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2)

    (out / "input.json").write_text(encode(spec), encoding="utf8")
    (out / "result.json").write_text(encode(result), encoding="utf8")
    (out / "replay.json").write_text(
        encode(dict(spec, parameters=params, iterations=0)), encoding="utf8"
    )
    with (out / "history.csv").open("w", newline="", encoding="utf8") as f:
        w = csv.writer(f)
        w.writerow(
            ["time_s", "com_dz_m", "world_contact", "absolute_work_J"]
            + [f"q{j}" for j in range(model.nq)]
            + [f"v{j}" for j in range(model.nv)]
            + [f"effort{j}" for j in range(model.nv)]
        )
        w.writerows(trace)
    data = {
        "frames": frames,
        "geoms": geometry,
        "parents": model.body_parentid.tolist(),
        "metrics": met,
        "history": history,
        "en": bool(spec.get("en", False)),
        "profile": profile,
    }
    html = (HERE / "viewer.html").read_text(encoding="utf8")
    (out / "index.html").write_text(
        html.replace(
            "__PAYLOAD__", json.dumps(data, allow_nan=False).replace("<", "\\u003c")
        ),
        encoding="utf8",
    )
    print(
        f"Peak rise {met['peakRise']:.4f} m   Flight {met['flight']:.3f} s   "
        f"Absolute work {met['absWork']:.2f} J",
        flush=True,
    )
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    try:
        run(json.loads(args.config.read_text(encoding="utf-8-sig")), args.output)
    except (ValueError, OSError, KeyError, TypeError, IndexError, RuntimeError) as err:
        print(str(err), file=sys.stderr, flush=True)
        sys.exit(1)
