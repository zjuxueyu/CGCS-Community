"""Integration tests for the compiled CGCS Lagrangian dynamics solver.

This test driver uses only the standard library. The application has no Python
runtime dependency. Set CGCS_GO2_XML to exercise the optional model.
"""
import csv
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
EXE = Path(os.environ.get("CGCS_EXE", ROOT / "build/Release/cgcs.exe"))
LOCAL = ROOT / "build/robot-models/go2.xml"
GO2 = os.environ.get("CGCS_GO2_XML", str(LOCAL) if LOCAL.is_file() else None)


class Tests(unittest.TestCase):
    def solve(self, spec, invalid=False):
        with tempfile.TemporaryDirectory() as name:
            config, dest = Path(name) / "input.json", Path(name) / "output"
            config.write_text(json.dumps(spec), encoding="utf8")
            env = dict(os.environ)
            # No workers, environment paths or Python packages from the dev PC.
            env["PATH"] = os.pathsep.join(
                (str(EXE.parent), str(Path(os.environ["SystemRoot"]) / "System32"))
            )
            p = subprocess.run(
                [EXE, "--robot-dynamics", config, dest], cwd=name, env=env,
                timeout=150, capture_output=True,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            )
            if invalid:
                self.assertEqual(p.returncode, 2, p.stderr)
                self.assertFalse(dest.exists())
                return
            self.assertEqual(p.returncode, 0, p.stderr)
            result = json.loads((dest / "result.json").read_text(encoding="utf8"))
            self.assertEqual(result["engine"], "CGCS.LagrangeAD")
            data = json.loads((dest / "frames.json").read_text(encoding="utf8"))
            self.assertEqual(data["metrics"], result["metrics"])
            self.assertGreater(len(data["frames"]), 1)
            page = (dest / "index.html").read_text(encoding="utf8")
            self.assertNotIn("__PAYLOAD__", page)
            with (dest / "history.csv").open(encoding="utf8") as f:
                trace = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(f)]
            replay = json.loads((dest / "replay.json").read_text(encoding="utf8"))
            return result, trace, replay

    def test_servo_and_floating_root(self):
        spec = {
            "model": str(ROOT / "tools/robotics/lever.urdf"), "duration": 0.7,
            "servos": {"hinge": {"kp": 42, "kd": 2, "limit": 6,
                                 "power": 20, "speed": 12,
                                 "points": [[0, 0, 0, 0], [0.15, -0.5, 0, 0]]}},
        }
        result, tr, _ = self.solve(spec)
        self.assertEqual(result["dof"], 1)
        self.assertLess(tr[-1]["q0"], -0.38)
        self.assertLessEqual(result["metrics"]["peakEffort"], 6)
        self.assertLessEqual(result["metrics"]["maxPower"], 20 + 1e-8)
        # An internal torque moves the two links but must not propel the COM.
        spec.update(floating=True, floor=False)
        result, tr, _ = self.solve(spec)
        self.assertEqual(result["dof"], 7)
        for row in tr:
            self.assertAlmostEqual(row["com_dz_m"], -4.905 * row["time_s"]**2, places=9)
            self.assertAlmostEqual(row["com_x"], tr[0]["com_x"], places=9)
        spec["servos"]["hinge"]["points"][1][0] = 0
        self.solve(spec, invalid=True)

    def test_free_rotor_across_vertical(self):
        # Constant spin through 2*pi about a principal axis. No Euler chart.
        with tempfile.TemporaryDirectory() as d:
            file = Path(d) / "free.urdf"
            file.write_text('<robot name="test"><link name="box"><inertial>'
                            '<mass value="2"/><inertia ixx=".21" iyy=".3" izz=".35"/>'
                            '</inertial></link></robot>', encoding="utf8")
            spec = dict(model=str(file), floating=True, floor=False, gravity=0,
                        duration=1, qvel=[0, 0, 0, 0, 2 * math.pi, 0])
            result, tr, _ = self.solve(spec)
            self.assertAlmostEqual(result["metrics"]["pitchTurns"], 1., places=9)
            for row in tr:
                self.assertAlmostEqual(row["kinetic"], .15 * (2 * math.pi)**2, places=9)
                self.assertAlmostEqual(sum(row[f"q{i}"]**2 for i in range(3, 7)), 1, places=10)
            # Non-principal spin, Euler's rigid body equation at the first step.
            spec.update(duration=.01, dt=.0001, qvel=[0, 0, 0, 1, 2, 3])
            result, tr, _ = self.solve(spec)
            self.assertAlmostEqual((tr[-1]["v3"] - 1) / .01, (.3 - .35)*6/.21, delta=.03)

    def test_substep_replay(self):
        base = dict(model="hopper", profile="hopper", duration=.92, dt=.002)
        split, _, replay = self.solve(dict(base, maxInternalStep=.0005))
        fine, _, _ = self.solve(dict(base, dt=.0005))
        self.assertEqual(split["dt"], .002)
        self.assertEqual(split["substeps"], 4)
        self.assertEqual(split["internalStepCount"], 1840)
        self.assertEqual(split["internalStep"], .0005)
        self.assertEqual(split["metrics"], fine["metrics"])
        again, _, _ = self.solve(replay)
        self.assertEqual(split["metrics"], again["metrics"])
        self.solve(dict(base, maxInternalStep=-.0001), invalid=True)
        self.solve(dict(base, duration=10, maxInternalStep=.00001), invalid=True)

    def test_self_collision_and_stops(self):
        # Prismatic tip against the base. Collision points on the adjacent
        # guide must be filtered, even across the fixed tip extension.
        with tempfile.TemporaryDirectory() as d:
            model = Path(d) / "slider.urdf"
            inertia = ('<inertial><mass value="1"/><inertia ixx=".01" iyy=".01" '
                       'izz=".01"/></inertial>')
            shape = '<collision><geometry><sphere radius=".1"/></geometry></collision>'
            model.write_text(
                f'<robot name="stop"><link name="base">{inertia}{shape}</link>'
                f'<link name="guide">{inertia}{shape}</link><link name="end">{inertia}</link>'
                f'<link name="tip">{shape}</link>'
                '<joint name="side" type="prismatic"><parent link="base"/><child link="guide"/>'
                '<axis xyz="0 1 0"/></joint>'
                '<joint name="push" type="prismatic"><parent link="guide"/><child link="end"/>'
                '<axis xyz="1 0 0"/><origin xyz=".19 0 0"/>'
                '<limit lower="-.2" upper=".1" effort="10" velocity="3"/></joint>'
                '<joint name="mount" type="fixed"><parent link="end"/><child link="tip"/></joint>'
                '</robot>', encoding="utf8")
            spec = dict(model=str(model), duration=.08, gravity=0, floor=False)
            off, _, _ = self.solve(spec)
            on, tr, _ = self.solve(dict(spec, selfCollision=True))
            self.assertEqual(off["metrics"]["lastPosition"], [0, 0])
            self.assertAlmostEqual(on["metrics"]["maxSelfPenetration"], .01, places=7)
            self.assertGreater(on["metrics"]["selfContactTime"], 0.)
            self.assertAlmostEqual(on["metrics"]["groundImpulse"], 0.)
            self.assertGreater(on["metrics"]["lastPosition"][1], 0.)
            self.assertEqual(on["jointTypes"]["push"], "prismatic")
            self.assertLess(on["metrics"]["limitViolation"], 1.e-8)
            self.assertEqual(tr[0]["self_contacts"], 1)
            self.assertFalse(any(r["world_contact"] for r in tr))
            spec.update(qpos=[0, .09], qvel=[0, 2.5])
            stopped, _, _ = self.solve(spec)
            self.assertAlmostEqual(stopped["metrics"]["lastPosition"][1], .1, places=8)

    def check_bundled_motion(self, name, dof, feet, min_rise, min_flight, turns):
        # Always test the shipped JSON before changing its integration grid.
        # These examples run without the optional vendor model.
        folder = ROOT / "tools/robotics"
        spec = json.loads((folder / f"{name}.json").read_text(encoding="utf8"))
        spec["model"] = str(folder / spec["model"])
        default, samples, _ = self.solve(spec)
        self.assertEqual(default["dof"], dof)
        self.assertTrue(default["closedLoop"])
        self.assertTrue(default["selfCollision"])
        self.assertEqual(default["base"], "floating_SO3")

        # An outer 2 ms step with four internal steps must reproduce direct
        # 0.5 ms integration, including all 10 ms samples and contact events.
        split, trace, replay = self.solve(dict(spec, dt=.002, maxInternalStep=.0005))
        if default["dt"] == .0005 and default["substeps"] == 1:
            fine, reference = default, samples
        else:
            fine, reference, _ = self.solve(dict(spec, dt=.0005, maxInternalStep=0.))
        self.assertEqual(replay["dt"], .002)
        self.assertEqual(replay["maxInternalStep"], .0005)
        self.assertEqual(split["substeps"], 4)
        self.assertEqual(split["internalStep"], .0005)
        self.assertEqual(split["internalStepCount"], fine["internalStepCount"])
        self.assertEqual(split["metrics"], fine["metrics"])
        self.assertEqual(trace, reference)

        # A change in the actual step can alter impact peaks. Check jump
        # height, continuous flight and touchdown stability independently.
        for key, tolerance in (("peakRise", .01), ("flight", .01)):
            self.assertAlmostEqual(default["metrics"][key], fine["metrics"][key], delta=tolerance)
        for result, rows in ((default, samples), (split, trace)):
            met = result["metrics"]
            self.assertTrue(met["stableLanding"])
            self.assertGreaterEqual(met["stableSupportTime"], .15)
            self.assertLess(met["finalTilt"], .08)
            self.assertLess(met["finalVelocityNorm"], .5)
            self.assertEqual(met["nonFootContactTime"], 0.)
            self.assertLess(met["maxSelfPenetration"], .001)
            self.assertLess(met["limitViolation"], 1.e-5)
            self.assertEqual(met["contactIterationLimitSteps"], 0)
            self.assertEqual(len(met["feet"]), feet)
            self.assertGreater(met["peakRise"], min_rise)
            self.assertGreater(met["flight"], min_flight)
            self.assertGreater(met["peakFootClearance"], .01)
            self.assertAlmostEqual(met["pitchTurns"], turns, delta=.02)
            if turns == -1:
                self.assertTrue(-.9 < met["airPitchTurns"] < -.6)
            else:
                self.assertLess(abs(met["airPitchTurns"]), .1)
            self.assertTrue(all(row[f"effort{i}"] == 0. for row in rows for i in range(6)))
            airborne = [row for row in rows if met["takeoff"] < row["time_s"] < met["touchdown"]]
            self.assertGreater(len(airborne), 15)
            self.assertTrue(all(row["foot_contacts"] == row["ground_N"] == 0. for row in airborne))

    def test_bundled_biped(self):
        self.check_bundled_motion("Biped", 12, 2, .03, .18, 0)

    def test_bundled_humanoid(self):
        self.check_bundled_motion("Humanoid", 18, 2, .03, .18, 0)

    def test_bundled_quadruped(self):
        self.check_bundled_motion("Quadruped", 18, 4, .2, .35, 0)

    def test_bundled_quadruped_flip(self):
        self.check_bundled_motion("QuadrupedFlip", 18, 4, .6, .6, -1)

    def test_quadruped_landing_under_load(self):
        # Point mass at the nominal trunk COM, leaving the inertia tensor
        # about that COM unchanged. Use the same controller in every run.
        folder = ROOT / "tools/robotics"
        spec = json.loads((folder / "QuadrupedFlip.json").read_text(encoding="utf8"))
        with tempfile.TemporaryDirectory() as tmp:
            tree = ET.parse(folder / spec["model"])
            mass = tree.find("./link[@name='trunk']/inertial/mass")
            nominal = float(mass.get("value"))
            spec["model"] = str(Path(tmp) / "robot.urdf")
            for payload in (0., .25, .5):
                mass.set("value", str(nominal + payload))
                tree.write(spec["model"])
                for mu in (.35, .4, .45, .7):
                    with self.subTest(payload=payload, friction=mu):
                        summary, _, _ = self.solve(dict(spec, friction=mu))
                        metrics = summary["metrics"]
                        self.assertTrue(metrics["stableLanding"])
                        self.assertEqual(metrics["nonFootContactTime"], 0.)
                        self.assertEqual(metrics["contactIterationLimitSteps"], 0)
                        self.assertAlmostEqual(metrics["pitchTurns"], -1., delta=.02)

    def test_biped_feedback(self):
        base = ROOT / "tools/robotics"
        spec = json.loads((base / "Biped.json").read_text(encoding="utf8"))
        spec.update(model=str(base / "Biped.urdf"), closedLoop=True, selfCollision=True)
        result, tr, _ = self.solve(spec)
        met = result["metrics"]
        self.assertEqual(result["parameters"], [1, 1, 1])
        self.assertTrue(met["stableLanding"])
        self.assertGreater(met["flight"], .15)
        self.assertGreater(met["peakFootClearance"], .01)
        self.assertEqual(len(met["feet"]), 2)
        self.assertAlmostEqual(met["absWork"], met["positiveWork"]-met["negativeWork"], places=8)
        self.assertEqual([p["phase"] for p in met["phaseTransitions"]], [1, 2, 3, 4, 5])
        self.assertTrue(all(row[f"effort{i}"] == 0. for row in tr for i in range(6)))
        self.assertTrue(all(row["ground_N"] == 0. for row in tr
                            if met["takeoff"] < row["time_s"] < met["touchdown"]))
        self.assertGreater(met["groundImpulse"], 0.)
        self.assertGreaterEqual(met["preProjectionMomentumError"], met["angularMomentumError"])

    def test_sole_regularization(self):
        folder = ROOT / "tools/robotics"
        spec = json.loads((folder / "Biped.json").read_text(encoding="utf8"))
        spec.update(model=str(folder / "Biped.urdf"), closedLoop=True, selfCollision=True,
                    contactIterations=180, impulseTolerance=1.e-6, dt=.0005)
        original, _, _ = self.solve(dict(spec, footTangentialCompliance=0.))
        regularized, _, _ = self.solve(dict(spec, footTangentialCompliance=.05))
        a, b = original["metrics"], regularized["metrics"]
        self.assertLess(b["contactIterationLimitSteps"], a["contactIterationLimitSteps"])
        self.assertLessEqual(b["maxImpulseDelta"], 1.e-6)
        self.assertLess(abs(a["peakRise"] - b["peakRise"]), .0001)
        self.assertLess(abs(a["flight"] - b["flight"]), .002)
        self.assertLess(abs(a["maxFootSlip"] - b["maxFootSlip"]), .001)
        self.assertTrue(b["stableLanding"])

    def test_invalid(self):
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder) / "asset.xml"
            p.write_text('<mujoco><include file="../model.xml"/></mujoco>')
            self.solve(dict(model=str(p)), invalid=True)
        self.solve(dict(model="hopper", profile="go2"), invalid=True)
        self.solve(dict(model="hopper", profile="hopper", dt=-.1), invalid=True)
        self.solve(dict(model="hopper", profile="hopper", selfCollision="yes"), invalid=True)
        self.solve(dict(model="hopper", profile="hopper", footLinks=["typo"]), invalid=True)
        self.solve(dict(model="hopper", profile="hopper", contactIterations=0), invalid=True)
        self.solve(dict(model="hopper", profile="hopper", impulseTolerance=-1), invalid=True)
        self.solve(dict(model="hopper", profile="hopper", footTangentialCompliance=-1), invalid=True)

    def test_double_pendulum(self):
        result, _, _ = self.solve(dict(model="pendulum", profile="pendulum"))
        self.assertLess(result["metrics"]["energyDrift"], 1.e-6)

    def test_hopper(self):
        result, _, spec = self.solve(dict(model="hopper", profile="hopper", iterations=2))
        self.assertTrue(result["metrics"]["landing"])
        self.assertGreater(result["metrics"]["flight"], .2)
        self.assertGreater(result["iterations"][-1]["score"], result["iterations"][0]["score"])
        again, _, _ = self.solve(spec)
        self.assertEqual(again["metrics"], result["metrics"])

    @unittest.skipUnless(GO2, "Set CGCS_GO2_XML to the Go2 XML file")
    def test_go2_contact_feedback(self):
        # The open-loop timing was tuned on mu=.4. Use the same servo and
        # contact limits on a more slippery floor to isolate feedback.
        spec = dict(model=GO2, profile="flip", duration=2.2, dt=.001,
                    friction=.35, selfCollision=True)
        baseline, _, _ = self.solve(spec)
        improved, trace, _ = self.solve(dict(spec, closedLoop=True))
        old, met = baseline["metrics"], improved["metrics"]
        self.assertLess(met["nonFootContactTime"], old["nonFootContactTime"])
        self.assertTrue(met["stableLanding"])
        self.assertAlmostEqual(met["pitchTurns"], -1., delta=.02)
        self.assertTrue(-.9 < met["airPitchTurns"] < -.6)
        self.assertEqual(len(met["feet"]), 4)
        self.assertLessEqual(met["maxPower"], 550.001)
        self.assertLess(met["maxSelfPenetration"], .001)
        self.assertGreater(met["stableSupportTime"], .15)
        self.assertAlmostEqual(met["groundImpulse"],
                               sum(x["normalImpulse"] for x in met["feet"].values()), places=7)
        self.assertTrue(all(r[f"effort{i}"] == 0. for r in trace for i in range(6)))
        self.assertTrue(all(r["ground_N"] == 0. for r in trace
                            if met["takeoff"] < r["time_s"] < met["touchdown"]))

    @unittest.skipUnless(GO2, "Set CGCS_GO2_XML to the Go2 XML file")
    def test_go2(self):
        for profile in ("go2", "flip"):
            heights = []
            for dt in (.002, .001, .0005):
                result, trace, _ = self.solve(dict(model=GO2, profile=profile, duration=2.2, dt=dt))
                self.assertEqual(result["dof"], 18)
                met = result["metrics"]
                heights.append(met["peakRise"])
                print(profile, dt, met["peakRise"], met["flight"], met["pitchTurns"], flush=True)
                self.assertTrue(met["landing"])
                self.assertEqual(met["nonFootContactTime"], 0)
                self.assertLess(met["limitViolation"], 1e-6)
                self.assertLess(met["finalTilt"], .08)
                self.assertLess(met["finalVelocityNorm"], .5)
                self.assertAlmostEqual(met["pitchTurns"], -1. if profile == "flip" else 0., delta=.02)
                self.assertGreater(met["flight"], .32)
                self.assertLessEqual(met["peakEffort"], 45.431)
                self.assertLessEqual(met["maxPower"], 550.001)
                self.assertLess(met["ballisticError"], 1.e-9)
                self.assertLess(met["centroidError"], 1.e-10)
                self.assertLess(met["angularMomentumError"], 1.e-9)
                air = [r for r in trace if met["takeoff"] < r["time_s"] < met["touchdown"]]
                self.assertGreater(len(air), 30)
                for r in air:
                    self.assertEqual(r["ground_N"], 0.)
                    for axis in ("Lx", "Ly", "Lz"):
                        self.assertAlmostEqual(r[axis], air[0][axis], places=9)
                    for i in range(6):
                        self.assertEqual(r[f"effort{i}"], 0.)
                    t = r["time_s"] - air[0]["time_s"]
                    expected = air[0]["com_z"] + air[0]["vz"] * t - 4.905 * t*t
                    self.assertAlmostEqual(r["com_z"], expected, places=8)
            self.assertLess(max(heights)-min(heights), .012)


if __name__ == "__main__":
    unittest.main()
