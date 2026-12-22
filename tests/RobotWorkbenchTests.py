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

    def test_invalid(self):
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder) / "asset.xml"
            p.write_text('<mujoco><include file="../model.xml"/></mujoco>')
            self.solve(dict(model=str(p)), invalid=True)
        self.solve(dict(model="hopper", profile="go2"), invalid=True)
        self.solve(dict(model="hopper", profile="hopper", dt=-.1), invalid=True)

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
