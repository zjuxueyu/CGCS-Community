"""Run using the environment containing tools/robotics/requirements.txt."""

import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/robotics"))
import robot as rb


class Tests(unittest.TestCase):
    def test_urdf(self):
        path = ROOT / "tools/robotics/lever.urdf"
        self.assertEqual(rb.load_xml(path, floating=True).nv, 7)
        m = rb.load_xml(path)
        self.assertEqual(m.nv, 1)
        config = {
            "model": str(path),
            "duration": 0.7,
            "servos": {
                "hinge": {
                    "kp": 42,
                    "kd": 2,
                    "limit": 6,
                    "power": 20,
                    "speed": 12,
                    "points": [[0, 0, 0, 0], [0.15, -0.5, 0, 0]],
                }
            },
        }
        met, _, tr = rb.simulate(m, config, [], True)
        self.assertLess(tr[-1][4], -0.38)
        self.assertLessEqual(met["peakEffort"], 6.0)
        self.assertLessEqual(met["maxPower"], 20.0 + 1e-8)
        config["servos"]["hinge"]["points"][1][0] = 0
        with self.assertRaises(ValueError):
            rb.control_table(m, config)

    def test_invalid(self):
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder) / "asset.xml"
            p.write_text('<mujoco><include file="../model.xml"/></mujoco>')
            with self.assertRaises(ValueError):
                rb.load_xml(p)

    def test_double_pendulum(self):
        spec = {"model": "pendulum", "profile": "pendulum"}
        result = rb.simulate(rb.get_model(spec), spec, [])[0]
        self.assertLess(result["energyDrift"], 1e-6)
        self.assertEqual(result["flight"], 0.0)

    def test_hopper(self):
        spec = {"model": "hopper", "iterations": 2}
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder)
            result = rb.run(spec, out)
            self.assertTrue(result["metrics"]["landing"])
            self.assertGreater(result["metrics"]["flight"], 0.2)
            self.assertGreater(
                result["metrics"]["score"], result["iterations"][0]["score"]
            )
            self.assertNotEqual(result["parameters"][2], 360)
            self.assertNotIn(
                "__PAYLOAD__", (out / "index.html").read_text(encoding="utf8")
            )
            replay = json.loads((out / "replay.json").read_text(encoding="utf8"))
            again = rb.simulate(rb.get_model(replay), replay, replay["parameters"])[0]
            self.assertAlmostEqual(again["peakRise"], result["metrics"]["peakRise"])

    @unittest.skipUnless(
        os.environ.get("CGCS_GO2_XML"), "Set CGCS_GO2_XML to the official Go2 XML"
    )
    def test_go2(self):
        spec = {"model": os.environ["CGCS_GO2_XML"], "duration": 2.2}
        m = rb.get_model(spec)
        self.assertEqual(m.nu, 12)
        for mode, params in (("go2", [12.0, 0.14, 0.90]), ("flip", rb.FLIP)):
            spec["profile"] = mode
            for dt in (0.002, 0.001, 0.0005):
                spec["dt"] = dt
                met = rb.simulate(m, spec, params)[0]
                print(
                    mode,
                    dt,
                    "peak",
                    met["peakRise"],
                    "flight",
                    met["flight"],
                    "pitch turns",
                    met["pitchTurns"],
                    "end tilt",
                    met["finalTilt"],
                )
                self.assertTrue(met["landing"])
                self.assertLess(met["finalTilt"], 0.2)
                self.assertLess(met["finalVelocityNorm"], 0.5)
                self.assertAlmostEqual(
                    met["pitchTurns"], -1.0 if mode == "flip" else 0.0, delta=0.05
                )
                self.assertGreater(met["flight"], 0.32)
                self.assertLessEqual(met["peakEffort"], 45.431)
                self.assertLessEqual(met["maxPower"], 550.001)


if __name__ == "__main__":
    unittest.main()
