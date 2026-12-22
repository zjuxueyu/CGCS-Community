"""Build a new driven-jump project from the bundled six-strut drop test."""

import argparse
import json
import struct
import zlib
from pathlib import Path


def generate(dest, squat=0.004, thrust=0.008, duration=0.010, total=1.65, repeat=2):
    root = Path(__file__).resolve().parents[1]
    base = (root / "examples/01-Robot.cgcs").read_bytes()
    model = json.loads(zlib.decompress(base[12:]))
    g = model["modellingModel"]
    assert len(g["generalizedNodes"]) == 7 and len(g["elements"]) == 25
    g["generalizedNodes"] = g["generalizedNodes"][:6]
    g["elements"] = g["elements"][:24]
    g["constraints"] = []
    g["loads"] = [x for x in g["loads"] if x["targetSubnodeId"] <= 48]
    g["solutionGuess"] = {}
    p = {s["id"]: s["localCoord"] for n in g["generalizedNodes"] for s in n["subnodes"]}
    floor = min(x[2] for x in p.values())
    for gc in (g["groundContact"], model["modellingGroundContact"]):
        gc.update(groundZ=floor, dampingRatio=0.24, stiffness=160000.0)
    model["designedModel"] = {"hasDesignModel": False}  # Rebuild from the new baseline on load.
    task = model["analysis"]["tasks"][0]
    task.update(
        name="六杆主动跳跃", hasResult=False, runtimeStatus="pending", runtimeMessage=""
    )
    for k in ("result", "dynamicResult", "staticResult", "resultStorage"):
        task.pop(k, None)
    opt = task["dynamicOptions"]
    opt.update(
        analysisType="driven",
        totalTime=total,
        timeStep=0.001,
        newmarkBeta=0.275625,
        newmarkGamma=0.55,
        dampingRatio=0.0,
        rayleighBetaK=0.0004,
        frictionMu=0.45,
        cableRuptures=[],
        outputEveryNSteps=3,
        cableDrives=[],
        robotDynamics={"tensionOnly": [e["id"] for e in g["elements"]]},
    )
    for e in g["elements"]:
        i, j = e["subnodeIds"]
        top = max(p[i][2], p[j][2]) > -0.01
        bottom = min(p[i][2], p[j][2]) < -0.19
        knots = [0.0, 0.0]
        for cycle in range(repeat):
            t = 0.15 + cycle * 0.65
            pull = -squat if bottom else 0.0
            push = -thrust if top else 0.0
            knots.extend(
                [
                    t,
                    0.0,
                    t + 0.1,
                    pull,
                    t + 0.125,
                    pull,
                    t + 0.125 + duration,
                    push,
                    t + 0.14 + duration,
                    push,
                    t + 0.225 + duration,
                    0.0,
                ]
            )
        opt["cableDrives"].append(
            {
                "elementId": e["id"],
                "startTime": 0.0,
                "duration": total,
                "deltaLength": 0.0,
                "timeDeltaTable": knots,
            }
        )
    raw = json.dumps(model, ensure_ascii=False, separators=(",", ":")).encode()
    dest.write_bytes(b"CGCSQZ1\n" + struct.pack(">I", len(raw)) + zlib.compress(raw, 6))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("destination", type=Path)
    a = ap.parse_args()
    if a.destination.exists():
        ap.error("choose a new output path")
    generate(a.destination)
