"""Verify saved numerical results without launching Qt or re-solving the examples."""
import json
import math
from pathlib import Path
import zlib

root = Path(__file__).resolve().parents[1]


def read(name):
    data = (root / "examples" / name).read_bytes()
    assert data.startswith(b"CGCSQZ1\n")
    text = zlib.decompress(data[12:])
    assert len(text) == int.from_bytes(data[8:12], "big")
    return json.loads(text)


def main():
    robot = read("01-Robot.cgcs")
    ground = robot["modellingModel"]["groundContact"]
    task = robot["analysis"]["tasks"][0]
    frames = task["staticResult"]["steps"]
    times = task["staticResult"]["responseXAxisValues"]
    assert task["dynamicResult"]["completed"] and len(frames) == len(times) == 501
    assert task["dynamicResult"]["triggeredRuptures"] == [{"elementId": 25, "ruptureTime": 0.5}]
    assert ground["enabled"] and times[-1] == 5
    first = next(t for t, frame in zip(times, frames)
                 if min(p[3] for p in frame["compactFrame"]["solvedSubnodeCoords"]) <= ground["groundZ"])
    assert abs(first - 0.79) < 1e-8
    print(f"Robot: {len(frames)} frames, first recorded contact at {first:.2f} s")

    frame = read("02-Frame.cgcs")
    initial = {s["id"]: s["localCoord"] for node in frame["modellingModel"]["generalizedNodes"]
               for s in node["subnodes"]}
    solved = frame["analysis"]["tasks"][0]["result"]["solvedSubnodeCoords"]
    assert {p[0] for p in solved} == set(initial)
    peak, node = max((math.dist(initial[i], coord) * 1000, i) for i, *coord in solved)
    assert node == 54 and abs(peak - 42.96259) < 0.001
    print(f"Frame: peak {peak:.5f} mm at node {node}")

    canopy = read("03-Membrane.cgcs")
    result = canopy["parameterDesign"]["tasks"][1]["formFindingResult"]
    tables = result["tables"]
    thickness = {e["id"]: e["thickness"] for e in canopy["modellingModel"]["elements"] if e["family"] == "membrane"}
    forces = dict(zip(tables["modelElementIds"], result["elementForces"], strict=True))
    stress = [forces[i] / thickness[i] / 1e6 for i in tables["membraneElementIds"]]
    assert len(stress) == 1674 and all(abs(s - 2) < 1e-7 for s in stress)
    print(f"Canopy: {len(stress)} membranes, {min(stress):.9f} to {max(stress):.9f} MPa")


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Checks require assertions enabled")
    main()
