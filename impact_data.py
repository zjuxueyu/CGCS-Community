"""Pair native CGCS drop-test renders with the corresponding saved responses."""
import hashlib
import json
from pathlib import Path
import zlib

ROOT = Path(__file__).resolve().parent
# The two cameras were rendered for these exact saved frames.
PROJECT_SHA256 = "713cc1995a5f121d2af29b9df13d432914e239a2fa6c5df4f3aac1a8f2bfe964"


def extract(path):
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != PROJECT_SHA256:
        raise ValueError("Re-render the drop views for this project before repacking")
    job = json.loads(zlib.decompress(data[12:]))["analysis"]["tasks"][0]
    series = job["staticResult"]
    frames = []
    for t, step in zip(series["responseXAxisValues"], series["steps"], strict=True):
        frame = step["compactFrame"]
        z = {i: height for i, x, y, height in frame["solvedSubnodeCoords"]}
        if not frames:
            start = z[33]
        frames.append({
            "ms": round(t * 1000),
            "force": round(frame["elementForces"][0], 6),
            "drop": round((start - z[33]) * 1000, 6),
            # Exclude the roller/guide contacts. Bodies 2 and 6 are the
            # carriage and hammer. Output is sampled every 25 steps.
            "hit": any(row[0] == 1 and set(row[1:3]) == {2, 6} for row in frame["frameForces"]),
        })
    if [f["ms"] for f in frames] != list(range(0, 1551, 25)) or not any(f["hit"] for f in frames):
        raise ValueError("Incomplete drop time history")
    return frames


def build():
    frames = extract(ROOT / "projects" / "Drop-510_200.cgcs")
    for i in range(0, len(frames), 3):
        sheet = ROOT / "media" / f"impact-{i // 3}.webp"
        if not sheet.is_file():
            raise FileNotFoundError(sheet)
    payload = json.dumps(frames, separators=(",", ":"), allow_nan=False)
    (ROOT / "impact-data.js").write_bytes(("const impactData=" + payload + ";\n").encode())


if __name__ == "__main__":
    build()
