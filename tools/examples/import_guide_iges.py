"""Tessellate the 1010 upper and 1215 lower housings for GuideAssemblyGeometry.

python tools/examples/import_guide_iges.py path/to/drawings --out path/to/meshes

This is an offline example conversion using Gmsh 4.15.2. It reads the two original
files without modifying either of them. Compiled CGCS projects embed both meshes.
"""

import argparse
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

MESH_OPTIONS = """
SetFactory("OpenCASCADE");
Merge "part.igs";
Mesh.MeshSizeMax=8.0;
Mesh.MeshSizeMin=0.15;
Mesh.MeshSizeFromCurvature=36;
Mesh.MeshSizeExtendFromBoundary=0;
Mesh.Algorithm=6;
Mesh.MshFileVersion=2.2;
"""


def mesh(path, moving):
    records = path.read_text(encoding="ascii").splitlines()
    start = records.index("$Nodes") + 2
    vertices = []
    indices = {}
    for row in records[start:start + int(records[start - 1])]:
        key, x, y, z = row.split()
        indices[int(key)] = len(vertices)
        vertices.append([round(float(c), 10) for c in (x, y, z)])
    start = records.index("$Elements") + 2
    faces = []
    for row in records[start:start + int(records[start - 1])]:
        data = list(map(int, row.split()))
        if data[1] == 2:
            faces.append([indices[node] for node in data[-3:]])
    sizes = [max(axis) - min(axis) for axis in zip(*vertices)]
    thickness = 28 if moving else 30
    if not faces or len(sizes) != 3 or max(abs(a-b) for a, b in zip(sizes, (75, 300, thickness))) > 1.e-3:
        raise ValueError(f"Expected a 75 × 300 × {thickness} mm housing")
    edges = Counter((a,b) for f in faces for a,b in zip(f, f[1:] + f[:1]))
    if any(a == b or n != 1 or edges[b,a] != 1 for (a,b),n in edges.items()):
        raise ValueError("Non-manifold mesh or inconsistent normals")
    origin = vertices[0]
    volume = 0.
    for f in faces:
        (a,b,c),(d,e,g),(h,i,j) = [[u-v for u,v in zip(vertices[k], origin)] for k in f]
        volume += (a*(e*j-g*i) - b*(d*j-g*h) + c*(d*i-e*h))/6.
    if abs(abs(volume) - (236936. if moving else 255910.)) > 100.:
        raise ValueError("Unexpected volume for this housing")
    if volume < 0:
        faces = [list(reversed(t)) for t in faces]
    print(f"{len(vertices)} vertices, {len(faces)} triangles, {abs(volume):.5f} mm³")
    return {"vertices":vertices, "triangles":faces}


def convert(gmsh, path, target):
    records = path.read_bytes().splitlines()
    if not records or not all(len(record) == 80 for record in records):
        raise ValueError("Expected fixed-width 80-byte IGES records")
    print(f"{path.name} IGES sections D/P SHA-256", sha256(
        b"".join(r for r in records if r[72:73] in (b"D", b"P"))).hexdigest())
    with TemporaryDirectory(dir=target.parent) as scratch:
        root = Path(scratch)
        # Preserve Hollerith byte counts in the AutoCAD header. Metadata is
        # sanitized in the scratch copy only. Coordinates and units are intact.
        ascii_header = bytes.maketrans(bytes(range(128,256)), b"_"*128)
        normalized = [r.translate(ascii_header) if r[72:73] == b"G" else r for r in records]
        (root/"part.igs").write_bytes(b"\n".join(normalized) + b"\n")
        (root/"part.geo").write_text(MESH_OPTIONS, encoding="ascii")
        subprocess.run([str(gmsh), "part.geo", "-2", "-format", "msh2", "-o", "part.msh", "-v", "2"],
                       cwd=root, check=True, timeout=180,
                       creationflags=getattr(subprocess,"CREATE_NO_WINDOW",0))
        data = mesh(root/"part.msh", target.name == "top.json")
        # Exclusive creation protects pre-existing files, including any link
        # that happens to name one of the two source drawings.
        text = json.dumps(data, separators=(",", ":"), allow_nan=False)
        if target.exists() and not target.is_symlink() and target.read_bytes() == text.encode("utf8"):
            print(f"{target.name} already matches")
            return
        with target.open("x", encoding="utf8") as stream:
            stream.write(text)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    root = Path(__file__).resolve().parents[2]
    parser.add_argument("drawings", nargs="?", type=Path, default=Path.cwd(),
                        help="Folder containing the 1010 upper and 1215 lower IGES files")
    parser.add_argument("--out", required=True, type=Path, help="Destination for top.json and bottom.json")
    parser.add_argument("--gmsh", type=Path, default=root / "build/Release/tools/gmsh/gmsh.exe")
    args = parser.parse_args()
    gmsh = args.gmsh.resolve()
    if not gmsh.is_file():
        parser.error(f"No Gmsh at {gmsh}. Use --gmsh path/to/gmsh.exe")
    parts = [(args.drawings / "1010加工_上部.igs", args.out / "top.json"),
             (args.drawings / "1215下半部分结构.igs", args.out / "bottom.json")]
    for source, _ in parts:
        if not source.is_file():
            parser.error(f"Missing IGES file: {source}")
    args.out.mkdir(parents=True, exist_ok=True)
    for source, target in parts:
        try:
            convert(gmsh, source, target)
        except FileExistsError:
            parser.error(f"Refusing to overwrite {target}. Choose a different --out folder")


if __name__ == "__main__":
    main()
