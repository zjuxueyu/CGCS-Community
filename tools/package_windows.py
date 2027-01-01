"""Build a user-local Windows installer and portable ZIP from a clean Release tree."""
from pathlib import Path
import argparse
import hashlib
import json
import math
import os
import re
import shutil
import subprocess
import tempfile
import zipfile
from prepare_gmsh import DIGESTS, EXE_SHA, SOURCE

root = Path(__file__).resolve().parents[1]
binary = root / "build/Release"
reader = root / "build/import-reader-dist/cgcs_document_reader"
version = json.loads((root / "vcpkg.json").read_text())["version-string"]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def files(crt):
    inventory = {}

    def add(file, name=None):
        if not file.is_file() or file.is_symlink():
            raise ValueError(str(file))
        name = name or file.name
        if name in inventory or any(x in name.lower() for x in (".pdb", ".pyc", ".pfx")):
            raise ValueError(name)
        inventory[name] = file

    def tree(base, prefix):
        if not base.is_dir():
            raise FileNotFoundError(str(base))
        for file in sorted(base.rglob("*")):
            if file.is_file():
                add(file, prefix + "/" + file.relative_to(base).as_posix())

    add(binary / "cgcs.exe")
    mkl = {"libiomp5md.dll", "libimalloc.dll", "mkl_intel_thread.2.dll", "mkl_core.2.dll"}
    mkl.update(f"mkl_{prefix}{arch}.2.dll" for prefix in ("", "vml_") for arch in ("def", "mc3", "avx2", "avx512"))
    if sha(binary / "tools/gmsh/gmsh.exe") != EXE_SHA:
        raise ValueError("Run tools/prepare_gmsh.py with the approved Gmsh CLI archive")
    for n in ("gmsh.exe", "LICENSE.txt", "CREDITS.txt", "README.txt", "CHANGELOG.txt"):
        add(binary / "tools/gmsh" / n, "tools/gmsh/" + n)
    for file in sorted(binary.glob("*.dll")):
        if "gmsh" in file.name.lower() or (file.name.lower().startswith("mkl_") and file.name not in mkl):
            raise ValueError(f"Unexpected DLL in Release build: {file.name}")
        if file.name.lower() not in {"dxcompiler.dll", "dxil.dll", "d3dcompiler_47.dll"}:
            add(file)
    if not mkl.issubset(inventory):
        raise ValueError(f"Missing Intel runtime libraries: {mkl.difference(inventory)}")
    for name in ("msvcp140", "msvcp140_1", "msvcp140_2", "vcruntime140", "vcruntime140_1"):
        add(crt / (name + ".dll"))
    for name in ("generic", "iconengines", "imageformats", "networkinformation", "platforms", "styles", "tls", "translations"):
        if (binary / name).is_dir():
            tree(binary / name, name)
    for name in ("sections", "docs/ai", "docs/images", "examples", "licenses"):
        tree(root / name, name)
    for name in ("CGCS-English.cmd", "START.html", "README.md", "BUILDING.md", "LICENSE.md", "THIRD_PARTY_NOTICES.md",
                 "docs/README.en.md", "docs/CONTRIBUTING.md", "docs/SECURITY.md",
                 "docs/QUICKSTART.md", "docs/SOURCE.md", "docs/MEMBRANE_CUTTING.md", "docs/ROBOTICS.md", "CGCS-Robots.cmd",
                 "docs/SURFACE_CONTACT_PLAYBACK.md", "docs/VIEWPORT_RENDERING.md",
                 "docs/SLIDING_CABLES.md", "docs/REDUNDANT_CONSTRAINTS.md", "docs/AXIAL_SPRINGS.md",
                 "docs/SEALED_GAS.md", "docs/UPDATES.md"):
        add(root / name, name)
    tree(reader, "tools/import-reader")
    for name in ("Jump.cgcs", "Motor-cable.cgcs", "Backflip.cgcs"):
        add(binary / "tools/robotics" / name, "tools/robotics/" + name)
    for key in ("platforms/qwindows.dll", "Qt6Core.dll", "Qt6Xml.dll", "casadi.dll", "TKernel.dll", "licenses/oneMKL/license.rtf",
                "tools/import-reader/cgcs_document_reader.exe", "examples/01-Robot.cgcs"):
        if key not in inventory:
            raise FileNotFoundError(key)
    return inventory


def verify_backflip(task):
    """Check the motion of the bundled Backflip.cgcs using saved solver frames."""
    options = task["dynamicOptions"]
    drives = options["robotDynamics"]["jointDrives"]
    if not task["dynamicResult"]["completed"] or len(drives) != 8 or not all(d["enabled"] for d in drives):
        raise RuntimeError("Bundled eight-axis quadruped analysis failed")
    result = task["staticResult"]
    times, frames = result["responseXAxisValues"], result["steps"]
    if (not times or times[0] != 0 or len(times) != len(frames) or not math.isclose(times[-1], options["totalTime"])
            or any(not 0 < b - a <= .01 for a, b in zip(times, times[1:]))):
        raise RuntimeError("Incomplete backflip time history")

    # This model initially faces +Y and stands on Z=0. Track pitch from the rear to front hip.
    feet = (9, 24, 39, 54)
    previous = takeoff = settled = None
    turns = longest_flight = flight_turns = 0.0
    for t, frame in zip(times, frames):
        points = {n: (x, y, z) for n, x, y, z in frame["compactFrame"]["solvedSubnodeCoords"]}
        if not frame["success"] or not all(math.isfinite(v) for p in points.values() for v in p):
            raise RuntimeError(f"Invalid backflip frame at {t:g} s")
        angle = math.atan2(points[1][2] - points[31][2], points[1][1] - points[31][1])
        if previous is not None:
            turns += math.remainder(angle - previous, math.tau) / math.tau
        previous = angle
        # Require one continuous flight, excluding the smaller rebounds after landing.
        if min(p[2] for p in points.values()) > .002:
            if takeoff is None:
                takeoff = t, turns
            if t - takeoff[0] > longest_flight:
                longest_flight, flight_turns = t - takeoff[0], turns - takeoff[1]
        else:
            takeoff = None
        # Require level posture, four feet near the floor and <5 mm drift over the final 100 ms.
        if t >= times[-1] - .1:
            if settled is None:
                settled = points
            if (abs(angle) > .05 or max(abs(points[k][2]) for k in feet) > .005
                    or max(math.dist(points[k], settled[k]) for k in (1, 31, *feet)) > .005):
                raise RuntimeError(f"Quadruped did not settle on four feet at {t:g} s")
    if abs(turns - 1) > .02 or longest_flight < .45 or flight_turns < .65:
        raise RuntimeError(f"Backflip failed: {turns:.3f} turns, {flight_turns:.3f} in {longest_flight:.3f} s of flight")


def validate_upgrade(base_version, target_version):
    def parse(v):
        if not re.fullmatch(r"(?:0|[1-9][0-9]*)\.(?:0|[1-9][0-9]*)\.(?:0|[1-9][0-9]*)", v):
            raise ValueError(f"Expected a numeric version (X.Y.Z), got {v!r}")
        return tuple(map(int, v.split(".")))

    if parse(base_version) >= parse(target_version):
        raise ValueError("The update must target a newer version")


def safe_name(name):
    """Use one spelling per Windows path in both manifests and ZIPs."""
    for part in name.split("/"):
        if (not part or part.endswith((".", " ")) or re.search(r'[\\<>:"|?*\x00-\x1f]', part)
                or re.match(r"^(?:CON|PRN|AUX|NUL|COM[1-9]|LPT[1-9])(?:\.|$)", part, re.I)):
            raise ValueError(f"Unsafe Windows file name: {name!r}")
    return name.casefold()


def write_delta(stage, base_archive, base_version, items, hashes):
    """Only stage files named in the new manifest. Never execute files from the old ZIP."""
    previous = stage / "previous"
    previous.mkdir()
    seen, reused = set(), set()
    with zipfile.ZipFile(base_archive) as old:
        for entry in old.infolist():
            if not entry.filename.startswith("CGCS/") or entry.orig_filename != entry.filename:
                raise ValueError(f"Invalid base ZIP entry: {entry.orig_filename!r}")
            name = entry.filename[5:]
            key = safe_name(name)
            if key in seen:
                raise ValueError(f"Duplicate base ZIP entry: {name}")
            seen.add(key)
            if name not in items:
                continue
            if name != "cgcs.exe" and entry.file_size != items[name].stat().st_size:
                continue
            if name == "cgcs.exe" and entry.file_size > 512 * 1024 * 1024:
                raise ValueError("Invalid base cgcs.exe size")
            path = previous / name
            path.parent.mkdir(parents=True, exist_ok=True)
            with old.open(entry) as src, path.open("xb") as dst:
                shutil.copyfileobj(src, dst)
            if sha(path) == hashes[name]:
                reused.add(name)
        if "CGCS/README.md" in old.namelist():
            with old.open("CGCS/README.md") as readme:
                link = re.search(rb"/releases/download/v([0-9.]+)/CGCS_Setup\.exe", readme.read(16384))
                if link and link.group(1).decode() != base_version:
                    raise ValueError("Base archive README does not match --base-version")
    if not reused or not (previous / "cgcs.exe").is_file():
        raise ValueError("Expected a previous CGCS-portable.zip with reusable files and cgcs.exe")
    with zipfile.ZipFile(stage / "delta.zip", "w", compression=zipfile.ZIP_DEFLATED, compresslevel=5) as delta:
        for name, file in items.items():
            if name not in reused:
                delta.write(file, "CGCS/" + name)
    print(f"Delta: {len(items)-len(reused)} new/changed files, {len(reused)} reused")
    return previous


def build_installers(stage, items, archive, setup, target_version, base_archive=None, base_version=None):
    if len({safe_name(n) for n in items}) != len(items):
        raise ValueError("Case-insensitive duplicate in installation manifest")
    hashes = {n: sha(p) for n, p in items.items()}
    (stage / "manifest").write_text("".join(f"{h}  {n}\n" for n, h in hashes.items()), encoding="utf-8")
    src = (root / "tools/windows/Setup.cs").read_text(encoding="utf-8").replace("@VERSION@", target_version)
    src = src.replace("@PAYLOAD_ID@", sha(stage / "manifest")[:12])
    csc = Path(os.environ["WINDIR"]) / "Microsoft.NET/Framework64/v4.0.30319/csc.exe"
    base = [str(csc), "/nologo", "/target:winexe", "/platform:x64", "/codepage:65001", "/optimize+",
            "/win32icon:" + str(root / "symbols/cgcs_icon.ico"), "/resource:manifest,manifest",
            "/r:System.IO.Compression.dll", "/r:System.Windows.Forms.dll", "/r:System.Drawing.dll"]
    cs = stage / "Setup.cs"
    cs.write_text(src, encoding="utf-8")
    subprocess.run(base + ["/define:REMOVE", "/out:Remove.exe", "Setup.cs"], cwd=stage, check=True)
    src = src.replace("@REMOVE_HASH@", sha(stage / "Remove.exe"))
    cs.write_text(src, encoding="utf-8")
    subprocess.run(base + ["/resource:Remove.exe,remove", "/resource:" + str(archive) + ",payload",
                           "/out:" + str(setup), "Setup.cs"], cwd=stage, check=True)
    subprocess.run([str(setup), "--self-test"], cwd=stage, check=True, timeout=180)
    if base_archive is not None:
        validate_upgrade(base_version, target_version)
        previous = write_delta(stage, base_archive, base_version, items, hashes)
        update = setup.with_name(f"CGCS-Update-{base_version}-to-{target_version}.exe")
        cs.write_text(src.replace("@BASE_VERSION@", base_version).replace(
            "@BASE_HASH@", sha(previous / "cgcs.exe")), encoding="utf-8")
        subprocess.run(base + ["/define:UPDATE", "/resource:Remove.exe,remove", "/resource:delta.zip,payload",
                               "/out:" + str(update), "Setup.cs"], cwd=stage, check=True)
        subprocess.run([str(update), "--self-test", "--source-dir", str(previous)],
                       cwd=stage, check=True, timeout=240)
        print(update.name, update.stat().st_size, sha(update))


def make(dist, crt, base_archive=None, base_version=None):
    dist.mkdir(exist_ok=True, parents=True)
    if sha(dist / SOURCE) != DIGESTS["src/" + SOURCE]:
        raise ValueError("Include the Gmsh source archive in this release")
    items = files(crt)
    archive = dist / "CGCS-portable.zip"
    setup = dist / "CGCS_Setup.exe"
    if (base_archive is None) != (base_version is None):
        raise ValueError("--base-archive and --base-version must be specified together")
    if base_archive is not None:
        validate_upgrade(base_version, version)
        if not base_archive.is_file() or base_archive.resolve() == archive.resolve():
            raise ValueError("--base-archive must be a separate, existing CGCS-portable.zip")
    with zipfile.ZipFile(archive, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=5) as z:
        for name, file in items.items():
            z.write(file, "CGCS/" + name)
    with tempfile.TemporaryDirectory(prefix="cgcs-build-") as tmp:
        stage = Path(tmp)
        build_installers(stage, items, archive, setup, version, base_archive, base_version)
        with zipfile.ZipFile(archive) as z:
            z.extractall(stage)
        env = {k:v for k,v in os.environ.items() if not k.upper().startswith(("QT_", "QML_", "PYTHON", "CASADI"))}
        env["PATH"] = os.path.expandvars(r"%SystemRoot%\System32;%SystemRoot%")
        env["QT_QPA_PLATFORM"] = "windows"
        app = stage / "CGCS"
        subprocess.run([str(app / "cgcs.exe"), "--verify-backends"], cwd=app, env=env, check=True, timeout=180)
        subprocess.run([str(app / "cgcs.exe"), "--verify-examples"], cwd=app, env=env, check=True, timeout=90)
        subprocess.run([str(app / "cgcs.exe"), "--lang=en", "--verify-examples"],
                       cwd=app, env=env, check=True, timeout=90)
        for name in ("01-Collision", "02-Stack", "03-ElasticNode", "04-MeshFloor", "05-Offset"):
            source = app / "examples/contact" / (name + ".cgcs")
            report = stage / (name + ".json")
            subprocess.run([str(app / "cgcs.exe"), "--dump-cgcs-json", str(source), str(report)],
                           cwd=app, env=env, check=True, timeout=90)
            task = json.loads(report.read_text(encoding="utf-8"))["analysis"]["tasks"][0]
            series = task["staticResult"]
            if (not task["dynamicResult"]["completed"] or len(series["steps"]) < 2
                    or len(series["steps"]) != len(series["responseXAxisValues"])):
                raise RuntimeError(f"Incomplete collision playback in {source.name}")
            print(f"OK {source.name} ({len(series['steps'])} frames)")
        solved = stage / "backflip.cgcs"
        subprocess.run([str(app / "cgcs.exe"), "--solve-drive",
                        str(app / "tools/robotics/Backflip.cgcs"), str(solved), "1"],
                       cwd=stage, env=env, check=True, timeout=300)
        dump = stage / "backflip.json"
        subprocess.run([str(app / "cgcs.exe"), "--dump-cgcs-json", str(solved), str(dump)],
                       cwd=stage, env=env, check=True, timeout=90)
        task = json.loads(dump.read_text(encoding="utf8"))["analysis"]["tasks"][0]
        verify_backflip(task)
        sample = stage / "test.docx"
        with zipfile.ZipFile(sample, "w") as z:
            z.writestr("word/document.xml", '<w:document xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main"><w:body><w:p><w:r><w:t>CGCS</w:t></w:r></w:p></w:body></w:document>')
        subprocess.run([str(app / "tools/import-reader/cgcs_document_reader.exe"), str(sample),
                        str(stage / "read.json")], cwd=app, env=env, check=True, timeout=60)
        if not json.loads((stage / "read.json").read_text(encoding="utf-8"))["ok"]:
            raise RuntimeError("Document reader failed")
    for file in (archive, setup):
        print(file.name, file.stat().st_size, sha(file))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--dist", type=Path, default=root / "dist")
    parser.add_argument("--crt", type=Path, default=Path(os.getenv("VCToolsRedistDir", ".")) / "x64/Microsoft.VC143.CRT")
    parser.add_argument("--base-archive", type=Path, help="Previous official CGCS-portable.zip for a file-level update")
    parser.add_argument("--base-version", help="Version of --base-archive, e.g. 0.12.0")
    args = parser.parse_args()
    make(args.dist.resolve(), args.crt.resolve(), args.base_archive, args.base_version)
