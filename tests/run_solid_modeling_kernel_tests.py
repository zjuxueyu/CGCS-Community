"""Build and run the solid-modelling kernel / shape-library tests without a full app rebuild.

Compiles tests/SolidModelingKernelTests.cpp together with src/modelling/SolidModelingKernel.cpp,
src/modelling/ShapeLibraryService.cpp and src/rendering/MeshShading.cpp using the compile flags of an OpenCASCADE translation unit from
build/Release/compile_commands.json, links Qt Core/Gui and the OpenCASCADE toolkits, and runs it.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess

OCC_LIBS = ["TKernel", "TKMath", "TKG2d", "TKG3d", "TKGeomBase", "TKBRep", "TKGeomAlgo", "TKTopAlgo",
            "TKMesh", "TKPrim", "TKBO", "TKBool", "TKFillet", "TKOffset", "TKShHealing"]


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", type=Path, default=root / "build/Release")
    parser.add_argument("--work-dir", type=Path, default=root / "build/solid-modeling-tests")
    parser.add_argument("--qt-dir", type=Path, default=Path(os.environ.get("QT_ROOT_DIR", ".")))
    parser.add_argument("--vcvars", type=Path, default=Path(os.environ.get("VCVARS64", "vcvars64.bat")))
    args = parser.parse_args()
    build, work = args.build_dir.resolve(), args.work_dir.resolve()
    work.mkdir(parents=True, exist_ok=True)

    commands = json.loads((build / "compile_commands.json").read_text(encoding="utf-8"))
    reference = next(entry["command"] for entry in commands
                     if entry["file"].replace("\\", "/").endswith("src/io/CadGeometryImportService.cpp"))
    flags = reference.split(" ", 1)[1]
    flags = flags[:flags.index("/Fo")]  # drop output/source arguments

    occ = Path(next(line.split("=", 1)[1] for line in (build / "CMakeCache.txt").read_text(encoding="utf-8").splitlines() if line.startswith("OpenCASCADE_DIR:"))).parents[1]
    sources = [root / "tests/SolidModelingKernelTests.cpp",
               root / "src/modelling/SolidModelingKernel.cpp",
               root / "src/modelling/ShapeLibraryService.cpp",
               root / "src/rendering/MeshShading.cpp"]
    exe = work / "solid-modeling-tests.exe"
    compile_rsp, link_rsp = work / "compile.rsp", work / "link.rsp"
    compile_rsp.write_text(flags + " /c " + " ".join(f'"{s}"' for s in sources), encoding="utf-8")
    objects = [work / (s.stem + ".obj") for s in sources]
    libs = [str(args.qt_dir / "lib/Qt6Core.lib"), str(args.qt_dir / "lib/Qt6Gui.lib")]
    libs += [str(occ / "lib" / (name + ".lib")) for name in OCC_LIBS]
    link_rsp.write_text(subprocess.list2cmdline(["/nologo", "/SUBSYSTEM:CONSOLE", "/MACHINE:X64", f"/OUT:{exe}",
                                                 *map(str, objects), *libs]), encoding="utf-8")
    script = work / "build.cmd"
    script.write_text("\n".join([
        "@echo off",
        f'call "{args.vcvars}" >nul' if args.vcvars.is_file() else "rem Developer prompt",
        "if errorlevel 1 exit /b 1",
        f'cd /d "{work}"',
        f'cl @"{compile_rsp}"',
        "if errorlevel 1 exit /b 1",
        f'link @"{link_rsp}"',
        "exit /b %errorlevel%",
    ]) + "\n", encoding="utf-8")
    subprocess.run(["cmd.exe", "/d", "/c", str(script)], check=True)
    environment = os.environ.copy()
    environment["PATH"] = os.pathsep.join([str(occ / "bin"), str(args.qt_dir / "bin"), str(build),
                                           environment.get("PATH", "")])
    return subprocess.run([str(exe)], cwd=work, env=environment).returncode


if __name__ == "__main__":
    raise SystemExit(main())
