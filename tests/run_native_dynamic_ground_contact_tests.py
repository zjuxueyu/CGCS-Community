"""Run dynamic ground-contact regression tests against a current Windows Ninja build.

Build general_tensegrity_native first. Like run_native_real_joint_tests.py this links the
exact objects and libraries listed for cgcs.exe (minus main.cpp), so stale objects are never
picked up by a glob. The dialog check needs the offscreen platform plugin from Qt itself.
"""
import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", type=Path, default=root / "build/Release")
    parser.add_argument("--work-dir", type=Path, default=root / "build/dynamic-ground-contact-tests")
    parser.add_argument("--vcvars", type=Path,
                        default=Path(os.environ.get("VCVARS64", "vcvars64.bat")))
    parser.add_argument("--qt-plugins", type=Path,
                        default=Path(os.environ.get("QT_ROOT_DIR", ".")) / "plugins")
    parser.add_argument("--robot", action="store_true", help="Run rigid-body and servo regression tests")
    parser.add_argument("--motor", action="store_true", help="Run joint motor integration tests")
    parser.add_argument("--motor-ui", action="store_true", help="Run motor editor and persistence tests")
    parser.add_argument("--robot-ui", action="store_true", help="Run the native joint drive desktop workflow")
    parser.add_argument("--unified-contact", action="store_true", help="Run coupled contact physics and conservation checks")
    parser.add_argument("--rigid-contact", action="store_true", help="Run rigid mesh contact tests and save the solved projects in the work directory")
    parser.add_argument("--asset-appearance", action="store_true", help="Run appearance editor, project and collision proxy tests")
    parser.add_argument("--rigid-geometry", action="store_true", help="Run convex hull, closest feature and manifold geometry tests")
    parser.add_argument("--wireframe", action="store_true", help="Check the 3D switch and original wireframe drawing")
    parser.add_argument("--studio", action="store_true", help="Run desktop OpenGL studio rendering tests")
    parser.add_argument("--movie", action="store_true", help="Run playback time and rigid interpolation tests")
    args = parser.parse_args()
    build, work = args.build_dir.resolve(), args.work_dir.resolve()
    work.mkdir(parents=True, exist_ok=True)
    lines = (build / "build.ninja").read_text(encoding="utf-8").splitlines()
    link_start = next(i for i, line in enumerate(lines) if line.startswith("build cgcs.exe:"))
    compile_start = next(i for i, line in enumerate(lines)
                         if line.startswith("build ") and "src\\main.cpp.obj:" in line)

    def setting(start, key):
        return next(line.split(" = ", 1)[1] for line in lines[start:]
                    if line.startswith(f"  {key} ="))

    objects = [build / path for path in re.findall(r"(CMakeFiles\\\S+\.obj)(?=\s)", lines[link_start])
               if not path.endswith("\\main.cpp.obj")]
    source = root / "tests/DynamicGroundContactTests.cpp"
    obj, exe = work / "dynamic-ground-contact-tests.obj", work / "dynamic-ground-contact-tests.exe"
    if args.unified_contact:
        source = root / "tests/UnifiedContactTests.cpp"
        obj, exe = work / "unified-contact-tests.obj", work / "unified-contact-tests.exe"
    if args.robot:
        source = root / "tests/RobotDynamicsTests.cpp"
        obj, exe = work / "robot-tests.obj", work / "robot-tests.exe"
    if args.motor:
        source = root / "tests/JointMotorTests.cpp"
        obj, exe = work / "joint-motor-tests.obj", work / "joint-motor-tests.exe"
    if args.motor_ui:
        source = root / "tests/JointMotorUiTests.cpp"
        obj, exe = work / "motor-ui-tests.obj", work / "motor-ui-tests.exe"
    if args.robot_ui or args.wireframe:
        source = root / "tests/RobotUiTests.cpp"
        obj, exe = work / "robot-ui-tests.obj", work / "robot-ui-tests.exe"
        if work != build:
            assets = work / "tools/robotics"
            assets.mkdir(parents=True, exist_ok=True)
            for example in ("Motor-cable.cgcs", "Backflip.cgcs"):
                shutil.copy2(build / "tools/robotics" / example, assets)
    if args.wireframe:
        source = root / "tests/ViewportWireframeTests.cpp"
        obj, exe = work / "wireframe-tests.obj", work / "wireframe-tests.exe"
    if args.rigid_contact:
        source = root / "tests/RigidContactDynamicsTests.cpp"
        obj, exe = work / "rigid-contact-tests.obj", work / "rigid-contact-tests.exe"
    if args.studio:
        source = root / "tests/StudioRendererTests.cpp"
        obj, exe = work / "studio-tests.obj", work / "studio-tests.exe"
    if args.movie:
        source = root / "tests/ViewportMovieTests.cpp"
        obj, exe = work / "movie-tests.obj", work / "movie-tests.exe"
    if args.asset_appearance:
        source = root / "tests/AssetAppearanceTests.cpp"
        obj, exe = work / "asset-appearance-tests.obj", work / "asset-appearance-tests.exe"
    if args.rigid_geometry:
        source = root / "tests/RigidContactGeometryTests.cpp"
        obj, exe = work / "rigid-geometry-tests.obj", work / "rigid-geometry-tests.exe"
        objects = [p for p in objects if p.name == "RigidContactGeometry.cpp.obj"]
        if len(objects) != 1:
            parser.error("Expected one RigidContactGeometry.cpp object. Rebuild cgcs.exe first.")
    compile_response, link_response = work / "compile.rsp", work / "link.rsp"
    flags = "\n".join(setting(compile_start, key) for key in ("DEFINES", "FLAGS", "INCLUDES"))
    compile_response.write_text(flags + "\n" + subprocess.list2cmdline(
        ["/nologo", "/bigobj", "/utf-8", f"/Fo{obj}", "/c", str(source)]), encoding="utf-8")
    link_response.write_text(subprocess.list2cmdline(
        ["/nologo", "/SUBSYSTEM:CONSOLE", "/MACHINE:X64", f"/OUT:{exe}", str(obj), *map(str, objects)])
        + "\n" + setting(link_start, "LINK_LIBRARIES") + "\n" + setting(link_start, "LINK_PATH"),
        encoding="utf-8")
    commands = ["@echo off"]
    if args.vcvars.is_file():
        commands += [f'call "{args.vcvars.resolve()}" >nul', "if errorlevel 1 exit /b 1"]
    commands += [f'cd /d "{build}"', f'cl @"{compile_response}"', "if errorlevel 1 exit /b 1",
                 f'link @"{link_response}"', "exit /b %errorlevel%"]
    script = work / "build.cmd"
    script.write_text("\n".join(commands) + "\n", encoding="utf-8")
    subprocess.run(["cmd.exe", "/d", "/c", str(script)], check=True)
    environment = os.environ.copy()
    environment["PATH"] = str(build) + os.pathsep + environment.get("PATH", "")
    environment["QT_QPA_PLATFORM"] = "windows" if args.studio or args.wireframe else "offscreen"
    environment.setdefault("QT_PLUGIN_PATH", str(args.qt_plugins))
    command = [str(exe)]
    if args.rigid_contact:
        command += ["--export", str(work)]
    return subprocess.run(command, cwd=work, env=environment).returncode


if __name__ == "__main__":
    raise SystemExit(main())
