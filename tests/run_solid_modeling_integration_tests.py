"""Build and run tests/GeometryWorkbenchTests.cpp (or --source) against the current Release build.

Like run_native_section_design_tests.py this links every general_tensegrity_native object except
main.cpp.obj (rebuild the app first). The viewport parts need a real OpenGL window, so the test runs on
the native platform plugin; pass --shots DIR to save dialog/viewport screenshots there.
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
    parser.add_argument("--work-dir", type=Path, default=root / "build/geometry-workbench-tests")
    parser.add_argument("--source", type=Path, default=root / "tests/GeometryWorkbenchTests.cpp")
    parser.add_argument("--qt-dir", type=Path, default=Path(os.environ.get("QT_ROOT_DIR", ".")))
    parser.add_argument("--vcvars", type=Path, default=Path(os.environ.get("VCVARS64", "vcvars64.bat")))
    parser.add_argument("--shots", type=Path, default=None, help="directory for screenshots")
    args = parser.parse_args()
    build, work = args.build_dir.resolve(), args.work_dir.resolve()
    work.mkdir(parents=True, exist_ok=True)
    lines = (build / "build.ninja").read_text(encoding="utf-8").splitlines()
    link_start = next(i for i, line in enumerate(lines) if line.startswith("build cgcs.exe:"))
    compile_start = next(i for i, line in enumerate(lines)
                         if line.startswith("build ") and "src\\main.cpp.obj:" in line)

    def setting(start, key):
        return next(line.split(" = ", 1)[1] for line in lines[start:] if line.startswith(f"  {key} ="))

    objects = [build / path for path in re.findall(r"(CMakeFiles\\\S+\.obj)(?=\s)", lines[link_start])
               if not path.endswith("\\main.cpp.obj")]
    source = args.source.resolve()
    # The agent looks up its tool guides relative to applicationDirPath().
    if source.name.startswith("Ai") and work != root:
        shutil.copytree(root / "docs/ai", work / "docs/ai", dirs_exist_ok=True)
    if source.name in ("AiCableJumpTests.cpp", "RobotUiTests.cpp") and work != build:
        assets = work / "tools/robotics"
        assets.mkdir(parents=True, exist_ok=True)
        if source.name == "AiCableJumpTests.cpp":
            shutil.copy2(build / "tools/robotics/Jump.cgcs", assets)
            shutil.copy2(build / "cgcs.exe", work / "cgcs.exe")
        else:
            for example in ("Motor-cable.cgcs", "Backflip.cgcs"):
                shutil.copy2(build / "tools/robotics" / example, assets)
    obj, exe = work / "tests.obj", work / "solid-modeling-integration-tests.exe"
    compile_rsp, link_rsp = work / "compile.rsp", work / "link.rsp"
    flags = "\n".join(setting(compile_start, key) for key in ("DEFINES", "FLAGS", "INCLUDES"))
    compile_rsp.write_text(flags + "\n" + subprocess.list2cmdline(
        ["/nologo", "/bigobj", "/utf-8", f"/Fo{obj}", "/c", str(source)]), encoding="utf-8")
    link_rsp.write_text(subprocess.list2cmdline(
        ["/nologo", "/SUBSYSTEM:CONSOLE", "/MACHINE:X64", f"/OUT:{exe}", str(obj), *map(str, objects)])
        + "\n" + setting(link_start, "LINK_LIBRARIES") + "\n" + setting(link_start, "LINK_PATH"),
        encoding="utf-8")
    script = work / "build.cmd"
    script.write_text("\n".join([
        "@echo off",
        f'call "{args.vcvars}" >nul',
        "if errorlevel 1 exit /b 1",
        f'cd /d "{build}"',
        f'cl @"{compile_rsp}"',
        "if errorlevel 1 exit /b 1",
        f'link @"{link_rsp}"',
        "exit /b %errorlevel%",
    ]) + "\n", encoding="utf-8")
    subprocess.run(["cmd.exe", "/d", "/c", str(script)], check=True)
    environment = os.environ.copy()
    environment["PATH"] = os.pathsep.join([str(build), environment.get("PATH", "")])
    environment["QT_PLUGIN_PATH"] = str(args.qt_dir / "plugins")
    command = [str(exe)] + ([str(args.shots.resolve())] if args.shots else [])
    return subprocess.run(command, cwd=work, env=environment).returncode


if __name__ == "__main__":
    raise SystemExit(main())
