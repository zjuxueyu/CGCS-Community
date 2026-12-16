"""Build and run tests/AnsysApdlImportTests.cpp against the current Release build.

Links every general_tensegrity_native object except main.cpp.obj (rebuild the app first, or pass
--extra-object for an AnsysApdlFileService.obj compiled separately). The real ANSYS samples are used
when they exist: --small/--full point at them, --output receives the converted .cgcs files.
"""
import argparse
import os
from pathlib import Path
import re
import subprocess


def main():
    root = Path(__file__).resolve().parents[1]
    samples = root.parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", type=Path, default=root / "build/Release")
    parser.add_argument("--work-dir", type=Path, default=root / "build/ansys-apdl-import-tests")
    parser.add_argument("--qt-dir", type=Path, default=Path(os.environ.get("QT_ROOT_DIR", ".")))
    parser.add_argument("--vcvars", type=Path, default=Path(os.environ.get("VCVARS64", "vcvars64.bat")))
    parser.add_argument("--extra-object", type=Path, action="append", default=[])
    parser.add_argument("--small", type=Path, default=samples / "ANSY/ansys (2).txt")
    parser.add_argument("--full", type=Path, default=samples / "ansys/模型/模型/模型/双层索膜命令流.txt")
    parser.add_argument("--output", type=Path, default=None)
    parser.add_argument("--source", type=Path, default=root / "tests/AnsysApdlImportTests.cpp")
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
    extra = [path.resolve() for path in args.extra_object]
    names = {path.name for path in extra}
    objects = [path for path in objects if path.name not in names] + extra
    source = args.source.resolve()
    obj, exe = work / "tests.obj", work / "ansys-apdl-import-tests.exe"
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
    environment["QT_QPA_PLATFORM"] = "offscreen"
    command = [str(exe)]
    if args.small.exists():
        command.append(str(args.small))
        if args.full.exists():
            command.append(str(args.full))
            if args.output:
                args.output.mkdir(parents=True, exist_ok=True)
                command.append(str(args.output.resolve()))
    return subprocess.run(command, cwd=work, env=environment).returncode


if __name__ == "__main__":
    raise SystemExit(main())
