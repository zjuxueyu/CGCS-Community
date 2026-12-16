"""Usage: python tests/run_viewport_frame_perf_ab.py build/viewport-frame-perf-ab, then run probe_before.exe and
probe_after.exe from that folder (QT_PLUGIN_PATH set, build/Release on PATH).

Builds the viewport perf probe twice: against the current Release objects ("after") and with
SceneViewportWidget.cpp.obj replaced by a build of the HEAD version of that file ("before").
The current header is used for both, so object layouts agree."""
import re
import subprocess
import sys
from pathlib import Path
import os

root = Path(__file__).resolve().parents[1]
build = root / "build/Release"
work = Path(sys.argv[1]).resolve()
work.mkdir(parents=True, exist_ok=True)
vcvars = Path(os.environ.get("VCVARS64", "vcvars64.bat"))

lines = (build / "build.ninja").read_text(encoding="utf-8").splitlines()
link_start = next(i for i, line in enumerate(lines) if line.startswith("build cgcs.exe:"))
compile_start = next(i for i, line in enumerate(lines)
                     if line.startswith("build ") and "src\\SceneViewportWidget.cpp.obj:" in line)


def setting(start, key):
    return next(line.split(" = ", 1)[1] for line in lines[start:] if line.startswith(f"  {key} ="))


objects = [path for path in re.findall(r"(CMakeFiles\\\S+\.obj)(?=\s)", lines[link_start])
           if not path.endswith("\\main.cpp.obj")]
viewport_obj = next(path for path in objects if path.endswith("\\src\\SceneViewportWidget.cpp.obj"))
flags = "\n".join(setting(compile_start, key) for key in ("DEFINES", "FLAGS", "INCLUDES"))

old_source = work / "SceneViewportWidget_head.cpp"
old_source.write_bytes(subprocess.run(["git", "show", "HEAD:src/SceneViewportWidget.cpp"], cwd=root,
                                      check=True, capture_output=True).stdout)
probe = root / "tests/ViewportFramePerfProbe.cpp"
commands = ["@echo off", f'call "{vcvars}" >nul', "if errorlevel 1 exit /b 1", f'cd /d "{build}"']


def compile_step(name, source, extra):
    obj = work / f"{name}.obj"
    rsp = work / f"{name}.rsp"
    rsp.write_text(flags + "\n" + subprocess.list2cmdline(
        ["/nologo", "/bigobj", "/utf-8", *extra, f"/Fo{obj}", "/c", str(source)]), encoding="utf-8")
    commands.extend([f'cl @"{rsp}"', "if errorlevel 1 exit /b 1"])
    return obj


def link_step(name, objs):
    exe = work / f"{name}.exe"
    rsp = work / f"{name}_link.rsp"
    rsp.write_text(subprocess.list2cmdline(
        ["/nologo", "/SUBSYSTEM:CONSOLE", "/MACHINE:X64", f"/OUT:{exe}", *map(str, objs)])
        + "\n" + setting(link_start, "LINK_LIBRARIES") + "\n" + setting(link_start, "LINK_PATH"),
        encoding="utf-8")
    commands.extend([f'link @"{rsp}"', "if errorlevel 1 exit /b 1"])


include_src = f"/I{root / 'src'}"
old_obj = compile_step("viewport_head", old_source, [include_src])
probe_before = compile_step("probe_before", probe, ["/DPROBE_BASELINE"])
probe_after = compile_step("probe_after", probe, [])
link_step("probe_before", [probe_before, old_obj] + [build / path for path in objects if path != viewport_obj])
link_step("probe_after", [probe_after] + [build / path for path in objects])
script = work / "build.cmd"
script.write_text("\n".join(commands + ["exit /b 0"]) + "\n", encoding="utf-8")
raise SystemExit(subprocess.run(["cmd.exe", "/d", "/c", str(script)]).returncode)
