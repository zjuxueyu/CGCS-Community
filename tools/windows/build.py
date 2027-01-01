"""Build the CGCS Windows desktop app from a checkout or an unpacked source ZIP."""
import argparse
import ctypes
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time
import urllib.request
import zipfile

ROOT = Path(__file__).resolve().parents[2]
BUILD = ROOT / "build"
RELEASE = BUILD / "Release"
TOOLS = Path(os.environ.get("CGCS_TOOLS_DIR") or BUILD / "tools").resolve()
PY = BUILD / "py/Scripts/python.exe"
QT = "6.8.3"
KIT = Path(QT, "msvc2022_64")
BASELINE = json.loads((ROOT / "vcpkg.json").read_text("utf-8"))["builtin-baseline"]
VCPKG = TOOLS / ("vk-" + BASELINE[:10])
LOG = BUILD / "build.log"
GIT_ZIP = "https://github.com/git-for-windows/git/releases/download/v2.56.1.windows.2/MinGit-2.56.1.2-64-bit.zip"
GIT_SHA = "e9a9cad9be796c049d2bf709aadb728d85615011675b8e0c67548bda66f30d28"
VS_URL = "https://aka.ms/vs/17/release/vs_BuildTools.exe"
PS = Path(os.environ["SystemRoot"], "System32/WindowsPowerShell/v1.0/powershell.exe")
ENV = os.environ.copy()
for key in ("PYTHONHOME", "PYTHONPATH", "VIRTUAL_ENV", "PYTHONUSERBASE"):
    ENV.pop(key, None)
ENV.update(VSLANG="1033", PYTHONUTF8="1", PIP_DISABLE_PIP_VERSION_CHECK="1",
           VCPKG_DISABLE_METRICS="1")
log = None


def say(s):
    print(s, flush=True)
    if log:
        print(s, file=log, flush=True)


def default_jobs():
    # Eigen template compilation can use several GB per compiler process.
    available_kib = ctypes.c_ulonglong()
    if not ctypes.windll.kernel32.GetPhysicallyInstalledSystemMemory(ctypes.byref(available_kib)):
        return 2
    return max(1, min(6, (os.cpu_count() or 4) // 2, available_kib.value // (4 * 1024**2)))


def run(*args, cwd=ROOT, env=None):
    if env is None:
        env = ENV
    cmd = [str(s) for s in args]
    cmd[0] = shutil.which(cmd[0], path=env["PATH"]) or cmd[0]
    say("> " + subprocess.list2cmdline(cmd))
    with subprocess.Popen(cmd, cwd=cwd, env=env, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, encoding="utf-8", errors="replace") as proc:
        for line in proc.stdout:
            say(line.rstrip())
    if proc.returncode:
        raise RuntimeError(f"{Path(cmd[0]).name} exited with code {proc.returncode}")


def read(*args):
    p = subprocess.run(args, cwd=ROOT, env=ENV, capture_output=True,
                       encoding="utf-8", errors="replace")
    return p.stdout.strip() if p.returncode == 0 else ""


def fetch(url, file, digest=None, algorithm="sha256"):
    def valid(path):
        if not digest or not path.is_file():
            return False
        result = hashlib.new(algorithm)
        with path.open("rb") as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                result.update(chunk)
        return result.hexdigest() == digest
    if valid(file):
        return
    say("Downloading " + url)
    partial = file.with_suffix(".part")
    for attempt in range(3):
        try:
            with urllib.request.urlopen(url, timeout=90) as response, partial.open("wb") as out:
                shutil.copyfileobj(response, out)
            break
        except OSError:
            if attempt == 2:
                raise
            say("Transfer interrupted. Retrying " + file.name)
            time.sleep(3)
    if digest and not valid(partial):
        raise RuntimeError("Checksum mismatch for " + file.name)
    partial.replace(file)


def vs_install():
    where = Path(ENV["PROGRAMFILES(X86)"], "Microsoft Visual Studio/Installer/vswhere.exe")
    if where.is_file():
        home = read(where, "-utf8", "-latest", "-products", "*", "-version", "[17.0,18.0)",
                    "-requires", "Microsoft.VisualStudio.Component.VC.Tools.x86.x64",
                    "-property", "installationPath")
        if home:
            return Path(home)
    return None


def install_msvc():
    say("Visual Studio 2022 C++ Build Tools + Windows SDK are missing.\n"
        "将启动微软安装程序，需要管理员权限。请阅读并确认微软许可条款。\n"
        "https://visualstudio.microsoft.com/license-terms/")
    if not sys.stdin.isatty() or input("安装微软编译工具 / Install Microsoft Build Tools? [y/N] ").lower() != "y":
        raise RuntimeError("Install Visual Studio 2022 with Desktop development with C++ and Windows SDK.")
    setup = TOOLS / "vs_BuildTools.exe"
    fetch(VS_URL, setup)
    ENV["CGCS_MS_SETUP"] = str(setup)
    run(PS, "-NoProfile", "-Command", """
$ErrorActionPreference='Stop'
$s = Get-AuthenticodeSignature -LiteralPath $env:CGCS_MS_SETUP
if ($s.Status -ne 'Valid' -or $s.SignerCertificate.Subject -notmatch '(^|, )CN=Microsoft Corporation(,|$)') {
    throw 'Invalid signature on Microsoft setup'
}
$p = Start-Process -FilePath $env:CGCS_MS_SETUP -Verb RunAs -Wait -PassThru -ArgumentList '--wait --passive --norestart --add Microsoft.VisualStudio.Workload.VCTools --includeRecommended'
if ($p.ExitCode -eq 3010) { throw 'Restart Windows, then run build.bat again.' }
exit $p.ExitCode
""")


def developer_env(home):
    ENV["VCVARS64"] = str(home / "VC/Auxiliary/Build/vcvars64.bat")
    for key in ("VSCMD_VER", "VSINSTALLDIR", "VCINSTALLDIR", "VCToolsInstallDir",
                "CMAKE_PREFIX_PATH", "Qt6_DIR", "QTDIR", "QT_PLUGIN_PATH", "QT_QPA_PLATFORM_PLUGIN_PATH",
                "CMAKE_TOOLCHAIN_FILE", "VCPKG_ROOT"):
        ENV.pop(key.upper(), None)
    # Unicode output preserves spaces and non-ASCII characters in user profiles.
    result = subprocess.run(r'cmd.exe /d /u /c call "%VCVARS64%" >nul && set',
                            env=ENV, capture_output=True, check=True)
    for line in result.stdout.decode("utf-16le").splitlines():
        k, _, value = line.partition("=")
        if k.upper() in ("PATH", "INCLUDE", "LIB", "LIBPATH", "VCTOOLSREDISTDIR", "VCINSTALLDIR",
                         "WINDOWSSDKDIR", "WINDOWSSDKVERSION", "VCTOOLSINSTALLDIR", "VSINSTALLDIR",
                         "UNIVERSALCRTSDKDIR", "UCRTVERSION"):
            ENV[k.upper()] = value
    if not shutil.which("cl.exe", path=ENV["PATH"]) or not shutil.which("rc.exe", path=ENV["PATH"]):
        raise RuntimeError("In Visual Studio Installer, add MSVC v143 x64/x86 and Windows 10/11 SDK.")
    ENV["VCPKG_VISUAL_STUDIO_PATH"] = str(home)


def prepend(path):
    ENV["PATH"] = str(path) + os.pathsep + ENV["PATH"]


def qt_home():
    roots = [TOOLS / "Qt" / KIT, Path.home() / "Qt" / KIT]
    for drive in ("C:", ROOT.drive, "D:"):
        roots.append(Path(drive + "/Qt") / KIT)
    if ENV.get("CMAKE_PREFIX_PATH"):
        roots[:0] = [Path(p) for p in ENV["CMAKE_PREFIX_PATH"].split(";") if p]
    if ENV.get("QT6_DIR"):
        roots.insert(0, Path(ENV["QT6_DIR"]) / "../../..")
    if ENV.get("QT_ROOT_DIR"):
        roots.insert(0, Path(ENV["QT_ROOT_DIR"]))
    for path in roots:
        if all((path / k).is_file() for k in ("lib/cmake/Qt6/Qt6Config.cmake", "lib/Qt6Core.lib",
               "bin/windeployqt.exe", "bin/lrelease.exe", "bin/Qt6Svg.dll", "plugins/platforms/qwindows.dll", "bin/qmake.exe")):
            if read(path / "bin/qmake.exe", "-query", "QT_VERSION") == QT and \
                    read(path / "bin/qmake.exe", "-query", "QMAKE_XSPEC") == "win32-msvc":
                return path.resolve()
    return None


def python_env():
    if not PY.is_file():
        run(sys.executable, "-I", "-m", "venv", PY.parents[1])
    prepend(PY.parent)
    req = ROOT / "tools/import_reader/requirements.txt"
    pack = ROOT / "tools/import_reader/package.py"
    reader = BUILD / "import-reader-dist/cgcs_document_reader/cgcs_document_reader.exe"
    stamp = BUILD / "py/reader.sha256"
    key = hashlib.sha256(req.read_bytes() + pack.read_bytes() + pack.with_name("reader.py").read_bytes()
                         + read(PY, "--version").encode()).hexdigest()
    if not (reader.is_file() and stamp.exists() and stamp.read_text() == key):
        run(PY, "-m", "pip", "install", "--retries", "4", "-r", req)
        run(PY, pack)
        stamp.write_text(key)


def git_exe():
    g = shutil.which("git.exe", path=ENV["PATH"])
    if g:
        return Path(g)
    for path in (TOOLS / "git", Path(ENV["PROGRAMFILES"], "Git")):
        if (path / "cmd/git.exe").is_file():
            return path / "cmd/git.exe"


def get_vcpkg(git):
    existing = os.environ.get("VCPKG_ROOT")
    if existing:
        path = Path(existing).resolve()
        if (path / "vcpkg.exe").is_file() and (path / "scripts/buildsystems/vcpkg.cmake").is_file() and \
                read(git, "-C", path, "rev-parse", "HEAD") == BASELINE:
            return path
        say("VCPKG_ROOT differs from the pinned version. Keeping it unchanged.")
    if not (VCPKG / ".git").exists():
        if VCPKG.exists() and any(VCPKG.iterdir()):
            raise RuntimeError("Unexpected files in " + str(VCPKG))
        run(git, "init", "-q", VCPKG)
    if read(git, "-C", VCPKG, "rev-parse", "HEAD") != BASELINE:
        for attempt in range(3):
            try:
                run(git, "-C", VCPKG, "-c", "http.version=HTTP/1.1", "-c", "http.lowSpeedLimit=100",
                    "-c", "http.lowSpeedTime=90", "fetch", "--no-tags", "--depth=1",
                    "https://github.com/microsoft/vcpkg.git", BASELINE)
                break
            except RuntimeError:
                if attempt == 2:
                    raise
                say("Retrying vcpkg download...")
                time.sleep(3)
        run(git, "-C", VCPKG, "-c", "advice.detachedHead=false", "checkout", "--detach", BASELINE)
    if not (VCPKG / "vcpkg.exe").is_file():
        run("cmd.exe", "/d", "/c", "bootstrap-vcpkg.bat", "-disableMetrics", cwd=VCPKG)
    return VCPKG


def prepare_powershell(vcpkg):
    # The vcpkg curl downloader can fail behind a Windows proxy. Keep its own
    # version and checksum, including its second integrity check during install.
    if shutil.which("pwsh.exe", path=ENV["PATH"]):
        return
    metadata = json.loads((vcpkg / "scripts/vcpkg-tools.json").read_text(encoding="utf-8"))
    tool = next(t for t in metadata["tools"] if t["name"] == "powershell-core"
                and t["os"] == "windows" and t.get("arch") == "x64")
    downloads = Path(ENV.get("VCPKG_DOWNLOADS") or vcpkg / "downloads")
    downloads.mkdir(exist_ok=True, parents=True)
    fetch(tool["url"], downloads / tool["archive"], tool["sha512"], "sha512")



def get_tools(vs, qt, git):
    if not git:
        archive = TOOLS / "mingit.zip"
        fetch(GIT_ZIP, archive, GIT_SHA)
        with zipfile.ZipFile(archive) as z:
            z.extractall(TOOLS / "git")
        git = TOOLS / "git/cmd/git.exe"
    prepend(git.parent)
    bundle = vs / "Common7/IDE/CommonExtensions/Microsoft/CMake"
    for app, folder, minimum, wheel in [
        ("cmake", "CMake/bin", (3, 25), "cmake==3.31.6"),
        ("ninja", "Ninja", (1, 10), "ninja==1.11.1.4"),
    ]:
        for directory in [p for p in ENV["PATH"].split(";") if p] + [bundle / folder]:
            exe = Path(directory) / (app + ".exe")
            if exe.is_file():
                version = re.search(r"(\d+)\.(\d+)", read(exe, "--version"))
                if version and tuple(map(int, version.groups())) >= minimum:
                    prepend(exe.parent)
                    break
        else:
            run(PY, "-m", "pip", "install", wheel)
            prepend(PY.parent)
    if not qt:
        run(PY, "-m", "pip", "install", "aqtinstall==3.3.0")
        run(PY, "-m", "aqt", "install-qt", "windows", "desktop", QT, "win64_msvc2022_64",
            "-O", TOOLS / "Qt", cwd=TOOLS)
        qt = qt_home()
        if not qt:
            raise RuntimeError("Incomplete Qt installation. Set QT_ROOT_DIR to Qt 6.8.3 MSVC x64.")
    ENV.update(QT_ROOT_DIR=str(qt), QT_PLUGINS=str(qt / "plugins"))
    prepend(qt / "bin")
    say(f"Qt: {qt}")
    vcpkg = get_vcpkg(git)
    ENV["VCPKG_ROOT"] = str(vcpkg)
    say("vcpkg: " + ENV["VCPKG_ROOT"])
    if not (RELEASE / "vcpkg_installed/vcpkg/status").exists():
        prepare_powershell(vcpkg)


def build(options):
    os.chdir(ROOT)
    vs, qt, git = vs_install(), qt_home(), git_exe()
    say("CGCS Community | Windows x64 | Release")
    say(f"Source: {ROOT}\nTools: {TOOLS}\nPython: {sys.executable}")
    say(f"VS 2022: {vs or 'installation required'}\nQt {QT}: {qt or 'automatic download'}")
    say(f"Git: {git or 'automatic download'}\nvcpkg baseline: {BASELINE}")
    say(f"Available on {ROOT.drive} {shutil.disk_usage(ROOT).free / (1024**3):.1f} GiB")
    if options.check:
        if vs:
            developer_env(vs)
            say("MSVC + Windows SDK: OK")
        for app in ("cmake", "ninja"):
            say(f"{app}: {shutil.which(app, path=ENV['PATH']) or 'VS bundle or automatic download'}")
        say("Detection only. No packages installed, no compilation performed.")
        return
    TOOLS.mkdir(parents=True, exist_ok=True)
    jobs = options.jobs or default_jobs()
    ENV.setdefault("VCPKG_MAX_CONCURRENCY", str(jobs))
    say("[1/6] 编译工具 / MSVC and Windows SDK")
    if not vs:
        install_msvc()
        vs = vs_install()
        if not vs:
            raise RuntimeError("No VS 2022 C++ Build Tools detected after setup.")
    developer_env(vs)
    say("[2/6] 文档导入 / Offline reader")
    python_env()
    say("[3/6] 准备依赖 / Qt, CMake, Ninja, Git and vcpkg")
    get_tools(vs, qt, git)
    say("[4/6] 配置 / CMake + vcpkg. First build can take a long time.")
    run("cmake", "--preset", "msvc-release")
    say(f"[5/6] 编译 / Building with {jobs} jobs")
    run("cmake", "--build", "--preset", "msvc-release", "--parallel", jobs)
    say("[6/6] 验证 / Testing oneMKL, PARDISO, Gmsh and starter examples")
    run(PY, "tools/prepare_gmsh.py", "--dist", "dist")
    exe = RELEASE / "cgcs.exe"
    # A missing post-build DLL must not be masked by an installed development kit.
    runtime = {k: v for k, v in ENV.items() if not k.startswith(("QT_", "QML_", "CASADI", "PYTHON"))}
    runtime["PATH"] = os.pathsep.join([str(Path(ENV["SYSTEMROOT"], "System32")), ENV["SYSTEMROOT"]])
    run(exe, "--verify-backends", cwd=RELEASE, env=runtime)
    run(exe, "--verify-examples", cwd=RELEASE, env=runtime)
    run(PY, "tools/check_examples.py")
    if options.tests:
        run("cmake", "--build", "--preset", "msvc-release", "--target", "cgcs_release_tests")
        run(RELEASE / "cgcs_release_tests.exe", cwd=RELEASE)
        run(PY, "tests/PackageDeltaTests.py")
        run(PY, "tests/ImportDocumentReaderTests.py")
        run(PY, "tests/run_native_dynamic_ground_contact_tests.py")
        run(PY, "tests/run_solid_modeling_integration_tests.py", "--source",
            "tests/CorotationalBeamEnergyTests.cpp", "--work-dir", "build/beam-check")
    if options.package:
        run(PY, "tools/package_windows.py", "--dist", "dist")
        say("Installer and portable ZIP: " + str(ROOT / "dist"))
    say("\n构建完成 / Build succeeded\n" + str(exe))


def main():
    global log
    parser = argparse.ArgumentParser(prog="build.bat", description=__doc__)
    parser.add_argument("--check", action="store_true", help="detect tools only")
    parser.add_argument("--package", action="store_true", help="also create Windows packages")
    parser.add_argument("--tests", action="store_true", help="run additional reader, contact and beam tests")
    parser.add_argument("--no-pause", action="store_true", help="return immediately (CI)")
    parser.add_argument("--jobs", type=int, help="parallel compilations")
    options = parser.parse_args()
    if options.jobs is not None and options.jobs < 1:
        parser.error("--jobs must be positive")
    if os.name != "nt":
        parser.error("Windows x64 required")
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    try:
        if not options.check:
            BUILD.mkdir(exist_ok=True)
            log = LOG.open("w", encoding="utf-8")
            say("Log: " + str(LOG))
        build(options)
    except (OSError, RuntimeError, subprocess.SubprocessError, zipfile.BadZipFile, EOFError) as exc:
        say("\n构建未完成 / Build failed: " + str(exc))
        say("Fix the issue and run build.bat again. See BUILDING.md and " + str(LOG))
        return 1
    finally:
        if log:
            log.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
