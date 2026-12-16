"""Check an exported APDL command stream in ANSYS (MAPDL batch).

usage: python tests/run_ansys_apdl_export_check.py <model.cgcs | exported.txt> [--residual] [--np 4]

A .cgcs/.json model is exported first with `cgcs --export-ansys-apdl` (build/Release/cgcs.exe).
The file is run in a scratch folder with an ASCII job name (ANSYS cannot open results files of
non-ASCII job names) and the first form-finding pass is reported: CG_IT and the largest
displacement CG_UMAX. With --residual it also runs the initial state with every non-support node
held in translation (NLGEOM) and lists the largest reactions at those nodes: the out-of-balance
forces of the exported prestress.

ANSYS Student allows one MAPDL session: close the ANSYS GUI first.
"""
import argparse
import locale
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MAPDL = Path(os.environ.get("MAPDL_EXE") or shutil.which("MAPDL.exe") or "MAPDL.exe")


def decode_console(data):
    """cgcs writes its log as UTF-8 or in the console code page, depending on how it was started."""
    try:
        return data.decode("utf-8")
    except UnicodeDecodeError:
        return data.decode(locale.getpreferredencoding(False), errors="replace")


def run_mapdl(mapdl, workdir, job, inp, cores):
    if not mapdl.is_file():
        raise SystemExit("Set MAPDL_EXE or pass --mapdl with a path to the MAPDL executable")
    mapdl = mapdl.resolve()
    env = os.environ.copy()
    if len(mapdl.parents) > 3 and mapdl.parents[3].name.lower() == "v261":
        env.setdefault("AWP_ROOT261", str(mapdl.parents[3]))
    command = [str(mapdl), "-b", "-p", "ansys", "-smp", "-np", str(cores), "-dir", str(workdir), "-j", job,
               "-i", inp, "-o", f"{job}.out"]
    subprocess.run(command, cwd=workdir, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    out = (workdir / f"{job}.out").read_text(encoding="latin-1", errors="replace")
    if "license not available" in out or "Maximum licensed number" in out:
        raise SystemExit("ANSYS licence not available (is the ANSYS GUI open?)")
    errors = [line for line in out.splitlines() if "*** ERROR ***" in line]
    return out, errors


def residual_input(model_lines):
    loop = next(i for i, l in enumerate(model_lines) if l.startswith("! ---- 找形"))
    exit_ = next(i for i, l in enumerate(model_lines) if l == "*EXIT")
    enddo = next(i for i in range(exit_, len(model_lines)) if model_lines[i] == "*ENDDO")
    supports = {int(l.split(",")[1]) for l in model_lines if l.startswith("D,")}
    extra = [i for i, l in enumerate(model_lines) if l.startswith("! 梁方向节点") or l.startswith("! 梁端独立节点")]
    first_extra = min(extra) if extra else len(model_lines)
    free = [int(l.split(",")[1]) for l in model_lines[:first_extra] if l.startswith("N,") and int(l.split(",")[1]) not in supports]
    body = model_lines[:loop] + model_lines[enddo + 1:] + ["/PREP7", "NSEL,NONE"]
    body += [f"NSEL,A,NODE,,{n}" for n in free]
    body += ["D,ALL,UX,0,,,,UY,UZ", "ALLSEL,ALL", "FINISH", "/SOLU", "ANTYPE,STATIC", "NLGEOM,ON", "NSUBST,10,100,2",
             "SOLVE", "FINISH", "/POST1", "SET,LAST", "/OUTPUT,react,txt", "PRRSOL", "/OUTPUT", "FINISH", "/EXIT,NOSAVE"]
    return ["/BATCH"] + body, supports


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("model", type=Path)
    parser.add_argument("--mapdl", type=Path, default=DEFAULT_MAPDL)
    parser.add_argument("--cgcs", type=Path, default=ROOT / "build/Release/cgcs.exe")
    parser.add_argument("--qt-dir", type=Path, default=Path(os.environ.get("QT_ROOT_DIR", ".")))
    parser.add_argument("--np", type=int, default=4)
    parser.add_argument("--residual", action="store_true")
    parser.add_argument("--keep", action="store_true", help="keep the scratch folder")
    args = parser.parse_args()
    sys.stdout.reconfigure(errors="replace")  # the console code page may not cover the log text

    work =Path(tempfile.mkdtemp(prefix="cgcs_ansys_"))
    try:
        model = work / "model.txt"
        if args.model.suffix.lower() in (".cgcs", ".json", ".gtmodel", ".gtjson"):
            env = os.environ.copy()
            env["QT_PLUGIN_PATH"] = str(args.qt_dir / "plugins")
            env["QT_QPA_PLATFORM"] = "offscreen"
            result = subprocess.run([str(args.cgcs), "--export-ansys-apdl", str(args.model.resolve()), str(model)],
                                    env=env, capture_output=True)
            print(decode_console(result.stdout).strip())
            if result.returncode != 0:
                raise SystemExit(decode_console(result.stderr))
        else:
            shutil.copyfile(args.model, model)
        lines = model.read_text(encoding="utf-8").splitlines()

        run = ["/BATCH", "/INPUT,model,txt", "*CFOPEN,summary,txt", "*VWRITE,CG_IT,CG_UMAX", "('PASS ',F6.0,' MAXU ',E14.6)",
               "*CFCLOS", "/EXIT,NOSAVE"]
        (work / "run.inp").write_text("\n".join(run) + "\n", encoding="ascii")
        _, errors = run_mapdl(args.mapdl, work, "check", "run.inp", args.np)
        summary = work / "summary.txt"
        print("form-finding:", summary.read_text().strip() if summary.exists() else "no result", "| CG_TOL",
              next((l.split("=")[1].split()[0] for l in lines if l.startswith("CG_TOL=")), "?"))
        for line in errors[:5]:
            print("  ANSYS:", line.strip())

        if args.residual:
            body, supports = residual_input(lines)
            (work / "residual.inp").write_text("\n".join(body) + "\n", encoding="utf-8")
            _, errors = run_mapdl(args.mapdl, work, "residual", "residual.inp", args.np)
            rows = []
            react = work / "react.txt"
            for line in (react.read_text(encoding="latin-1").splitlines() if react.exists() else []):
                p = line.split()
                if len(p) >= 4 and p[0].isdigit():
                    try:
                        rows.append((int(p[0]), [float(v) for v in p[1:4]]))
                    except ValueError:
                        pass
            free = sorted(((math.hypot(*f), n) for n, f in rows if n not in supports), reverse=True)
            held = max((math.hypot(*f) for n, f in rows if n in supports), default=0.0)
            print(f"initial-state residual: largest support reaction {held:.4g} N; largest at free nodes:",
                  ", ".join(f"node {n} {r:.4g} N" for r, n in free[:5]) or "none")
            for line in errors[:5]:
                print("  ANSYS:", line.strip())
    finally:
        if args.keep:
            print("scratch folder:", work)
        else:
            shutil.rmtree(work, ignore_errors=True)


if __name__ == "__main__":
    main()
