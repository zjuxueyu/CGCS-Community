"""Extract the measured response curves and drop statistics from the submission."""

import argparse
import os
import subprocess
from concurrent.futures import ThreadPoolExecutor
from collections import defaultdict
from contextlib import closing
import json
from pathlib import Path

import numpy as np
from openpyxl import load_workbook


def read_drops(path, preset):
    multi = preset == "multistable"
    groups = defaultdict(list)
    with closing(load_workbook(path, read_only=True, data_only=True)) as book:
        data = book["Drops"].values
        columns = next(data)
        for values in data:
            row = dict(zip(columns, values))
            if not row.get("Video"):
                continue
            # Fig. 4 groups multistable drops by level. Each drop has its own
            # camera-calibrated height, and all use the same pretension (Notes).
            group = (300, row["HeightLevel"]) if multi else (row["Pretension_N"], row["DropHeight_cm"])
            groups[group].append(row)

    fields = {
        "heightMm": "DropHeight_cm",
        "speed": "ImpactVelocity_m_s",
        "compressionMm": "MaxCompression_mm",
        "reboundMm": "ReboundHeight_mm",
        "finalTravelMm": "FinalPlateTravel_mm" if multi else "FinalPlateDisplacement_mm",
        "inputEnergyJ": "InputEnergy_J",
        "elasticStorageJ": "ElasticStorage_J",
        "frictionWorkJ": "FrictionWork_J",
        "reboundEnergyJ": "ReboundEnergy_J",
        "residualJ": "Residual_J",
        "transferredEnergyJ": "TransferredEnergy_J",
    }
    if multi:
        fields.update(finalStableState="FinalStableState", statesCrossed="StatesCrossed")
    result = []
    for (tension, level), rows in sorted(groups.items()):
        if sorted(row["Repeat"] for row in rows) != [1, 2, 3]:
            raise ValueError(f"Unexpected repeats in {path.name}, {tension} N, {level}")
        item = dict(preset=preset, tension=tension, count=len(rows))
        if multi:
            item["heightLevel"] = level
        for name, column in fields.items():
            raw = [row[column] for row in rows]
            if all(x is None for x in raw) and name.endswith("J"):
                continue  # Bistable energy partition is only recorded at capture conditions.
            values = np.asarray(raw, float) * (10.0 if name == "heightMm" else 1.0)
            item[name] = float(np.mean(values))
            item["stdev" + name[0].upper() + name[1:]] = float(np.std(values, ddof=1))
        result.append(item)
    return result


def branches(path, grid=None):
    with closing(load_workbook(path, read_only=True, data_only=True)) as book:
        data = np.asarray([(u, f) for _, u, f in book.active.iter_rows(min_col=1, max_col=3,
                           min_row=2, values_only=True)], dtype=float)
    x, y = data[np.isfinite(data).all(axis=1)].T
    # fig2.m branches/uniq and fig4.m elastic both retain the first sample
    # at repeated displacements and include the peak in both branches.
    peak = np.argmax(x)
    xl, il = np.unique(x[:peak + 1], return_index=True)
    xu, iu = np.unique(x[peak:], return_index=True)
    if grid is None:
        grid = np.linspace(max(xl[0], xu[0]), min(xl[-1], xu[-1]), 1500)
    if grid[0] < max(xl[0], xu[0]) or grid[-1] > min(xl[-1], xu[-1]):
        raise ValueError(f"Incomplete displacement coverage in {path}")
    return grid, np.interp(grid, xl, y[il]), np.interp(grid, xu, y[peak + iu])


def curve(preset, tension, files, grid=None):
    samples = [branches(path, grid) for path in files]
    x, loads, unloads = zip(*samples)
    if any(not np.array_equal(x[0], other) for other in x[1:]):
        raise ValueError("Repeats must share a displacement grid.")
    load, unload = np.stack(loads), np.stack(unloads)
    elastic = (load + unload) / 2
    out = dict(preset=preset, tension=tension, count=len(samples), xMm=x[0].tolist(),
               loadN=load.mean(axis=0).tolist(), unloadN=unload.mean(axis=0).tolist(),
               meanN=elastic.mean(axis=0).tolist())
    if len(samples) > 1:
        out["stdevMeanN"] = elastic.std(axis=0, ddof=1).tolist()
        out["repeatMeanN"] = elastic.tolist()  # fig2.m uses per-repeat NRMSE then averages
    else:
        # Fig. 4 uses movmean only to draw the force panel. Energy is obtained
        # separately from the unsmoothed branch mean on a 1000-point grid.
        window = np.ones(5)
        out["plotMeanN"] = (np.convolve(elastic[0], window, "same") /
                            np.convolve(np.ones_like(elastic[0]), window, "same")).tolist()
        xq = np.linspace(x[0][0], x[0][-1], 1000)
        f = np.interp(xq, x[0], elastic[0])
        energy = np.r_[0., np.cumsum((f[1:] + f[:-1]) * np.diff(xq) / 2000.)]
        out["energyXMm"] = xq.tolist()
        out["energyJ"] = (energy - energy.min() + tension**2 / (2 * 20000.)).tolist()
    return out


def extract(root):
    b = root / "maintextfig2" / "data" / "AllModules" / "bistable"
    d = root / "maintextfig4" / "data"
    files = sorted(p for p in b.glob("*.xlsx") if not p.name.startswith("~$"))
    if len(files) != 3:
        raise ValueError(f"Expected three Fig. 2 bistable test files in {b}")
    drops = read_drops(d / "DropTests_Bistable.xlsx", "drop_bistable")
    drops.extend(read_drops(d / "DropTests_Multistable.xlsx", "multistable"))
    curves = [curve("bistable", 500, files, np.linspace(10., 120., 1000))]
    for tension in (80, 200, 290):
        curves.append(curve("drop_bistable", tension, [d / f"Bistable_{tension}N.xlsx"]))
    curves.append(curve("multistable", 300, [d / "Multistable_300N.xlsx"]))
    cycles = root / "maintextfig2" / "data" / "TrilinearCycles"
    curves.insert(0, curve("trilinear", 400, [cycles / f"c{i}.xlsx" for i in range(51, 101)],
                           np.linspace(10., 120., 1000)))
    return dict(drops=drops, curves=curves)



def compare(lab, outputs):
    # One simulation per condition. The means of repeats, not individual
    # trials, are the reference. Also retain the unregistered Fig. 4 error.
    force_errors, drop_errors = [], []
    for ref, result in zip(lab["curves"], outputs):
        x = np.asarray(ref["xMm"])
        f = np.asarray(ref["meanN"])
        up, down = np.split(np.asarray(result["rows"]), 2)
        down = down[::-1]
        shift = 0.
        if ref["preset"] == "drop_bistable":
            shift = 35. - x[np.cumsum(f)[:len(f)//2].argmin()]
        if ref["preset"] == "multistable":
            shift = 16.61 - 18.294

        def error(delta):
            grid = x + delta
            valid = (grid >= 0.) & (grid <= 140.)
            a = np.interp(grid[valid], up[:, 0], up[:, 1])
            b = np.interp(grid[valid], down[:, 0], down[:, 1])
            return 100 * np.linalg.norm((a+b)*.5 - f[valid]) / np.linalg.norm(f[valid])
        force_errors.append(dict(preset=ref["preset"], tension=ref["tension"], shiftMm=shift,
                                 rawPercent=error(0.), registeredPercent=error(shift)))
    for ref, result in zip(lab["drops"], outputs[len(lab["curves"]):]):
        drop_errors.append(dict(preset=ref["preset"], tension=ref["tension"], heightMm=ref["heightMm"],
                                compressionErrorMm=result["compressionMm"]-ref["compressionMm"],
                                reboundErrorMm=result["reboundMm"]-ref["reboundMm"],
                                statesCrossed=result["statesCrossed"], settled=result["settled"],
                                apexObserved=result["apexObserved"]))
    checks = []
    if len(outputs) == 33:
        # Compare apex location in the coordinate system at impact. The short
        # refined histories do not yet have a reliable final resting level.
        def apex_position(data):
            if not data["apexObserved"]:
                raise ValueError("Extend the refined history to capture the first apex")
            return min(data["rows"], key=lambda point: abs(point[0]-data["apexTime"]))[1]
        for i, (base, fine) in enumerate(zip(outputs[6:18], outputs[21:33])):
            checks.append(dict(case=i+6,
                               deltaCompressionMm=fine["compressionMm"]-base["compressionMm"],
                               deltaApexPositionMm=apex_position(fine)-apex_position(base)))
    return dict(curves=force_errors, drops=drop_errors, firstImpactRefinement=checks)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="Path to the submission's data and code directory")
    parser.add_argument("runner", type=Path, help="Executable linked from tests/SlidingInterfaceTests.cpp")
    parser.add_argument("output", type=Path)
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--check-impact", action="store_true",
                        help="Repeat all first impacts below the contact time step recommendation")
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    lab = extract(args.root)

    def save(path, data):
        path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    save(out / "measurements.json", lab)
    cases = [dict(preset=c["preset"], tension=c["tension"], mode="cycle",
                  samples=1401 if c["preset"] == "multistable" else 501) for c in lab["curves"]]
    cases.extend({k: d[k] for k in ("preset", "tension", "speed", "heightMm")} for d in lab["drops"])
    cases += [dict(preset="trilinear", mode="drive"),
              dict(cases[10], timeStep=.00005, samples=501), dict(cases[16], timeStep=.000025)]
    if args.check_impact:
        cases += [dict(c, duration=.38 if i < 9 else .20, timeStep=.00001 if i < 9 else .000004)
                  for i, c in enumerate(cases[6:18])]
    save(out / "cases.json", cases)

    def solve(index):
        folder = out / f"case-{index:02d}"
        folder.mkdir(exist_ok=True)
        path = folder / "settings.json"
        save(path, [cases[index]])
        subprocess.run([str(args.runner.resolve())], check=True, env=dict(
            os.environ, CGCS_LAB_CASE=str(path), CGCS_LAB_DIR=str(folder)))
        data = json.loads((folder / "0.json").read_text(encoding="utf8"))
        if not data.get("completed"):
            raise RuntimeError(f"Incomplete solver history for case {index}")
        print(index, data["summary"], flush=True)
        return data
    with ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        outputs = list(pool.map(solve, range(len(cases))))
    save(out / "comparison.json", compare(lab, outputs))


if __name__ == "__main__":
    main()
