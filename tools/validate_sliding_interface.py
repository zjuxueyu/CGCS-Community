"""Extract measured curves and drops, and compare optional CGCS support-drive exports."""

import argparse
import csv
import re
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


def driven_branches(path, grid):
    """Read a complete Z support cycle and sample its two sides in mm and N."""
    with path.open(encoding="utf-8-sig", newline="") as stream:
        if path.suffix.lower() == ".csv":
            reader = csv.reader(stream)
            headers = next(reader, [])
            # The dialog appends node and source labels after the quantities.
            units = [re.search(r"\(([^()]*)\)", h) for h in headers[:2]]
            if len(units) != 2 or not all(units):
                raise ValueError(f"Expected CGCS displacement and force headers with units in {path}")
            x_unit, y_unit = (u.group(1) for u in units)
            rows = list(reader)
        else:
            data = json.load(stream)
            if ("nextOffset" in data or data.get("offset", 0) > 0 or
                    data.get("rowsCount", len(data["rows"])) != len(data["rows"])):
                raise ValueError(f"Combine all pages of post.read_result_steps before comparing {path}")
            x_unit, y_unit = data.get("xUnit", "m"), data.get("yUnit", "N")
            rows = data["rows"]
    if x_unit not in ("m", "mm") or y_unit not in ("N", "kN"):
        raise ValueError(f"Expected m/mm and N/kN in {path}, got {x_unit} and {y_unit}")
    samples = np.asarray([r[:2] for r in rows], float)
    if len(samples) < 3 or samples.shape[1] != 2 or not np.isfinite(samples).all():
        raise ValueError(f"Missing or invalid displacement and force samples in {path}")
    x, f = samples.T
    x *= 1000. if x_unit == "m" else 1.
    f *= 1000. if y_unit == "kN" else 1.
    # Compare in the test's positive loading direction. Change both signs
    # together, preserving the signed force at each reversal and the work.
    if x.min() < -1.e-7 and x.max() <= 1.e-7:
        x, f = -x, -f
    # Distinct incoming/outgoing reactions can occur at the same travel.
    # Preserve them in frame order instead of sorting all rows by displacement.
    peak = np.flatnonzero(np.isclose(x, x.max(), rtol=0., atol=1e-7))
    first, last = peak[0], peak[-1]
    if last - first > 1 or first == 0 or last == len(x)-1 or not np.isclose(x[0], x[-1], rtol=0., atol=1e-6):
        raise ValueError(f"Expected one complete forward/return displacement cycle in {path}")
    result = []
    for u, y in ((x[:first+1], f[:first+1]), (x[last:][::-1], f[last:][::-1])):
        if np.any(np.diff(u) <= 0) or u[0] > grid[0]+1e-7 or u[-1] < grid[-1]-1e-7:
            raise ValueError(f"Each branch must monotonically span the measured range in {path}")
        result.append(np.interp(grid, u, y))
    return result


def compare(ref, path):
    """Compute relative L2 errors and signed loop work on the observed interval."""
    x = np.asarray(ref["xMm"])
    up, down = driven_branches(path, x)
    load, unload = np.asarray(ref["loadN"]), np.asarray(ref["unloadN"])
    mean = np.asarray(ref["meanN"])

    def error(actual, measured):
        return 100. * np.linalg.norm(actual - measured) / np.linalg.norm(measured)

    def work(gap):
        return np.sum((gap[1:] + gap[:-1]) * np.diff(x)) / 2000.

    return dict(preset=ref["preset"], tension=ref["tension"], count=ref["count"],
                rangeMm=[x[0], x[-1]], loadErrorPercent=error(up, load),
                unloadErrorPercent=error(down, unload), meanErrorPercent=error((up+down)/2., mean),
                meanRMSE_N=np.sqrt(np.mean(((up+down)/2. - mean)**2)),
                measuredLoopJ=work(load-unload), simulatedLoopJ=work(up-down))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="Submission's 'data and code' folder or cached measurements.json")
    parser.add_argument("output", type=Path, help="Directory for measurements.json and comparison.json")
    for preset in ("trilinear", "bistable"):
        parser.add_argument("--" + preset, type=Path, metavar="CURVE",
                            help="Complete Z displacement vs support reaction from the CGCS CSV dialog "
                                 "or merged post.read_result_steps rows (JSON, m and N)")
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    lab = (json.loads(args.root.read_text(encoding="utf-8-sig")) if args.root.is_file()
           else extract(args.root))

    def save(path, data):
        path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")

    if args.root.resolve() != out / "measurements.json":
        save(out / "measurements.json", lab)
    curves = {c["preset"]: c for c in lab["curves"]}
    results = [compare(curves[preset], path)
               for preset, path in (("trilinear", args.trilinear), ("bistable", args.bistable)) if path]
    if results:
        save(out / "comparison.json", dict(curves=results))
        for row in results:
            print(f"{row['preset']}: mean L2 error {row['meanErrorPercent']:.3f}% "
                  f"(loading {row['loadErrorPercent']:.3f}%, unloading {row['unloadErrorPercent']:.3f}%)")


if __name__ == "__main__":
    main()
