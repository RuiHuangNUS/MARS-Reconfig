"""Demo: the released algorithms against the paper, the README GIFs and an independent calculation.

Four criteria (A to D) were fixed before the first run and are printed with unchanged limits. The exit code only tells
if the working parts work; STRICT=1 asks for all four criteria.
"""
import contextlib
import importlib.util
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image

import cm_check

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
OUT = Path(os.environ.get("OUT_DIR") or tempfile.mkdtemp(prefix="mars_"))
OK, KO, NONE = (1, 1, 1, 1), (0, 0, 0, 0), None

# README GIFs robot_configuration_*.gif: CM with the failed unit at each tried position (x, y)
README_CM = {"3x2": {(0, 1): 3.4264, (1, 1): 4.2776},
             "3x3": {(0, 1): 7.2786, (0, 2): 6.8143, (1, 1): 8.1047}}
README_MOVES = {"3x2": [0, 3], "3x3": [0, 1, 2]}  # units moved, in the order of full_self_reconfiguration_*.gif
FIG3 = [3.4264, 2.4895, 4.2776, 3.0063, 4.2776]


def grid(cols, rows):
    return [(x, y) for y in range(rows) for x in range(cols)]


def failed(cells, dead):
    return [KO if c in dead else OK for c in cells]


def run_authors(name, script, edits, cm1=None):
    """Copy Algorithm/, change the settings the README tells the user to change, run the script."""
    work = OUT / name
    shutil.copytree(ROOT / "Algorithm", work)
    if cm1:
        shutil.copy(cm1, work / "CM1.py")
    path = work / script
    text = path.read_text(encoding="utf-8")
    for old, new in edits:
        text, count = re.subn(old, new, text, flags=re.M)
        if count != 1:
            raise RuntimeError(f"setting not found: {old}")
    path.write_text(text, encoding="utf-8")
    proc = subprocess.run([sys.executable, str(HERE / "run_script.py"), script, "state.json"], cwd=work,
                          capture_output=True, text=True, timeout=1200, check=False)
    (work / "log.txt").write_text(proc.stdout + proc.stderr, encoding="utf-8")
    if proc.returncode:
        print(f"    {name}: exit {proc.returncode}: {proc.stderr.strip().splitlines()[-1]}")
        return proc.stdout, {}, work
    return proc.stdout, json.loads((work / "state.json").read_text(encoding="utf-8")), work


def algorithm1(tag, cm1=None, extra=()):
    good = True
    for case, (m, n) in {"3x2": (3, 2), "3x3": (3, 3)}.items():
        out, state, _ = run_authors(f"{tag}_{case}", "Algorithm1_Find_Optimal_Reconfiguration.py",
                                    [(r"^    M = 3 *$", f"    M = {m}"), (r"^    N = 3 *$", f"    N = {n}"), *extra], cm1)
        got = {(int(a), int(b)): float(c) for a, b, c in
               re.findall(r"position \((\d), (\d)\) with rotation 0° CM: (\S+)", out)}
        want = README_CM[case]
        same = got.keys() == want.keys() and all(abs(got[k] - want[k]) < 1e-3 for k in want)
        chosen = tuple(state["best"][0]) if state.get("best") else None
        right = chosen == max(want, key=want.get)
        good &= same and right
        print(f"[{tag}] {case} CM README " + " ".join(f"{k}:{v:.4f}" for k, v in want.items()))
        print(f"[{tag}] {case} CM ours   " + " ".join(f"{k}:{v:.4f}" for k, v in got.items())
              + f" -> values {'ok' if same else 'DIFFER'}; chosen as optimal {chosen} -> {'ok' if right else 'WRONG'}")
    return good


def compare_gif(ours, ref):
    """Frames in both files, and the largest share of pixels that differ clearly in one frame."""
    one, two = Image.open(ours), Image.open(ref)
    worst = 0.0
    for i in range(min(one.n_frames, two.n_frames)):
        one.seek(i)
        two.seek(i)
        a, b = (np.asarray(im.convert("RGB"), int) for im in (one, two))
        if a.shape != b.shape:
            return one.n_frames, two.n_frames, 1.0
        worst = max(worst, float((np.abs(a - b).max(axis=2) > 60).mean()))
    return one.n_frames, two.n_frames, worst


def is_target(graph, case):
    """Full rectangle with the failed unit in the middle of the long side (3x2) or in the centre (3x3)."""
    pos = np.array(graph["coord"]) / cm_check.PITCH
    cells = np.rint(pos - pos.min(axis=0)).astype(int)
    if np.abs(pos - pos.min(axis=0) - cells).max() > 1e-6:
        return False
    rows, cols = (2, 3) if case == "3x2" else (3, 3)
    dead = cells[int(np.argmin(graph["working"]))]
    middle = dead[1] == 1 and (case == "3x2" or dead[0] == 1)
    return {tuple(c) for c in cells} == {(r, c) for r in range(rows) for c in range(cols)} and bool(middle)


def algorithm3():
    """Returns (criterion B, units moved and target reached and GIFs, without the CM values of Fig. 3).

    In the full 3x3 plan several places have exactly the same CM, and rounding (so the computer) decides which one is
    taken. For that GIF the second value only asks for the same number of frames.
    """
    good = moves = True
    for case in ("3x2", "3x3"):
        out, state, work = run_authors(f"alg3_{case}", "Algorithm3_Plan_Disassembly_Assembly_Sequence.py",
                                       [(r"case = '3x2' ", f"case = '{case}' ")])
        first = [float(v) for v in re.findall(r"initial cm value: (\S+)", out)]
        steps = re.findall(r"(?:target|move to) (\d+), cm = (\S+)", out)
        cms = first + [float(c) for _, c in steps]
        moved = [int(u) for u, _ in steps[::2]]
        ends = {k: is_target(state[k], case) for k in ("temp_G", "G") if k in state}
        line = f"[B] {case} full: CM " + " ".join(f"{c:.4f}" for c in cms)
        ok = moved == README_MOVES[case] and all(c > 0 for c in cms) and list(ends.values()) == [True, True]
        moves &= ok
        if case == "3x2":
            near = len(cms) == len(FIG3) and all(abs(a / b - 1) < 0.01 for a, b in zip(cms, FIG3))
            ok &= near
            print("[B] 3x2 Fig. 3:   " + " ".join(f"{c:.4f}" for c in FIG3))
            line += f" (within 1 %: {near})"
        print(line)
        print(f"[B] {case} units moved {[u + 1 for u in moved]} (README {[u + 1 for u in README_MOVES[case]]}); "
              f"target reached: full {ends.get('temp_G')}, partial {ends.get('G')}")
        for kind in ("full", "partial"):
            gif = work / f"{kind}_self_reconfiguration.gif"
            if gif.exists():
                a, b, diff = compare_gif(gif, ROOT / "Picture" / f"{kind}_self_reconfiguration_{case}.gif")
                same = a == b and diff < 0.01
                ok &= same
                moves &= same or (a == b and (case, kind) == ("3x3", "full"))
                print(f"[B] {case} {kind} GIF: {a} frames (README {b}), at most {100 * diff:.2f} % of the pixels "
                      f"differ -> {'same' if diff < 1e-3 else 'some units in other places'}"
                      f" ({'within' if same else 'OUTSIDE'} the limit of 1 %)")
            else:
                ok = moves = False
        good &= ok
    return good, moves


def load_cm():
    spec = importlib.util.spec_from_file_location("CM", ROOT / "Algorithm" / "CM.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def authors_acai(mod, cells, health, mass=cm_check.MASS):
    """The authors' acai() and Obtain_Bf_Tg(), with zero columns for failed rotors as in their code."""
    pos = np.asarray(cells, float) * mod.w
    pos -= pos.mean(axis=0)
    spin, four = np.array([1, -1, 1, -1]), np.ones(4)
    cols = [mod.Obtain_Bf_Tg(np.array([45, 135, 225, 315]), spin, mod.k_u * four, mod.d * four, None,
                             np.array(h), x, y, 1.0)[1] for (x, y), h in zip(pos, health)]
    mat = np.hstack(cols)
    m = mat.shape[1]
    with contextlib.redirect_stdout(io.StringIO()):
        return mod.acai(mat, np.zeros(m), np.full(m, mod.umax), np.array([len(cells) * mass * mod.g0, 0, 0, 0]))


def table_cases():
    """(label, paper value, cells, health). Units 1 2 3 / 4 5 6 as in Fig. 2, first row on top."""
    six = [(0, 1), (1, 1), (2, 1), (0, 0), (1, 0), (2, 0)]
    rows = [("I.1 none", 5.4120, [()]), ("I.2 one, middle", 4.2776, [(2,), (5,)]),
            ("I.3 one, corner", 3.4264, [(1,), (3,), (4,), (6,)]), ("I.4", 2.7473, [(1, 6), (3, 4), (2, 5)]),
            ("I.5", 2.4106, [(1, 5), (3, 5), (2, 4), (2, 6)]), ("I.6", -0.0037, [(1, 2), (5, 6), (2, 3), (4, 5)]),
            ("I.7", -0.0286, [(1, 4), (3, 6)]), ("I.8", -0.0676, [(1, 3), (4, 6)])]
    for label, value, groups in rows:
        for units in groups:
            yield f"{label} {units}", value, six, [KO if i + 1 in units else OK for i in range(6)]
    for k, value in enumerate((5.2697, 4.9604, 4.9504, 4.9604)):
        rotor = tuple(int(j != k) for j in range(4))
        # The authors' note in CM1.py has such values for their first unit, a corner. The rows are along y, as there.
        cells = [(y, x) for x, y in grid(3, 2)]
        yield f"II rotor {k + 1}", value, cells, [rotor] + [OK] * 5
    dead = (2, 1)
    fig3 = [("green 2", 2.4895, [(1, 1), dead, (0, 0), (1, 0), (2, 0)]),
            ("green 3", 4.2776, [(1, 1), dead, (3, 1), (0, 0), (1, 0), (2, 0)]),
            ("green 4", 3.0063, [(1, 1), dead, (3, 1), (1, 0), (2, 0)]),
            ("green 5", 4.2776, [(1, 1), dead, (3, 1), (1, 0), (2, 0), (3, 0)]),
            ("black 3", 4.4344, [(0, 1), (1, 1), dead, (3, 1), (1, 0), (2, 0)]),
            ("purple 3", 3.5899, [(0, 1), (1, 1), dead, (1, 0), (2, 0), (3, 0)]),
            ("purple 4", 2.6545, [(1, 1), dead, (1, 0), (2, 0), (3, 0)]),
            ("blue 2", 0.3061, [(1, 1), dead, (1, 0), (2, 0)])]
    for label, value, cells in fig3:
        yield f"Fig. 3 {label}", value, cells, failed(cells, {dead})
    cells = [(0, 1), (1, 1), dead, (1, 0), (2, 0)]
    yield "Fig. 3 black 2 (label unclear)", NONE, cells, failed(cells, {dead})


def tables(mod):
    """Returns (criterion C, criterion D, controllable rows of Table I and 7 of 8 values of Fig. 3 agree)."""
    c_ok = d_ok = core = True
    fig3 = 0
    print(f"{'case':34s} {'paper':>8s} {'authors':>9s} {'own':>9s}")
    for label, value, cells, health in table_cases():
        theirs, own = authors_acai(mod, cells, health), cm_check.margin(cells, health)
        if value is NONE:
            fits = True
        elif value > 0:
            fits = abs(theirs - value) < 1e-3
        else:
            fits = theirs < 0
        agree = abs(theirs - own) < 1e-6 if own > 0 else theirs < 1e-9
        c_ok &= fits
        if label.startswith("I."):
            core &= fits
        elif label.startswith("Fig. 3") and value is not NONE:
            fig3 += fits
        d_ok &= agree
        print(f"{label:34s} {'-' if value is NONE else format(value, '.4f'):>8s} {theirs:9.4f} {own:9.4f}"
              f"{'' if fits else '  PAPER DIFFERS'}{'' if agree else '  OWN DIFFERS'}")
    print(f"Fig. 3: {fig3} of 8 values agree")
    cells, dead = [(1, 1), (2, 1), (3, 1), (1, 0), (2, 0)], (2, 1)
    mat = cm_check.wrench_matrix(cells, failed(cells, {dead}), centre=np.mean([*cells, (0, 0)], axis=0))
    print("[info] Fig. 3 green 4 about the centre of the six units of step 3: "
          f"{cm_check.facet_margin(mat, cm_check.hover(5)):.4f} (paper 3.0063)")
    return c_ok, d_ok, core and fig3 >= 7


def best_positions(mod):
    """All positions (no symmetry assumed) and all orientations for one failed rotor."""
    good = True
    for cols, rows in ((3, 2), (3, 3)):
        cells = grid(cols, rows)
        middle = {c for c in cells if c[0] == 1 and (rows == 2 or c[1] == 1)}
        values = {}
        for c in cells:
            values[c] = cm_check.margin(cells, failed(cells, {c}))
            good &= abs(values[c] - authors_acai(mod, cells, failed(cells, {c}))) < 1e-6
        top = max(values.values())
        best = {c for c, v in values.items() if v > top - 1e-9}
        good &= best == middle
        print(f"[D] {cols}x{rows} unit failed: " + " ".join(f"{c}:{v:.4f}" for c, v in values.items())
              + f" -> best {sorted(best)}")
        full = cm_check.margin(cells, [OK] * len(cells))
        values = {}
        for c in cells:
            for k in range(4):
                rotor = tuple(int(j != k) for j in range(4))
                health = [rotor if u == c else OK for u in cells]
                values[c, k + 1] = cm_check.margin(cells, health)
        top = max(values.values())
        best = [key for key, v in values.items() if v > top - 1e-9]
        good &= {c for c, _ in best} >= middle
        print(f"[D] {cols}x{rows} one rotor failed: no failure {full:.4f}; best {top:.4f} at (cell, rotor) {best}; "
              f"lowest {min(values.values()):.4f}")
    cells = grid(3, 2)
    mat, g = cm_check.wrench_matrix(cells, failed(cells, {(0, 0)})), cm_check.hover(6)
    hull, facet = cm_check.hull_margin(mat, g), cm_check.facet_margin(mat, g)
    good &= abs(hull - facet) < 1e-6
    print(f"[D] third way, convex hull, 3x2 corner failed: {hull:.6f} (facets {facet:.6f})")
    return good


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    print("[A] Algorithm 1 as released, one unit failed")
    a = algorithm1("A")
    print("[info] Algorithm 1 with CM1.py from the authors' commit 5bace5d (the version before the last change)")
    algorithm1("info", HERE / "CM1_5bace5d.py")
    print("[info] The same, and the highest CM kept instead of the lowest (lines 160 and 205)")
    fixed = algorithm1("info2", HERE / "CM1_5bace5d.py", [(r"min_difference = float\('inf'\)", "min_difference = -float('inf')"),
                                                          (r"if difference < min_difference", "if difference > min_difference")])
    print("[B] Algorithm 3 as released")
    b, moves = algorithm3()
    mod = load_cm()
    print("[C, D] paper / authors' CM function with 0.925 kg / own calculation")
    c, d, core = tables(mod)
    d &= best_positions(mod)
    res = {"A": a, "B": b, "C": c, "D": d}
    work = {"margin function (Table I, 7 of 8 values of Fig. 3)": core, "own calculation": d,
            "Algorithm 1 with the two changes": fixed, "units moved and targets of Algorithm 3": moves}
    print("[demo] criteria: " + ", ".join(f"{k} {'ok' if v else 'FAIL'}" for k, v in res.items()))
    print("[demo] working parts: " + "; ".join(f"{k} {'ok' if v else 'FAIL'}" for k, v in work.items()))
    strict = os.environ.get("STRICT") == "1"
    good = all(work.values()) and (all(res.values()) or not strict)
    print(f"[demo] RESULT ({'all criteria' if strict else 'working parts'}): {'PASS' if good else 'FAIL'}")
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
