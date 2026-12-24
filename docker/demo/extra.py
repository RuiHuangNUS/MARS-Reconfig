"""For information (not part of the pass criterion): what explains the differences, with own calculation.

usage: python3 /mars/docker/demo/extra.py
"""
import shutil
import subprocess
import sys
from itertools import permutations

import numpy as np

import cm_check
import run_demo
from cm_check import margin

OK, KO = (1, 1, 1, 1), (0, 0, 0, 0)
ROTOR1 = (0, 1, 1, 1)


def connected(cells):
    todo, seen = [cells[0]], {cells[0]}
    while todo:
        x, y = todo.pop()
        for c in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
            if c in cells and c not in seen:
                seen.add(c)
                todo.append(c)
    return len(seen) == len(cells)


def value(cells, dead, state=KO, mass=cm_check.MASS):
    return margin(cells, [state if c == dead else OK for c in cells], mass=mass)


def sequence(start, dead, moves, **kw):
    """CM of the whole structure that holds the failed unit, after each removal and each docking."""
    cells, out = list(start), [value(start, dead, **kw)]
    for old, new in moves:
        cells = [c for c in cells if c != old]
        out.append(value(cells, dead, **kw))
        cells = cells + [new]
        out.append(value(cells, dead, **kw))
    return out


def exhaustive(start, dead, movers, places):
    """All orders and places for one unit at a time, moving no other unit. Best lowest CM and best sum."""
    cache, plans = {}, []

    def cached(cells):
        key = frozenset(cells)
        if key not in cache:
            cache[key] = value(sorted(key), dead)
        return cache[key]

    for order in permutations(movers):
        for spots in permutations(places):
            cells, cms = list(start), []
            for old, new in zip(order, spots):
                rest = [c for c in cells if c != old]
                cells = rest + [new]
                if not (connected(rest) and connected(cells)):
                    break
                cms += [cached(rest), cached(cells)]
            else:
                plans.append((min(cms), sum(cms), list(zip(order, spots))))
    return plans


def show(label, values):
    print(f"{label:52s} " + " ".join(f"{v:.4f}" for v in values))


def main():
    # 3x2: x to the right, y up, unit 3 at (2, 1). Moves of the released plan (README GIF).
    start2, dead2 = run_demo.grid(3, 2), (2, 1)
    plan2 = [((0, 1), (3, 1)), ((0, 0), (3, 0))]
    # 3x3: unit 8 at (1, 0); units 1, 2, 3 of the top row go below.
    start3, dead3 = run_demo.grid(3, 3), (1, 0)
    plan3 = [((0, 2), (0, -1)), ((1, 2), (2, -1)), ((2, 2), (1, -1))]
    print("1. CM of the whole structure along the released plans")
    show("3x2, 0.925 kg (Fig. 3 green)", sequence(start2, dead2, plan2))
    show("3x2, 0.825 kg as in CM.py", sequence(start2, dead2, plan2, mass=0.825))
    show("3x3, 0.925 kg, unit failed (Fig. 8 blue, dashed)", sequence(start3, dead3, plan3))
    show("3x3, 0.925 kg, rotor 1 failed", sequence(start3, dead3, plan3, state=ROTOR1))
    show("3x3, 0.825 kg as in CM.py", sequence(start3, dead3, plan3, mass=0.825))

    print("2. Algorithm 3 with 0.925 kg in CM.py (one constant changed), printed by the authors' code")
    for case in ("3x2", "3x3"):
        work = run_demo.OUT / f"alg3_{case}_0.925"
        run_demo.OUT.mkdir(parents=True, exist_ok=True)
        shutil.copytree(run_demo.ROOT / "Algorithm", work)
        for name, old, new in (("CM.py", "m_unit = 0.825", "m_unit = 0.925"),
                               ("Algorithm3_Plan_Disassembly_Assembly_Sequence.py", "case = '3x2' ", f"case = '{case}' ")):
            text = (work / name).read_text(encoding="utf-8")
            (work / name).write_text(text.replace(old, new, 1), encoding="utf-8")
        proc = subprocess.run([sys.executable, "Algorithm3_Plan_Disassembly_Assembly_Sequence.py"], cwd=work,
                              capture_output=True, text=True, timeout=1200, check=True)
        for line in proc.stdout.splitlines():
            if "cm" in line:
                print(f"   {case} {line}")

    print("3. All one-unit-at-a-time plans with the same units and places")
    for label, start, dead, plan in (("3x2", start2, dead2, plan2), ("3x3", start3, dead3, plan3)):
        plans = exhaustive(start, dead, [a for a, _ in plan], [b for _, b in plan])
        cms = sequence(start, dead, plan)[1:]
        low, total = max(p[0] for p in plans), max(p[1] for p in plans)
        print(f"   {label}: {len(plans)} feasible plans; released plan lowest CM {min(cms):.4f}, sum {sum(cms):.4f}; "
              f"best lowest CM {low:.4f}, best sum {total:.4f}; first of the best: "
              f"{max(plans, key=lambda p: (round(p[0], 9), p[1]))[2]}")

    print("4. Partial disassembly and the sub-assemblies drawn for the baseline (unit failed / rotor 1 failed)")
    for label, cells, dead in (
            ("2x2 left when units 1, 4 move (3x2 partial)", [(0, 0), (1, 0), (0, 1), (1, 1)], (1, 1)),
            ("2x3 left when the top row moves (3x3 partial)", run_demo.grid(3, 2), (1, 0)),
            ("row of 3, failed unit in the middle", run_demo.grid(3, 1), (1, 0)),
            ("2 units, one failed", run_demo.grid(2, 1), (1, 0))):
        mod_value = run_demo.authors_acai(run_demo.load_cm(), cells, run_demo.failed(cells, {dead}))
        rotor = [value(cells, dead, state=tuple(int(j != k) for j in range(4))) for k in range(4)]
        print(f"   {label:46s} {value(cells, dead):.4f} (authors' function {mod_value:.4f}) / "
              + " ".join(f"{v:.4f}" for v in rotor))

    print("5. Table II (rotor k of unit 1 failed): pitch 0.53 m, and 0.265 m along the long side as in the released CM1.py")
    cells = run_demo.grid(3, 2)
    for label, squeeze in (("0.53 m", 1.0), ("0.265 m", 0.5)):
        # CM1.py lists the three units of a row along its y axis
        layout = [(row, col * squeeze) for col, row in cells]
        show(f"   {label}", [margin(layout, [tuple(int(j != k) for j in range(4))] + [OK] * 5) for k in range(4)])
    show("   paper", [5.2697, 4.9604, 4.9504, 4.9604])
    layout = np.array([(row, col * 0.5) for col, row in cells])
    show("   unit failed at 0.265 m: corner, middle", [margin(layout, [KO if i == d else OK for i in range(6)]) for d in (0, 1)])


if __name__ == "__main__":
    main()
