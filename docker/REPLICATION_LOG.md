---
venue: ICRA
year: 2025
repo: RuiHuangNUS__MARS-Reconfig
url: https://github.com/RuiHuangNUS/MARS-Reconfig
commit: fe109c3
paper: Robust Self-Reconfiguration for Fault-Tolerant Control of Modular Aerial Robot Systems
languages: Python, Lua (inside the CoppeliaSim scenes)
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/demo/run_demo.py, docker/demo/cm_check.py, docker/demo/run_script.py, docker/demo/extra.py, docker/demo/CM1_5bace5d.py, docker/sim/{Dockerfile,Dockerfile.dockerignore,run_scene.sh,pose_logger.lua,analyse.py}
base_image: python:3.9-slim-bookworm
gpu_required: "no"
data: bundled (cases in the scripts, README GIFs as reference)
demo: "Algorithms 1 and 3 as released on 3x2 and 3x3, compared with the README GIFs, Tables I and II, Fig. 3 and an own calculation of the controllability margin"
run_command: "docker build -t mars-reconfig:demo . && docker run --rm mars-reconfig:demo"
result: partial
result_detail: "The margin function is right: the five controllable rows of Table I and 7 of 8 values of Fig. 3 agree to 4 decimals and with an own calculation, and the middle position is the best by enumeration. Algorithm 3 moves the units of the README GIFs in the same order (in 3x3 some places have equal margins and can be exchanged), but its printed margins differ from Fig. 3 (0.825 kg instead of 0.925 kg, and units that still have to move are not counted). Algorithm 1 as released gives wrong margins and keeps the worst position; with the authors' earlier CM1.py and the comparison reversed it gives the README result. The two CoppeliaSim scenes fly in 4.10: one unit at a time docks in 7 of 7 runs, two units together in 8 of 10 (twice they touch out of line and slide without docking). Criteria: A, B, C FAIL, D ok"
fixes: "numpy, scipy and matplotlib added (README names only imageio); Matplotlib Agg; M, N and case set in copies; no upstream file edited; the earlier CM1.py and the reversed comparison are only reported, not counted"
image_size: 410 MB
build_minutes: 1
date: "2026-12-24"
---

## Summary

Partial. The Python part runs headless in about 2 minutes. The core of the paper, the controllability margin (CM), is correct:
the authors' function gives the controllable rows of Table I and almost all of Fig. 3 to 4 decimals. An own calculation from the equations agrees,
and an enumeration confirms that the middle position is the best place for a failed unit.

The released scripts do not give these numbers directly:

- **Algorithm 1** gives wrong margins, because the last change of `CM1.py` (commit 8bc5137) no longer fits it. It also
  keeps the position with the *lowest* margin. With the earlier `CM1.py` from the history and the comparison reversed, it
  gives the README values and the right position.
- **Algorithm 3** moves the units of the README GIFs in the same order and reaches the same shape. In 3x2 all places are the same too; in 3x3 some units
  can end in each other's place, because several places have exactly the same margin. The printed margins differ from Fig. 3, because
  `CM.py` uses 0.825 kg per unit and the paper's numbers need 0.925 kg, and because one of the two printed values counts only the units already in their final place
  (as a comment in the code says).

The two CoppeliaSim scenes were run unchanged, headless, in version 4.10 (4.6, the version of the authors, is no longer offered). They have a live controller with fixed gains
and hard-coded moves, so they test the flight and not the planning method. Moving one unit at a time worked in 7 of 7 runs. Moving two units together worked
in 8 of 10; in the other two the pair touched the structure slightly out of line and slid along it without docking. The tracking errors (Figs. 6 and 7) and the
baseline [11] are not checked: neither is in the repository.

## Repository

- `Algorithm/`: Algorithm 1 with `CM1.py`; Algorithm 3 with `CM.py`, for full (one unit at a time) and partial disassembly (groups).
  Algorithm 2, the search for the smallest controllable subassembly, is only a stub (`minn_controllability.py`). The set is given by hand
  (`minimum_assembly_idx`), and the planners do not use it.
- `Simulation/`: two scenes for CoppeliaSim 4.6, 3x2, full and partial disassembly.
- `Picture/`: GIFs written by the same scripts, with CM values for Algorithm 1. They are the reference outputs.
- One branch, no releases, no issues (24 December 2026).

## Steps

1. Read the paper (arXiv v1, text and page images), the code, its history and the GIFs.
2. Wrote the pass criterion before the first run. The code had been read, so problems in A and B were expected:
   - A: Algorithm 1 as released (only M and N set) gives the CM values of the README GIFs within 0.001 and chooses the middle.
   - B: Algorithm 3 as released (only `case` set) gives the moves of the GIFs, reaches the target, all CM above 0, and the 3x2 values
     within 1 % of Fig. 3.
   - C: the authors' CM function with 0.925 kg gives Table I (rows 1 to 5), Table II and Fig. 3 within 0.001; rows 6 to 8 of Table I negative.
   - D: an own calculation agrees, and the enumeration confirms the best positions.
   - PASS needs all four. Without the simulation, the result can be `partial` at most.
3. Built the image (Python 3.9 as in the `.pyc` files, imageio 2.9.0 as in the README) and ran the demo as non-root user:
   D ok; A, B and C fail. The criterion was not changed. Three complete runs, the same result; the first two compared line by line, equal.
4. Looked for the causes with `extra.py` and the history of `CM1.py` (next section).
5. Read the scripts inside the scenes with a small own decoder. The file format is in the open source of CoppeliaSim's
   library (Huffman packing and a simple text encoding).
6. Afterwards, ran both scenes in CoppeliaSim 4.10 (section "CoppeliaSim scenes"). The scenes write to `D:\` and `E:\`; on Linux this
   creates files with that name in the working folder, so nothing had to be changed.

## Result

```
[A] 3x2 CM README (0, 1):3.4264 (1, 1):4.2776
[A] 3x2 CM ours   (0, 1):1.7274 (1, 1):1.7274 -> values DIFFER; chosen as optimal (0, 1) -> WRONG
[A] 3x3 CM README (0, 1):7.2786 (0, 2):6.8143 (1, 1):8.1047
[A] 3x3 CM ours   (0, 1):1.7274 (0, 2):0.7075 (1, 1):1.7274 -> values DIFFER; chosen as optimal (0, 2) -> WRONG
[info2] 3x2 CM ours   (0, 1):3.4264 (1, 1):4.2776 -> values ok; chosen as optimal (1, 1) -> ok
[info2] 3x3 CM ours   (0, 1):7.2786 (0, 2):6.8143 (1, 1):8.1047 -> values ok; chosen as optimal (1, 1) -> ok
[B] 3x2 Fig. 3:   3.4264 2.4895 4.2776 3.0063 4.2776
[B] 3x2 full: CM 3.6228 2.7130 3.4295 3.4295 4.2776 (within 1 %: False)
[B] 3x2 units moved [1, 4] (README [1, 4]); target reached: full True, partial True
[B] 3x3 units moved [1, 2, 3] (README [1, 2, 3]); target reached: full True, partial True
[demo] criteria: A FAIL, B FAIL, C FAIL, D ok
[demo] working parts: margin function (Table I, 7 of 8 values of Fig. 3) ok; own calculation ok; Algorithm 1 with the two changes ok; units moved and targets of Algorithm 3 ok
[demo] RESULT (working parts): PASS
```

All four GIFs of Algorithm 3 have the same number of frames as in the README (31, 13, 46, 13), and at most 0.9 % of the pixels differ in any frame.
Three of them are the same (0.02 %). In the full 3x3 GIF the difference is real, but below our limit of 1 %: in the README unit 2 goes to the right and unit 3 to the middle of the new row, and
in our run the other way round. At 0.825 kg the free places have the same margin (5.6314 for all three, then 6.4359 for both), so rounding decides. With another
OpenBLAS kernel (`OPENBLAS_CORETYPE=Haswell`) the same script takes a third order.

`info2` is Algorithm 1 with the `CM1.py` of commit 5bace5d and the highest instead of the lowest CM kept.

### Margins, paper against the authors' function (0.925 kg, 0.53 m) and our own calculation

| Case | Paper | Authors' function | Own |
| --- | --- | --- | --- |
| Table I: no failure | 5.4120 | 5.4120 | 5.4120 |
| One failed, middle / corner | 4.2776 / 3.4264 | 4.2776 / 3.4264 | 4.2776 / 3.4264 |
| Two failed, rows 4 / 5 | 2.7473 / 2.4106 | 2.7473 / 2.4106 | 2.7473 / 2.4106 |
| Two failed, row 6 (uncontrollable) | -0.0037 | -0.0037 | -2.2090 |
| Row 7 (uncontrollable) | -0.0286 | -0.0286 | -5.0792 |
| Row 8 (uncontrollable) | -0.0676 | -0.0467 and -0.0176 (second computer: -0.0676 and -0.0176) | -0.2186 |
| Table II, rotor 1 / 2 / 3 / 4 | 5.2697 / 4.9604 / 4.9504 / 4.9604 | 5.2525 / 4.9604 / 4.9604 / 5.0654 | same as authors' function |
| Fig. 3 green, steps 2 to 5 | 2.4895, 4.2776, 3.0063, 4.2776 | 2.4895, 4.2776, **3.3642**, 4.2776 | same |
| Fig. 3 black step 3; purple 3, 4; blue 2 | 4.4344; 3.5899, 2.6545; 0.3061 | equal to 4 decimals | same |

- **Fig. 3, step 4**: for the five units drawn we get 3.3642. The value of the paper, 3.0063, comes out to 4 decimals when the moments are taken about the
  centre of mass of the six units of step 3, that is, before unit 4 leaves. The other steps use the centre of mass of the units that are left. The black and
  purple label at step 2 (3.5899) is drawn at about 1.5; we get 1.5355 for the black configuration.
- **Table II** is obtained to 4 decimals when the units are 0.265 m apart along the long side, as in the released `CM1.py`, instead of
  0.53 m. Table I needs 0.53 m (with 0.265 m the corner gives 3.5216, not 3.4264). At 0.53 m, the range is 4.9604 to 5.2525,
  so the conclusion (the orientation matters) stays.
- **Fig. 8** has no labels. CM of the whole structure along the released 3x3 plan, 0.925 kg: 7.279, 6.361, 7.659, 6.652, 7.958, 6.996, 8.105 (unit failed).
  The dashed blue line, read by eye, is within about 0.1 of these. With one failed rotor, 8.118 and 7.216 in turn, as the solid line.

### Why the released scripts differ

- `CM1.py`, commit 8bc5137 (May 2025): six fixed positions are used for any M and N, so a 3x3 run has only six units. The codes changed to
  0 = healthy, 1 to 4 = one rotor failed, 5 = unit failed. `Algorithm1` still writes 0 for the failed unit and 1 for the healthy ones. So the
  healthy units are computed with one failed rotor and the failed unit as healthy. The change fits its own test at the end of the file and Table II.
- `Algorithm1_Find_Optimal_Reconfiguration.py`, line 205: `if difference < min_difference` keeps the lowest CM. The result is only drawn and not saved
  (line 255 has no `save_path`), so this is easy to miss.
- `CM.py`, line 14: 0.825 kg. With 0.925 kg (one constant), the 3x2 run prints 3.4264, 2.4895, 3.3642, 3.3642, 4.2776: the start, step 2
  and the end agree with Fig. 3.
  The 3x2 moves stay the same. In 3x3 the units move in the same order, but units 1 and 2 change places, so unit 1 goes to the middle, which has the highest margin. In the README GIF it goes to the left, which is possible only with 0.825 kg.
- Algorithm 3 prints "assembly ... cm" for the units already in their final place, without those that still have to move
  (`curr_assembled_pos` in `single_arrangement.py`; the comment there says "the cm value of new assembling units"). Line 10 of Algorithm 3 in the paper adds the unit to the whole structure P, which gives 4.2776 at step 3.
  In both cases the choice of place is the same as in Fig. 3.

### Independent checks

- Own CM from eqs. (3) to (8): facets of the reachable set, a linear program for controllability, and a convex hull as third way for one case. All
  positive margins agree with the authors' function within 1e-6.
- All positions without using symmetry: one failed unit is best in the middle for 3x2 (4.2776, both middle cells) and in the centre for 3x3 (8.1047; edge 7.2786, corner 6.8143).
- One failed rotor: for 3x2 the middle cells are best (5.2697 for two of the four orientations). For 3x3 it hardly matters: the margin is 8.1029 to 8.1180, and 16 of
  the 36 cases, corners included, equal the margin without failure.
- All orders and places for the same units, one at a time: 4 feasible plans for 3x2, 36 for 3x3. The released plans have the best possible lowest CM (2.4895 and 6.3607).
  For 3x3, another order (2, 1, 3) has the same lowest CM and a slightly higher sum (43.87 against 43.73).
- **Negative margins only have a meaningful sign.** For points outside, eq. (8) asks for the distance to the boundary. `acai()` returns minus the smallest
  absolute value over all planes (`CM.py`, line 76). The planes also include arbitrary ones when three chosen rotors do not define one, for example with failed rotors.
  Two units with one failed: the function gives values from -0.0 to -1.41, depending only on which unit is failed, the direction and the mass (0.825 or 0.925 kg);
  the distance is 3.51 or 4.22. The -0.2824 in the text for the baseline was not obtained, but the state is indeed uncontrollable.
- Partial disassembly: the scripts compute no CM. Ours: 0.3061 for 3x2 (as in Fig. 3) and 4.2776 for 3x3, both controllable.

### Baseline comparison

The baseline [11] is not in the repository and was not reimplemented. From the figure: 11 steps against 6 and 2, which gives 45.45 % and
81.8 % fewer steps, as stated. For the drawn subassemblies we get 4.2776, 1.3736 and an uncontrollable pair (one unit failed), and 4.9604 or 5.2697, 1.5750 and 0.7081 or 0.7875 (one rotor
failed); this fits the purple lines. We did not find how the improvements of 264.50 % and 138.63 % are computed. The paper gives no computation times, only
the order O(m²n²).

### CoppeliaSim scenes

Run on 2026-12-24 with CoppeliaSim Edu 4.10.0 rev0 (official download), hidden window, software rendering, no network. The scene files and their
scripts are the authors'; the pose logger and the analysis (`docker/sim/`) are ours. The criterion was written before the download and not changed:
S1 the last docking happens within 600 s of simulated time; S2 the moving units get more than 0.45 m away from the others, which keep their shape; S3 the final shape is the 3x2 rectangle with the failed unit in the middle,
each unit within 0.05 m; S4 height within 0.5 m, roll and pitch below 20 degrees. Three runs per scene must pass; more runs were added after the third partial run did not dock.

| | Full disassembly (unit 1, then unit 4) | Partial disassembly (1 and 4 together) |
| --- | --- | --- |
| Runs | 7 | 10 |
| Docked in the right shape (S1 to S4) | 7 | 8 |
| First three runs, which decide the criterion | 3 of 3: **pass** | 2 of 3: **fail** |
| Last docking, simulated time | 54 to 58 s | 35 to 37 s |
| Largest position error in the final shape | 1.2 to 2.7 cm | 2.1 to 2.7 cm |
| Height deviation / largest roll or pitch | below 1 cm / 1.3 degrees | 1.1 cm / 1.4 degrees |
| Largest yaw of the structure during the run | 3.7 to 6.6 degrees | 2.3 to 4.8 degrees |

- **The two runs without docking.** The pair arrives with the drones touching (centres 0.36 to 0.37 m apart, 0.35 m is the docked distance) and a sideways offset of a few centimetres. The scene docks only when the mean distance to the target
  is below 0.02 m. The offset then grows slowly instead of closing: 12 cm at 93 s in one run, 32 cm at 447 s in the other. Both were ended by our limit on real time (at 102 and 447 s of simulated time), so
  the full 600 s were not reached. In the six good runs checked the offset is below 2 cm at contact. There is no recovery step in the scene. Runs differ because the propeller particles use `math.random`.
- **Fig. 5 (full disassembly, yaw of the failed unit).** The docking times fit: 27 to 31 s and 54 to 58 s, about 29 and 53 s in the figure. The yaw range from 3 s before to 10 s after a docking is 1.1 to 5.5 degrees in the first six runs
  (paper: "approximately 1°"), above 3 degrees in 2 of the 12 dockings. The structure also turns away from zero by up to 6.6 degrees, against about 1.5 in the figure. The version of the simulator, or that of the scene, may explain it; not known.
- **Docking is not a contact mechanism.** The script attaches the unit to a force sensor of its neighbour when it is close enough, so the shape cannot open again, and "the others keep their shape" holds by construction.
- **Control check (ours, one run).** With the roll, pitch and yaw gains of the group set to those of a single unit (1 instead of 3, 5.07 and 20.13) and the thrust unchanged, the units still dock (at 73 s), but the structure turns by up to 91 degrees and drifts 0.30 m
  (0.04 to 0.13 m before). So the tuned gains matter for the yaw.

From reading the scripts (one Lua script per scene; only CoppeliaSim's own graph module is needed):

- The flight is a live dynamic simulation: a controller per drone, with the structure and comments of CoppeliaSim's standard quadcopter example ("This control algo was quickly
  written ... SIMPLE example"), sends forces to the propellers. It is not a recorded motion.
- The reconfiguration is scripted: a state machine with fixed units ({1}, then {4}; or {1, 4}) and fixed waypoints. This is the plan of
  Algorithm 3, written by hand. The scene computes no CM and reads no plan.
- The fault-tolerant control is a set of fixed gains per configuration. In the four-unit part, only units 2 and 6 have gains above 0 (twice the normal thrust);
  units 3 (failed) and 5 give none.
- The spacing is 0.35 m; the algorithms use 0.53 m.
- Position (both scenes), angle and acceleration (full scene) are written to `D:\` or `E:\`.
- The spiral tracking of Figs. 6 and 7 is not in these scenes: the state for it (`State == 66`) is never reached, and its trajectory is commented out.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/RuiHuangNUS__MARS-Reconfig.git
cd RuiHuangNUS__MARS-Reconfig
docker build -t mars-reconfig:demo .
docker run --rm mars-reconfig:demo
docker run --rm mars-reconfig:demo python3 /mars/docker/demo/extra.py   # causes, all plans, subassemblies
```

Simulation, only after reading and accepting the CoppeliaSim Edu terms (217 MB download, image 1.1 GB):

```bash
docker build -f docker/sim/Dockerfile --build-arg ACCEPT_COPPELIASIM_EDU_LICENSE=yes -t mars-sim .
mkdir -p out && chmod 777 out
docker run --rm --network none -v "$PWD/out:/out" mars-sim full      # or: partial; about 2 minutes, up to 30 if it does not dock
```

The first version of the demo ended with FAIL and exit code 1. The four criteria and their limits are unchanged, but the exit code now covers only the
working parts (`-e STRICT=1` asks for all four). To keep the GIFs and logs, see the header of the `Dockerfile`.

## Limitations / notes

- Not covered: trajectory tracking (Figs. 6 and 7) and the baseline code.
- The scenes were run in CoppeliaSim 4.10, not in 4.6. The site offers 4.11, 4.10, 4.3 and 4.1. CoppeliaSim Edu is only for students, teachers, professors, schools and universities; the program is not part of this
  repository, and `docker/sim/Dockerfile` builds only for someone who states that they accept its terms. Do not publish that image.
- With a partly failed unit, the earlier `CM1.py` always assumes two failed rotors, whatever `rotor_faults` says. The README GIFs only show complete failure.
- The versions of numpy, scipy and matplotlib are our choice.
- CPU only.

## Reviewer note (2026-12-24)

- The Python part was built and run again on a second computer, with the same margins, moves and chosen positions. Only a value of row 8 of Table I changed (see the table): for
  uncontrollable cases the number depends on how `null_space` picks a vector, and only its sign has a meaning.
- A second margin calculation, written apart from the first, gives the same values for Tables I and II and Fig. 3.
- Corrections: the places in the full 3x3 GIF differ from the README (equal margins, see above), and this was hidden by our limit of 1 %; the reference point behind the 3.0063 of Fig. 3 was found, and the rotors of Table II are now listed with the axes of `CM1.py` (the order was different before).
- The CoppeliaSim runs were not repeated on the second computer.
- Algorithm 1 with `git checkout 5bace5d -- Algorithm/CM1.py` and the comparison of lines 160 and 205 reversed was run as a separate copy, for 3x2 and 3x3: README values, and the middle is chosen.
