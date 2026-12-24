"""Run one of the authors' scripts unchanged and save the variables that it does not print.

usage: run_script.py <script.py> <out.json>   (current folder = a copy of Algorithm/)
"""
import json
import os
import runpy
import sys

sys.path.insert(0, os.getcwd())
state = runpy.run_path(sys.argv[1], run_name="__main__")
out = {}
if state.get("best_configuration") is not None:
    out["best"] = [[r.x, r.y] for r in state["best_configuration"] if r.faulty]
for key in ("temp_G", "G"):
    if key in state:
        graph = state[key]
        out[key] = {"coord": graph.coord.tolist(), "working": graph.is_working.tolist()}
with open(sys.argv[2], "w", encoding="utf-8") as handle:
    json.dump(out, handle)
