#!/bin/bash
# run_scene.sh full|partial [wall limit in s] : one headless run of an unchanged scene; results in /out
set -u
kind=${1:-full}; limit=${2:-1800}
[ "$kind" = full ] && export FINAL_STATE=16 || export FINAL_STATE=9
export RUN_LIMIT=${RUN_LIMIT:-600} LIBGL_ALWAYS_SOFTWARE=1
mkdir -p "/out/$kind" && cd "/out/$kind" || exit 1   # the scenes write files named "D:\..." or "E:\..." here
sed "s|'/out/|'/out/$kind/|g; s|0,'/out/'|0,'/out/$kind/'|" /opt/sim_tools/pose_logger.lua > /tmp/logger.lua
timeout "$limit" xvfb-run -a -s '-screen 0 1280x1024x24' /opt/coppeliasim/coppeliaSim.sh -h -a/tmp/logger.lua "/scenes/3x2_${kind}_disassembly.ttt" > log.txt 2>&1
echo "exit $?"
python3 /opt/sim_tools/analyse.py "$kind" "/out/$kind"
