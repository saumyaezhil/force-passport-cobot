#!/bin/bash
# runs the same 40 joints with the fixed limit, then with the passport limit; results are appended to ~/results_p2.csv
for mode in fixed passport; do
  pkill -f gzserver; sleep 3
  ros2 launch force_passport_sim pullout.launch.py limit_mode:=$mode trials:=${1:-40} gui:=false
done
pkill -f gzserver
