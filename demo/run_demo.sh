#!/usr/bin/env bash
# Design memo (public repo, 2026-12)
# Role: run one demo case in one line with the official setting (the arguments of the runs behind the published tables).
# Usage: demo/run_demo.sh <main|main_nohuman|stop> <uniform|effmass> <seed> <person npz> <out prefix>
#   main         main demo (pass beside the left elbow), scene demo/main/scene_main_1.json, 15 s, start at the scene's q_start
#   main_nohuman the same scene with the person moved 10 m aside (no-person reference path), 40 s
#   stop         stop demo (head-on approach to the left forearm), scene demo/stop/scene_final.json, legs of 6 s, home start
# The person npz is not published (see README); DRY_RUN=1 prints the simulation command instead of running it.
# In/out: -> <out>_steps.npz, <out>_human.npz, <out>_summary.json, <out>_mpc.log (demo/sim_night.sh).
# Why: the per-demo arguments live in one place; sim_night.sh keeps the options shared by all demos.
set -u
D=$(dirname "$(realpath "$0")"); DEMO=${1:?main|main_nohuman|stop}; ME=${2:?uniform|effmass}; SEED=${3:?seed}; HN=${4:?person npz}; OUT=${5:?out prefix}
case "$DEMO" in
  main)         exec "$D/sim_night.sh" "$OUT" "$HN" "$D/main/scene_main_1.json" "$ME" "$SEED" 15.00 --sim-q0 "" --duration 15.00 ;;
  main_nohuman) exec "$D/sim_night.sh" "$OUT" "$HN" "$D/main/scene_main_1.json" "$ME" "$SEED" 40.00 --sim-q0 "" --duration 40.00 --sim-shift 0,10,0 ;;
  stop)         exec "$D/sim_night.sh" "$OUT" "$HN" "$D/stop/scene_final.json" "$ME" "$SEED" 6 ;;
  *) echo "demo: main | main_nohuman | stop"; exit 2 ;;
esac
