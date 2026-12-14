#!/usr/bin/env bash
# Design memo (public repo, 2026-12)
# Role: one lockstep simulation run of goal1/real_prep5/stall/sim_diag.py with the official setting of the demos (options shared by
#   all demos below; per-demo arguments in demo/run_demo.sh). Needs Isaac Sim python, the GPU MPC library, ROS 2 paths
#   (env_check/scripts/run_isaac_ros.sh), the built ws/ (effmass_msgs, effmass_robot) and the robot model in goal1/fr3v2_1/ (not in this repo).
# Usage: sim_night.sh <out prefix> <person npz> <scene json> <uniform|effmass> <seed> <leg timeout s> [more sim options]
#   DRY_RUN=1: print the command (one argument per line) instead of running it.
# sim_night.sh - night 2026-12-08: copy of opt1208/shift/y1207/sim_one.sh WITHOUT the GPU lock (gpu_run.sh) and nice: night_runner.py
# takes flock goal1/real_prep5/.gpu.lock + nice 19 + setsid timeout itself (session rule: one lock, held by the runner only).
# Per-scene options (--sim-q0, --duration, ...) are passed as extra args; argparse keeps the last value.
# Give joint lists as --sim-q0=<q> (with '='): argparse reads a value that starts with '-' as a new option.
# sim_one.sh <out prefix> <human npz> <scene json> <uniform|effmass> <seed> <leg timeout s> [more sim options] - opt1207/headon (2026-12-07):
# ONE lockstep run of the 11-25 sim copy goal1/real_prep5/stall/sim_diag.py (the tool of the 12-03 / 12-05 simulations) with the official
# setting of today's real replays: PRESET real of night1122/harness/run_sim.sh + the .h1_choice MPC_EXTRA options + real_run.sh
# --speed 0.5 --smooth (profile = today's t41 profile copy, --lim-ref cmd --lim-v 0.5) + --human-eta-max 0.25 --human-other-d-base 0.10
# --human-other-k-gain 0 (uniform) / 0.10 (effmass), mass mode human; start joints = today's real home (--sim-q0, t41 meas_q[0]); scenes
# with more than 2 goals get --goal-cycle 1 (as real_run.sh). Why not run_sim.sh: it fixes RIR_DOMAIN_ID 81; this run uses domain 77
# (sim_diag does not start rclpy anyway). GPU: gpu_run.sh takes goal1/real_prep5/.gpu.lock itself (not taken here again), nice -n 19.
# Skips a run whose <out>_summary.json exists. Log <out>_mpc.log.
set -u
OUT=$(realpath -m "${1:?out}"); HN=$(realpath "${2:?npz}"); SJ=$(realpath "${3:?scene}"); ME=${4:?method}; SEED=${5:?seed}; LEG=${6:?leg s}; shift 6
G=${EFFMASS_ROOT:-$HOME/effmass_mpc}/goal1; P5=$G/real_prep5
PROF=$G/real_prep4/real_c1k_effmass_none_t41_1207_145648_profile.yml
HOMEQ=0.002,-0.779,-0.005,-2.355,-0.005,1.578,0.769
[[ $ME == uniform || $ME == effmass ]] || { echo "method uniform|effmass"; exit 2; }
[[ ${DRY_RUN:-0} != 1 && -f ${OUT}_summary.json ]] && { echo "exists $OUT"; exit 0; }
[[ -e $P5/REAL_RUN_ACTIVE ]] && { echo "REAL_RUN_ACTIVE -> stop"; exit 75; }
[[ ${DRY_RUN:-0} == 1 ]] || mkdir -p "$(dirname "$OUT")"
OK=0; KG=(); [[ $ME == effmass ]] && { OK=0.10; KG=(--human-k-gain 0.10); }
GC=(); python3 -I -c "import json,sys; s=json.load(open(sys.argv[1])); sys.exit(0 if len(s['goals_wxyz']) > 2 else 1)" "$SJ" && GC=(--goal-cycle 1)
PRE=(--k 1 --acc-clip 1 --warm-reset 1 --lim-ref cmd --lim-v 0.50 --hsel topk --hsel-k 3 --hsel-every new --human-jump-filter 1 --hjf-mode anchor
     --human-vel-clean 1 --human-d-base 0.10 --human-field 1 --hf-wt 100 --infeas-escape 1)
RUN=(); [[ ${DRY_RUN:-0} == 1 ]] && RUN=(printf "%s\n")
"${RUN[@]}" env EFFMASS_WS=1 RIR_DOMAIN_ID=77 RIR_LOCALHOST_ONLY=1 RIR_RMW=rmw_fastrtps_cpp RIR_FASTRTPS_PROFILE="" ROS_METHOD=min \
  ${EFFMASS_ROOT:-$HOME/effmass_mpc}/env_check/scripts/run_isaac_ros.sh $P5/stall/sim_diag.py --out "$OUT" "${PRE[@]}" \
  --profile "$PROF" --scene-json "$SJ" --sim-human "$HN" --duration 31 --sim-q0="$HOMEQ" \
  --human shm --human-frame "$G/config/live_frame_rp5.yml" --rec-human 1 --mppi-seed "$SEED" \
  --human-base-exclude "$G/config/base_exclude.yaml" --human-shoulder 1 --rec-plan 1 --human-robot-exclude link0,link1 --human-mass-mode human \
  --human-method "$ME" "${KG[@]}" --human-eta-max 0.25 --human-other-d-base 0.10 --human-other-k-gain $OK \
  --arrive-pos-tol 0.05 --leg-timeout "$LEG" "${GC[@]}" "$@" > "$([[ ${DRY_RUN:-0} == 1 ]] && echo /dev/stdout || echo "${OUT}_mpc.log")" 2>&1
rc=$?
echo "$(date +%T) $(basename "$OUT") rc $rc"
exit $rc
