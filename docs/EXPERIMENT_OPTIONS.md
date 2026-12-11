# EXPERIMENT_OPTIONS: MPC 프로그램 옵션

실물 MPC 프로그램(`goal1/scripts/rp2_mpc_rt.py`, 옵션 108개)과 lockstep 시뮬 사본(`goal1/real_prep5/stall/sim_diag.py`, 109개)의 옵션을 셋으로 나눴다. 실험할 때마다 옵션을 더해 왔고, 기본값은 늘 그 이전 동작이다. 그래서 기본값만으로는 데모가 재현되지 않는다. 공식 설정은 아래 1의 값이다.

- 표는 `goal1/real_prep5/opt1208/public_stage_tools/options_table.py`로 만들었다. 공식 값은 `DRY_RUN=1 demo/run_demo.sh`가 실제로 내는 명령에서 읽었다(손으로 옮겨 적지 않음).
- 도움말은 코드의 help 문자열을 150자에서 자른 것이다.
- 데모 프로필 `goal1/real_prep4/real_c1k_effmass_none_t41_1207_145648_profile.yml`(`--profile`)에는 옵션이 아닌 MPC 설정이 들어 있다. MPPI 반복 3, 구 속도 비용(0.4 m/s, 거리 10 m, 가중치 3e5), 자세 회전 가중치 200, 사람 형상 등속 이동(cv), 구 속도 상한 0.5 m/s, 로봇 설정 `goal1/fr3v2_1/fr3v2_1_acc10.yml`이다.
- 옵션을 지우거나 기본값을 올리는 일은 아직 하지 않았다. 후보는 `docs/CLEANUP_CANDIDATES.md`에 있다.

## 1. 공식 설정에서 쓰는 옵션과 그 값 (36개)

메인 데모(`main`, `main_nohuman`)와 멈춤 데모(`stop`), 두 방식(`uniform`, `effmass`) 공통이다. 값이 다르면 칸에 나눠 적었다. "default"는 옵션을 주지 않았을 때의 값이다.

| option | demo value | default | help |
|---|---|---|---|
| `--acc-clip` | 1 | 0 | (real_prep3) 1: clip the differenced acceleration / velocity of the published first point |
| `--arrive-pos-tol` | 0.05 | None | (arrtol) arrival position tolerance of the goal switch, m (default POS_TOL_M 0.01) |
| `--duration` | main 15.00, main_nohuman 40.00, stop 31 | 180.0 | measured loop length, s (wall clock) |
| `--goal-cycle` | 1 | 0 | (demo) 1: visit all goals of the scene in order (0 = A <-> B toggle, as before) |
| `--hf-wt` | 100 | 0.0 | (H2 field) field height W (cost units, as the pose cost) |
| `--hjf-mode` | anchor | 'hold' | (H2 jf) hold = the first rule (default); anchor = rp5_jump_filter.AnchorFilter |
| `--hsel` | topk | 'off' | (OVERNIGHT_H1) human shapes used by the effective-mass cost: off = all (as before); topk = the K segments with the shortest time to collision (gap min |
| `--hsel-every` | new | 'new' | (OVERNIGHT_H1) select on new human data or every step |
| `--hsel-k` | 3 | 3 | (OVERNIGHT_H1) K for --hsel topk |
| `--human` | shm | 'off' | (real_prep5 H1) shm: human input from rp5_human_relay.py shared memory; off = as before |
| `--human-base-exclude` | goal1/config/base_exclude.yaml | '' | (baseex) yaml of the robot base / cart box: records with the pelvis inside are not a person (empty = off) |
| `--human-d-base` | 0.10 | None | (H2 cost) human cost base clearance d_base, m (default 0.065) |
| `--human-eta-max` | 0.25 | None | (kgain) upper bound eta_max of the clearance thickness, m (default 0.25 as before; raised to d_base if below) |
| `--human-field` | 1 | 0 | (H2 field) 1: effective-mass risk field (outer hill + inner wall) |
| `--human-frame` | goal1/config/live_frame_rp5.yml | '' | (H1) node world -> robot base frame file (live_frame yml); required with --human shm |
| `--human-jump-filter` | 1 | 0 | (H2 jf) 1: reject human records whose torso jumps (rp5_jump_filter.py) |
| `--human-k-gain` | (effmass only) 0.10 | None | (night E2) mass-dependent part k_gain of the gain_part cost (default: 0.10 as before; 0 = uniform clearance d_base) |
| `--human-mass-mode` | human | 'reduced' | (massmode 1124) eta reference: reduced (mu, as before) \| human (m_h only) |
| `--human-method` | uniform / effmass | '' | (exp1121) avoidance method of the human cost, same risk field and other options for both: effmass = effective-mass clearance (k_gain 0.10, as the defa |
| `--human-other-d-base` | 0.10 | None | (kgain) base clearance of the non-arm segments, m (default: not given = d_base, as the arms) |
| `--human-other-k-gain` | uniform 0 / effmass 0.10 | None | (kgain) mass-dependent part of the non-arm segments (default: not given = k_gain, as the arms) |
| `--human-robot-exclude` | link0,link1 | '' | (robex) comma list of robot links whose spheres are left out of the human cost (e.g. link0,link1; empty = off) |
| `--human-shoulder` | 1 | 0 | (shoulder 1124) 1: shoulder spheres + shoulders as arm parts + ISO reference 3 kg (see the docstring) |
| `--human-vel-clean` | 1 | 0 | (H2 cost) 1: clip human segment velocities, 0 for jump-filter-rejected records, EMA restart |
| `--infeas-escape` | 1 | 0 | (night task 1) 1: on an infeasible step with the MEASURED state inside the self-collision buffer (self term > 0), move the joints one small step down  |
| `--k` | 1 | 1 | horizon points per JointTrajectory |
| `--leg-timeout` | main 15.00, main_nohuman 40.00, stop 6 | None | (cam20) leg timeout, s (default: LEG_MAX_STEPS 400 steps = 6.67 s) |
| `--lim-ref` | cmd | 'meas' | (filter) sphere speed limiter reference: meas = measured joints (as before), cmd = previously published point |
| `--lim-v` | 0.50 | 0.0 | (filter) with --lim-ref cmd: sphere speed limit of the commanded path, m/s (0 = profile sphere_speed_limit) |
| `--mppi-seed` | 0 | 0 |  |
| `--out` | <out prefix> | None |  |
| `--profile` | goal1/real_prep4/real_c1k_effmass_none_t41_1207_145648_profile.yml | '\~/effmass_mpc/goal1/config/real_acc10.yml' |  |
| `--rec-human` | 1 | 0 | (H2 rec) 1: with --human shm, record the human data the MPC used -> <out>_human.npz |
| `--rec-plan` | 1 | 0 | (recplan 1124) 1: record the MPC plan up to 0.5 s ahead (steps npz plan_q, plan_t) |
| `--scene-json` | main, main_nohuman: demo/main/scene_main_1.json; stop: demo/stop/scene_final.json | \~/effmass_mpc/goal1/live/... (old default) |  |
| `--warm-reset` | 1 | 1 | (real_prep3) 1: reset the solver state filter to the measured state (velocity 0) after the warm-up; 0 = off |

## 2. 시뮬 사본에만 있는 옵션 (12개)

`--sim-*`와 `--diag-t`는 `sim_diag.py`에만 있다. 데모가 주는 것은 `--sim-human`, `--sim-q0`, `--sim-shift`이고, 나머지(명령 지연 27.5 ms, 발행 시간 등)는 기본값이 실물에서 잰 값이다.

| option | demo value | default | help |
|---|---|---|---|
| `--diag-t` | (not given) | '' | (stall diag) a,b[;c,d] s: cost breakdown of the executed plan at these steps |
| `--sim-delay` | (not given) | 0.0275 | (sim) command delay to the robot after publishing, s (fit: 27.5 ms) |
| `--sim-hf-lscale` | (not given) | None | (sim, tuning) risk field width L = this x d_req (needs kernel support; see g1_meff_gpu) |
| `--sim-human` | <person npz> | '' | (sim) human npz with msg_* records (needs --human shm); empty: no human |
| `--sim-pub` | (not given) | 0.0103 | (sim) publish time after the step start, s (real median step compute) |
| `--sim-q0` | main: (empty = scene q_start), stop: 0.002,-0.779,-0.005,-2.355,-0.005,1.578,0.769 | '' | (sim) start joints, 7 comma separated; empty = scene q_start; rec = meas_q[0] of --sim-human |
| `--sim-shift` | main_nohuman: 0,10,0 | '0,0,0' | (sim) human translation dx,dy,dz (m, base frame) |
| `--sim-spcw` | (not given) | None | (sim, tuning) speed cost weight (profile speed_cap_w) |
| `--sim-t0` | (not given) | 0.0 | (sim) recording time (s after the recording's first publish) at sim step 0 |
| `--sim-tau` | (not given) | 0.0 | (sim) robot first-order lag, s (0 = none = fit) |
| `--sim-vel` | (not given) | 'cmd' | (sim) measured joint velocity: lag = of the lag model; cmd = velocity of the command in force (a tracker that follows position and velocity, e.g. ruck |
| `--sim-w` | (not given) | None | (sim, tuning) human clearance cost weight w (default 1e5) |


## 3. 실물 전용 (25개)

실물 로봇 연결(토픽, QoS, 제어 PC 게이트웨이, 공유 메모리)과 실시간 박자(phase lock, 발행 시각)에 관한 옵션이다. 시뮬 사본에도 있는 것은 사본에서 효과가 없거나(토픽, QoS) 실물 재생 때만 쓴다(`--human-shift`). "rp2 only"는 실물 프로그램에만 있다.

| option | default | in | help |
|---|---|---|---|
| `--age-comp` | 0 | rp2 + harness |  |
| `--e2e-echo` | 0 | rp2 only | (night1130 e2e) 1: record main-PC times per step and publish /mpc/e2e_echo after each trajectory (see the docstring); 0 = off, as before |
| `--human-shift` | '' | rp2 + harness | (cam20) human record translation dx,dy,dz in the node world frame, m (empty = none) |
| `--human-shm` | 'rp5_human' | rp2 + harness | (H1) shared memory name written by rp5_human_relay.py |
| `--js-qos` | 'reliable' | rp2 + harness | QoS of the joint-state subscription (best_effort = rclpy qos_profile_sensor_data) |
| `--js-source` | 'topic' | rp2 + harness |  |
| `--js-topic` | None | rp2 + harness | default /NS_1/franka/joint_states; with --link c6 /c6/joint_states |
| `--jt-topic` | '/mpc/joint_trajectory' | rp2 + harness |  |
| `--link` | 'local' | rp2 + harness | (real_prep4) c6: control-PC gateway topics / QoS / message format |
| `--phase-lock` | 0 | rp2 only | (sync 1202) 1: move the 60 Hz beat so that steps start just after new human records arrive |
| `--pl-gain` | 0.1 | rp2 only | (sync 1202) EMA gain of the arrival phase estimate |
| `--pl-hold-ms` | 100.0 | rp2 only | (sync 1202) no new record for this long: fixed beat |
| `--pl-int-max-ms` | 17.0 | rp2 only | (sync 1202) largest scheduled command interval, ms |
| `--pl-int-min-ms` | 16.4 | rp2 only | (sync 1202) smallest scheduled command interval, ms |
| `--pl-margin-ms` | -1.0 | rp2 only | (sync 1202) step start after the arrival, ms; < 0 = auto (lateness p95 + pad) |
| `--pl-margin-pad-ms` | 1.0 | rp2 only | (sync 1202) added to the auto margin, ms |
| `--pl-max-ms` | 0.3 | rp2 only | (sync 1202) largest beat move per step, ms |
| `--plan-pub` | 0 | rp2 only | (plan 1202) 1: the trajectory message carries the plan points within 0.5 s, time from the joint state used, header stamp = its stamp (see the docstrin |
| `--pub-fix-ms` | 0.0 | rp2 only | (final 1202) > 0: publish no earlier than the scheduled slot + this many ms |
| `--rec-camera-pose` | '' | rp2 + harness | (H2 rec) camera pose yml kept (path + text) in <out>_human.npz |
| `--shm-name` | 'rp2_js' | rp2 + harness |  |
| `--skip-late` | 0 | rp2 + harness | (H2) 1: a step that starts after the next slot has passed drops the overdue slots and goes on at the next slot (no backlog); the run still ends at slo |
| `--stale-ms` | 0.0 | rp2 + harness | (real_prep4) stop for good if no joint state for this long; 0 = off |
| `--wait-human` | 120.0 | rp2 + harness | (H1) s to wait for the first human record before the warm-up |
| `--wait-js` | 60.0 | rp2 + harness | s to wait for the first joint state |


## 4. 실험용, 데모는 기본값 그대로 (47개)

지난 실험에서 시험한 경로다. 데모는 이 옵션들을 주지 않으므로 기본값(= 시험 전 동작)으로 돈다. 출력 필터(`--out-lpf*`), field A(`--human-field-a`, `--hfa-*`), 깊이 여유(`--human-depth-margin`), 사람 데이터 끊김 때 감속(`--human-gap-slow`, `--hgs-*`), 프로파일링(`--meff-noop`) 등이다.

| option | default (kept by the demos) | help |
|---|---|---|
| `--acc-max` | 9.5 | (real_prep3) rad/s^2, per joint |
| `--clip-feedback` | 1 | (real_prep3) with --acc-clip 1: write the sent point into the solver state filter |
| `--esc-step` | 0.004 | (night task 1) joint step norm per 1/60 s step of the escape, rad (0.004 = 0.24 rad/s) |
| `--hdm-camera` | '' | (H2 field) camera pose yml for the depth margin (t = camera position, world) |
| `--hfa-dwall` | 0.03 | (field A) arm wall thickness d_wall, m (no mass term) |
| `--hfa-kf` | 0.1 | (field A) field range gain kf per unit of part excess, m (uniform method: 0) |
| `--hfa-l0` | 0.1 | (field A) field range L0 at no mass excess, m |
| `--hfa-lmax` | 0.25 | (field A) field range upper bound L_max, m |
| `--hfa-p` | 2.0 | (field A) field exponent p: W (1 - (d - d_wall) / L)^p |
| `--hgs-age` | 0.1 | (H2 gap) human data older than this (s) counts as missing |
| `--hgs-rate` | 2.0 | (H2 gap) largest change of the cap, m/s per s |
| `--hgs-v` | 0.14 | (H2 gap) sphere speed cap while the human data is missing, m/s |
| `--hjf-back` | 0.2 | (H2 jf) torso back within this of the last accepted one ends the hold, m |
| `--hjf-hold` | 1.5 | (H2 jf) longest hold, s (then the new position is taken) |
| `--hjf-hold-max` | 3.0 | (H2 jf anchor) longest hold, s (then the record is taken as is) |
| `--hjf-jump` | None | (H2 jf) torso jump per record that starts a hold, m (default 0.2; 0.3 with --hjf-mode anchor) |
| `--hjf-near` | 0.25 | (H2 jf anchor) a new place this close (m) to a robot sphere surface is not taken by settling (0 = no test) |
| `--hjf-settle-n` | 3 | (H2 jf anchor) records in a row with a small torso step that take a new place |
| `--hjf-settle-step` | 0.1 | (H2 jf anchor) small torso step per record, m |
| `--hsel-r` | 1.0 | (OVERNIGHT_H1) R (m) for --hsel dist, from the robot spheres at the measured joints |
| `--human-depth-margin` | 0.0 | (H2 field) torso depth margin D, m (0 = off) |
| `--human-field-a` | 0 | (field A) 1: arm parts wall d_wall + risk field of range L(m) (0 = off, as before) |
| `--human-gap-slow` | 0 | (H2 gap) 1: lower the sphere speed cap while human data is rejected or old |
| `--human-iso-override-json` | '' | (shoulder 1124) ISO reference override (default goal1/data/iso_ref_override.json) |
| `--human-meff-parts` | '' | (tune_a 1125) parts that use the effective mass: comma list of segment names, or +a,b added to the default; empty = as before |
| `--human-near` | 1 | (H1) 1: record the minimum gap robot sphere - human shape per step after publishing; (OVERNIGHT_H1) N > 1: every N-th step, 0: off |
| `--human-shoulder-json` | '' | (shoulder 1124) shoulder spheres (default goal1/data/shapes_v2_shoulder.json) |
| `--hvc-max` | 2.0 | (H2 cost) segment speed above this (m/s) is set to 0 |
| `--lim-guard` | 3.0 | (filter) with --lim-ref cmd: also keep every sphere within guard x limit x DT of the measured one (0 = off) |
| `--lim-reuse` | 1 | (filter) with --lim-ref cmd: 1 = reuse the previous step's spheres of the published point (no extra kinematics call) |
| `--meff-noop` | 0 | (OVERNIGHT_H1, profiling only) 1: the effective-mass kernel returns at once (no human cost) |
| `--mpc-override` | '' | (filter) yml merged into the MPC task settings; empty = off |
| `--out-lpf` | 'none' | (filter) smoothing of the published first point: none = off (as before), ema, bw2, cd2, sg, blend, chains a+b |
| `--out-lpf-at` | 'post' | (filter) smoothing before (pre) or after (post) the sphere speed limiter |
| `--out-lpf-deg` | 1 | (filter) sg: polynomial degree |
| `--out-lpf-feedback` | 1 | (filter) 1: write the smoothed point into the solver state filter |
| `--out-lpf-hz` | 12.0 | (filter) cut-off Hz for ema / bw2 / cd2 |
| `--out-lpf-m` | 4 | (filter) blend: number of plans |
| `--out-lpf-n` | 9 | (filter) sg: number of targets |
| `--rec-goal-err` | 0 | (filter) 1: record goal_pe / goal_qe / raw_q per step and the out_filter summary |
| `--reuse-fk` | 0 | (OVERNIGHT_H1) 1: the goal / near check after publishing reuses the speed limiter's kinematics of the measured joints (same input) instead of computin |
| `--rinert-every` | '1' | (OVERNIGHT_H1) robot inverse inertia update: 1 = every step (as before), N = every N-th step, new = on steps with new human data (at least every 4th s |
| `--speed-cap-dist` | None | (H2 cost) override the profile's speed_cap_dist, m (default: profile) |
| `--vel-frac` | 0.9 | (real_prep3) velocity limit = this x URDF velocity limit |
| `--via-rot-tol` | 0.1 | (demo) switch orientation tolerance, rad, of the 'via' goals (with --goal-cycle 1) |
| `--via-tol` | 0.03 | (demo) switch tolerance, m, of the goals listed in the scene key 'via' (with --goal-cycle 1) |
| `--warmup` | 10 |  |

