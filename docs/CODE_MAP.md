# CODE_MAP: 코드 지도

처음 읽는 사람을 위한 안내다. 읽는 순서, 실행 입구, 데이터 흐름, 파일별 역할을 적는다. 줄 번호는 2026-12 공개판 기준이다.

## 1. 읽는 순서

1. 이 문서
2. `demo/run_demo.sh`와 `demo/sim_night.sh`: 데모 하나를 어떤 옵션으로 돌리는지 본다.
3. `goal1/scripts/g1_meff_gpu.py` 머리 메모: 식의 기호와 코드 변수 이름이 대응돼 있다.
   - 이어서 `MeffChannel.set_cost`, `set_parts`, `set_other`와 warp 커널 `meff_kernel_n`의 mode 6 부분(η 계산, 벽 비용, 위험 필드)을 읽는다.
4. `goal1/scripts/rp2_mpc_rt.py`: 실물 MPC 프로그램이다.
   - 옵션(argparse)
   - MPC 만들기(`S.build_mpc`, 408행)
   - 사람 채널 연결(`G1M.MeffChannel`)
   - 한 스텝 루프(`for k in range(N)`, 894행)
   - 기록(`_steps.npz`, `_summary.json`)
5. `goal1/real_prep5/stall/sim_diag.py`: 위 프로그램의 lockstep 시뮬 사본이다.
   - 다른 곳: `SimRobot`(566행, 지연 모형 로봇), `_Pub`(603행), `sim_human_deliver`(661행, 녹화된 사람 재생), 가상 시계 `_VT`(337행)
6. `demo/metrics_core.py`, `demo/bulge_table.py`, `demo/stop_wait_table.py`: 기록에서 README 표를 다시 낸다.

## 2. 실행 입구

| 입구 | 하는 일 | 필요한 것 |
|---|---|---|
| `demo/run_demo.sh <main\|main_nohuman\|stop> <uniform\|effmass> <seed> <사람 npz> <out>` | 데모 실행 1회 (lockstep 시뮬) | Isaac Sim(`ISAAC_ROOT`, 기본 `<repo>/isaacsim`), GPU MPC library, ROS 2 Humble, `ws/` 빌드(`effmass_msgs`, `effmass_robot`), `goal1/fr3v2_1/` 로봇 모델(저장소에 없음), 사람 npz(공개하지 않음) |
| `DRY_RUN=1 demo/run_demo.sh ...` | 실행하지 않고 시뮬 명령만 출력 | bash |
| `python3 demo/bulge_table.py` | 메인 데모 휜 높이 표 (csv에서) | numpy |
| `python3 demo/stop_wait_table.py` | 멈춤 데모 기다린 거리 표 (csv에서) | numpy |
| `env_check/scripts/run_isaac_ros.sh goal1/scripts/rp2_mpc_rt.py ...` | 실물 MPC (ROS 2, 60 Hz) | 위 + 실물 로봇 연결 (effmass-mpc-franka) |

## 3. 데이터 흐름 (한 스텝, 1/60 s)

```
사람 자세 (실물: 사람 인식 → human_inertia_state / 시뮬: --sim-human npz 재생, sim_human_deliver)
  → 사람 입력 정리: 점프 거르기 rp5_jump_filter, 받침 제외 rp5_base_exclude, 속도 정리, 어깨 구 human_shoulder
  → GPU 입력 (g1_meff_gpu.MeffInputs, 고정 주소에 copy_)
  → 비용: MPC rollout의 (후보, 시점, 로봇 구)마다 가장 가까운 사람 형상의 d, u, m_h로 η를 정하고 벽 비용 + 위험 필드
     (g1_meff_gpu.MeffChannel, warp 커널, CUDA graph 안)
  → MPC 한 스텝 (GPU MPC library MPPI, step2_scene.build_mpc로 만든 solver)
  → 명령 다듬기: 가속 자르기 acc_clip, 구 속도 제한 (--lim-ref cmd), 출력 필터 (--out-lpf, 데모에서는 꺼짐)
  → 보내기 (실물: JointTrajectory / 시뮬: _Pub → SimRobot, 스텝 시작 10.3 ms 뒤 발행 + 명령 지연 27.5 ms, 1차 지연 τ 기본 0)
  → 기록 (<out>_steps.npz 스텝별 배열, <out>_human.npz MPC가 쓴 사람 데이터, <out>_summary.json)
  → 지표 (demo/metrics_core.py: 휜 높이, 한 번 휨, 되돌아옴 / stop_wait_table.py: 다가가기 최소 간격, 기다린 거리)
```

로봇 쪽 역관성은 `ws/src/effmass_robot/effmass_robot/robot_inertia_np.py`가 측정 관절에서 스텝마다 계산한다. 데모의 mode 6은 사람 쪽 m_h만 쓰므로 이 값은 기록과 mode 4·5에서만 비용에 들어간다.

## 4. 파일별 역할

| 파일 | 역할 |
|---|---|
| `goal1/scripts/rp2_mpc_rt.py` | 실시간 MPC 프로그램. 실물 실행의 입구다. 실험 경로는 모두 기본값이 이전 동작인 옵션이다(`docs/EXPERIMENT_OPTIONS.md`) |
| `goal1/real_prep5/stall/sim_diag.py` | lockstep 시뮬 사본. 같은 MPC·비용·옵션에 가상 시계와 지연 모형 로봇을 쓴다. 같은 입력이면 비트 단위로 같은 출력이 나온다 |
| `goal1/real_prep5/stall/diag_hook.py` | 실행된 계획의 비용 분해 (`--diag-t`, 기본 꺼짐) |
| `goal1/scripts/g1_meff_gpu.py` | 사람 비용 채널. 유효질량 이격 η, 벽 비용, 위험 필드를 warp 커널 하나로 계산한다 |
| `goal1/scripts/g1_human_link.py` | 사람 입력 수신·재생과 GPU 입력 채우기 (Isaac 표시는 선택) |
| `goal1/scripts/human_shoulder.py` | 어깨 구와 어깨 ISO 기준 질량 (`--human-shoulder 1`) |
| `goal1/scripts/rp5_jump_filter.py` | 몸통이 튀는 사람 프레임 거르기 (`--human-jump-filter`) |
| `goal1/scripts/rp5_base_exclude.py` | 로봇 받침·카트 영역 사람 후보 제외 (`--human-base-exclude`) |
| `goal1/scripts/rp5_out_filter.py` | 보내는 관절 목표 평활 (`--out-lpf`, 데모에서는 꺼짐) |
| `env_check/scripts/step2_scene.py` | GPU MPC library 설정 공통 (로봇 설정, 장면 판, MPPI solver) |
| `env_check/scripts/step3_ros_common.py` | ROS 2 python 경로를 sys.path 맨 뒤에 붙인다 |
| `env_check/scripts/step3_msgs.py` | ROS 메시지 도우미 (사람 자세 토픽 구독 때만) |
| `env_check/scripts/run_isaac_ros.sh` | Isaac python을 깨끗한 환경 + ROS 2 경로로 실행 |
| `ws/src/effmass_robot/` | 로봇 구별 역관성 (numpy), colcon 패키지 |
| `ws/src/effmass_msgs/` | 사람 관성 상태 메시지 `HumanInertiaState` (사람 수신·재생 `g1_human_link`이 가져온다), colcon 패키지 |
| `goal1/config/live_frame_rp5.yml`, `base_exclude.yaml` | 사람 좌표 → 로봇 받침 변환, 받침 제외 상자 |
| `goal1/config/real_acc10.yml` | `--profile` 기본값 |
| `goal1/real_prep4/real_c1k_effmass_none_t41_1207_145648_profile.yml` | 데모 프로필 (MPPI 반복 3, 구 속도 비용, 로봇 설정 경로) |
| `goal1/data/iso_15066.json`, `iso_ref_override.json`, `shapes_v2_shoulder.json` | 부위별 ISO 기준 유효질량, 어깨 기준 질량, 어깨 구 |
| `goal1/scene_g1.json` | `step2_scene.py` 기본 장면 |
| `demo/` | 데모 장면, 실행 래퍼, csv, 표 스크립트, 그림, GIF·mp4 |
| `media/system_architecture.png` | README 시스템 구성 그림 |

## 5. 성능에 민감해서 구조를 바꾸지 않은 곳

- `g1_meff_gpu.py`의 warp 커널(`meff_kernel`, `meff_kernel_n`, `_warp`의 100줄 넘는 본문)
- CUDA graph에 잡힌 고정 버퍼(`MeffInputs`, `spar`, `apar`)
- `rp2_mpc_rt.py`·`sim_diag.py` 스텝 루프의 계산 순서

이 세 곳은 설계 메모와 이 지도로만 설명한다.
