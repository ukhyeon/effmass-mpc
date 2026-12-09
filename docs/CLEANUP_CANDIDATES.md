# CLEANUP_CANDIDATES: 나중에 정리할 후보

이번 정리(2026-12, 동작 그대로)에서 고치지 않고 적어 둔 것이다. 한 줄에 하나씩 파일, 무엇, 왜를 적는다. 정리할 때는 lockstep 회귀(같은 입력에서 관절 명령·진단 배열이 비트 단위로 같음)와 스텝 계산 시간 p99로 확인한다.

## 중복

- `goal1/real_prep5/stall/sim_diag.py`: 실물 프로그램 `rp2_mpc_rt.py`의 2026-11-25 사본(1195줄 vs 1264줄)이다. 사본 뒤 실물에 더한 옵션 11개(`--phase-lock`, `--pl-*`, `--pub-fix-ms`, `--plan-pub`, `--e2e-echo`)는 없고 `--sim-*` 12개가 있다. 두 파일을 같이 고쳐야 하므로, 시계·로봇·사람 입력만 바꿔 끼우는 구조로 합칠 후보다.
- `goal1/scripts/g1_meff_gpu.py`: warp 커널 `meff_kernel`과 `meff_kernel_n`은 형상 수를 인자로 받느냐, 장치 배열에서 읽느냐만 다르고 본문(약 190줄)이 같다. 하나로 합칠 후보다(GPU 커널이라 성능 확인 필요).

## 지울 수 있어 보이는 옵션 (지우기 전에 실물 실행 기록에서 쓰였는지 확인)

- `--out-lpf`, `--out-lpf-*`(6개), `goal1/scripts/rp5_out_filter.py`: 출력 평활 실험이다. 데모는 기본값 `none`이다.
- `--human-field-a`, `--hfa-*`(5개): field A 실험이다. 기본 꺼짐이고 데모는 `--human-field 1`(벽 + 바깥 필드)을 쓴다.
- `--human-depth-margin`, `--hdm-camera`: 몸통 깊이 여유 실험이다. 기본 0이다.
- `--human-gap-slow`, `--hgs-*`(3개): 사람 데이터가 끊길 때 감속하는 실험이다. 기본 꺼짐이다.
- `--meff-noop`: 프로파일링 전용이다.
- `--human-mass-mode reduced`(기본) vs `human`(데모): 결정됐으면 `human`을 기본으로 올리고 `reduced` 경로를 지울 후보다.
- `--hjf-mode hold`(기본) vs `anchor`(데모), `--lim-ref meas`(기본) vs `cmd`(데모), `--hsel off`(기본) vs `topk`(데모): 같은 종류의 승격 후보다.
- `--sim-hf-lscale`, `--sim-spcw`, `--sim-w`: 시뮬 조정용이다.

## 100줄 넘는 함수와 모듈 최상위 실행문

- `goal1/scripts/g1_meff_gpu.py`: `_warp`(438줄), `meff_kernel_n`(193줄), `meff_kernel`(191줄). GPU 커널 본문이라 구조는 바꾸지 않고 설계 메모로 설명했다.
- `goal1/scripts/rp2_mpc_rt.py`(최상위 실행문 307개), `goal1/real_prep5/stall/sim_diag.py`(299개): 스텝 루프가 모듈 최상위에 있다. `main()`과 단계 함수(상태 읽기 → 사람 입력 → MPC 한 스텝 → 명령 다듬기 → 보내기 → 기록)로 나눌 후보다. 실시간 루프 계산 순서를 지켜야 한다.

## 그 밖

- `goal1/real_prep5/stall/sim_diag.py` 763, 826, 849, 866행의 `read_shm()`와 988행의 `SB`: 사본에 정의가 없다. 시뮬에서는 지나가지 않는 경로라 데모 출력에는 영향이 없지만, 그 경로에 들어가면 NameError가 난다.
- `goal1/scripts/rp2_mpc_rt.py`, `sim_diag.py`의 `--scene-json` 기본값이 공개하지 않은 파일(`goal1/live/.../scene_AB.json`)을 가리킨다.
- `env_check/scripts/step2_scene.py`, `step3_msgs.py`, `step3_ros_common.py`, `goal1/scripts/g1_human_link.py`: 독스트링이 한국어이고 옛 단계 이름(1-2d, 3단계)을 쓴다. 이번에는 영어 설계 메모만 맨 위에 더했다.
- `ws/src/effmass_robot/setup.py`, `package.xml`: license가 "Proprietary"다. 공개 저장소의 라이선스와 맞출 것.
- 이번에 공개 모듈에서 지운 함수 27개와 상수 9개(정리 도구의 기록 tidy_log.json)는 작업 폴더의 비공개 도구가 아직 쓴다. 작업 폴더 쪽을 정리할 때 함께 본다.
