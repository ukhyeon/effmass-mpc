effmass-mpc is a human-avoidance MPC that sets the thickness of the clearance zone around a person from the person's direction-dependent effective mass.
In simulation, the robot detours 17.3 cm further around a person's elbow than with a uniform clearance (mean of 5 seeds).
The real-robot setup and experiments are in [effmass-mpc-franka](https://github.com/ukhyeon/effmass-mpc-franka).

# effmass-mpc: 유효질량으로 이격 구역을 바꾸는 사람 회피 MPC

effmass-mpc는 사람의 방향별 유효질량으로 이격 구역의 두께를 바꾸는 사람 회피 MPC다.

[실물 저장소: effmass-mpc-franka](https://github.com/ukhyeon/effmass-mpc-franka) · [석사 연구: human-robot-safety-system](https://github.com/ukhyeon/human-robot-safety-system) · [이전 프로젝트: franka-depth-mppi](https://github.com/ukhyeon/franka-depth-mppi)

![메인 데모: 왼팔꿈치 옆을 지나가는 로봇](demo/main/media/main_demo.gif)

시뮬레이션에서 로봇 손끝이 사람 왼팔꿈치 옆을 지나간다. 파랑은 균일 회피, 주황은 유효질량 회피, 회색 점선은 사람 없이 실행한 경로, 빨강은 사람의 왼 위팔과 아래팔이다.
유효질량 회피가 팔꿈치 쪽을 더 크게 비켜 지나가는 것을 보면 된다. 영상 속 숫자는 seed(MPC가 후보 동작을 무작위로 뽑을 때 쓰는 난수 시작값) 0 한 번의 값이라, 1절 표의 seed 5개 평균과 조금 다르다. 영상 속 글자의 뜻은 다음과 같다.

- **Detour**(비켜 간 거리): 출발에서 도착까지 한 번 가는 길(first leg)에서, 손끝이 회색 점선을 벗어나 사람 팔 반대쪽으로 가장 멀리 간 거리.
- **Min gap now**: 그 순간 로봇과 사람 사이의 가장 짧은 거리(간격). 마지막 장면은 두 로봇이 도착한 뒤라 두 값이 비슷하다.
- **Elbow clearance needed now**: 그 순간 왼팔꿈치 쪽(왼 위팔과 아래팔)에 정해진 이격 구역. 이 장면에서 로봇은 왼 아래팔(부위 질량 2 kg)의 무거운 방향, 곧 유효질량이 부위 질량보다 큰 방향으로 다가간다. 그래서 이 값은 가장 크게 비켜 가는 순간 약 0.23 m까지 넓어지고, 도착한 뒤의 마지막 장면에서는 0.13 m로 줄어 있다.

로봇이 사람 옆을 지날 때 어디서 얼마나 떨어져야 하는지가 이 저장소의 문제다. 로봇이 사람 몸의 한 곳을 어떤 방향으로 밀 때, 사람 쪽에서 함께 밀려 움직이는 질량을 유효질량이라 한다. 같은 곳이라도 미는 방향과 자세에 따라 값이 다르다.

유효질량이 안전 규격(ISO/TS 15066)이 그 부위에 정해 둔 질량(부위 질량)보다 큰 방향은, 부딪혔을 때 힘이 더 크게 걸릴 것으로 예상되는 방향이다. 그래서 그런 방향일수록 이격 구역, 곧 로봇이 사람 몸 부위와 두려고 하는 거리를 넓혔다. 비교 기준은 방향과 상관없이 이격 구역을 0.10 m로 두는 균일 회피다. 이 저장소에는 다음이 들어 있다.

- **유효질량 회피 비용**: 로봇 충돌 구와 사람 몸 형상의 쌍마다, 로봇이 그 부위로 다가가는 방향의 유효질량으로 이격 구역 두께를 정한다. 비용은 GPU 커널 하나로 계산한다.
- **실시간 MPC 프로그램**: 실물 로봇에 쓰는 60 Hz MPC 프로그램이다. 데모는 이 프로그램의 시뮬레이션용 사본으로 실행하며 MPC 계산은 같다.
- **데모 실행 도구**: 메인 데모와 멈춤 데모를 1절 결과의 설정으로 실행하는 스크립트와 장면 파일이다.
- **결과 재현 데이터**: 손끝 경로와 간격 시계열 csv, 그리고 README 표의 일부를 다시 내는 스크립트다(5.1).

## 1. 결과

**비켜 간 거리**는 로봇 손끝이, 사람 없이 돌린 길에서 사람 팔에서 멀어지는 쪽으로 가장 멀리 벗어난 거리다. 사람 없이 돌린 길은 seed 3개의 평균이다.

MPC는 로봇을 공 61개(충돌 구)로, 사람 몸을 양 끝이 둥근 원기둥(캡슐)과 공으로 단순화해 거리를 계산한다. 이 README의 **간격**은 둘 사이의 가장 짧은 거리다. 충돌 구는 로봇 모양에 맞춘 공을 2 cm씩 키운 것이라, 로봇은 그만큼 여유를 두고 피한다.

### 1.1 메인 데모: 팔꿈치 옆 지나가기

| 지표 | 균일 회피 | 유효질량 회피 | 차이(유효질량 − 균일) |
|---|---|---|---|
| 비켜 간 거리 (cm) | 6.7 ± 1.0 | 24.1 ± 0.7 | **17.3 ± 0.6** |
| 최소 간격 (cm) | 12.2 ± 0.5 | 19.1 ± 1.0 | 6.9 ± 1.4 |
| 도착 시간 (s) | 2.84 ± 0.14 | 3.58 ± 0.14 | 0.73 ± 0.05 |

시뮬레이션, seed 5개의 평균 ± 표준편차다. 차이는 seed마다 두 방식의 차이를 구해 평균했다. 균일 회피는 이격 0.10 m 한 가지 설정만 시험했다. 그래서 이 차이에는 이격 구역이 두꺼워진 효과도 섞여 있다(7절 9번, 비교 계획은 8절). 사람은 합성한 정지 자세이고 체형은 저자 본인의 것이다.

### 1.2 다른 자세

| 자세 | 비켜 간 거리 균일 (cm) | 비켜 간 거리 유효질량 (cm) | 비켜 간 거리 차이 (cm) | 최소 간격 균일 (cm) | 최소 간격 유효질량 (cm) |
|---|---|---|---|---|---|
| A: 왼팔을 옆으로 50° 들고 팔꿈치를 접음 | 6.7 ± 1.0 | 24.1 ± 0.7 | 17.3 ± 0.6 | 12.2 ± 0.5 | 19.1 ± 1.0 |
| B: 왼팔을 몸에서 30° 벌리고 팔꿈치를 접음 | 8.9 ± 0.6 | 22.9 ± 1.8 | 14.0 ± 2.3 | 9.4 ± 0.2 | 12.3 ± 0.0 |
| C: 왼팔을 거의 수평으로 들고 아래팔을 늘어뜨림 | 10.6 ± 0.6 | 25.7 ± 1.6 | 15.1 ± 1.6 | — | — |

시뮬레이션, 자세마다 seed 5개의 평균 ± 표준편차다. —는 비교하지 않은 칸이다. 자세 C는 로봇이 팔 가까이에서 출발해, 두 방식의 최소 간격이 모두 출발 순간의 6.9 cm다.

**자세 B**

![자세 B: 왼팔을 몸에서 30° 벌리고 팔꿈치를 접은 자세](demo/main/media/demo_2.gif)

**자세 C**

![자세 C: 왼팔을 거의 수평으로 들고 아래팔을 늘어뜨린 자세](demo/main/media/demo_3.gif)

- 자세 A는 메인 데모의 자세다.
- 세 자세 모두 비켜 간 거리 차이가 미리 정한 기준 8 cm를 넘는다(17.3 / 14.0 / 15.1 cm, 자세마다 seed 5개).
- 자세 C는 로봇이 팔 가까이에서 출발하므로 최소 간격은 비교하지 않는다.
- 자세 4개(위의 A, B, C와 최종 장면으로 고르지 않은 자세 하나)와 사람이 서는 자리, 경로를 바꿔 만든 장면 후보 가운데 두 방식을 모두 시뮬레이션한 40개에서, 36개는 유효질량 회피가 더 멀리 비켜 갔다. 후보 대부분은 seed 1개로 실행했다([그림](demo/main/figs/fig_effect_readme.png)).
- 영상 속 숫자는 seed 0 한 번의 값이라 표의 평균과 조금 다르다.

### 1.3 멈춤 데모: 지나갈 길이 없을 때

![멈춤 데모: 왼아래팔로 정면으로 다가가는 로봇](demo/stop/media/stop_demo_mass.gif)

지나갈 길이 없을 때 균일 회피는 **14.9 cm**, 유효질량 회피는 **23.4 cm** 떨어져 기다린다. 로봇이 곧장 다가가는 방향은 왼 아래팔의 사람 쪽 유효질량이 약 8.1 kg인 방향으로, 아래팔 기준값 2 kg의 약 4배다. 균일 회피는 방향과 상관없이 이격 구역을 0.10 m로 두고, 유효질량 회피는 이 방향의 이격 구역을 약 0.20 m로 넓힌다(계산). 위험 필드는 두 방식 모두 이격 구역의 두 배까지 뻗는다. 두 방식 모두 목표 쪽으로 끌리는 비용과 사람에게서 밀어내는 비용이 맞서는 자리에서 멈추므로, 기다린 간격은 이격 구역 바깥, 위험 필드 안쪽이다. 그래서 회피할 길이 없을 때, 유효질량 회피는 사람 쪽 유효질량이 큰 방향, 곧 부딪혔을 때 힘이 더 크게 걸릴 것으로 예상되는 방향일수록 더 멀리서 멈추고 기다린다.

![멈춤 데모: 기다린 간격과 그 자리의 사람 쪽 유효질량](demo/stop/figs/fig_stop_bars.png)

기다린 간격(왼쪽)과 그 자리의 사람 쪽 유효질량(오른쪽), seed 3개 × 다가가기 4번의 평균, 점은 seed별 값.

시뮬레이션, seed 3개 × 다가가기 4번의 평균이다. 사람은 실제 녹화의 한 장면을 고정한 자세다. 간격은 다가가기 마지막 2 s의 중앙값이다. 사람 쪽 유효질량은 다가가기 끝에서, 비용이 가장 큰 로봇 충돌 구로부터 가장 가까운 사람 형상 쪽 방향으로 구한 값이다. 본문의 약 8.1 kg과 0.20 m는 같은 간격에서 곧장 다가가는 직선 위에 섰다면 가졌을 값이고, 그림 오른쪽은 실제로 기다린 자리의 값이다.

### 1.4 실물

실물에서도 같은 장면에서 유효질량 회피가 모든 통과에서 더 비켜 갔다. 두 날에 걸쳐 실행한 세 세트를 합치면 비켜 간 거리는 유효질량 회피 **23.7 cm**, 균일 회피 **12.7 cm**이고, 최소 간격은 **18.3 cm**와 **9.5 cm**다(통과 6번과 12번). 이격 구역은 강한 소프트 제약이라, 균일 회피는 지나가는 순간 이격 구역 안쪽으로 조금 들어왔다(간격 기준 평균 0.5 cm, 가장 깊이 들어온 실행에서 1.1 cm). 회피할 길이 없을 때도 실물에서 유효질량 회피가 더 멀리서 멈추고 기다렸다(왼 아래팔에서 유효질량 17.1\~20.0 cm 대 균일 12.4\~13.4 cm, [effmass-mpc-franka 1.3절](https://github.com/ukhyeon/effmass-mpc-franka#13-길이-막혔을-때)). 실물 실행 12회(사람 없음 3회를 포함한 세 세트의 10회와, 첫 세트 날의 유효질량 회피 2회)를 같은 입력으로 돌린 소프트웨어 인 더 루프 시뮬레이션(3절)과 통과마다 견주면, 비켜 간 거리 차이는 평균 1.0 cm, 최대 2.6 cm였다. 자세한 결과와 영상은 [effmass-mpc-franka](https://github.com/ukhyeon/effmass-mpc-franka)에 있다.

통과는 로봇이 출발점에서 통과점을 거쳐 목표점까지 팔 옆을 한 번 지나가는 구간이다. 한 세트에서 유효질량 회피는 실제 사람이 서 있는 상태로 1회 실행했고, 균일 회피는 두 방식이 같은 사람 자세를 보도록 그 사람의 기록을 재생해 실행했다(균일 회피는 첫 세트에서 2회 실행했고, 더 빨리 지나가 20 s 안의 통과도 실행마다 하나 더 많다). 유효질량 회피의 여섯 통과(21.5\~26.3 cm)는 균일 회피의 열두 통과(9.2\~16.4 cm) 모두보다 더 비켜 갔다. 값은 통과마다 잰 값의 평균이다.

사람이 합성 자세가 아니라 실제로 선 사람이고 기준인 사람 없이 돌린 길도 실물에서 세트마다 따로 실행한 것이라 1.1 표와 값을 직접 비교하지 않는다. 시뮬레이션과의 1 cm 차이는 실물과 같은 지연(MPC 계산 2번, 3절)의 모형으로 잰 값이다.

## 2. 방법

로봇의 충돌 구마다 가장 가까운 사람 형상까지의 간격 $d$와 방향 $u$를 구한다. 그 방향으로 부딪혔을 때 사람 부위가 받는 질량이 사람 쪽 유효질량 $m_h$다. $m_h$가 부위별 기준값 $m_{iso}$보다 클수록 이격 구역 두께 $\eta$를 키운다. 위험 필드는 간격 $2\eta$부터 커지기 시작해 $\eta$ 안쪽에서는 최댓값 $W$를 유지하고 간격이 $\eta$보다 작으면 여기에 이격 구역 비용이 더해진다.

$$m_h = \frac{1}{u^\top \Lambda_h^{-1} u}$$

$$\eta = d_0 + k \cdot \max\left(\sqrt{m_h / m_{iso}} - 1,\ 0\right), \qquad d_0 \le \eta \le \eta_{max}$$

$$\text{이격 구역 비용} = w \frac{(\eta - d)^2}{2\eta} \quad (0 \le d < \eta)$$

$$\text{위험 필드} = \begin{cases} W & (d < \eta) \\ W \left(1 - \frac{d - \eta}{\eta}\right)^2 & (\eta \le d < 2\eta) \\ 0 & (d \ge 2\eta) \end{cases}$$

$d = \eta$에서 이격 구역 비용은 0이고 위험 필드는 양쪽 모두 $W$라, 비용은 이 경계에서 끊기지 않는다.

$\Lambda_h^{-1}$은 사람 부위의 작업 공간 역관성 행렬이다. 균일 회피는 $k = 0$이라 어디서나 $\eta = d_0$다.

| 기호 | 코드 옵션 | 값 | 뜻 |
|---|---|---|---|
| $d_0$ | `--human-d-base`, `--human-other-d-base` | 0.10 m | 기본 이격 (팔 / 그 밖의 부위) |
| $k$ | `--human-method`, `--human-k-gain`, `--human-other-k-gain` | 균일 회피 0, 유효질량 회피 0.10 m | 유효질량에 따른 이격 증가 |
| $\eta_{max}$ | `--human-eta-max` | 0.25 m | 이격 구역 두께 상한 |
| $m_h$ | `--human-mass-mode` | human | 사람 쪽 유효질량만 쓴다 |
| $m_{iso}$ | `goal1/data/iso_15066.json`, `--human-shoulder 1` | 위팔 3, 아래팔 2, 손 0.6, 어깨 3 kg | 부위별 기준 유효질량 (ISO/TS 15066:2016, Annex A) |
| $w$ | 기본값 | 1e5 | 이격 구역 비용 가중치 |
| $W$ | `--human-field 1 --hf-wt` | 100 | 위험 필드 세기 |
| — | `--human-robot-exclude` | link0, link1 | 사람 비용에서 제외한 로봇 링크 |

기호 칸의 —는 식에 나오지 않는 설정이다. 공식 설정의 나머지 옵션과 값은 [docs/EXPERIMENT_OPTIONS.md](docs/EXPERIMENT_OPTIONS.md)에 있다.

## 3. 시뮬레이션 방식

데모는 소프트웨어 인 더 루프(SIL) 방식으로 실행했다. 실물에서 쓰는 MPC 프로그램을 그대로 실행하고 로봇만 명령 지연 모형으로 대신했다. 둘은 한 스텝씩 맞물려 실행된다.

데모는 명령이 로봇 측정값에 나타나기까지 MPC 계산 3번(약 50 ms)인 모형으로 실행했다. 이 모형은 지연을 줄이는 설정(브리지 계획 모드 등)을 쓰지 않은 실물 기록으로 맞춘 것이다. 그 설정을 쓰는 실물은 2번(약 33 ms)이고, 2번 모형은 3번 모형보다 실물과의 손끝 위치 차이가 작다(2.4 cm 대 5.5 cm, 통과마다 잰 손끝 위치 차이의 평균, [effmass-mpc-franka](https://github.com/ukhyeon/effmass-mpc-franka) 참고).

로봇 동역학, 접촉, 카메라 인식 지연, 제어 PC 브리지는 들어 있지 않다. 영상은 기록된 궤적을 Isaac Sim으로 다시 그린 것이다.

![실물 구성](media/system_architecture.png)

실물 구성이다. 메인 PC에서 사람 인식과 MPC가 실행되고 제어 PC의 브리지를 거쳐 Franka FR3를 1 kHz로 제어한다. 데모 시뮬레이션은 이 중 MPC만 실행한다.

## 4. 요구 사항

Ubuntu 22.04, RTX 2080 Ti, ROS 2 Humble에서 시험했다.

| 항목 | 시험한 판 |
|---|---|
| OS | Ubuntu 22.04.5 LTS |
| GPU | NVIDIA GeForce RTX 2080 Ti (11 GB), 드라이버 580.196.07 |
| Isaac Sim | 4.5.0 (Python 3.10) |
| NVIDIA GPU MPC 라이브러리 (cuRobo) | v0.7.7, [NVlabs/curobo](https://github.com/NVlabs/curobo)의 v0.7.7 태그를 소스에서 설치, CUDA 11.8 툴킷으로 빌드 |
| PyTorch | 2.5.1+cu118 (Isaac Sim에 포함) |
| NVIDIA Warp | 1.5.0 (Isaac Sim에 포함) |
| ROS 2 | Humble |
| colcon | colcon-common-extensions 0.3.0 |
| Python 패키지 | numpy 1.26, PyYAML 6.0, scipy 1.10 |
| 사람 자세 메시지 | hrc_ws의 `hrc_interfaces` 메시지 패키지(빌드한 것). 이 저장소에는 없고, 위치는 환경 변수 `HRC_WS`(기본 `~/hrc_ws`)로 정한다 |

- Isaac Sim은 그 안의 Python 환경만 쓴다. 시뮬레이터 화면과 물리 엔진은 실행하지 않는다.
- 로봇 모델: franka_description 2.9.0으로 만든 URDF·메시와 NVIDIA GPU MPC 라이브러리 설정을 `goal1/fr3v2_1/`에 둔다. 이 저장소에는 포함하지 않는다.

## 5. 실행

### 5.1 csv로 결과 표 다시 내기

사람 자세 파일과 GPU 없이 numpy만으로 실행된다.

```bash
python3 demo/bulge_table.py
python3 demo/stop_wait_table.py
```

정상이면 마지막에 다음이 나온다.

```
fixed person, 5 seeds (cm, mean +- std): uniform 6.74 +- 0.98, effmass 24.07 +- 0.75, difference 17.33 +- 0.63
waiting distance uniform  14.9 cm (real gap 16.9 cm)
waiting distance effmass  23.4 cm (real gap 25.4 cm)
```

`real gap`은 충돌 구를 키우기 전의 간격(간격 + 2 cm)이다.

이 csv로 다시 낼 수 있는 값은 1.1 표의 비켜 간 거리와 도착 시간(seed별 도착 시간이 함께 출력된다), 1.3의 대기 거리다. 1.1의 최소 간격, 1.2의 자세 B·C 표, 1.3의 사람 쪽 유효질량(kg) 값, 그림은 저장소의 csv와 스크립트만으로는 다시 낼 수 없다.

### 5.2 패키지 빌드

```bash
export EFFMASS_ROOT=$PWD
cd ws && source /opt/ros/humble/setup.bash
colcon build --packages-select effmass_msgs effmass_robot
cd ..
```

정상이면 `Summary: 2 packages finished`가 나온다.

### 5.3 데모 실행

시뮬레이션을 처음부터 다시 돌리는 데 필요한 로봇 모델(4절), 합성 사람 자세 파일, 자세 생성 코드는 이 저장소에 없고 자세 생성에 쓰는 SMPL 모델은 라이선스상 따로 받아야 한다. 저장소만으로는 5.1, 5.2와 아래 `DRY_RUN=1`의 명령 확인까지 할 수 있다.

```bash
export EFFMASS_ROOT=$PWD
export ISAAC_ROOT=/path/to/isaac-sim
demo/run_demo.sh main effmass 0 "$PERSON_NPZ" out/main_eff
```

인자는 `<데모> <방식> <seed> <사람 자세 파일> <출력 이름>`이다.

- 데모: `main`(메인 데모, 15 s), `main_nohuman`(사람을 10 m 옆으로 옮긴 기준 경로, 40 s), `stop`(멈춤 데모, 31 s)
- 방식: `uniform`(균일 회피), `effmass`(유효질량 회피)
- 출력: `<출력 이름>_steps.npz`(스텝별 명령과 진단), `_human.npz`(MPC가 쓴 사람 데이터), `_summary.json`, `_mpc.log`

정상이면 마지막 줄에 시각, 출력 이름, 종료 코드 0이 나온다.

```
22:23:44 main_eff rc 0
```

`DRY_RUN=1`을 앞에 붙이면 실행하지 않고 명령만 출력한다.

## 6. 저장소 구조

처음 읽을 곳은 [docs/CODE_MAP.md](docs/CODE_MAP.md)다(읽는 순서, 실행 입구, 데이터 흐름).

```
demo/                     데모 실행 래퍼, 장면, 결과 csv, 표 스크립트, 그림과 영상
goal1/scripts/            MPC 프로그램(rp2_mpc_rt.py), 유효질량 회피 비용(g1_meff_gpu.py), 사람 입력 처리
goal1/real_prep5/stall/   데모 실행기(sim_diag.py): MPC 프로그램의 시뮬레이션용 사본 + 명령 지연 모형 로봇
goal1/config/, goal1/data/  프로필, 좌표 변환, 부위별 기준 유효질량
env_check/scripts/        Isaac Sim Python 실행 래퍼, MPC 설정 공통 모듈
ws/src/                   ROS 2 패키지: 로봇 역관성(effmass_robot, 실행할 때 로봇 모델을 읽음), 사람 상태 메시지(effmass_msgs)
docs/                     코드 지도, 옵션 표, 정리 후보, 저장소 규칙
media/                    시스템 구성 그림
```

`goal1/` 아래 폴더 이름은 개발 단계 이름을 그대로 둔 것이다.

## 7. 한계

1. 사람은 정지해 있고 체형은 한 명이다. 메인 데모 표는 자세 하나, 다른 자세는 둘을 더 시험했다.
2. 팔꿈치의 무거운 쪽(사람 쪽 유효질량이 큰 쪽)을 지나도록 고른 장면이다. 시뮬레이션까지 실행한 후보 40개 중 36개에서 같은 방향의 결과가 나왔다.
3. 출발점에서 통과점까지의 직선(접근 길이)을 0.25 m로 짧게 잡은 경로다. 이 직선이 길면 사람이 없어도 MPC 경로가 가운데에서 처져 기준인 사람 없이 돌린 길이 직선에서 크게 벗어난다.
4. 사람 없이 실행한 경로도 seed마다 조금 다르다. 직선에서 벗어난 최대 거리가 seed 3개에서 4.5\~5.1 cm다.
5. 유효질량 회피는 더 크게 비켜 가므로 도착이 약 0.7 s 늦다.
6. 목표가 위험 필드 안에 있으면 로봇이 목표 직전에 멈출 수 있다.
7. 명령 지연 값은 하위 제어기를 바꾸기 전의 실물 기록에 맞췄다.
8. 영상의 사람 메시와 계산에 쓰는 캡슐은 위팔에서 최대 약 3 cm 다르다.
9. 균일 회피는 이격 0.10 m 한 가지 설정만 시험했다. 이격 구역을 고르게 두껍게 한 균일 회피와는 비교하지 않았으므로, 메인 데모의 비켜 간 거리 차이에는 방향별 유효질량의 효과와 이격 구역이 두꺼워진 효과가 함께 들어 있다. 멈춤 데모도 다가가는 방향이 하나뿐이고, 이격 구역을 0.20 m로 고르게 두껍게 한 균일 회피와 견주지 않았다. 그래서 기다린 간격의 차이(8.5 cm)가 방향별 유효질량에서 왔는지, 이격 구역이 두꺼워진 데서 왔는지 이 데모만으로는 나누지 못한다.
10. 회피 거리와 이동 시간 사이의 균형을 정하는 정량 기준을 정하지 않았다. 그래서 이격 구역과 위험 필드의 설정 값을 이 균형에 맞춰 최적화하지 않았다.

## 8. 앞으로 할 일

1. **두꺼운 균일 회피와의 비교**: 균일 회피의 이격 구역 두께를 0.10\~0.25 m로 바꿔 유효질량 회피와 같은 만큼 비켜 가게 할 때, 도착 시간과 목표 도착 여부를 잰다.
2. **움직이는 사람에 대한 정량 평가**: 지금 MPC는 사람의 미래 위치를 등속으로만 예측하고 정량 비교도 정지 자세에서만 했다. SMPL 기반 동작 예측을 비용에 넣고 움직이는 팔에서 평가한다.

## 9. 관련 저장소와 참고문헌

- [effmass-mpc-franka](https://github.com/ukhyeon/effmass-mpc-franka): 실물 Franka FR3 구성(메인 PC 코드, 실시간 데모)
- [human-robot-safety-system](https://github.com/ukhyeon/human-robot-safety-system): 석사 연구. SMPL 기반 개인별·방향별 사람 유효질량을 실시간으로 추정해 Indy7의 충돌 위험 평가와 속도 조절에 적용했다. 이 저장소의 사람 유효질량 계산은 여기서 이어진다.
- [franka-depth-mppi](https://github.com/ukhyeon/franka-depth-mppi): Isaac Sim Franka의 MPPI에 손 근접 비용을 더하고 가정한 손 유효질량에 따라 활성 거리를 바꿔 비교했다. 비용 채널 구조는 여기서 이어진다.

1. ISO/TS 15066:2016, Robots and robotic devices - Collaborative robots.
2. G. Williams et al., "Information theoretic MPC for model-based reinforcement learning," ICRA, 2017.
3. B. Sundaralingam et al., "cuRobo: Parallelized collision-free minimum-jerk robot motion generation," arXiv:2310.17274, 2023.
4. M. Loper et al., "SMPL: A skinned multi-person linear model," ACM Trans. Graphics, vol. 34, no. 6, 2015.
5. D. Kulic and E. A. Croft, "Real-time safety for human-robot interaction," Robotics and Autonomous Systems, vol. 54, no. 1, 2006.
