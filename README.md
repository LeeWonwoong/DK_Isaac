# DK_Isaac — Isaac Sim UAV 외란 데이터 수집

Isaac Sim + Pegasus + PX4(SITL) 위에서 드론을 **오프보드 자동** 또는
**조종기 수동**으로 날리며, 주행 도중 **바람 · 질량 증가(누적 페이로드) ·
수평 충격**을 실물리로 인가하고, UWB·IMU 를 포함한 전 채널 + **외란 참값
d_k** 를 `.mat` 으로 저장한다.

가제보 워크플로(`virtual_uwb_publisher` / `force_injector` /
`payload_injector` / `sim_logger_unified`)를 Isaac 으로 이식한 것이다.
가제보 전용 메커니즘(`gz topic` EntityWrench, Breadcrumbs)만 `/datagen/*`
ROS 토픽 → 엔진 실물리 조작으로 대체됐고, truth 토픽과 `.mat` 스키마는
호환을 유지한다.

**이 README 가 전체 레퍼런스**(명령어 · 시나리오 · 각 코드 역할 · 인젝터 ·
조종기 설정)이고, [RUNBOOK.md](RUNBOOK.md) 는 순서만 따라가는 체크리스트,
[COMMANDS.md](COMMANDS.md) 는 옵션 사전이다.

---

## 목차

1. [빠른 시작](#1-빠른-시작)
2. [저장소 구조 — 각 코드의 역할](#2-저장소-구조--각-코드의-역할)
3. [경로 A — 오프보드 자동 주행 + 데이터 생성](#3-경로-a--오프보드-자동-주행--데이터-생성)
4. [시나리오 — 어떤 상황을 만드는가](#4-시나리오--어떤-상황을-만드는가)
5. [경로 B — 수동 조종기 주행 + 주행 중 외란 발생](#5-경로-b--수동-조종기-주행--주행-중-외란-발생)
6. [키보드 인젝터 상세](#6-키보드-인젝터-상세)
7. [ROS 토픽](#7-ros-토픽)
8. [.mat 스키마와 로드](#8-mat-스키마와-로드)
9. [수집 후 검증](#9-수집-후-검증)
10. [Sim-to-Real 정합 (Q250)](#10-sim-to-real-정합-q250)
11. [트러블슈팅](#11-트러블슈팅)

---

## 1. 빠른 시작

모든 명령은 **저장소 루트**(`~/projects/DK_Isaac`)에서 실행한다.

```bash
# 0) 환경 + 잔재 정리 (매 세션 1회)
source /opt/ros/humble/setup.bash
source ~/colcon_ws/install/setup.bash                 # px4_msgs
pkill -f run_datagen.py; pkill -f commander.py; pkill -f manual_session.py
pkill -f sim_logger_unified; pkill -f virtual_uwb_publisher; pkill -9 -f bin/px4

# A) 오프보드 자동 수집 — 30 궤적을 data_mat/*.mat 으로
bash datagen/launch_collect.sh 30 data_mat 1.0

# B) 수동 조종기 세션 (터미널 3~5개, §5 참고)
bash datagen/launch_manual.sh data_manual wind        # T1: 엔진 + 세션
python3 nodes/virtual_uwb_publisher.py                # T2: 가상 UWB
SIM_LOG_AUTO=1 SIM_LOG_SAVE_DIR=$PWD/data_manual \
    python3 nodes/sim_logger_unified.py               # T3: .mat 로거
python3 nodes/force_injector.py                       # T4: 충격 (키 1~5)
python3 nodes/payload_injector.py                     # T5: 페이로드 (키 1~5)
```

의존성: Isaac Sim(`~/isaacsim/python.sh`) + Pegasus + PX4 SITL,
ROS2 Humble + `px4_msgs`, 일반 파이썬에 `numpy`, `scipy>=1.11`
(`pip install --user --upgrade scipy` — numpy 2 호환 필요).

---

## 2. 저장소 구조 — 각 코드의 역할

```
DK_Isaac/
├── config.py                      파라미터 단일 출처
├── datagen/
│   ├── run_datagen.py             ★ Isaac 엔진 (Isaac 파이썬 전용)
│   ├── commander.py               ★ 오프보드 오케스트레이터
│   ├── manual_session.py          수동 비행 세션 (조종기)
│   ├── scenario.py                시나리오 샘플러
│   ├── wind.py                    바람 모델
│   ├── patterns.py                비행 패턴 기준궤적 `_ref`
│   ├── pilot.py                   파일럿 프로토콜 (사람 느낌 오프보드)
│   ├── traj_logger.py             npz 원본 로거 (엔진 내부)
│   ├── calibration.json           추력/토크 계수
│   ├── launch_collect.sh          ★ 자동 수집 원커맨드
│   ├── launch_manual.sh           수동 비행 런처
│   ├── launch_pilot.sh            파일럿 프로토콜 런처
│   └── launch_datagen.sh          npz 만 필요할 때의 구 런처
└── nodes/                         일반 파이썬 ROS2 노드 (colcon 불필요)
    ├── virtual_uwb_publisher.py   가상 UWB 4채널
    ├── force_injector.py          ★ 키보드 수평 충격
    ├── payload_injector.py        ★ 키보드 페이로드 블록
    └── sim_logger_unified.py      ★ .mat 로거
```

### 각 파일이 하는 일

| 파일 | 실행 환경 | 역할 |
|---|---|---|
| **`config.py`** | — | 앵커 좌표, 시나리오 종류·확률·세기, 궤적 길이, 기체 질량/관성 등 **모든 파라미터의 단일 출처**. 엔진이 부팅 시 1회 읽으므로 **수집 시작 전에** 수정한다. |
| **`datagen/run_datagen.py`** | Isaac 파이썬 (`~/isaacsim/python.sh`) | **엔진**. Isaac+Pegasus 월드와 PX4 SITL 을 띄우고 물리 250 Hz 로 돌린다. 시나리오/수동 명령을 받아 **실물리로 외란을 인가**(`set_masses` = 질량 변경, `apply_forces` = 바람·충격)하고, `/gt/odometry` 50 Hz 참값과 truth 토픽 6종을 발행한다. **외란 인가와 truth 발행의 단일 주체** — 자동 시나리오든 키보드 수동이든 같은 채널로 찍힌다. |
| **`datagen/commander.py`** | 일반 ROS2 파이썬 | **오프보드 오케스트레이터**. 궤적마다 ① 시나리오 샘플 → ② `/datagen/scenario` 발행 → ③ PX4 arm + offboard 진입 → ④ `start_log` 후 50 Hz `TrajectorySetpoint` 로 패턴 비행 → ⑤ `stop_save` → ⑥ `reset` 을 반복한다. 사람이 없어도 도는 자동 경로의 두뇌. |
| **`datagen/manual_session.py`** | 일반 ROS2 파이썬 | **수동 비행 세션**. commander 를 대신하되 **조종은 사람이** 한다. 시나리오 JSON 발행 + 이륙 감지(고도 0.5 m 2초) + `start_log` → sim 시간 카운트 → `stop_save` 만 담당. 매초 외란 창 상태를 터미널에 출력하고, 끝나면 재부팅 없이 다음 궤적을 이어 받는다. |
| **`datagen/scenario.py`** | 일반 파이썬 | **시나리오 샘플러**. `config.scenario_types/probs` 로 종류를 뽑고 세기·시각·방향을 난수로 채워 dict 하나를 만든다. 이 dict 가 그대로 `.mat` 의 `scenario_json` 에 기록되므로 사후 재현이 된다. |
| **`datagen/wind.py`** | 일반 파이썬 | **바람 모델**. 지속풍 + 돌풍 + OU 난류로 바람 속도 벡터를 만들고 항력 `F = ½ρC_dA·v_rel·|v_rel|` 을 낸다. 엔진이 매 물리 스텝 호출한다. |
| **`datagen/patterns.py`** | 일반 파이썬 | **비행 패턴 기준궤적 `_ref(pattern, t, c)`** → (위치, 속도, 헤딩). commander 와 pilot 이 공유한다. 학습 패턴은 `helical` `figure8` `waypoint`, 파일럿 프로토콜은 `rect` `hairpin` `uturn_arc` `helix_once` 등. 기하는 앵커 사각형 안쪽 1.5 m 여유(x,y 2.5–7.5 m)로 고정 — 넓히면 앵커 hull 밖으로 나가 z 관측성이 무너진다. |
| **`datagen/pilot.py`** | 일반 파이썬 | **파일럿 프로토콜**. 오프보드 자동인데 "사람이 조종한 것처럼" 보이도록 기준궤적에 표류·수정 펄스·요 흔들림을 얹는다. `launch_pilot.sh` 전용이며 일반 수집에는 쓰지 않는다. |
| **`datagen/traj_logger.py`** | 엔진 내부 | 엔진 프로세스 안에서 50 Hz 로 `traj_XXXX.npz` + `meta_XXXX.json` 을 쓴다. `.mat` 과 별개의 **원본 백업**이다. |
| **`datagen/calibration.json`** | — | 추력/토크 계수(`C_thrust` 40.3 등)와 기체 제원. 엔진이 읽는다. |
| **`nodes/virtual_uwb_publisher.py`** | 일반 ROS2 파이썬 | **가상 UWB**. `/gt/odometry` 참값에서 앵커 4개까지 거리를 계산하고 앵커별 σ~U(0.04, 0.06) m 가우시안 노이즈를 얹어 `/uwb_range`(노이즈)와 `/uwb_range_true`(참값)를 낸다. 앵커 좌표는 `config.anchors` 단일 출처. |
| **`nodes/force_injector.py`** | 일반 ROS2 파이썬 | **키보드 수평 충격 주입기**. 키 `1~5` → 임펄스 JSON 을 `/datagen/impact` 로 발행. 힘은 엔진이 건다. §6 참고. |
| **`nodes/payload_injector.py`** | 일반 ROS2 파이썬 | **키보드 페이로드 주입기**. 키 `1~5` → 블록 질량 JSON 을 `/datagen/payload` 로 발행. 질량 변경은 엔진이 한다. §6 참고. |
| **`nodes/sim_logger_unified.py`** | 일반 ROS2 파이썬 | **`.mat` 로거**. 모든 채널을 50 Hz 로 모아 `saved_*` 행렬로 저장한다. 자동 모드(`SIM_LOG_AUTO=1`)는 `start_log`/`stop_save` 에 맞춰 궤적별로, 수동 모드는 실행 즉시 기록해 **Enter** 로 저장·종료한다. 토픽이 없어도 0 으로 채우고 계속 돈다. |

### 런처 3종

| 런처 | 명령 | 하는 일 |
|---|---|---|
| `launch_collect.sh` | `bash datagen/launch_collect.sh [n] [out] [speed]` | 엔진 + UWB + 로거(AUTO) + commander 를 순서대로 띄우고 `.mat` 까지 뽑는 **주 경로** |
| `launch_manual.sh` | `bash datagen/launch_manual.sh <out> <mode> [speed] [args]` | 엔진(화면 ON) + `manual_session.py`. UWB·로거·인젝터는 **직접** 띄운다 |
| `launch_pilot.sh` | `bash datagen/launch_pilot.sh <protocol> [n] [out] [speed]` | 파일럿 프로토콜 오프보드 수집 (npz) |

---

## 3. 경로 A — 오프보드 자동 주행 + 데이터 생성

### 3-1. 실행

```bash
bash datagen/launch_collect.sh <n_traj> <out_dir> <speed>

bash datagen/launch_collect.sh 30 data_mat 1.0              # 30 궤적, 실시간
HEADLESS=0 bash datagen/launch_collect.sh 5 data_test 1.0   # 창 띄우고 관찰
bash datagen/launch_collect.sh 100 data_mat 2.0             # 2배속 대량 수집
```

| 인자 | 기본 | 설명 |
|---|---|---|
| `n_traj` | 30 | 수집할 궤적 수 (궤적당 `config.traj_duration_s` = 50 s) |
| `out_dir` | `data_mat` | `.mat` 저장 경로 (npz 원본은 `<out_dir>/npz/`) |
| `speed` | 1.0 | 물리 배속. 외란 창은 **sim 시간 기준**이라 배속과 무관하게 정확하다 |
| `HEADLESS` | 1 | `0` 이면 Isaac 창을 띄운다 (느려짐) |

### 3-2. 런처가 도는 순서 — 직접 할 일은 없다

```
0. ROS2/colcon 소싱 + MicroXRCEAgent 기동 (없으면 자동)
1. run_datagen.py 백그라운드            → 엔진 + PX4 SITL 부팅
2. /gt/odometry 등장까지 대기 (최대 5분) → 부팅 완료 판정
3. virtual_uwb_publisher.py            → 가상 UWB
   sim_logger_unified.py (AUTO)        → .mat 로거
4. commander.py 포그라운드
     궤적 루프: 시나리오 샘플 → /datagen/scenario 발행 → arm + offboard
                → 시작점 이동 → start_log → 50 s 패턴 비행(외란 자동 인가)
                → stop_save (로거가 .mat 저장) → reset → 반복
5. commander 종료 → 엔진 shutdown → 전체 정리
```

결과: `<out_dir>/train_XXXX_YYMMDD_HHMMSS_sim_data.mat`

`Ctrl-C` 한 번이면 trap 이 전부 정리한다. 이미 저장된 `.mat` 은 남는다.

### 3-3. 노드를 따로 띄워 디버깅할 때

```bash
# T1 — 엔진
~/isaacsim/python.sh datagen/run_datagen.py --headless 1 --speed 1.0 --out data_mat/npz
ros2 topic list | grep /gt/odometry           # 뜰 때까지 대기

# T2 — 가상 UWB
python3 nodes/virtual_uwb_publisher.py

# T3 — .mat 로거 (자동 모드)
SIM_LOG_AUTO=1 SIM_LOG_SAVE_DIR=$PWD/data_mat python3 nodes/sim_logger_unified.py

# T4 — commander
python3 datagen/commander.py --n_train 30 --n_heldout 0 --alt 1.5 --cx 5 --cy 5
```

commander 주요 인자: `--n_train` `--n_heldout` `--start_id` `--seed`
`--alt`(순항 고도) `--cx/--cy`(패턴 중심).

---

## 4. 시나리오 — 어떤 상황을 만드는가

시나리오는 `datagen/scenario.py` 가 궤적마다 dict 하나로 샘플하고, 엔진이
그 시각에 실물리로 인가한다. dict 는 `.mat` 의 `scenario_json` 에 통째로
저장되므로 사후에 어떤 외란이 언제 걸렸는지 정확히 복원된다.

### 4-1. 종류와 확률 — `config.py`

```python
scenario_types  = ("nominal", "sustained_wind", "payload_multi", "impact")
scenario_probs  = (0.10,      0.30,             0.30,            0.30)
traj_duration_s = 50.0
flight_patterns = ("helical", "figure8", "waypoint")
```

| 타입 | 확률 | 인가되는 것 | 엔진 동작 |
|---|---|---|---|
| **`nominal`** | 0.10 | 상시 미풍(OU 난류)만 | 기준선 — 외란 없음 |
| **`sustained_wind`** | 0.30 | 지속풍 + 돌풍 창 | `apply_forces` 로 항력 인가 |
| **`payload_multi`** | 0.30 | 블록이 여러 번 부착돼 **총질량 계단식 증가** | `set_masses` 로 질량·관성 실제 변경 + 부착 순간 하강 임펄스 |
| **`impact`** | 0.30 | 짧고 강한 **수평 충격** 1~3회 | `apply_forces` 로 0.15 s 동안 일정 힘 |

`nominal` 을 제외한 모든 경우에도 상시 미풍은 함께 걸린다. PX4 는 언제나
**nominal 질량을 믿는다** — 질량 증가가 진짜 모델 불일치로 나타난다.

### 4-2. 세기 파라미터 — `config.py`

```python
# 수평 충격
impact_count_range   = (1, 3)        # 궤적당 횟수
impact_impulse_range = (1.0, 6.0)    # 임펄스 J [N·s] → Δv ≈ J / 1.34 kg
impact_duration_s    = 0.15          # 인가 시간 [s], 힘 F = J / duration
impact_gap_s         = 5.0           # 충격 간 최소 간격
# 배치: 궤적의 15 % 지점부터 88 % 지점 사이에 균등, 방향은 XY 평면 균등

# 누적 페이로드
payload_event_count_range = (1, 3)                        # 궤적당 부착 횟수
payload_masses            = (0.10, 0.20, 0.35, 0.50, 0.70) # kg, 누적
payload_attach_speed      = 2.5                            # 낙하 접촉속도 [m/s]
# 배치: 15 % ~ 80 % 구간, 간격 5 s. 부착된 블록은 궤적 끝까지 유지(해제 없음)

# 바람
gust_speed_range    = (9.0, 15.0)    # 돌풍 [m/s]
gust_duration_range = (4.0, 8.0)
gust_count_range    = (2, 4)
```

**충격 세기는 힘이 아니라 임펄스(N·s)로 정의**한다. 가제보 EntityWrench 는
메시지당 1 물리스텝만 힘이 걸리지만 Isaac 은 창 동안 매 스텝 연속 인가하므로,
재현 가능한 물리량이 임펄스다. 총질량 1.34 kg 기준 Δv ≈ J / 1.34 —
J = 3 N·s 면 약 2.2 m/s 의 순간 속도 변화다.

### 4-3. 앵커와 비행 영역

```python
anchors = ((0,0,0), (0,10,2.2), (10,10,0), (10,0,2.2))    # config.py 단일 출처
```

패턴 기준궤적은 x,y 2.5–7.5 m, 고도 0.8–2.2 m 로 클램프된다. 앵커 hull 밖으로
나가거나 앵커 평면에 근접하면 z 관측성이 무너지므로 넓히지 말 것.

---

## 5. 경로 B — 수동 조종기 주행 + 주행 중 외란 발생

사람이 QGC 조이스틱으로 조종하면서 외란을 만드는 경로다. **상황을 만드는
방법이 둘**이고, 그에 따라 저장 방식도 다르다.

| | **B-Ⅰ 시나리오 창** | **B-Ⅱ 키보드 인젝터** |
|---|---|---|
| 외란 | 바람 / 질량 증가 | 수평 충격 / 페이로드 블록 |
| 시점 | 정해진 시각에 자동 (재현 가능) | 사람이 원하는 순간에 키로 |
| 코드 | `manual_session.py` 가 시나리오 발행 | `force_injector.py` / `payload_injector.py` |
| 저장 | 세션의 `stop_save` → 궤적별 자동 `.mat` | 로거 수동 모드, **Enter → 저장·종료** |

둘은 **함께 쓸 수 있다** (B-Ⅰ 로 돌리면서 키보드로 충격 추가).

### 5-0. 조종기 준비 (최초 1회)

게임패드든 실제 조종기든 **코드 경로는 완전히 같다**. QGC 가 조이스틱 입력을
MAVLink `MANUAL_CONTROL` 로 PX4 에 전달하고, PX4 는 그것을 RC 입력으로 처리한다.

**A. USB 게임패드** (Xbox / PS / 로지텍 등)

1. PC 에 USB 연결 → 인식 확인 `ls /dev/input/js*` (축 확인은 `jstest-gtk`)
2. **엔진을 먼저 띄운 뒤** QGroundControl 실행 → PX4 SITL 에 UDP 자동 연결
3. QGC → **Vehicle Setup → Joystick** → `Enable joystick input` 체크 → **Calibrate**
   (스로틀/요/피치/롤 4축). Arm·모드 전환을 버튼에 할당해도 된다

**B. 실제 조종기** (RadioMaster / FrSky Taranis / Jumper 등)

1. 조종기를 USB 로 연결 → 조종기 화면에서 **"USB Joystick (HID)"** 선택
   (EdgeTX/OpenTX 는 연결 시 모드 선택 팝업이 뜬다. 충전 모드로 잡으면 안 된다)
2. 시뮬레이터 동글(트레이너 포트 → USB)도 OS 에는 HID 조이스틱으로 잡히므로 동일
3. 이후는 게임패드와 같은 QGC Joystick 캘리브레이션

**공통 설정**

| 항목 | 값 | 이유 |
|---|---|---|
| `COM_RC_IN_MODE` | **1** (Joystick/무RC) | QGC → Parameters. SITL 기본값이 보통 1 |
| 비행모드 | **Position** | 스틱 중립 = 호버 유지. Stabilized 는 난이도가 훨씬 높다 |
| QGC Horizontal 캡 | 2.0 ~ 2.5 m/s | 풀스틱이어도 데이터 분포 안에 들어온다 |
| QGC Vertical 캡 | 1.0 m/s | 고도 급변 방지 |
| QGC Responsiveness | 0.6 ~ 0.8 | 낮추면 스틱이 둔해져 오히려 흔들린다 |

이륙은 스로틀을 올리거나 QGC Takeoff 슬라이더를 쓴다.

### 5-0-1. 화면 보조 (GUI 실행 시 자동)

`launch_manual.sh` 는 기본 `HEADLESS=0` 이라 엔진이 시각 전용 가이드를
자동으로 그린다. **충돌체가 없고 headless 실행에서는 생성조차 안 되므로
기록되는 데이터는 완전히 동일하다.**

| 표시 | 의미 |
|---|---|
| **초록 사각형** (바닥) | 앵커 사각형 = **넘으면 안 되는 경계** |
| **주황 기둥 4개** | 앵커 위치. 높은 쪽 기둥의 눈금은 **초록 1.5 / 2.0 m**(권장 대역), **주황 2.5 m**(상한) |
| **하늘색 점선 나선** | mass/nominal 회차 가이드 — 반경 2.7 m 로 반시계 1바퀴, 고도 0.5 → 2.5 m 로 상승. 매 방위를 서로 다른 고도에서 한 번씩 지나므로 경로가 겹치지 않는다 |
| **자홍색 점선 대각선** | wind 회차 가이드 — 경계에서 1.2 m 안쪽, **SW → NE** 직선. 고도는 1.7 m 중심으로 완만한 아치 |
| **주황색 점선 지그재그** | 대안 waypoint 코스 (평평한 z = 1.5 m). 대각선과 나란히 그려지니 둘 다 날아보고 나은 쪽을 남긴다 |
| **흰색 퍽** | 각 경로의 **시작점** — 기록 전 여기서 호버한다 |
| **`>` 셰브런** | 진행 **방향** |

카메라는 기울어진 오버뷰로 자동 전환된다. 실패 시 뷰포트 카메라 메뉴에서
`/World/ManualAids/OverviewCam` 을 직접 고르면 된다. 시야각 조정:

```bash
MANUAL_CAM_TILT=50 MANUAL_CAM_H=15 bash datagen/launch_manual.sh data_manual wind
```

### 5-0-2. 조종 요령

* **순항 속도는 스틱 절반 ≈ 1.0~1.2 m/s.** 풀스틱은 쓰지 않는다
* **요(왼스틱 좌우) 절대 금지** — 기수가 돌면 스틱 방향과 지도 방향이 어긋난다
* **자세를 보정하려 하지 않는다.** 기울기는 PX4 가 계산한다. 스틱은 "속도" 명령이다
* **외란 창 동안 밀리는 것을 허용한다.** 스틱은 1/4 정도만 유지. 학습 데이터도
  "이동 중에 맞는" 그림이다. 압도되면 **손을 뗀다** (Position 홀드)
* **창 동안 멈추지 않는다.** 정지하면 3D 궤적 그림에서 그 구간이 점으로 뭉친다
* 고도는 순항 **1.5~2.0 m**, **상한 2.5 m 엄수** (앵커 평면 3 m 아래 유지 →
  네 앵커가 거의 동일 평면이 되면 z 관측성이 무너진다)
* 바람은 `dir 180°` = **−x(서쪽)로 민다**. 자홍색 대각선을 타면 바람과 나란해
  좌우 보정이 거의 필요 없다. 힘들면 `--wind-speed 9` 까지 낮춰도 된다
* 질량 회차는 픽업 순간 가라앉는다 — **스로틀로 고도만 복구하고 수평 진행은 유지**한다

### 5-1. B-Ⅰ — 시나리오 창 방식 (바람 / 질량)

터미널 3개를 **이 순서로** 띄운다.

```bash
# T1 — 엔진 + 수동 세션
bash datagen/launch_manual.sh <out_dir> <mode> [speed] [extra args]

bash datagen/launch_manual.sh data_manual wind        # 바람 창, 8 초 궤적
bash datagen/launch_manual.sh data_manual mass        # 질량 +70 %, 15 초 궤적
bash datagen/launch_manual.sh data_manual nominal     # 외란 없음, 15 초

# T2 — 가상 UWB (T1 에 "✓ 엔진 준비 완료" 가 뜬 뒤)
python3 nodes/virtual_uwb_publisher.py

# T3 — .mat 로거 (자동 모드: start_log/stop_save 에 맞춰 궤적별 저장)
SIM_LOG_AUTO=1 SIM_LOG_SAVE_DIR=$PWD/data_manual python3 nodes/sim_logger_unified.py
```

* `speed` 는 **1.0 고정** (사람이 조종하므로 실시간이어야 한다)
* 기본 `HEADLESS=0` — 화면을 보며 조종한다. SSH 라면 `HEADLESS=1 bash …`
* 런처가 이전 세션 잔재를 감지하면 **거부**한다 → §11 정리 후 재실행
* 저장 파일명: `heldout_0000_YYMMDD_HHMMSS_sim_data.mat`

**비행 순서**

1. QGC 에서 조이스틱 확인 → Position 모드 → 이륙
2. 시작점 호버 (바람 회차는 풍상쪽 `(7.5, 5, 1.7)`)
3. **고도 0.5 m 를 2초 유지하면 자동으로 기록 시작** (`--start enter` 면 Enter)
4. T1 에 매초 상태가 찍힌다:
   `[log] t = 5/ 8s  z = 1.66 m  << WIND 11.5 m/s ACTIVE >>`
5. `--duration` 경과 → `stop_save` → 로거가 `.mat` 저장
6. `y` → **Isaac 재부팅 없이** 다음 궤적 (traj_id 자동 증가) / `n` → 종료

**옵션** (T1 명령 뒤에 붙인다)

```bash
--traj_id 5                     # 기존 기록에 이어서 (traj_0005 부터)
--start enter                   # 고도 트리거 대신 Enter 로 시작
--duration 20                   # 궤적 길이 (기본 wind 8 s / mass·nominal 15 s)
--wind-speed 9 --wind-dir 180   # 바람 세기·방향 (기본 11.5 m/s, 180°)
--windows "3.5:3.0"             # 바람 창 "시작:지속" (쉼표로 여러 개)
--mass-delta 0.5 --mass-onset 8 --mass-duration 4    # 질량 이벤트
--ambient-turb 0.3              # 상시 미풍 std [m/s]
```

> **길이가 다른 궤적은 폴더를 분리할 것.** wind(8 s)와 mass/nominal(15 s)을
> 한 디렉터리에 섞으면 로더가 텐서로 스택하지 못한다.

### 5-2. B-Ⅱ — 키보드 인젝터 방식 (충격 / 페이로드)

터미널 5개. T1~T3 은 위와 같되 **로거를 수동 모드로** 띄우는 점이 다르다.

```bash
# T1 — 엔진 + 세션 (외란 창은 안 쓰므로 nominal, 시작은 Enter, 길게)
bash datagen/launch_manual.sh data_manual nominal 1.0 --start enter --duration 120

# T2 — 가상 UWB
python3 nodes/virtual_uwb_publisher.py

# T3 — .mat 로거 (수동 모드: 실행 즉시 기록, Enter 로 저장·종료)
SIM_LOG_SAVE_DIR=$PWD/data_manual python3 nodes/sim_logger_unified.py

# T4 — 수평 충격 인젝터
python3 nodes/force_injector.py

# T5 — 페이로드 인젝터
python3 nodes/payload_injector.py
```

**진행 순서**

1. QGC → Position 모드 → 이륙 → 앵커 사각형(1–9 m) 안쪽, 고도 1.5–2.0 m 순항
2. **T3 로거는 실행 즉시 기록 중**이다 — 이륙 직전에 띄우면 낭비가 적다
3. 주행 중 원하는 순간에 **T4/T5 터미널에 포커스를 두고** 숫자 키를 누른다
4. 충분히 기록했으면 **T3 에서 Enter** → `YYMMDD_HHMMSS_sim_data.mat` 저장 후 종료
5. T1 은 Ctrl-C 로 정리

---

## 6. 키보드 인젝터 상세

두 인젝터 모두 **명령만 보내고 물리는 건드리지 않는다**. 실제 힘/질량 변경과
truth 발행은 전부 엔진(`run_datagen.py`)이 한다 — 그래서 자동 시나리오로 만든
외란과 키보드로 만든 외란이 **완전히 같은 채널·같은 참값**으로 기록된다.

```
[사람] 키 입력
   └→ force_injector / payload_injector   (터미널, tty raw 모드)
        └→ /datagen/impact | /datagen/payload   (String, JSON)
             └→ run_datagen.py 엔진
                  ├→ 실물리 인가 (apply_forces / set_masses)
                  └→ /external_force_truth, /payload_event_truth,
                     /disturbance_truth  → sim_logger_unified → .mat
```

터미널이 raw 모드로 들어가므로 **키를 누를 창에 포커스**가 있어야 한다.
`q` 로 나가면 터미널 설정이 원복된다.

### 6-1. `nodes/force_injector.py` — 수평 충격

```bash
python3 nodes/force_injector.py
```

| 키 | 동작 |
|---|---|
| `1` | J = 1.0 N·s — Δv ≈ 0.75 m/s (살짝 스침) |
| `2` | J = 2.0 N·s — Δv ≈ 1.5 m/s |
| `3` | J = 3.0 N·s — Δv ≈ 2.2 m/s (**첫 시험 권장**) |
| `4` | J = 4.5 N·s — Δv ≈ 3.4 m/s |
| `5` | J = 6.0 N·s — Δv ≈ 4.5 m/s (강한 충돌) |
| `d` | **방향 모드 순환** `random` → `cycle8` → `fixed+y` |
| `r` | 진행 중·대기 중 충격 전체 취소 |
| `q` | 종료 |

**방향 모드**

| 모드 | 방향 결정 |
|---|---|
| `random` (기본) | 매번 XY 평면에서 균등 난수 — 자동 시나리오와 같은 분포 |
| `cycle8` | 누를 때마다 45° 씩 회전 (0°, 45°, 90° …) — 방향별 반응 비교용 |
| `fixed+y` | 항상 +Y (90°) 고정 — 가제보 원판과 같은 방향, 반복 재현용 |

**인가 방식**: 임펄스 J 를 `duration_s = 0.15 s` 동안 **일정 힘**
`F = J / 0.15` 로 수평(world XY)에 건다. J = 3 N·s → F = 20 N 이 0.15 s.
z 성분은 0 이다.

발행 JSON:

```json
{"impulse_ns": 3.0, "dir_rad": 1.57, "duration_s": 0.15}
{"cancel": true}
```

엔진 로그: `[IMPACT] ⚡ 수동 J=3.0 N·s → F=20 N @ 90°, 150 ms`

### 6-2. `nodes/payload_injector.py` — 누적 페이로드 블록

```bash
python3 nodes/payload_injector.py
```

| 키 | 동작 |
|---|---|
| `1` | 0.10 kg 블록 추가 (+7.5 %) |
| `2` | 0.20 kg 블록 추가 (+15 %) |
| `3` | 0.35 kg 블록 추가 (+26 %) |
| `4` | 0.50 kg 블록 추가 (+37 %) |
| `5` | 0.70 kg 블록 추가 (+52 %) |
| `r` | **전체 제거** — nominal 질량(1.34 kg) 복귀 |
| `q` | 종료 |

**누적이다.** `3` 을 두 번 누르면 0.70 kg 이 붙는다. 총질량 =
`1.34 + Σ(블록)`. 백분율은 기체 총질량 1.34 kg 기준이다.

**엔진이 하는 일** (`_apply_total_payload`)

1. 누적 합으로 body 질량·관성을 **실제로** 변경 (`set_masses`)
2. 부착 순간 블록 낙하 접촉의 **하강 운동량 임펄스** Δv_z = m_block × 2.5 / 총질량 인가
3. `/payload_total_mass`, `/payload_box_count`, `/payload_event_truth`(12차원) 발행
4. **PX4 는 계속 nominal 질량을 믿는다** → 고도가 가라앉고 스로틀이 올라간다

발행 JSON:

```json
{"action": "add", "mass": 0.35}
{"action": "clear"}
```

### 6-3. 세기 선택과 안전

* 충격은 **`3`(3 N·s)부터** 시작해 `.mat` 의 Δv 를 보고 올린다
* 페이로드는 누적이다 — `5` 를 **세 번 누르면 +2.1 kg** (기체 1.34 kg 초과) → 추락. `r` 로 언제든 복귀
* 두 인젝터를 동시에 쓸 때는 질량 증가 상태에서 충격이 더 약해 보인다 (Δv = J / 총질량)
* 압도되면 **스틱에서 손을 뗀다** (PX4 Position 홀드). 요 스틱은 쓰지 않는다
* 고도 상한 **2.5 m 엄수** — 앵커 평면 아래를 유지해야 z 관측성이 산다
* 인젝터는 **엔진이 떠 있어야** 의미가 있다. 엔진 없이 키를 눌러도 토픽만 나가고 아무 일도 일어나지 않는다

### 6-4. 인젝터가 잘 먹었는지 확인

```bash
ros2 topic echo /datagen/impact          # 키 입력이 나가는지
ros2 topic echo /external_force_truth    # 엔진이 실제로 힘을 걸었는지
ros2 topic echo /payload_total_mass      # 총질량이 계단식으로 오르는지
```

---

## 7. ROS 토픽

| 토픽 | 타입 | 발행자 | 내용 |
|---|---|---|---|
| `/gt/odometry` | Odometry | 엔진 | 50 Hz 참값 (ENU). 부팅 완료 판정에도 쓴다 |
| `/uwb_range` | Float32MultiArray[4] | virtual_uwb | 노이즈 낀 앵커 거리 (학습 입력) |
| `/uwb_range_true` | Float32MultiArray[4] | virtual_uwb | 참 거리 (평가용) |
| `/external_force_truth` | Float32MultiArray[3] | 엔진 | 인가 중 충격 힘 [N, world] |
| `/payload_event_truth` | Float32MultiArray[12] | 엔진 | `[총질량, 블록수, type1~5 개수, last_type, last_code, last_t, cmds, 0]` |
| `/payload_total_mass` | Float32 | 엔진 | 페이로드 합 [kg] |
| `/payload_box_count` | Int32 | 엔진 | 블록 개수 |
| `/payload_deployed` | Bool | 엔진 | 부착 여부 |
| `/wind_truth` | Float32MultiArray[6] | 엔진 | `[v_wind(3), F_drag(3)]` |
| `/disturbance_truth` | Float32MultiArray[5] | 엔진 | **d_k 참값** `[F_ext(3), m_true, Δm]` |
| `/datagen/scenario` | String(JSON) | commander / manual_session | 시나리오 dict |
| `/datagen/control` | String | commander / manual_session | `start_log` \| `stop_save` \| `reset` \| `shutdown` |
| `/datagen/impact` | String(JSON) | force_injector | 수동 충격 명령 |
| `/datagen/payload` | String(JSON) | payload_injector | 수동 페이로드 명령 |

---

## 8. `.mat` 스키마와 로드

파일명: 자동 `train_XXXX_YYMMDD_HHMMSS_sim_data.mat` /
수동세션 `heldout_XXXX_…` / 수동로거 `YYMMDD_HHMMSS_sim_data.mat`

| 키 | 크기 | 내용 |
|---|---|---|
| `saved_t` | 1×N | sim 시간 [s] (`dt` = 0.02) |
| `saved_uwb` / `saved_uwb_true` | 4×N | UWB 거리 (노이즈 / 참값) |
| `saved_imu` | 7×N | `[ts; acc(3); gyro(3)]` (`sensor_combined`) |
| `saved_gt` | 9×N | 참값 ENU `[p(3); v(3); rpy(3)]` |
| `saved_dist` | 5×N | **외란 참값** `[F_ext(3) N world; m_true; Δm]` |
| `saved_wind` | 6×N | `[v_wind(3); F_drag(3)]` |
| `saved_force_truth` | 3×N | 충격 힘 [N] |
| `saved_payload` | 12×N | 페이로드 상태 (§7 레이아웃) |
| `saved_odom` | 9×N | PX4 EKF 추정 |
| `saved_u` | 4×N | 제어 입력 (스틱/셋포인트) |
| `saved_mode` | 5×N | 비행 모드 플래그 |
| `saved_gps` / `saved_local` | 3×N / 11×N | 기본 0-fill (`SIM_LOG_ENABLE_*=1` 로 활성) |
| `anchors` | 4×3 | 앵커 좌표 |
| `scenario_json` | 문자열 | 시나리오 dict 전체 |
| `dt` | 1×1 | 0.02 |

```matlab
d    = load('data_mat/train_0000_260820_183000_sim_data.mat');
t    = d.saved_t;      uwb = d.saved_uwb;    imu = d.saved_imu;
gt   = d.saved_gt;     dist = d.saved_dist;
sc   = jsondecode(d.scenario_json);
```

```python
from scipy.io import loadmat
d = loadmat("data_mat/..._sim_data.mat")
```

**외란 GT 조립**: 힘 수준 d_k = `saved_dist(1:3)`. 가속도 수준은
`saved_dist` + `saved_u`(추력) + `saved_gt`(자세) + `m_true` 로 오프라인
계산한다 — 정의를 바꿔도 데이터를 다시 만들 필요가 없다.

---

## 9. 수집 후 검증

수집 중 토픽 확인:

```bash
ros2 topic list | grep -E "uwb|truth|datagen|gt"
ros2 topic hz /uwb_range                      # ≈ 50 Hz
ros2 topic echo /disturbance_truth --once     # d_k 참값
tail -f /tmp/collect_*/engine.log             # RTF·외란 인가 로그
```

저장 직후 **0-fill 검사** (필수):

```bash
python3 - <<'EOF'
import glob, numpy as np
from scipy.io import loadmat
for f in sorted(glob.glob('data_mat/*.mat'))[-3:]:
    d = loadmat(f)
    u, imu, dist = d['saved_u'], d['saved_imu'], d['saved_dist']
    print(f.split('/')[-1],
          'N=%d' % d['saved_t'].shape[1],
          'u OK' if np.abs(u).max() > 0 else '*** u ALL ZERO (XRCE 브리지) ***',
          'imu OK' if np.abs(imu).max() > 0 else '*** imu ALL ZERO ***',
          '|F_ext|max=%.2f N' % np.linalg.norm(dist[:3], axis=0).max(),
          'm: %.3f→%.3f kg' % (dist[3].min(), dist[3].max()))
EOF
```

`u ALL ZERO` 는 `MicroXRCEAgent` 가 죽어 있었다는 뜻이다 — 브리지를 띄우고
다시 수집한다.

### 수동 회차 채택 게이트

사람이 조종한 회차는 속도·고도·경계가 학습 데이터 대역 안에 들어와야 쓸 수
있다. 저장한 뒤 아래를 돌려 탈락한 회차는 버리고 다시 난다.

```bash
python3 - <<'EOF'
import glob, numpy as np
from scipy.io import loadmat
for f in sorted(glob.glob('data_manual/*.mat')):
    gt = loadmat(f)['saved_gt']                 # 9xN [p(3); v(3); rpy(3)]
    p, v = gt[0:3], gt[3:6]
    hp = np.linalg.norm(v[:2], axis=0)          # 수평 속도
    ok = (0.7 <= np.median(hp) <= 1.3 and hp.max() <= 2.5
          and np.abs(v[2]).max() <= 0.6
          and p[2].min() >= 1.2 and p[2].max() <= 2.5
          and p[0].min() >= 1 and p[0].max() <= 9
          and p[1].min() >= 1 and p[1].max() <= 9)
    print(f.split('/')[-1], '채택 ✓' if ok else '탈락 ✗',
          f"(v중앙 {np.median(hp):.2f} 최대 {hp.max():.2f}, "
          f"z {p[2].min():.2f}~{p[2].max():.2f})")
EOF
```

| 기준 | 값 |
|---|---|
| 수평 속도 | 중앙값 0.7~1.3 m/s, 최대 ≤ 2.5 m/s |
| 수직 속도 | 최대 ≤ 0.6 m/s |
| 고도 | 1.2 ≤ z ≤ 2.5 m |
| 경계 | 앵커 사각형 안쪽 (x, y ∈ [1, 9] m) |

---

## 10. Sim-to-Real 정합 (Q250)

| 항목 | 값 | 적용 지점 |
|---|---|---|
| 총 비행질량 | **1.340 kg** (USD+PhysX 양쪽) | `_apply_body_calib` |
| 관성 | I = [0.0169, 0.020, 0.0369] (로터 평행축 차감) | 〃 |
| 결합 K | [+0.00182, +0.01210, −0.00195] → COM 이동 | `_apply_com_align` |
| 모터 지연 | `MOTOR_TAU` **0.014** (τ_eff ≈ 23 ms) | `_install_motor_lag` |
| 로터 | rotor_k 8.549e-6, **ROTOR_CM 7.2e-7** (yaw 1.195) | `config_multirotor` |
| 항력 | LinearDrag **[0.35, 0.40, 0]** | 〃 |
| 호버 정합 | **THR_MDL_FAC 0.78** → u ≈ 0.326 (실기 0.33) | `PX4_PARAM_*` env |
| 폐루프 제한 | MPC XY 2.0 / Z 3.0·2.25 (실기 PX4_6.params) | 〃 |
| 계수 | C_thrust 40.3, C_torque 3.261 / 3.10 / 1.378 | `datagen/calibration.json` |

env 로 개별 오버라이드:

```bash
MOTOR_TAU=0.014                        # 0 = 끔, UP/DOWN 비대칭도 가능
MOTOR_TAU_UP=0.010 MOTOR_TAU_DOWN=0.025
ROTOR_CM=7.2e-7  ROTOR_K=8.54858e-6
DRAG_XYZ=0.35,0.40,0.0
THR_MDL_FAC=0.78
COM_ALIGN=0                            # COM 이동 끄기

# 정합 전부 끄고 Iris 기본으로 비교 수집
MOTOR_TAU=0 ROTOR_CM=1e-6 DRAG_XYZ=0.50,0.30,0.0 THR_MDL_FAC=1.0 COM_ALIGN=0 \
  bash datagen/launch_collect.sh 5 data_iris_baseline 1.0
```

**부팅 확인** — `engine.log` 에 이 5줄이 순서대로 나와야 한다:

```
[PX4LIM] Q250 정합 파라미터 주입: … THR_MDL_FAC=0.78
[ROTOR]  rotor_k=8.54858e-06  rolling_moment_c=7.20000e-07  drag=[0.35, 0.4, 0.0]
[MOTOR]  1차 지연 활성(대칭) τ_up=14.0ms τ_down=14.0ms
[MASS][init] OK … 총1.340000kg (목표 1.340000)
[COM][init]  … readback=(…)
```

비행 확인: 호버 thrust setpoint ≈ **0.326**, 호버트림 roll/pitch 부호 (−, −).

---

## 11. 트러블슈팅

### 잔재 프로세스 정리 — 가장 흔한 실패 원인

```bash
pkill -f run_datagen.py; pkill -f commander.py; pkill -f manual_session.py
pkill -f sim_logger_unified; pkill -f virtual_uwb_publisher
pkill -9 -f bin/px4
sleep 3
ros2 topic list | grep -c "^/gt/odometry$"      # 0 이어야 정상
```

### 로거 환경변수

```bash
SIM_LOG_AUTO=1                 # commander/session 이 start_log·stop_save 로 구동
SIM_LOG_SAVE_DIR=~/data_mat    # 저장 경로 (기본 ./data_mat)
SIM_LOG_CLOCK=wall             # 샘플 클럭: gt(기본, sim 시간) | wall
SIM_LOG_PX4_NS=""              # PX4 네임스페이스 (기본 auto 탐지)
SIM_LOG_PUBLISH_OFFBOARD=1     # offboard heartbeat (기본 OFF — commander 와 충돌 주의)
SIM_LOG_ENABLE_GPS=1           # SensorGps 구독 (기본 OFF)
SIM_LOG_ENABLE_LOCAL=1         # VehicleLocalPosition 구독 (기본 OFF)

UWB_SEED=7 UWB_RATE_DIV=5      # UWB 노이즈 시드 / 데시메이션(1=50 Hz, 5=10 Hz)
```

### 증상별

| 증상 | 원인 / 해결 |
|---|---|
| `.mat` 의 `saved_u`·`saved_imu` 가 전부 0 | uXRCE 브리지 없음 → `MicroXRCEAgent udp4 -p 8888` 후 재수집 |
| 런처가 `/gt/odometry 가 이미 존재` 로 거부 | 이전 엔진 잔재 → 위 정리 후 재실행 |
| QGC 가 계속 Disconnected | 고아 `bin/px4` 가 포트 점유 → `pkill -9 -f bin/px4`, 3초 뒤 재실행 |
| QGC 에 Joystick 탭이 없음 | 기체 연결 전에는 안 보임 — SITL 연결 후 Vehicle Setup |
| 스틱을 움직여도 반응 없음 | `COM_RC_IN_MODE=1`, Joystick Enable, 모드 Position 확인 |
| 조종기가 PC 에서 안 잡힘 | 조종기 USB 모드를 "Joystick (HID)" 로 |
| 기록이 자동 시작 안 됨 | 고도 트리거(0.5 m, 2초) 미달 → `--start enter` |
| 조종이 어색/느림 | `speed` 가 1.0 인지 확인 (수동은 실시간 고정) |
| 엔진이 5분 내 안 뜸 | `tail -20 /tmp/{collect,manual}_*/engine.log` |
| `.mat` 이 안 생김 | AUTO 는 `stop_save` 가 있어야 저장, 수동은 Enter |
| 저장은 됐는데 샘플 0개 | 로거를 `start_log` 뒤에 띄운 것 → 로거를 먼저 띄울 것 |
| 키를 눌러도 외란이 안 걸림 | 인젝터 터미널에 포커스 확인, `ros2 topic echo /datagen/impact` 로 발행 확인, 엔진 생존 확인 |

프로세스 상태 한눈에:

```bash
pgrep -af "run_datagen.py|commander.py|manual_session.py|sim_logger|virtual_uwb|bin/px4"
```
