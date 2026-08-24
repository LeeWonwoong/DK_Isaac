# RUNBOOK — 실행 순서 (오프보드 자동 수집 / 수동 조종 + 상황 발생)

이 문서는 **무엇을 어떤 순서로 실행하는가**만 다룬다.
**전체 레퍼런스(명령어·시나리오·각 코드 역할·인젝터)는 [README.md](README.md)**,
옵션 사전은 [COMMANDS.md](COMMANDS.md), 조종기/QGC 설정과 비행 안무는
[datagen/MANUAL_FLIGHT.md](datagen/MANUAL_FLIGHT.md).

모든 명령은 **저장소 루트**(`~/projects/DK_Isaac`)에서 실행한다.

두 가지 경로가 있다.

| | 경로 A — 오프보드 자동 | 경로 B — 수동 조종기 |
|---|---|---|
| 비행 | commander 가 패턴 자동 비행 | 사람이 QGC 조이스틱으로 조종 |
| 상황(외란) 발생 | 시나리오 샘플러가 자동 (바람/페이로드/충격) | ① 세션 시나리오 창(바람·질량) ② 키보드 injector(충격·페이로드) |
| 저장 | 궤적마다 자동 `.mat` | 세션 종료 시 자동 `.mat` 또는 Enter 수동 저장 |
| 용도 | **데이터 대량 생산 (주 경로)** | 파이프라인 검증 · 사람 궤적 수집 |

---

## 0. 사전 준비 (매 세션 1회)

### 0-1. 환경 소싱

```bash
source /opt/ros/humble/setup.bash
source ~/colcon_ws/install/setup.bash          # px4_msgs
```

### 0-2. 잔재 프로세스 정리 — **가장 흔한 실패 원인**

이전 세션의 `px4` / 엔진이 살아 있으면 QGC 가 연결되지 않거나 새 엔진이
못 뜬다. 새로 시작할 때마다 먼저 실행할 것.

```bash
pkill -f run_datagen.py; pkill -f commander.py; pkill -f manual_session.py
pkill -f sim_logger_unified; pkill -f virtual_uwb_publisher
pkill -9 -f bin/px4
sleep 3
ros2 topic list | grep -c "^/gt/odometry$"      # 0 이어야 정상
```

### 0-3. 의존성 (최초 1회)

```bash
pip install --user --upgrade "scipy>=1.11"      # numpy 2 호환 (.mat 저장에 필요)
```

`MicroXRCEAgent` 는 런처들이 자동 기동한다. 직접 띄우려면:

```bash
MicroXRCEAgent udp4 -p 8888
```

> 브리지가 없으면 `/fmu/out/*` 가 침묵해서 `.mat` 의 `saved_u`·`saved_imu` 가
> **전부 0 으로** 기록된다. 저장 후 반드시 확인할 것(§3-2).

---

## 경로 A — 오프보드 자동 주행 + 데이터 생성

### A-1. 한 줄 실행 (권장)

```bash
bash datagen/launch_collect.sh <n_traj> <out_dir> <speed>

# 예: 30 궤적을 data_mat/ 에 실시간 배속으로
bash datagen/launch_collect.sh 30 data_mat 1.0

# 예: 창을 띄우고 5 궤적만 관찰 (디버깅)
HEADLESS=0 bash datagen/launch_collect.sh 5 data_test 1.0

# 예: 배속 수집 (외란 창은 sim 시간 기준이라 배속과 무관하게 정확)
bash datagen/launch_collect.sh 100 data_mat 2.0
```

런처가 내부에서 수행하는 순서 — **직접 할 일은 없다**:

```
0. ROS2/colcon 소싱 + MicroXRCEAgent 기동
1. Isaac 엔진(datagen/run_datagen.py) 백그라운드
     └ 실물리 외란 인가(set_masses / apply_forces) + truth 토픽 발행
2. /gt/odometry 등장까지 대기 (= Isaac+PX4 부팅 완료, 최대 ~5분)
3. nodes/virtual_uwb_publisher.py       (가상 UWB 4채널)
   nodes/sim_logger_unified.py  AUTO    (.mat 로거)
4. datagen/commander.py 포그라운드
     └ 궤적마다: 시나리오 샘플 → 패턴 비행 → 외란 인가
                start_log → 50 s 비행 → stop_save (로거가 .mat 저장)
5. commander 종료 → 엔진 shutdown → 전체 정리
```

### A-2. 부팅 확인 (엔진 로그)

런처가 출력한 `LOGDIR` 에서:

```bash
tail -f /tmp/collect_*/engine.log
```

아래 5줄이 순서대로 보이면 정합값이 제대로 주입된 것:

```
[PX4LIM] Q250 정합 파라미터 주입: … THR_MDL_FAC=0.78
[ROTOR]  rotor_k=8.54858e-06  rolling_moment_c=7.20000e-07  drag=[0.35, 0.4, 0.0]
[MOTOR]  1차 지연 활성(대칭) τ_up=14.0ms τ_down=14.0ms
[MASS][init] OK … 총1.340000kg (목표 1.340000)
[COM][init]  … readback=(…)
```

비행 중 확인: 호버 thrust setpoint ≈ **0.326**, 호버트림 roll/pitch 부호 (−, −).

### A-3. 상황(외란) 믹스 조정 — `config.py`

수집 **시작 전에** 편집한다 (엔진 부팅 시 1회 로드).

```python
scenario_types  = ("nominal", "sustained_wind", "payload_multi", "impact")
scenario_probs  = (0.10, 0.30, 0.30, 0.30)     # 합 1.0
traj_duration_s = 50.0                          # 궤적 길이 [s]

impact_count_range   = (1, 3)                   # 궤적당 충격 횟수
impact_impulse_range = (1.0, 6.0)               # N·s (Δv ≈ J / 1.34 kg)
impact_duration_s    = 0.15
impact_gap_s         = 5.0

payload_event_count_range = (1, 3)              # 궤적당 부착 이벤트
payload_masses            = (0.10, 0.20, 0.35, 0.50, 0.70)   # kg, 누적
payload_attach_speed      = 2.5                 # 낙하 접촉속도 [m/s]

gust_speed_range = (9.0, 15.0)                  # 바람 [m/s]
```

### A-4. 결과 확인

```bash
ls -lh data_mat/*.mat | tail          # train_XXXX_YYMMDD_HHMMSS_sim_data.mat
ls data_mat/npz | wc -l               # 엔진 원본 npz
```

### A-5. 중단 / 재개

`Ctrl-C` 한 번이면 런처의 trap 이 엔진·노드를 모두 정리한다.
정리가 안 된 것 같으면 §0-2 를 다시 실행한 뒤 재시작. 이미 저장된 `.mat` 은
그대로 남으므로, 부족한 개수만큼 다른 `out_dir` 로 이어 받고 나중에 합치면 된다.

### A-6. (선택) 수동 조립 — 노드별로 따로 띄워 디버깅할 때

런처가 하는 일을 터미널 4개로 쪼갠 형태다. 순서를 지킬 것.

```bash
# T1 — 엔진
~/isaacsim/python.sh datagen/run_datagen.py --headless 1 --speed 1.0 --out data_mat/npz

# (T1 로그에 /gt/odometry 가 뜰 때까지 대기)
ros2 topic list | grep /gt/odometry

# T2 — 가상 UWB
python3 nodes/virtual_uwb_publisher.py

# T3 — .mat 로거 (자동 모드)
SIM_LOG_AUTO=1 SIM_LOG_SAVE_DIR=$PWD/data_mat python3 nodes/sim_logger_unified.py

# T4 — commander
python3 datagen/commander.py --n_train 30 --n_heldout 0 --alt 1.5 --cx 5 --cy 5
```

---

## 경로 B — 수동 조종기 주행 + 주행 중 상황 발생 + 저장

수동 경로는 **상황을 만드는 방법이 두 가지**이고, 그에 따라 저장 방식도 다르다.

| | B-Ⅰ 시나리오 창 방식 | B-Ⅱ 키보드 injector 방식 |
|---|---|---|
| 상황 | 세션이 정해진 시각에 자동 인가 (**바람 / 질량 증가**) | 사람이 원하는 순간 키로 인가 (**충격 / 페이로드 누적**) |
| 타이밍 | `start_log` 기준 고정 창 → 재현 가능 | 임의 (조종하며 판단) |
| 저장 | 세션이 `stop_save` → 궤적별 자동 `.mat` | 로거 수동 모드, **Enter → 저장·종료** |
| 용도 | 사람 궤적 + 재현 가능한 외란 | 충격/페이로드 반응 눈으로 확인 |

두 방식은 **섞어 쓸 수 있다** (B-Ⅰ 로 돌리면서 키보드로 충격을 추가).

### B-0. 조종기 준비 (최초 1회)

1. 게임패드는 USB 연결, 실제 조종기(EdgeTX/OpenTX)는 연결 시 **"USB Joystick (HID)"** 선택
2. 인식 확인: `ls /dev/input/js*`
3. QGroundControl 실행 → PX4 SITL 에 자동 연결(UDP) — **엔진을 먼저 띄운 뒤에 연결됨**
4. QGC → **Vehicle Setup → Joystick** → `Enable joystick input` 체크 → **Calibrate**
5. QGC → Parameters → `COM_RC_IN_MODE = 1` (Joystick/무RC) 확인
6. 비행모드는 **Position** 권장 (스틱 중립 = 호버 유지)

자세한 매핑·속도 캡·비행 안무는 [datagen/MANUAL_FLIGHT.md](datagen/MANUAL_FLIGHT.md).

---

### B-Ⅰ. 시나리오 창 방식 (바람 / 질량 — 재현 가능)

터미널 3개를 **이 순서로** 띄운다.

#### T1 — 엔진 + 수동 세션

```bash
bash datagen/launch_manual.sh <out_dir> <mode> [speed] [extra args]

bash datagen/launch_manual.sh data_manual wind        # 바람 창, 8 초 궤적
bash datagen/launch_manual.sh data_manual mass        # 질량 +70 %, 15 초 궤적
bash datagen/launch_manual.sh data_manual nominal     # 외란 없음(키보드 전용), 15 초
```

* `speed` 는 **1.0 고정** (사람이 조종하므로 실시간이어야 한다)
* 화면이 필요하므로 기본 `HEADLESS=0`. SSH 환경이면 `HEADLESS=1 bash …`
* 런처가 §0-2 의 잔재를 자동 감지해 **거부**한다 — 거부되면 정리 후 재실행

#### T2 — 가상 UWB

엔진 로그에 `✓ 엔진 준비 완료` 가 뜬 **뒤에** 띄운다.

```bash
python3 nodes/virtual_uwb_publisher.py
```

#### T3 — `.mat` 로거 (자동 모드)

세션이 보내는 `start_log` / `stop_save` 에 맞춰 **궤적별로 자동 저장**한다.

```bash
SIM_LOG_AUTO=1 SIM_LOG_SAVE_DIR=$PWD/data_manual python3 nodes/sim_logger_unified.py
```

→ 저장 파일명: `heldout_0000_YYMMDD_HHMMSS_sim_data.mat`

#### 비행 순서

1. QGC 에서 조이스틱 인식 확인 → **Position 모드** → 이륙
2. 시작점에서 호버 (바람 회차는 풍상쪽 `(7.5, 5, 1.7)`)
3. **고도 0.5 m 를 2 초 유지하면 자동으로 기록 시작** (`--start enter` 면 Enter 로 수동 시작)
4. T1 터미널에 매초 상태가 찍힌다 — 외란 창이 실시간으로 표시됨:
   ```
   [log] t =   4/ 8s  z =  1.68 m
   [log] t =   5/ 8s  z =  1.66 m  << WIND 11.5 m/s ACTIVE >>
   ```
5. `--duration` 경과 → 세션이 `stop_save` → T3 로거가 `.mat` 저장
6. `y` 입력 → **Isaac 재부팅 없이** 다음 궤적 연속 기록 (traj_id 자동 증가)
7. 끝내려면 `n` → T1 런처가 엔진·PX4 를 정리

#### 자주 쓰는 옵션 (T1 뒤에 그대로 붙인다)

```bash
# 기존 기록에 이어서 (traj_0005 부터)
bash datagen/launch_manual.sh data_manual wind 1.0 --traj_id 5

# 고도 트리거 대신 Enter 로 시작
bash datagen/launch_manual.sh data_manual mass 1.0 --start enter

# 궤적 길이 변경 (기본: wind 8 s / mass·nominal 15 s)
bash datagen/launch_manual.sh data_manual wind 1.0 --duration 20

# 바람 세기·방향·창 바꾸기 (기본 11.5 m/s, dir 180°)
bash datagen/launch_manual.sh data_manual wind 1.0 \
     --wind-speed 9 --wind-dir 180 --windows "3.5:3.0"

# 질량 이벤트 바꾸기 (기본 +70 %, 6 s 시작, 3 s 지속)
bash datagen/launch_manual.sh data_manual mass 1.0 \
     --mass-delta 0.5 --mass-onset 8 --mass-duration 4
```

> **길이가 다른 궤적은 폴더를 분리할 것.** wind(8 s)와 mass/nominal(15 s)을
> 한 디렉터리에 섞으면 로더가 텐서로 스택하지 못한다.

---

### B-Ⅱ. 키보드 injector 방식 (충격 / 페이로드 — 원하는 순간에)

터미널 5개. T1~T3 은 위와 같되 **로거를 수동 모드로** 띄우는 점이 다르다.

```bash
# T1 — 엔진 + 세션 (외란 창은 쓰지 않으므로 nominal, 시작은 Enter 로)
bash datagen/launch_manual.sh data_manual nominal 1.0 --start enter --duration 120

# T2 — 가상 UWB
python3 nodes/virtual_uwb_publisher.py

# T3 — .mat 로거 (수동 모드: 실행 즉시 기록 시작, Enter 로 저장·종료)
SIM_LOG_SAVE_DIR=$PWD/data_manual python3 nodes/sim_logger_unified.py

# T4 — 수평 충격 주입기
python3 nodes/force_injector.py

# T5 — 페이로드 주입기
python3 nodes/payload_injector.py
```

#### 진행 순서

1. QGC → Position 모드 → 이륙 → 앵커 사각형(1–9 m) 안쪽, 고도 1.5–2.0 m 순항
2. **T3 로거는 실행 즉시 기록 중**이다 — 이륙 직전에 띄우면 낭비가 적다
3. 주행 중 원하는 순간에 T4/T5 터미널에 **포커스를 두고 숫자 키**를 누른다
4. 충분히 기록했으면 **T3 에서 Enter** → `YYMMDD_HHMMSS_sim_data.mat` 저장 후 종료
5. T1 은 Ctrl-C (또는 세션 종료 프롬프트)로 정리

#### 키 표

| 노드 | 키 | 동작 |
|---|---|---|
| `force_injector` | `1`~`5` | 수평 충격 J = 1 / 2 / 3 / 4.5 / 6 N·s (0.15 s 인가, Δv ≈ J/1.34 kg) |
| | `d` | 방향 모드 순환: **랜덤 → 45° 씩 순환 → +Y 고정** |
| | `r` | 진행 중·대기 중 충격 취소 |
| | `q` | 종료 |
| `payload_injector` | `1`~`5` | 블록 0.10 / 0.20 / 0.35 / 0.50 / 0.70 kg **누적** 추가 |
| | `r` | 전체 제거 (nominal 질량 복귀) |
| | `q` | 종료 |

> 충격·페이로드 모두 **엔진이 실물리로 인가**하고 truth 토픽
> (`/external_force_truth`, `/payload_event_truth`, `/disturbance_truth`)도
> **엔진이** 발행한다 — 자동 시나리오와 수동 주입이 동일한 참값으로 기록된다.
> PX4 는 계속 nominal 질량을 믿으므로 질량 증가는 실제 외란으로 나타난다.

#### 안전 요령

* 충격은 `3` (3 N·s, Δv ≈ 2.2 m/s) 부터 시작해 반응을 보고 올린다
* 페이로드는 누적이다 — `5` 를 세 번 누르면 +2.1 kg (기체 총질량 1.34 kg) → 추락
* 압도되면 **스틱에서 손을 뗀다** (PX4 Position 홀드). 요 스틱은 쓰지 않는다
* 고도 상한 **2.5 m 엄수** (앵커 평면 3 m 아래 유지 → z 관측성 급락 방지)

---

## 3. 저장 후 검증

### 3-1. 토픽이 살아 있었는지 (수집 중 확인)

```bash
ros2 topic list | grep -E "uwb|truth|datagen|gt"
ros2 topic hz /uwb_range              # ≈ 50 Hz
ros2 topic echo /disturbance_truth --once   # d_k 참값 [F_ext(3), m_true, Δm]
```

### 3-2. `.mat` 이 0-fill 이 아닌지 (**저장 직후 필수**)

```bash
python3 - <<'EOF'
import glob, numpy as np
from scipy.io import loadmat
for f in sorted(glob.glob('data_mat/*.mat'))[-3:]:
    d = loadmat(f)
    u, imu, dist = d['saved_u'], d['saved_imu'], d['saved_dist']
    print(f.split('/')[-1],
          'N=%d' % d['saved_t'].shape[1],
          'u!=0' if np.abs(u).max() > 0 else '*** u ALL ZERO (XRCE 브리지 확인) ***',
          'imu!=0' if np.abs(imu).max() > 0 else '*** imu ALL ZERO ***',
          '|F_ext|max=%.2f N' % np.linalg.norm(dist[:3], axis=0).max(),
          'm: %.3f→%.3f kg' % (dist[3].min(), dist[3].max()))
EOF
```

`u ALL ZERO` 가 나오면 `MicroXRCEAgent` 가 죽어 있었던 것이다 — §0 부터 다시.

### 3-3. 로드 (MATLAB / Python)

```matlab
d = load('data_mat/train_0000_260820_183000_sim_data.mat');
t    = d.saved_t;            % 1xN, sim 초 (dt = d.dt = 0.02)
uwb  = d.saved_uwb;          % 4xN 노이즈 거리 (참값 saved_uwb_true)
imu  = d.saved_imu;          % 7xN [ts; acc(3); gyro(3)]
gt   = d.saved_gt;           % 9xN 참값 ENU [p(3); v(3); rpy(3)]
dist = d.saved_dist;         % 5xN d_k 참값 [F_ext(3) N world; m_true; dm]
sc   = jsondecode(d.scenario_json);
```

```python
from scipy.io import loadmat
d = loadmat("data_mat/..._sim_data.mat")
```

---

## 4. 트러블슈팅

| 증상 | 원인 / 해결 |
|---|---|
| `.mat` 의 `saved_u`·`saved_imu` 가 전부 0 | uXRCE 브리지 없음 → `MicroXRCEAgent udp4 -p 8888` 후 재수집 |
| 런처가 `/gt/odometry 가 이미 존재` 로 거부 | 이전 엔진 잔재 → §0-2 정리 후 재실행 |
| QGC 가 계속 Disconnected | 고아 `bin/px4` 가 포트 점유 → `pkill -9 -f bin/px4` 후 3초 뒤 재실행 |
| QGC 에 Joystick 탭이 없음 | 기체 연결 전에는 안 보임 — SITL 연결 후 Vehicle Setup |
| 스틱을 움직여도 반응 없음 | `COM_RC_IN_MODE=1`, QGC Joystick Enable, 모드 Position 확인 |
| 조종기가 PC 에서 안 잡힘 | 조종기 USB 모드를 "Joystick (HID)" 로 (충전 모드 아님) |
| 기록이 자동 시작 안 됨 | 고도 트리거(0.5 m, 2 s) 미달 → `--start enter` 사용 |
| 조종이 어색/느림 | `speed` 가 1.0 인지 확인 (수동은 실시간 고정) |
| 엔진이 5분 내 안 뜸 | `tail -20 /tmp/{collect,manual}_*/engine.log` 로 원인 확인 |
| `.mat` 이 안 생김 | 로거 모드 확인 — AUTO 는 `stop_save` 가 있어야 저장, 수동은 Enter |
| 저장은 됐는데 샘플 0개 | 로거를 `start_log` 이후에 띄운 것 → 로거를 먼저 띄울 것 |

프로세스 상태 한눈에:

```bash
pgrep -af "run_datagen.py|commander.py|manual_session.py|sim_logger|virtual_uwb|bin/px4"
```
