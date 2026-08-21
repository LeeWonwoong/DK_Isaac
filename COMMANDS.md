# COMMANDS — 실행 명령어 모음

모든 명령은 **저장소 루트**(`~/projects/DK_Isaac`)에서 실행한다.
**처음이거나 순서가 헷갈리면 [RUNBOOK.md](RUNBOOK.md) 를 먼저 볼 것** —
이 문서는 옵션 사전이고, RUNBOOK 은 단계별 실행 순서다.
개요·스키마·정합 상세는 [README.md](README.md).

---

## 0. 사전 준비 (한 번만 확인)

```bash
source /opt/ros/humble/setup.bash
source ~/colcon_ws/install/setup.bash          # px4_msgs

# uXRCE 브리지 — 없으면 /fmu/out/* 이 침묵해 u·IMU 가 전부 0 으로 기록됨.
# (런처들이 자동 기동하므로 보통 직접 띄울 필요 없음)
MicroXRCEAgent udp4 -p 8888
```

파이썬 의존성: `numpy`, `scipy>=1.11` (numpy 2 호환 필요 —
`pip install --user --upgrade scipy`).

잔재 프로세스 정리 (엔진이 안 뜨거나 토픽이 겹칠 때):

```bash
pkill -f run_datagen.py; pkill -f commander.py; pkill -9 -f bin/px4
pkill -f sim_logger_unified; pkill -f virtual_uwb_publisher
```

---

## 1. 자동 수집 (주 경로) — 오프보드 + 시나리오 자동 발생 → .mat

```bash
bash datagen/launch_collect.sh [n_traj] [out_dir] [speed]

bash datagen/launch_collect.sh 30 data_mat 1.0     # 30 궤적
HEADLESS=0 bash datagen/launch_collect.sh 5 data_test 1.0   # 창 띄우고 관찰
```

하는 일: Isaac 엔진 + XRCE agent + `virtual_uwb_publisher` +
`sim_logger_unified`(AUTO) 기동 → commander 가 패턴 비행하며 시나리오
(질량 블록·바람·수평 충격)를 자동 발생 → 궤적마다
`<out_dir>/train_XXXX_<시각>_sim_data.mat` 저장 (npz 원본은 `<out_dir>/npz/`).

시나리오 믹스·세기는 `config.py`:

```python
scenario_types  = ("nominal", "sustained_wind", "payload_multi", "impact")
scenario_probs  = (0.10, 0.30, 0.30, 0.30)
impact_impulse_range = (1.0, 6.0)     # N·s (Δv ≈ J/1.34 kg)
payload_masses  = (0.10, 0.20, 0.35, 0.50, 0.70)   # kg, 누적
```

---

## 2. 수동 테스트 (조종기/QGC — 파이프라인 검증용)

터미널 1 — 엔진 + 수동 세션:

```bash
bash datagen/launch_manual.sh data_manual nominal        # 외란은 키보드로
bash datagen/launch_manual.sh data_manual wind           # 시나리오 바람 창
bash datagen/launch_manual.sh data_manual mass 1.0 --traj_id 5
```

QGC 실행 → 조이스틱 설정(`datagen/MANUAL_FLIGHT.md`) → Position 모드 이륙.
수동 조종이므로 **speed 1.0 고정** 권장.

터미널 2~5 — 각각:

```bash
python3 nodes/virtual_uwb_publisher.py    # 가상 UWB (GT 기반)
python3 nodes/force_injector.py           # 수평 충격 (키보드)
python3 nodes/payload_injector.py         # 페이로드 블록 (키보드)
python3 nodes/sim_logger_unified.py       # .mat 로거 (Enter → 저장·종료)
```

### 키보드 injector 키

| 노드 | 키 | 동작 |
|---|---|---|
| force_injector | `1`~`5` | 충격 J = 1 / 2 / 3 / 4.5 / 6 N·s (0.15 s, 수평) |
| | `d` | 방향 모드 순환: **랜덤 → 45° 순환 → +Y 고정** |
| | `r` / `q` | 취소 / 종료 |
| payload_injector | `1`~`5` | 블록 0.10 / 0.20 / 0.35 / 0.50 / 0.70 kg **누적** 추가 |
| | `r` / `q` | 전체 제거(질량 복귀) / 종료 |

---

## 3. 개별 노드 옵션 (환경변수)

```bash
# virtual_uwb_publisher
UWB_SEED=7 UWB_RATE_DIV=5 python3 nodes/virtual_uwb_publisher.py
#   UWB_SEED      노이즈 시드 (0 = 비결정)
#   UWB_RATE_DIV  발행 데시메이션 (1=50 Hz, 5=10 Hz)

# sim_logger_unified
SIM_LOG_AUTO=1                # commander start_log/stop_save 로 궤적별 자동 저장
SIM_LOG_SAVE_DIR=~/data_mat   # 저장 경로 (기본 ./data_mat)
SIM_LOG_CLOCK=wall            # 샘플 클럭: gt(기본, sim 시간·RTF 불변) | wall
SIM_LOG_PX4_NS=""             # PX4 네임스페이스 (기본 auto 탐지)
SIM_LOG_PUBLISH_OFFBOARD=1    # offboard heartbeat (기본 OFF — commander 와 충돌 주의)
SIM_LOG_ENABLE_GPS=1          # SensorGps 구독 (기본 OFF, Fast CDR 이슈)
SIM_LOG_ENABLE_LOCAL=1        # VehicleLocalPosition 구독 (기본 OFF)
```

---

## 4. Sim-to-Real 정합 오버라이드 (엔진 env — 기본값이 Q250 정합값)

```bash
MOTOR_TAU=0.014        # 모터 1차 지연 [s] (0 = 끔). UP/DOWN 비대칭:
MOTOR_TAU_UP=0.010 MOTOR_TAU_DOWN=0.025
ROTOR_CM=7.2e-7        # yaw 권한 (rolling moment coefficient)
ROTOR_K=8.54858e-6     # 추력 상수
DRAG_XYZ=0.35,0.40,0.0 # 병진 항력 (x 잠정)
THR_MDL_FAC=0.78       # 추력곡선 선형화 (호버 0.326 정합)
COM_ALIGN=0            # 결합 K COM 이동 끄기

# 예: 정합 전부 끄고 Iris 기본으로 비교 수집
MOTOR_TAU=0 ROTOR_CM=1e-6 DRAG_XYZ=0.50,0.30,0.0 THR_MDL_FAC=1.0 COM_ALIGN=0 \
  bash datagen/launch_collect.sh 5 data_iris_baseline 1.0
```

MPC 속도 제한·질량/관성/COM 값 자체는 `run_datagen.py` `_PX4_ALIGN` 블록과
`datagen/calibration.json`(drone 블록)이 단일 출처다.

---

## 5. 부팅 확인 체크리스트 (engine.log)

```
[PX4LIM] Q250 정합 파라미터 주입: … THR_MDL_FAC=0.78
[ROTOR] rotor_k=8.54858e-06  rolling_moment_c=7.20000e-07  drag=[0.35, 0.4, 0.0]
[MOTOR] 1차 지연 활성(대칭) τ_up=14.0ms τ_down=14.0ms
[MASS][init] OK body=1.2214…kg +rotor=0.1186…kg = 총1.340000kg (목표 1.340000)
[COM][init] … → COM=(-0.013…, -0.002…, …)  readback=(…)
```

비행 확인: 호버 thrust setpoint ≈ **0.326**, 호버트림 roll/pitch 부호 (−, −),
commander 추종오차 로그(패턴 순항 ~2.0 m/s vs MPC 캡 2.0 — 뒤처지면 패턴
속도를 낮출 것, 캡을 올리면 실기 폐루프와 어긋남).

---

## 6. .mat 로드 (MATLAB / Python)

```matlab
d = load('data_mat/train_0000_260820_183000_sim_data.mat');
t     = d.saved_t;            % 1xN, sim 초 (dt = d.dt)
uwb   = d.saved_uwb;          % 4xN 노이즈 거리 (참값: saved_uwb_true)
imu   = d.saved_imu;          % 7xN [ts; acc(3); gyro(3)]  (sensor_combined)
gt    = d.saved_gt;           % 9xN 참값 ENU [p(3); v(3); rpy(3)]
dist  = d.saved_dist;         % 5xN d_k 참값 [F_ext(3) N world; m_true; dm]
wind  = d.saved_wind;         % 6xN [v_wind(3); F_drag(3)]
frc   = d.saved_force_truth;  % 3xN 충격 힘
pay   = d.saved_payload;      % 12xN [총질량; 개수; type별 5; …]
sc    = jsondecode(d.scenario_json);   % 시나리오 (외란 창 시각·세기)
```

```python
from scipy.io import loadmat
d = loadmat("data_mat/..._sim_data.mat")
```

외란 GT 조립: 힘 수준 d_k = `saved_dist(1:3)`. 가속도 수준은
`saved_dist + saved_u(추력) + saved_gt(자세)` 로 오프라인 계산.

---

## 7. 유틸

```bash
ros2 topic list | grep -E "uwb|truth|datagen|gt"     # 토픽 살아있나
ros2 topic echo /disturbance_truth --once            # d_k 참값 확인
ros2 topic hz /uwb_range                             # UWB 레이트
tail -f /tmp/collect_*/engine.log                    # RTF·외란 인가 로그
```
