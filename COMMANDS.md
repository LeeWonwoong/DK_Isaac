# 명령어 레퍼런스

DRLA-FME 저장소의 모든 실행 경로를 정리한다. 개요는 [README.md](README.md),
실험 구성의 근거 수치는 [paper/paper_setup.md](paper/paper_setup.md),
결정 이력은 [paper/progress.md](paper/progress.md).

**모든 명령은 저장소 루트에서 실행한다.** `tools/*.py` 와 `paper/make_all.sh` 가
루트 기준 상대경로를 쓴다.

---

## 목차

| | 내용 | Isaac Sim |
|---|---|---|
| [0](#0-사전-준비) | 사전 준비 | |
| [1](#1-논문-재현-isaac-불필요) | **논문 재현** — 표·그림 재생성 | 불필요 |
| [2](#2-학습과-평가) | 학습 · 평가 | 불필요 |
| [3](#3-데이터-생성) | **데이터 생성** — 아래 3갈래 | 필요 |
| [3-A](#3-a-자동-offboard-비행--traintestheldout) | 자동 offboard (train / heldout) | 필요 |
| [3-B](#3-b-pilot-프로토콜--offboard--사람-조종-특성-주입) | pilot 프로토콜 (offboard + 사람 특성) | 필요 |
| [3-C](#3-c-수동-조종--조이스틱-실조종) | 진짜 수동 조종 (조이스틱) | 필요 |
| [4](#4-데이터-qc) | 데이터 QC | 불필요 |
| [5](#5-인자-레퍼런스) | 인자 레퍼런스 | |
| [6](#6-트러블슈팅) | 트러블슈팅 | |

---

## 0. 사전 준비

### 재현만 할 경우 (§1, §2, §4)

```bash
pip install -r requirements.txt
```

GPU 권장. `--device cpu` 로 강제할 수 있으나 느리다.

### 데이터 생성까지 할 경우 (§3)

| 구성요소 | 역할 |
|---|---|
| NVIDIA Isaac Sim (`~/isaacsim/python.sh`) | 물리 250 Hz, 실물리 외란 주입 |
| Pegasus Simulator | Isaac ↔ PX4 다리, PX4 SITL 을 띄운다 |
| PX4 SITL | 비행제어. offboard 설정점 추종 |
| ROS 2 Humble + `~/colcon_ws` (`px4_msgs`) | 토픽 통신 |
| MicroXRCEAgent | PX4 ↔ ROS 2 브리지 |
| QGroundControl | §3-C 수동 조종에만 필요 |

세 런처(`launch_datagen.sh` / `launch_pilot.sh` / `launch_manual.sh`)가 ROS 2
소싱과 MicroXRCEAgent 기동을 알아서 한다. 수동으로 할 때만:

```bash
source /opt/ros/humble/setup.bash
source ~/colcon_ws/install/setup.bash
pgrep -x MicroXRCEAgent >/dev/null || nohup MicroXRCEAgent udp4 -p 8888 &
```

> ⚠ MicroXRCEAgent 가 없으면 `fmu/out/*` 토픽이 침묵해서 **제어입력 u 가 전부 0
> 으로 기록된다.** 데이터는 생성되지만 조용히 망가진다 (2026-07 원인 규명).

---

## 1. 논문 재현 (Isaac 불필요)

`data/` + `model/ckpt.pt` 만 읽는다. 전체 약 5분.

```bash
bash paper/make_all.sh              # 표 + 그림 전부
bash paper/make_all.sh table        # held-out 표만
bash paper/make_all.sh heldout      # held-out 그림만
bash paper/make_all.sh wind         # pilot wind 그림만
bash paper/make_all.sh wind mass    # pilot 그림 둘 다
```

시드와 (Q, R) 은 `tools/_common.py` 가 **단일 출처**다. `make_all.sh` 에 남은
인자는 그림 모양 옵션(평활, 캔버스 크기, 3-D 회전·평행이동·trim)뿐이다.

### 개별 실행

`make_all.sh` 를 거치지 않고 하나씩 돌릴 때. 아래가 `make_all.sh` 안의 실제 명령이다.

**held-out 표** → `paper/table_rmse.tex`

```bash
python3 tools/make_table.py --data_dir data --ckpt model/ckpt.pt \
    --out paper/table_rmse.tex
```

**held-out 시계열 그림** → `paper/figs/fig_combo3_{wind,payload}.png`

```bash
python3 tools/make_figs.py --data_dir data --ckpt model/ckpt.pt --combo 3 \
    --smooth 0.25 --adapt-smooth 0.2 --width 3.6 --combo-height 2.7 \
    --pad-to 3.6x2.72 \
    --wind-label "sustained wind" --wind-label-size 5.0 --label-size 6.5 \
    --outdir paper/figs
```

**pilot wind — combo 그림** → `paper/figs_pilot_hair/fig_combo3_04.png`

```bash
python3 tools/eval_manual.py --data_dir data/pilot_hair --ckpt model/ckpt.pt \
    --combo 4 --smooth 0.25 --adapt-smooth 0.2 --raw-alpha 0.35 \
    --width 3.6 --combo-height 2.7 --pad-to 3.6x2.72 \
    --outdir paper/figs_pilot_hair
```

**pilot wind — 3-D 궤적** → `traj3d_04{,_nodist,_flat,_flatlow}.png`

```bash
# 본판 (외란 구간 굵은 빨강)
python3 tools/plot_traj3d.py --data_dir data/pilot_hair --ckpt model/ckpt.pt \
    --traj 4 --no-zoom --no-title --anchor-z 3.0 --highlight line \
    --shift-traj=-1.3,-1.8 --height 2.72 --legend-mode box --legend-xy 0.94,0.845 \
    --pad-to 3.6x2.72 --filters EKF,UKF,FME,AFME --outdir paper/figs_pilot_hair

# 외란 표시 없음 --highlight none --suffix _nodist
# 세로 눌린 판   --zscale 0.5 --height 2.67 --suffix _flat        (pad-to 없음)
# 낮은 시점      --zscale 0.5 --height 2.67 --elev 22 --suffix _flatlow
```

**pilot payload** — 같은 구조, `--data_dir data/pilot_mass_rect --traj 18`,
`--rotate-traj auto --shift-traj=-1.1,-1 --trim-after 14.3`, 출력
`paper/figs_pilot_mass_rect`.

**pilot RMSE 표** → `paper/table_pilot.tex` (전 편 × 잡음시드 5개 평균)

`--seed` 는 **단일 정수**다 (nargs 아님). 표의 5시드 평균은 시드마다 따로 돌려
`mean` 행을 모아 평균한 값이다.

```bash
for s in 1 2 3 4 5; do
  python3 tools/eval_manual.py --data_dir data/pilot_hair --ckpt model/ckpt.pt \
      --no-per-traj --paired-seed --seed $s | tail -3
done
# data/pilot_mass_rect 도 동일하게
```

`--paired-seed` 는 네 방법이 **같은 측정잡음 실현**을 쓰게 한다. 이걸 빼면
방법마다 `PILOT_SETS[..]["seeds"]` 의 개별 시드가 걸린다 (그림용 규약).
출력 끝의 `# mean ordering KF > FME > AFME: OK` 가 순서 검사다.

**다중 시드 평가** → JSON

```bash
python3 tools/eval_seeds.py --data_dir data --ckpt model/ckpt.pt \
    --seeds 1-20 --json seeds.json
```

> ⚠ `tools/_common.py` 의 `PILOT_SETS` 는 **데이터 디렉터리의 basename** 으로
> pilot 설정(시드·외란 창·그림에 쓸 traj 번호)을 찾는다. `data/pilot_hair`,
> `data/pilot_mass_rect` 의 이름을 바꾸면 `_common.py` 의 키도 같이 고쳐야
> 한다. 안 고치면 에러 없이 **held-out 기본값으로 조용히 그려진다.**

### (Q, R) 을 바꿔 보기

상수를 건드리지 않고 CLI 로만 덮어쓸 수 있다. `--q-*-nom` 은 정상 구간,
`--q-*-dist` 는 외란 구간에만 걸린다.

```bash
# 미채택 후보 (paper/table_rmse_nom.tex) 재현
python3 tools/make_table.py --data_dir data --ckpt model/ckpt.pt \
    --q-ekf-nom 1.25e-3 --q-ukf-nom 4e-4 --out /tmp/t.tex
```

---

## 2. 학습과 평가

```bash
# 학습 (기본 50k 스텝, 64 병렬 환경)
python3 train.py --data_dir data --total_steps 50000 --outdir results/new

# Isaac 없이 합성 데이터로 파이프라인만 점검
python3 train.py --synth 200 --synth_heldout 20 --outdir results/smoke

# online-play 평가 (전 방법 비교)
python3 evaluate.py --data_dir data --ckpt results/new/ckpt.pt
```

`train.py` / `evaluate.py` 는 `config.py` 의 모든 필드를 `--<필드명> <값>` 으로
덮어쓸 수 있다 (`parse_cli`). 학습 시점 설정은 `outdir/config.json` 에 스냅샷으로
남고, 논문 정책의 것이 `model/config.json` 이다.

새 정책으로 논문 산출물을 다시 뽑으려면 `paper/make_all.sh` 의 `CK=model/ckpt.pt`
를 바꾸거나, 위 §1 개별 명령의 `--ckpt` 를 바꾼다.

---

## 3. 데이터 생성

**세 갈래가 서로 다르다.** 논문 데이터는 A(자동)와 B(pilot 프로토콜)로 만들었고,
C(진짜 수동 조종)는 논문에 쓰지 않았다.

| | 방식 | 설정점 | 논문 데이터 | 실시간성 |
|---|---|---|---|---|
| **A** | 자동 offboard | commander 가 패턴(helical/figure8/waypoint)을 그대로 발행 | `data/train`, `data/heldout` | 배속 가능 (2.0x) |
| **B** | pilot 프로토콜 | commander 가 발행하되 **사람 조종 특성을 주입** (표류·데드밴드·반응지연·펄스) | `data/pilot_hair`, `data/pilot_mass_rect` | 배속 가능 (2.0x) |
| **C** | 수동 조종 | **사람이 조이스틱**, QGC → PX4 Position 모드 | 미사용 | 1.0x 고정 |

A·B 는 둘 다 **offboard 자동 비행**이다. B 는 "사람이 조종한 것처럼 보이는 궤적"을
결정론적으로 합성한 것이지 사람이 잡은 게 아니다 — 논문에 "pilot-protocol" 이라고
쓴 이유다. C 만 실제 사람 입력이다.

공통 구조: **Isaac 엔진(`run_datagen.py`)은 isaacsim 전용 파이썬**으로 백그라운드,
**commander/session 은 일반 python3** 로 포그라운드. 런처가 `/gt/odometry` 토픽이
뜰 때까지 기다렸다가 두 번째를 띄운다. 두 프로세스로 나눈 이유는 엔진 부팅이
수 분 걸리는 반면 commander 는 자주 고쳐 재시작하기 때문이다.

---

### 3-A. 자동 offboard 비행 — train/heldout

```bash
# 한 줄 실행: [n_train] [n_heldout] [out_dir] [speed]
bash datagen/launch_datagen.sh 60 9 data_new 2.0

# Isaac 창을 띄우고 관찰하며 (느려지지만 데이터는 동일 — SIM time 기준)
HEADLESS=0 bash datagen/launch_datagen.sh 60 9 data_new 1.0
```

논문 데이터(`data/train` 59궤적, `data/heldout` 9궤적)가 이 경로로 나왔다.
held-out 9궤적의 구성(3비행패턴 × 3시나리오)은 `config.heldout_plan` 으로
**결정적으로 고정**되어 있고, train 은 시나리오를 무작위 샘플링한다.

**터미널 2개로 직접 돌리기** (런처가 하는 일 그대로)

```bash
# 터미널 1 — Isaac 엔진 (isaacsim 파이썬)
~/isaacsim/python.sh datagen/run_datagen.py --headless 1 --speed 2.0 --out data_new

# 터미널 2 — /gt/odometry 가 뜬 뒤 (일반 python3)
python3 datagen/commander.py --n_train 60 --n_heldout 9 --alt 1.5 --cx 5 --cy 5
```

commander 가 전 궤적을 마치면 엔진에 `shutdown` 을 보내 스스로 닫는다.

**이어서 생성** — 중단된 지점부터:

```bash
python3 datagen/commander.py --n_train 20 --n_heldout 0 --start_id 40
```

---

### 3-B. pilot 프로토콜 — offboard + 사람 조종 특성 주입

```bash
# <protocol> [n_traj] [out_dir] [speed]
bash datagen/launch_pilot.sh hairwind 21 data_pilot_hair 2.0
```

주입 요소 (`datagen/pilot.py`): 설정점 OU 표류(τ 2 s, σ_xy 0.20 m, σ_z 0.09 m),
데드밴드 0.45 m 를 벗어나면 반응지연 0.3 s 후 0.8 s 교정 펄스, 1차 지연 0.15 s +
가속 제한 1.0 m/s², 패턴 시계 지터 5 %. 목표는 "평균 가속은 정상인데 95 백분위만
두꺼운" 사람 특유의 서명을 만드는 것.

**프로토콜 목록** (`datagen/pilot.py` 의 `PROTOCOLS`)

| 프로토콜 | 경로 패턴 | 외란 | 비고 |
|---|---|---|---|
| `hairwind` | hairpin | sustained wind | **논문 wind 세트** |
| `rectmass` | rect | mass step | **논문 payload 세트** |
| `hairmass` | hairpin | mass step | 경로 비교용 (미채택) |
| `rectwind` / `rectlong` / `rect34` | rect | sustained wind | 창 길이 변형 |
| `uarc` / `uarcmass` | uturn_arc | wind / mass | |
| `uturn` | uturn | sustained wind | |
| `diag` | diag_line | sustained wind | |
| `helixwind` | helix_once | sustained wind | |
| `helix` | helix_once | 없음 | nominal |
| `payload` | waypoint_z | mass step | |

> ⚠ 프로토콜마다 궤적 길이가 다르다. `rlenv/dataset.py` 는 한 폴더의 궤적을 하나의
> 텐서로 쌓으므로 **프로토콜별로 출력 디렉터리를 반드시 분리**할 것.

**논문 데이터 재생성** — 정확한 원본 명령은 정리 과정에서 제거된 체인 스크립트에
있었으므로, 아래는 `data/pilot_*/heldout/meta_*.json` 에 기록된 실제 파라미터에서
역산한 것이다 (meta 가 권위 있는 출처다).

```bash
# wind — 헤어핀 21편 × 15 s, 지속풍 13.5 m/s, 창 6.28–10.29 s
WIND=13.5 WIND_VERT=0.26 AMBIENT=0.1 PILOT_SEED=7 \
  bash datagen/launch_pilot.sh hairwind 21 data_pilot_hair 2.0

# payload — 사각 20편 × 16 s, +70 % 질량, 창 7.20–11.70 s
MASS=0.70 AMBIENT=0.1 PILOT_SEED=7 \
  bash datagen/launch_pilot.sh rectmass 20 data_pilot_mass_rect 2.0
```

나머지 pilot 손잡이(σ 0.20, τ 2.0, deadband 0.45, pulse 0.80, smooth 0.60,
acc 1.0, jitter 0.05, yaw follow)는 런처 기본값이 meta 기록과 일치한다.
외란 창의 시각(`win_frac`)과 `rectmass` 의 CoM 오프셋 0.022 m·부착 임펄스
(z 0.45 / xy 0.25)는 CLI 가 아니라 `datagen/pilot.py` 의 `PROTOCOLS` 에 있다.

**환경변수** (전부 선택, 기본값은 `datagen/launch_pilot.sh` 상단)

| 변수 | 기본 | 의미 |
|---|---|---|
| `PILOT_SIGMA` | 0.20 | 수평 표류 std [m] |
| `PILOT_TAU` | 2.0 | 표류 상관시간 [s] |
| `PILOT_DEADBAND` | 0.45 | 수정 펄스 발사 문턱 [m] — 크게 하면 직선이 덜 꺾인다 |
| `PILOT_PULSE` | 0.80 | 수정 펄스 지속 [s] |
| `PILOT_SMOOTH` | 0.60 | 수정 동작 평활 시정수 [s] — **대역폭 손잡이.** 올리면 경로 흔들림은 유지한 채 각속도만 낮아진다. 자세 채널 오염은 σ보다 이걸 먼저 건드릴 것 |
| `PILOT_ACC` | 1.0 | 파일럿 지령 가속 상한 [m/s²] |
| `PILOT_JITTER` | 0.05 | 패턴 시계 배속 흔들림 |
| `PILOT_YAW` | follow | `follow` \| `hold` \| `wander` |
| `PILOT_SEED` | 7 | 첫 편의 pilot 시드 (이후 1007, 2007, …) |
| `WIND` | 12.0 | 지속풍 속도 [m/s] |
| `WIND_VERT` | 0.45 | 돌풍의 수직 성분 비 — 올리면 z 오차만 커지고 수평 경로는 안 밀린다 |
| `AMBIENT` | 0.1 | 평상시 외풍 OU std [m/s] |
| `MASS` | 0.70 | 페이로드 질량 증가율 |
| `HEADLESS` | 1 | 0 이면 Isaac 창 표시 |

> `AMBIENT` 가 held-out(0.5)보다 낮은 이유: pilot 의 상시 수정 동작이 그 자리를
> 대신 채운다. 목표는 총 여기(excitation)를 학습셋과 맞추는 것이라 0.5 로 두면
> 정책이 상시 경보 상태가 된다.

**터미널 2개로 직접 돌리기**

```bash
# 터미널 1
~/isaacsim/python.sh datagen/run_datagen.py --headless 1 --speed 2.0 --out data_pilot_hair

# 터미널 2
python3 datagen/commander.py --protocol hairwind --n_heldout 21 --n_train 0 \
    --split heldout --pilot-seed 7 --pilot-sigma 0.20 --pilot-tau 2.0 \
    --pilot-jitter 0.05 --pilot-smooth 0.60 --pilot-acc 1.0 \
    --pilot-deadband 0.45 --pilot-pulse 0.80 --pilot-yaw follow \
    --wind-speed 13.5 --wind-vert 0.26 --ambient-turb 0.1 \
    --alt 1.5 --cx 5 --cy 5
```

---

### 3-C. 수동 조종 — 조이스틱 실조종

사람이 QGroundControl 조이스틱으로 직접 난다. 상세 안내(입력장치 설정, 비행
프로파일, 모드별 안무)는 [datagen/MANUAL_FLIGHT.md](datagen/MANUAL_FLIGHT.md).

```bash
# <out_dir> <mode> [speed] [manual_session.py 로 넘길 인자...]
bash datagen/launch_manual.sh data_manual wind
bash datagen/launch_manual.sh data_manual mass 1.0 --traj_id 5
```

`<mode>` 는 `nominal` | `wind` | `mass`. **`speed` 는 1.0 을 강력 권장** — RTF > 1
이면 사람 반응이 시뮬레이션 시간 기준으로 느려져 조종성이 무너진다.
`HEADLESS` 기본값이 **0**(창 표시)인 것도 A·B 와 다르다. 화면 없는 SSH 환경이면
`HEADLESS=1` 로 덮어쓴다.

**절차**

1. 런처 실행 → Isaac + PX4 부팅 대기 (최대 5분)
2. QGroundControl 실행 → PX4 SITL 에 UDP 자동 연결
3. QGC → Vehicle Setup → Joystick → Enable joystick input → 스틱 캘리브레이션
4. 비행모드 **Position** 선택 → 이륙
5. 고도 0.5 m 를 넘으면 **자동으로 기록 시작** (`--alt-trigger` 로 변경)
6. 비행 (외란 창 상태가 터미널에 실시간 표시)
7. 자동 저장 → `y` 입력 시 다음 궤적 반복

**자주 쓰는 옵션** (`datagen/manual_session.py` 로 그대로 전달된다)

```bash
# 기존 기록에 이어서 (traj_0005 부터)
bash datagen/launch_manual.sh data_manual wind 1.0 --traj_id 5

# 고도 트리거 대신 엔터로 수동 시작
bash datagen/launch_manual.sh data_manual wind 1.0 --start enter

# 바람 세기·방향·창 바꾸기
bash datagen/launch_manual.sh data_manual wind 1.0 \
    --wind-speed 12 --wind-dir 180 --wind-vert 0.25 --windows 6,16,26,36

# 페이로드 타이밍
bash datagen/launch_manual.sh data_manual mass 1.0 \
    --mass-delta 0.70 --mass-onset 6.0 --mass-duration 3.0 --com-offset 0.04
```

> ⚠ 세션 시작 전 **잔재 프로세스가 없어야 한다.** 런처가 검사해서 발견하면
> 멈춘다 — `/gt/odometry` 가 이미 있으면 이전 엔진이 살아 있다는 뜻이고,
> 그대로 두면 새 Isaac 부팅이 끝나기도 전에 세션이 옛 엔진의 '비행 중' 고도를
> 읽어 오동작한다. §6 참조.

---

## 4. 데이터 QC

```bash
python3 tools/check_dataset.py --data_dir data_new --split heldout
python3 tools/check_dataset.py --data_dir data_new --split train --verbose
```

게이트: 무결성(길이·유한값·이륙추력), 워크스페이스 이탈(`--margin`, `--z-margin`),
속도 상한(`--v-max`). 관례상 탈락분은 지우지 않고 옮긴다:

```bash
mkdir -p data_new/excluded && mv data_new/train/{traj,meta}_00XX.* data_new/excluded/
```

> 엔진 기동 직후 첫 궤적(`traj_0000`)은 setpoint 스트림 아티팩트로 평균 추력이
> +5 % 쯤 튀는 재현성 있는 현상이 있다. 논문 학습셋도 이 이유로 60편 중
> `traj_0000` 을 빼고 59편을 썼다.

---

## 5. 인자 레퍼런스

### 런처 (위치 인자)

| 스크립트 | 형식 |
|---|---|
| `launch_datagen.sh` | `[n_train=24] [n_heldout=6] [out_dir=data_isaac] [speed=2.0]` |
| `launch_pilot.sh` | `<protocol> [n_traj=6] [out_dir=data_pilot_<proto>] [speed=2.0]` |
| `launch_manual.sh` | `<out_dir> <mode> [speed=1.0] [extra...]` |

셋 다 `HEADLESS` 환경변수를 받는다 (datagen/pilot 기본 1, manual 기본 0).

### `datagen/run_datagen.py` — Isaac 엔진 (isaacsim 파이썬 전용)

`--headless {0,1}` · `--speed <배속>` · `--out <dir>` · `--px4_ns <ns>`

### `datagen/commander.py` — 오케스트레이터 (일반 python3)

| 인자 | 기본 | 의미 |
|---|---|---|
| `--n_train` / `--n_heldout` | 200 / 50 | 생성할 궤적 수 |
| `--start_id` | 0 | 이어서 생성할 때 시작 번호 |
| `--seed` | 42 | 시나리오 샘플링 시드 |
| `--split` | heldout | 저장 서브폴더 |
| `--protocol` | (없음) | pilot 프로토콜. 주면 §3-B 모드 |
| `--duration` | 프로토콜 기본 | 궤적 길이 [s] |
| `--alt` / `--cx` / `--cy` | 1.5 / 5 / 5 | 순항고도·패턴 중심 [m] |
| `--wind-speed` / `--wind-vert` / `--wind-dir` | 12.0 / 0.45 / 랜덤 | 지속풍 |
| `--mass-delta` | 0.70 | 페이로드 증가율 |
| `--ambient-turb` | config | 배경 난류 OU std |
| `--pilot-*` | §3-B 표 | 사람 조종 특성 손잡이 |

### `datagen/manual_session.py` — 수동 세션

`--mode {nominal,wind,mass}` · `--traj_id` · `--split` · `--duration` ·
`--start {auto,enter}` · `--alt-trigger` · `--hold` · `--seed` ·
`--wind-speed` · `--wind-dir` · `--wind-vert` · `--windows s,e,s,e` ·
`--mass-delta` · `--mass-onset` · `--mass-duration` · `--com-offset` ·
`--ambient-turb` · `--shutdown-engine`

### `tools/` — 분석

| 도구 | 공통 인자 | 고유 인자 |
|---|---|---|
| `make_table.py` | `--data_dir --ckpt --device --seed*` | `--out --per-axis --fme-n --q-* --r-*` |
| `make_figs.py` | 〃 | `--combo --outdir --smooth --adapt-smooth --width --combo-height --pad-to --fig-pattern --avg-seeds --adapt-stat --wind-label --label-size` |
| `eval_manual.py` | 〃 | `--combo --outdir --split --no-per-traj --paired-seed --only --obs-scale` |
| `plot_traj3d.py` | 〃 | `--traj --filters --outdir --highlight {line,none,box,panel} --anchor-z --elev --azim --zscale --rotate-traj --shift-traj --trim-after --no-zoom --no-title --legend-mode --legend-xy --suffix --stride` |
| `eval_seeds.py` | 〃 | `--seeds 1-20 --json` |
| `check_dataset.py` | `--data_dir --split` | `--margin --z-margin --v-max --verbose` |

시드 인자는 전부 `--seed`(공통) / `--seed-ekf` / `--seed-ukf` / `--seed-fme` /
`--seed-afme`(방법별 덮어쓰기). (Q, R) 은 `--q-ekf-nom` / `--q-ekf-dist` 처럼
정상·외란 구간을 따로 준다.

---

## 6. 트러블슈팅

**제어입력 u 가 전부 0** — MicroXRCEAgent 가 안 떠 있어서 `fmu/out/*` 토픽이
침묵한 것. 데이터는 정상처럼 생성되므로 조용히 망가진다.

```bash
pgrep -x MicroXRCEAgent || nohup MicroXRCEAgent udp4 -p 8888 &
```

**QGC 가 Disconnected** / 새 PX4 가 안 뜸 — `run_datagen.py` 를 죽여도 Pegasus 가
띄운 PX4 는 살아남아 포트(TCP 4560 / UDP 18570)를 물고 있다.

```bash
pgrep -af bin/px4
pkill -9 -f bin/px4    # 3초 후 재실행
```

**`/gt/odometry 가 이미 존재`** — 이전 엔진/commander 가 아직 돌고 있다.

```bash
pgrep -af "run_datagen.py|commander.py"
pkill -f run_datagen.py; pkill -f commander.py; pkill -9 -f bin/px4
```

**엔진 조기 종료** — 런처가 `tail -20` 을 찍어 주고, 전체 로그는
`/tmp/{datagen,pilot,manual}_XXXXXX/engine.log` 에 있다.

**부팅 5분 초과** — `/gt/odometry` 미검출로 런처가 중단한다. Isaac 첫 실행은
셰이더 컴파일 때문에 더 걸릴 수 있으니 `engine.log` 로 진행을 확인할 것.

**그림이 이상한 창에 음영을 칠함** — pilot 데이터 디렉터리 이름이
`tools/_common.py` 의 `PILOT_SETS` 키와 다르면 held-out 기본값으로 조용히
떨어진다. 디렉터리명과 키를 맞출 것.

**RTF 가 목표 배속에 못 미침** — `HEADLESS=0` 의 렌더링 비용 때문. commander 는
SIM time(GT 메시지 카운트) 기준이라 **데이터 자체는 동일**하고 소요 시간만 는다.
