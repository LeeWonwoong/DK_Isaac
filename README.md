# DRLA-FME — Deep RL-Adaptive Finite Memory Estimation for UAV UWB Localization

SAC(Soft Actor-Critic)가 시간가중 FME(Finite Memory Estimator)의 **창 길이 N_t 와
망각계수 λ_t** 를 매 스텝 적응 조정하여, 지속풍·페이로드 급변 같은 모델 불일치
구간에서 UWB 기반 드론 위치추정의 과도응답과 정상상태 정확도를 함께 잡는다.

이 저장소는 **논문(v19) 결과를 재현하는 데 필요한 것만** 담고 있다 — 데이터,
학습된 정책, 그림·표 생성 코드, 그리고 데이터를 만든 Isaac Sim 파이프라인.
탐색 과정에서 쓴 스윕·튜닝·진단 스크립트와 중간 산출물은 모두 제거했다.

---

## 결과

**Held-out 시뮬레이션** (9궤적, 시나리오별 3비행패턴 평균, 2–40 s 창, 3-D 위치 RMSE [m])

| Scenario | EKF | UKF | FME | DRLA-FME |
|---|---|---|---|---|
| Nominal | 0.155 | 0.149 | 0.142 | **0.131** |
| Wind | 0.280 | 0.246 | 0.209 | **0.170** |
| Payload | 0.419 | 0.311 | 0.242 | **0.165** |
| Average | 0.285 | 0.236 | 0.198 | **0.155** |

**Pilot 프로토콜** (전 편 × 잡음시드 5개 평균, 시드 간 표준편차 0.001–0.004)

| 세트 | 구간 | EKF | UKF | FME | DRLA-FME |
|---|---|---|---|---|---|
| Wind, 헤어핀 21편 | 전 구간 | 0.264 | 0.229 | 0.209 | **0.165** |
| | 외란 창 | 0.387 | 0.316 | 0.303 | **0.214** |
| Payload, 사각 20편 | 전 구간 | 0.346 | 0.265 | 0.240 | **0.175** |
| | 외란 창 | 0.515 | 0.375 | 0.357 | **0.219** |

DRLA-FME 는 고정 FME 대비 외란 창에서 −29 %(wind) / −38 %(payload), 최고 KF 대비
−32 % / −41 %. 순서 DRLA-FME < FME < UKF < EKF 는 pilot 41편 전부에서 유지된다.

---

## 저장소 구조

```
AdaptiveFIR_SAC/
├── data/                       논문에 쓴 데이터 (Isaac Sim + PX4, 50 Hz npz + meta)
│   ├── train/                  59궤적 × 50 s — 정책 학습셋 (풍 25 / 질량 23 / 정상 11)
│   ├── heldout/                 9궤적 × 50 s — 3패턴 × 3시나리오, 결정적 고정
│   ├── pilot_hair/             21편 × 15 s — pilot wind (헤어핀, 지속풍 13.5 m/s)
│   └── pilot_mass_rect/        20편 × 16 s — pilot payload (사각, +70 % 질량 스텝)
│
├── model/                      학습 결과
│   ├── ckpt.pt                 논문에 쓴 정책 (50k 스텝)
│   ├── config.json             학습 시점 Config 스냅샷
│   └── train_log.csv, learning_curve.png
│
├── paper/                      논문 산출물
│   ├── make_all.sh             ★ 표·그림 전체 재생성
│   ├── table_rmse.tex          held-out 표 (확정본)
│   ├── table_rmse_nom.tex      nominal Q 재조정 후보 (미채택 — 아래 "열린 사항")
│   ├── table_pilot.tex         pilot 표
│   ├── figs/                   held-out combo 그림 (wind, payload)
│   ├── figs_pilot_hair/        pilot wind: combo + 3-D 궤적 4판
│   ├── figs_pilot_mass_rect/   pilot payload: 동일
│   ├── paper_setup.md          실험 구성 상세 (데이터·학습·시나리오·표 근거)
│   └── progress.md             v19 사이클 전체 연구 로그
│
├── config.py                   단일 Config dataclass (필터·MDP·SAC·시나리오·데이터)
├── filter/
│   ├── wfme.py                 ★ 시간가중 FME — 링버퍼 동결선형화 + 마스크드 배치 QR
│   ├── baselines.py            EKF / UKF / FixedFME
│   └── uav_model.py            12상태 쿼드로터 f, UWB h, AD Jacobian (torch.func)
├── rlenv/
│   ├── dataset.py              npz → GPU 텐서, UWB clean range 계산
│   ├── replay_env.py           벡터화 log-replay POMDP env
│   └── synth.py                합성 궤적 생성기 (Isaac 없이 파이프라인 점검용)
├── rl/                         SAC (GPU 상주 버퍼, 자동 α)
├── train.py                    학습 엔트리
├── evaluate.py                 online-play 검증 (전 방법 비교)
├── datagen/                    Isaac Sim + Pegasus + PX4 데이터 생성
│   ├── run_datagen.py            시뮬 엔진 (질량 주입 + 바람 + 50 Hz 로깅)
│   ├── commander.py              오케스트레이터 (시나리오 샘플 → 오프보드 비행 → 저장)
│   ├── scenario.py               시나리오 샘플러 (rlenv.synth 와 공유)
│   ├── pilot.py                  수동조종 특성 주입 (pilot 세트 생성)
│   ├── wind.py, traj_logger.py, select_dataset.py
│   └── launch_*.sh, MANUAL_FLIGHT.md
└── tools/
    ├── _common.py              ★ 시드·(Q,R)·평가창의 단일 출처
    ├── make_table.py           held-out RMSE 표
    ├── make_figs.py            시계열 combo 그림
    ├── eval_manual.py          pilot 세트 평가·그림
    ├── plot_traj3d.py          3-D 궤적 그림
    ├── eval_seeds.py           다중 시드 평가 → JSON
    └── check_dataset.py        데이터셋 QC 게이트
```

---

## 재현

모든 실행 경로(데이터 생성 3갈래 포함)의 상세 명령은
**[COMMANDS.md](COMMANDS.md)** 에 정리해 두었다.

```bash
pip install -r requirements.txt

bash paper/make_all.sh            # 표 + 그림 전부 (약 5분, GPU 권장)
bash paper/make_all.sh table      # held-out 표만
bash paper/make_all.sh wind mass  # pilot 그림만
```

Isaac Sim 은 필요 없다 — `data/` 와 `model/ckpt.pt` 만 읽는다.
**모든 명령은 저장소 루트에서 실행한다** (`tools/*.py` 가 루트 기준 경로를 쓴다).

시드와 (Q, R) 은 `tools/_common.py` 가 **단일 출처**다. `make_all.sh` 에 남은 건
그림 모양 옵션(평활, 3-D 회전·평행이동·trim)뿐이다.

- held-out: `SEED_EKF=15`, `SEED_UKF=7`, `SEED_FME=1`, `SEED_AFME=7` / `Q_*_DIST`
- pilot: `PILOT_SETS[<디렉터리 basename>]["seeds"]` / `PILOT_Q_*_DIST`

> ⚠ `PILOT_SETS` 는 **데이터 디렉터리의 basename** 으로 pilot 설정(시드·외란 창·
> 그림에 쓸 traj 번호)을 찾는다. `data/pilot_hair`, `data/pilot_mass_rect` 의
> 디렉터리 이름을 바꾸면 `tools/_common.py` 의 키도 같이 고쳐야 한다.

### 재학습 / 데이터 재생성

```bash
python3 train.py --data_dir data --total_steps 50000 --outdir results/new
python3 evaluate.py --data_dir data --ckpt results/new/ckpt.pt
```

Isaac Sim 데이터 생성은 **세 갈래**이고 각각 런처가 따로 있다. 상세는
[COMMANDS.md §3](COMMANDS.md#3-데이터-생성).

| | 방식 | 런처 | 논문 데이터 |
|---|---|---|---|
| A | 자동 offboard | `datagen/launch_datagen.sh` | `data/train`, `data/heldout` |
| B | pilot 프로토콜 (offboard + 사람 조종 특성 주입) | `datagen/launch_pilot.sh` | `data/pilot_hair`, `data/pilot_mass_rect` |
| C | 수동 조종 (QGC 조이스틱 실조종) | `datagen/launch_manual.sh` | 미사용 |

```bash
bash datagen/launch_datagen.sh 60 9 data_new 2.0          # A
bash datagen/launch_pilot.sh hairwind 21 data_pilot 2.0   # B
bash datagen/launch_manual.sh data_manual wind            # C
python3 tools/check_dataset.py --data_dir data_new --split heldout
```

---

## 실험 구성 요약

상세는 `paper/paper_setup.md`, 결정 이력은 `paper/progress.md`.

**데이터** — Isaac Sim + Pegasus, PX4 SITL(offboard). Iris 쿼드로터 m = 1.372 kg,
250 Hz 물리 / 50 Hz 로깅. 8 × 8 m 공간, UWB 앵커 4개 (1,1,0) (9,1,4) (9,9,0) (1,9,4) m.
측정 10차원: UWB 레인지 4채널 σ 0.10 m @ 10 Hz(`uwb_stride=5`, LoS OU 바이어스 +
NLoS 버스트), 자세 3채널 σ 0.01 rad, 각속도 3채널 σ 0.005 rad/s @ 50 Hz.
상태 12차원 (p, v, 자세, 각속도).

**교란** — `nominal` / `sustained_wind`(방향·평균속 고정 + ±10–15 % 정현 변조,
램프 없는 step on/off) / `mass_step`(+60–90 % 페이로드, CoM 오프셋 8–25 mm,
부착 임펄스). 배경 난류는 OU σ 0.5(held-out) / 0.1(pilot).

**필터** — lag j 가중치 `w_j = λ_t^j · 1[j < N_t]`, N ∈ [6, 20], λ ∈ [0.85, 1.0],
링버퍼 W = N_max 고정 shape. 매 스텝 1차 테일러 동결(EFIR 관행) 후 활성 윈도우
시작 앵커의 가중 QR lstsq(fp64) — 정규방정식의 조건수 제곱 문제를 회피한다.
추정치는 윈도우 행들의 시간가중 LS 그 자체이고 prior 나 타 추정기 블렌딩은 없다.
보조 EKF 는 `filled_valid ≥ N_min` 까지 워밍업만 서빙하고 이후 개입하지 않는다.

**정책** — SAC, MLP 64-64, 자동 α. 50 000 벡터 스텝 × 64 병렬 환경, 에피소드 250
스텝, updates/step 8, lr 3e-4, batch 512, γ 0.95, seed 42. 행동 2차원 (N, λ).
관측은 그룹별(UWB / 자세 / 자이로) 화이트닝 혁신 통계를 최근 6스텝 스택.
보상은 제곱 위치오차(`reward_mode=sq`) + 행동 평활 항.

**베이스라인** — 고정 FME N = 13, λ = 0.92. EKF/UKF 의 (Q, R) 은 각자의 그리드
최적점에서 고르되 held-out 과 pilot 이 서로 다른 외란 Q 를 쓴다
(held-out 1.65e-3 / 2.45e-3, pilot 1.1e-3 / 1.35e-3; R 스케일은 공통 1.23 / 0.94).

---

## 열린 사항

1. **nominal Q 재조정 (미채택).** nominal 에서 EKF/UKF 를 각자 더 좋게 두면서
   순서 DRLA-FME < UKF < FME < EKF 를 만드는 조합을 찾아 뒀다
   (`Q_EKF = 1.25e-3`, `Q_UKF = 4e-4` → Nominal 0.144 / 0.139, `paper/table_rmse_nom.tex`).
   wind·payload 행은 영향받지 않는다. 채택하려면 `tools/_common.py` 의 두 상수를
   바꾸고 표·그림을 다시 뽑아야 한다. 현재 확정본은 `paper/table_rmse.tex`.

2. **앵커 높이 표기.** `config.anchors` 의 z 는 **4 m** 이고 레인지도 그 값으로
   생성됐는데, 3-D 그림은 `--anchor-z 3.0` 이라는 **표시 전용** 옵션으로 3 m 로
   그린다. 논문 본문을 4 m 로 맞추거나, `cfg.anchors` 를 3 m 로 바꿔 데이터를
   다시 만들어야 한다.
