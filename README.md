# DK_Isaac — Isaac Sim UAV 외란 데이터 수집 (UWB + IMU → .mat)

Isaac Sim + Pegasus + PX4(SITL) 위에서 드론을 **오프보드 자동** 또는
**조종기 수동**으로 날리며, 주행 도중 **질량 증가(누적 페이로드 블록)·바람·
수평 충격(다방향)** 을 실물리로 인가하고, UWB·IMU 를 포함한 전 채널 +
**외란 참값 d_k** 를 `.mat` 로 저장한다. 학습은 저장된 `.mat` 기반으로
별도 수행한다.

**실행 순서는 [RUNBOOK.md](RUNBOOK.md)** (오프보드 자동 수집 / 수동 조종 +
주행 중 상황 발생 + 저장), 옵션 사전은 [COMMANDS.md](COMMANDS.md).

가제보 워크플로(woong: virtual_uwb_publisher / force_injector /
payload_injector / sim_logger_unified)를 Isaac 으로 이식한 것이다.
가제보 전용 메커니즘(`gz topic` EntityWrench, Breadcrumbs)만
`/datagen/*` ROS 토픽 → 엔진 실물리 조작으로 대체됐고, truth 토픽·.mat
스키마는 호환 유지.

---

## 구조

```
DK_Isaac/
├── config.py                   시나리오·물리·앵커 파라미터 (단일 출처)
├── datagen/
│   ├── run_datagen.py          ★ Isaac 엔진 — 물리 250 Hz, 실물리 외란 인가
│   │                             (set_masses 페이로드 / apply_forces 바람·충격)
│   │                             + truth 토픽 발행 + /gt/odometry 50 Hz
│   ├── commander.py            오프보드 오케스트레이터 (패턴 비행 + 시나리오)
│   ├── scenario.py             시나리오 샘플러 (impact / payload_multi 포함)
│   ├── wind.py                 바람 모델 (지속풍 + 돌풍 + OU 난류)
│   ├── manual_session.py       조종기 수동 세션 (QGC 조이스틱)
│   ├── launch_collect.sh       ★ 자동 수집 ONE-COMMAND
│   ├── launch_datagen.sh       (npz 만 필요할 때의 구 런처)
│   └── launch_manual.sh        수동 비행 런처
└── nodes/                      일반 파이썬 ROS2 노드 (colcon 불필요)
    ├── virtual_uwb_publisher.py  가상 UWB — GT 기반 거리 4채널 + 노이즈
    ├── force_injector.py         [테스트] 키보드 수평 충격 (1~5 세기, d 방향)
    ├── payload_injector.py       [테스트] 키보드 페이로드 블록 (1~5 무게)
    └── sim_logger_unified.py     .mat 로거 (자동/수동 모드)
```

## 자동 수집 (주 경로)

```bash
bash datagen/launch_collect.sh 30 data_mat 1.0     # 30 궤적 → data_mat/*.mat
```

엔진 부팅 → UWB·로거 노드 기동 → commander 가 패턴 비행하며 시나리오
(질량/바람/충격, `config.scenario_types` 믹스)를 자동 발생 → 궤적마다
`train_XXXX_*_sim_data.mat` 저장. 시나리오 이벤트는 **sim 시간 기준**이라
배속과 무관하게 정확하다.

## 수동 테스트 (파이프라인 검증용)

```bash
# T1: 엔진 + QGC 수동 비행
bash datagen/launch_manual.sh data_manual nominal
# T2~T5: 각각
python3 nodes/virtual_uwb_publisher.py
python3 nodes/force_injector.py        # 1~5 충격, d 방향모드, r 취소
python3 nodes/payload_injector.py      # 1~5 블록 추가, r 제거
python3 nodes/sim_logger_unified.py    # Enter → .mat 저장
```

## 토픽 (woong 호환)

| 토픽 | 발행자 | 내용 |
|---|---|---|
| `/uwb_range` / `/uwb_range_true` | virtual_uwb | 거리 4채널 (노이즈/참) |
| `/external_force_truth` | 엔진 | 인가 중 충격 힘 [N, world] |
| `/payload_event_truth` (12) 외 4종 | 엔진 | 누적 질량·블록 수·이벤트 |
| `/wind_truth` (6) | 엔진 | 바람 [v(3), F_drag(3)] |
| `/disturbance_truth` (5) | 엔진 | **d_k 참값** [F_ext(3), m_true, Δm] |
| `/datagen/impact`, `/datagen/payload` | injector | 수동 명령 (JSON) |
| `/datagen/scenario`, `/datagen/control` | commander | 시나리오·기록 제어 |

## .mat 스키마

`saved_t` 1×N (sim 초, 0.02 s), `saved_odom` 9 (PX4 EKF), `saved_u` 4
(스틱), `saved_imu` 7 (ts+acc3+gyro3, `sensor_combined`), `saved_uwb` /
`saved_uwb_true` 4, `saved_force_truth` 3, `saved_payload` 12,
`saved_gt` 9 (참값 ENU: p, v, rpy), `saved_wind` 6, `saved_dist` 5,
`saved_mode` 5, `saved_gps` 3 / `saved_local` 11 (기본 0-fill),
`anchors` 4×3, `scenario_json`, `dt`.

**외란 GT 조립**: 힘 수준 d_k = `saved_dist(1:3)`. 가속도 수준은
`saved_dist`, `saved_u`(추력), `saved_gt`(자세), `m_true` 로 오프라인 계산
— 정의를 바꿔도 데이터 재생성 불필요. 주입 외란 외의 잔여 모델오차는
`a_true − f_nominal(x,u)` 로 별도 산출 가능.

## 주의

- **충격 세기는 임펄스(N·s)** 로 정의 (가제보 EntityWrench 와 스케일 다름).
  Δv ≈ J/1.34 kg. 기본 5단계 1/2/3/4.5/6 N·s — 첫 비행에서 Δv 를 보고 조정.
- 앵커는 `config.anchors` 가 단일 출처 (woong 10×10 m, z 0/2.2 배치).
- 로거 heartbeat 는 기본 OFF (`SIM_LOG_PUBLISH_OFFBOARD=1` 로만 켤 것 —
  commander 와 모드 플래그 충돌).

## Sim-to-Real 정합 (Q250, 2026-08-20 적용)

`SIM_ALIGNMENT.md`(Issacsim-rhukf) 의 검증본을 `run_datagen.py` 에 이식:

| 항목 | 값 | 지점 |
|---|---|---|
| 총 비행질량 | **1.340 kg** (body = 1.340 − 로터, USD+PhysX 양쪽) | `_apply_body_calib` |
| 관성 | I [0.0169, 0.020, 0.0369] (로터 평행축 차감) | 〃 |
| 결합 K | [+0.00182, +0.01210, −0.00195] → COM 이동(희석 0.911 보정) | `_apply_com_align` |
| 모터 지연 | MOTOR_TAU **0.014** (τ_eff≈23 ms, a2 0.663 검증) | `_install_motor_lag` |
| 로터 | rotor_k 8.549e-6, **ROTOR_CM 7.2e-7** (yaw 1.195) | `config_multirotor` |
| 항력 | LinearDrag **[0.35, 0.40, 0]** (x 잠정) | 〃 |
| 호버 정합 | **THR_MDL_FAC 0.78** → u ≈ 0.326 (실기 0.33) | `PX4_PARAM_*` env |
| 폐루프 제한 | MPC XY 2.0 / Z 3.0·2.25 등 (실기 PX4_6.params) | 〃 |
| calibration.json | C_thrust 40.3, C_torque x/y/z 3.261/3.10/1.378 | `datagen/calibration.json` |

env 로 개별 오버라이드: `MOTOR_TAU` `ROTOR_CM` `DRAG_XYZ` `THR_MDL_FAC`
`COM_ALIGN=0`(끄기). 이식 안 한 것: UKF R·Q·CALIB_ERR(탐지필터 전용),
센서 σ 강제주입(우리 IMU 는 PX4 경로 — 첫 .mat 실측 후 필요 시 조정).

**부팅 후 확인할 로그**: `[PX4LIM] … THR_MDL_FAC=0.78` → `[ROTOR] …
rolling_moment_c=7.2e-07` → `[MOTOR] 1차 지연 활성 τ_up=14.0ms` →
`[MASS][init] OK … 총 1.340000 kg` → `[COM][init] … readback=…`.
비행 확인: 호버 thrust setpoint ≈ 0.326, 호버트림 roll/pitch 부호 (−, −).

이전 DRLA-FME 논문 자산(rl/·filter/·paper/·tools/·data/ 등)은 제거됨 —
git 이력(`d0962b0`, `3424ff3`)에서 복구 가능.
