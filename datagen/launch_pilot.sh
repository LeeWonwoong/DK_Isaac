#!/usr/bin/env bash
# ═══════════════════════════════════════════════════════════════════════
# datagen/launch_pilot.sh — 파일럿 프로토콜 데이터 생성 (offboard + 사람 느낌)
#
#   ./datagen/launch_pilot.sh <protocol> [n_traj] [out_dir] [speed]
#
#   protocol 목록은 datagen/pilot.py 의 PROTOCOLS 가 단일 출처다:
#     hairwind rectmass hairmass rectwind rectlong rect34
#     uarc uarcmass uturn diag helixwind helix payload
#
#   논문에 쓴 두 세트 (파라미터는 data/pilot_*/heldout/meta_*.json 에 기록됨):
#     WIND=13.5 WIND_VERT=0.26 AMBIENT=0.1 PILOT_SEED=7 \
#       ./datagen/launch_pilot.sh hairwind 21 data_pilot_hair      2.0
#     MASS=0.70 AMBIENT=0.1 PILOT_SEED=7 \
#       ./datagen/launch_pilot.sh rectmass 20 data_pilot_mass_rect 2.0
#
# launch_datagen.sh 와 동일한 절차(엔진 백그라운드 → /gt/odometry 대기 →
# commander 포그라운드)이며, commander 에 --protocol 을 넘기는 점만 다르다.
#
# ⚠ 프로토콜마다 궤적 길이가 다르다 (diag 12s / uturn·payload 20s /
#   helix 16s). rlenv/dataset.py 는 한 폴더의 궤적을 하나의 텐서로 쌓으므로
#   프로토콜별로 OUT 디렉터리를 반드시 분리할 것.
#
# 파일럿 노이즈 세기는 환경변수로 조절한다 (기본값 = 학습 분포에 맞춰 튜닝해
# 둔 값. 논문 두 세트가 이 기본값 그대로다):
#   PILOT_SIGMA=0.20  수평 표류 std [m] (자세 채널 대비를 지키는 상한)
#   PILOT_TAU=2.0     표류 상관시간 [s]
#   PILOT_DEADBAND=0.45 수정 펄스 발사 문턱 [m] — 크게 하면 직선이 덜 꺾인다
#   PILOT_PULSE=0.80  수정 펄스 지속 [s] — 길게 하면 되돌림이 부드럽다
#   PILOT_SMOOTH=0.35 수정 동작 평활 시정수 [s] — 대역폭 손잡이. 올리면 경로
#                     흔들림(σ)은 유지한 채 각속도만 낮아진다. 자세 채널
#                     오염을 잡는 데 σ보다 우선 시도할 것.
#   PILOT_ACC=1.8     파일럿 지령 가속 상한 [m/s^2]
#   PILOT_JITTER=0.15 패턴 시계 배속 흔들림
#   PILOT_YAW=follow  follow | hold | wander
#   WIND=11.0         sustained wind 속도 [m/s] (diag/uturn)
#   WIND_VERT=0.38    돌풍의 수직(상승기류) 비중 — 올리면 z 오차가 커지되
#                     수평 경로는 안 밀린다
#   AMBIENT=0.1       평상시 외풍 OU std [m/s]. heldout은 0.5지만, 파일럿의
#                     상시 수정 동작이 그 자리를 대신 채운다 — 총 '평온 구간
#                     여기(excitation)'를 학습셋과 맞추는 것이 목적이다.
#                     (0.5로 두면 자세 채널 여기가 1.41배 = 정책이 상시 경보 상태)
#   MASS=0.70         payload 질량 증가율 (payload)
# ═══════════════════════════════════════════════════════════════════════
set -o pipefail

PROTO=${1:?"protocol 필요 — 목록은 datagen/pilot.py 의 PROTOCOLS"}
N=${2:-6}
OUT=${3:-data_pilot_$PROTO}
SPEED=${4:-2.0}
HEADLESS=${HEADLESS:-1}

PILOT_SIGMA=${PILOT_SIGMA:-0.20}
PILOT_TAU=${PILOT_TAU:-2.0}
PILOT_DEADBAND=${PILOT_DEADBAND:-0.45}
PILOT_PULSE=${PILOT_PULSE:-0.80}
PILOT_SMOOTH=${PILOT_SMOOTH:-0.60}
PILOT_ACC=${PILOT_ACC:-1.0}
PILOT_JITTER=${PILOT_JITTER:-0.05}
PILOT_YAW=${PILOT_YAW:-follow}
PILOT_SEED=${PILOT_SEED:-7}
WIND=${WIND:-12.0}
WIND_VERT=${WIND_VERT:-0.45}
AMBIENT=${AMBIENT:-0.1}
MASS=${MASS:-0.70}

cd "$(dirname "$0")/.."                      # repo root

source /opt/ros/humble/setup.bash
[ -f "$HOME/colcon_ws/install/setup.bash" ] && source "$HOME/colcon_ws/install/setup.bash"
if ! pgrep -x MicroXRCEAgent >/dev/null; then
    echo "[launch] MicroXRCEAgent 기동"
    nohup MicroXRCEAgent udp4 -p 8888 > "$HOME/.xrce_agent.log" 2>&1 &
    sleep 1
fi

LOGDIR=$(mktemp -d /tmp/pilot_XXXXXX)
echo "[launch] protocol=$PROTO n=$N out=$OUT speed=${SPEED}x"
echo "[launch] pilot: sigma=$PILOT_SIGMA tau=$PILOT_TAU smooth=$PILOT_SMOOTH acc=$PILOT_ACC jitter=$PILOT_JITTER yaw=$PILOT_YAW"
echo "[launch] wind: gust=${WIND} m/s, ambient=${AMBIENT} m/s"
echo "[launch] 로그: $LOGDIR/{engine,commander}.log"

# ── 1) Isaac 엔진 (백그라운드) ──
"$HOME/isaacsim/python.sh" datagen/run_datagen.py \
    --headless "$HEADLESS" --speed "$SPEED" --out "$OUT" \
    > "$LOGDIR/engine.log" 2>&1 &
ENGINE_PID=$!
cleanup() {
    echo; echo "[launch] 정리 중..."
    kill "$ENGINE_PID" 2>/dev/null
    wait "$ENGINE_PID" 2>/dev/null
    exit "${1:-0}"
}
trap 'cleanup 130' INT TERM

# ── 2) 부팅 대기 ──
echo -n "[launch] Isaac+PX4 부팅 대기 (최대 ~5분)"
READY=0
for _ in $(seq 1 150); do
    if ! kill -0 "$ENGINE_PID" 2>/dev/null; then
        echo; echo "[launch] ✗ 엔진 조기 종료 — tail $LOGDIR/engine.log:"
        tail -20 "$LOGDIR/engine.log"; exit 1
    fi
    if ros2 topic list 2>/dev/null | grep -q "^/gt/odometry$"; then READY=1; break; fi
    echo -n "."; sleep 2
done
echo
if [ "$READY" -ne 1 ]; then
    echo "[launch] ✗ 300s 내 /gt/odometry 미검출 — tail $LOGDIR/engine.log:"
    tail -20 "$LOGDIR/engine.log"; cleanup 1
fi
echo "[launch] ✓ 엔진 준비 — commander 시작"

# ── 3) commander (포그라운드) ──
python3 datagen/commander.py \
    --protocol "$PROTO" --n_heldout "$N" --n_train 0 --split heldout \
    --pilot-seed "$PILOT_SEED" --pilot-sigma "$PILOT_SIGMA" \
    --pilot-tau "$PILOT_TAU" --pilot-jitter "$PILOT_JITTER" \
    --pilot-smooth "$PILOT_SMOOTH" --pilot-acc "$PILOT_ACC" \
    --pilot-deadband "$PILOT_DEADBAND" --pilot-pulse "$PILOT_PULSE" \
    --pilot-yaw "$PILOT_YAW" --wind-speed "$WIND" --mass-delta "$MASS" \
    --ambient-turb "$AMBIENT" --wind-vert "$WIND_VERT" \
    --alt 1.5 --cx 5 --cy 5 2>&1 | tee "$LOGDIR/commander.log"
CMD_RC=${PIPESTATUS[0]}

# ── 4) 엔진 자연 종료 대기 ──
echo "[launch] commander 종료(rc=$CMD_RC) — 엔진 마무리 대기 (최대 60s)"
for _ in $(seq 1 30); do
    kill -0 "$ENGINE_PID" 2>/dev/null || break
    sleep 2
done
kill "$ENGINE_PID" 2>/dev/null; wait "$ENGINE_PID" 2>/dev/null

echo "[launch] ✓ 완료 — 데이터: $OUT/heldout/  로그: $LOGDIR"
echo "[launch] 다음 (자세한 건 COMMANDS.md §3-B / §4):"
echo "  python3 tools/check_dataset.py --data_dir $OUT --split heldout"
echo "  python3 tools/eval_manual.py --data_dir $OUT --ckpt model/ckpt.pt --outdir figs_pilot_$PROTO"
echo "  python3 tools/plot_traj3d.py --data_dir $OUT --ckpt model/ckpt.pt --traj 0 --outdir figs_pilot_$PROTO"
echo "  # ⚠ tools/_common.py 의 PILOT_SETS 는 디렉터리 basename 으로 조회한다 —"
echo "  #   새 이름을 쓰려면 그 키도 함께 추가할 것 (안 하면 heldout 기본값으로 조용히 떨어짐)"
