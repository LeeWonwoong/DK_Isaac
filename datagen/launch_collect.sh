#!/usr/bin/env bash
# ═══════════════════════════════════════════════════════════════════════
# datagen/launch_collect.sh — ONE-COMMAND 자동 데이터 수집 (.mat)
#
#   bash datagen/launch_collect.sh [n_traj] [out_dir] [speed]
#   예)  bash datagen/launch_collect.sh 30 data_mat 1.0
#
# 오프보드 자동 비행 중 시나리오(질량 증가·바람·수평 충격)를 자동
# 발생시키고, 궤적마다 .mat 파일을 저장한다. 기동 순서:
#   0. ROS2 + colcon_ws 소싱, MicroXRCEAgent 기동
#   1. Isaac 엔진(run_datagen.py) 백그라운드 — 실물리 외란 인가 +
#      truth 토픽(/external_force_truth, /payload_*, /wind_truth,
#      /disturbance_truth) 발행
#   2. /gt/odometry 대기 (= Isaac+PX4 부팅 완료)
#   3. virtual_uwb_publisher + sim_logger_unified(AUTO) 백그라운드
#   4. commander.py 포그라운드 — 패턴 비행 + 시나리오 샘플·퍼블리시,
#      start_log/stop_save 로 로거가 궤적별 .mat 저장
#   5. commander 완료 → 엔진 shutdown → 전체 정리
#
# 시나리오 믹스는 config.py 의 scenario_types/scenario_probs
# (nominal / sustained_wind / payload_multi / impact).
# 수동(조종기) 테스트는 datagen/launch_manual.sh + nodes/ 키보드 injector.
# ═══════════════════════════════════════════════════════════════════════
set -o pipefail

N_TRAJ=${1:-30}
OUT=${2:-data_mat}
SPEED=${3:-1.0}
HEADLESS=${HEADLESS:-1}

cd "$(dirname "$0")/.."                      # repo root
OUT_ABS="$(pwd)/$OUT"

# ── 0) 환경 ──
source /opt/ros/humble/setup.bash
[ -f "$HOME/colcon_ws/install/setup.bash" ] && source "$HOME/colcon_ws/install/setup.bash"
if ! pgrep -x MicroXRCEAgent >/dev/null; then
    echo "[collect] MicroXRCEAgent 기동"
    nohup MicroXRCEAgent udp4 -p 8888 > "$HOME/.xrce_agent.log" 2>&1 &
    sleep 1
fi

LOGDIR=$(mktemp -d /tmp/collect_XXXXXX)
echo "[collect] n_traj=$N_TRAJ out=$OUT_ABS speed=${SPEED}x"
echo "[collect] 로그: $LOGDIR/{engine,uwb,logger,commander}.log"

PIDS=()
cleanup() {
    echo; echo "[collect] 정리 중..."
    for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done
    for p in "${PIDS[@]}"; do wait "$p" 2>/dev/null; done
    exit "${1:-0}"
}
trap 'cleanup 130' INT TERM

# ── 1) Isaac 엔진 ──
"$HOME/isaacsim/python.sh" datagen/run_datagen.py \
    --headless "$HEADLESS" --speed "$SPEED" --out "$OUT/npz" \
    > "$LOGDIR/engine.log" 2>&1 &
PIDS+=($!)
ENGINE_PID=$!

# ── 2) 부팅 대기 ──
echo -n "[collect] Isaac+PX4 부팅 대기 (최대 ~5분)"
READY=0
for _ in $(seq 1 150); do
    if ! kill -0 "$ENGINE_PID" 2>/dev/null; then
        echo; echo "[collect] ✗ 엔진 조기 종료 — tail $LOGDIR/engine.log:"
        tail -20 "$LOGDIR/engine.log"; cleanup 1
    fi
    if ros2 topic list 2>/dev/null | grep -q "^/gt/odometry$"; then READY=1; break; fi
    echo -n "."; sleep 2
done
echo
[ "$READY" -ne 1 ] && { echo "[collect] ✗ 부팅 실패"; tail -20 "$LOGDIR/engine.log"; cleanup 1; }

# ── 3) UWB + 로거 ──
python3 nodes/virtual_uwb_publisher.py > "$LOGDIR/uwb.log" 2>&1 &
PIDS+=($!)
SIM_LOG_AUTO=1 SIM_LOG_SAVE_DIR="$OUT_ABS" \
    python3 nodes/sim_logger_unified.py < /dev/null > "$LOGDIR/logger.log" 2>&1 &
PIDS+=($!)
sleep 2
echo "[collect] ✓ UWB + logger 기동 — commander 시작"

# ── 4) commander (포그라운드) ──
python3 datagen/commander.py \
    --n_train "$N_TRAJ" --n_heldout 0 \
    --alt 1.5 --cx 5 --cy 5 2>&1 | tee "$LOGDIR/commander.log"
CMD_RC=${PIPESTATUS[0]}

# ── 5) 마무리 ──
echo "[collect] commander 종료(rc=$CMD_RC) — 엔진 마무리 대기 (최대 60s)"
for _ in $(seq 1 30); do
    kill -0 "$ENGINE_PID" 2>/dev/null || break
    sleep 2
done
cleanup_rc=0
for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done
for p in "${PIDS[@]}"; do wait "$p" 2>/dev/null; done

N_MAT=$(ls "$OUT_ABS"/*.mat 2>/dev/null | wc -l)
echo "[collect] ✓ 완료 — .mat ${N_MAT}개: $OUT_ABS/  (npz 원본: $OUT/npz/)"
echo "[collect]   로그: $LOGDIR"
exit "$cleanup_rc"
