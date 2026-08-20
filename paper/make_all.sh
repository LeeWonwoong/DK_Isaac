#!/usr/bin/env bash
# ═══════════════════════════════════════════════════════════════════════
# paper/make_all.sh — 논문에 들어가는 그림·표를 전부 다시 뽑는다.
#
#   bash paper/make_all.sh            # 전부
#   bash paper/make_all.sh table      # 표만
#   bash paper/make_all.sh wind mass  # pilot 만
#
# 시드와 Q 는 tools/_common.py 가 단일 출처다:
#   heldout   -> SEED_* / Q_*_DIST
#   pilot     -> PILOT_SETS[<basename>]["seeds"] / PILOT_Q_*_DIST
#                (eval_manual 이 data_dir 을 보고 자동 적용한다)
# 여기 남는 건 그림 모양 옵션(평활, 3-D 회전·평행이동·trim)뿐이다.
# ═══════════════════════════════════════════════════════════════════════
set -o pipefail
cd "$(dirname "$0")/.."
CK=model/ckpt.pt
SM="--smooth 0.25 --adapt-smooth 0.2 --raw-alpha 0.35"
# 가로 2단(combo | 3-D) 배치용 공통 캔버스. 두 파일을 같은 픽셀 크기로 맞춰야
# \includegraphics[width=0.49\textwidth] 를 줬을 때 축소 배율·폰트·행 높이가
# 같아진다. 3.6 x 2.72 in = 540 x 408 px @150 dpi, 0.49\textwidth(3.5 in)에
# 사실상 1:1. 내용이 캔버스보다 커지면 pad_png_to 가 경고를 찍는다.
PAD="--pad-to 3.6x2.72"
FIGW="--width 3.6 --combo-height 2.7"
# 3-D 범례: 큐브 안 오른쪽 위 세로 상자. 0.94,0.845 가 앵커 마커·궤적과
# 안 겹치는 위치다. 가로 한 줄 범례보다 큐브를 크게 쓸 수 있다.
LEGBOX="--height 2.72 --legend-mode box --legend-xy 0.94,0.845"
# 세로를 줄인 판. --zscale 0.5 로 z 축 박스 비율을 절반으로 눌러 바닥이
# 마름모처럼 읽히게 한다 (좌표는 안 바뀌는 DISPLAY 전용 비율). _flat 은 시점
# 그대로(elev 32), _flatlow 는 앞에서 본 느낌으로 elev 22. 둘 다 폭 540 px 은
# 그대로고 높이만 408 -> 363 / 325 px 로 줄어 (그래서 $PAD 를 안 붙인다).
FLAT="--height 2.67 --legend-mode box --legend-xy 0.94,0.845 --zscale 0.5"
say() { printf '%s  %s\n' "$(date '+%H:%M:%S')" "$*"; }
want() { [ $# -eq 0 ] && return 0; for w in "$@"; do [ "$w" = "$TARGET" ] && return 0; done; return 1; }
TARGETS=("$@"); [ ${#TARGETS[@]} -eq 0 ] && TARGETS=(table heldout wind mass)
has() { for t in "${TARGETS[@]}"; do [ "$t" = "$1" ] && return 0; done; return 1; }

if has table; then
    say "표 (heldout 시드, Q_*_DIST)"
    python3 tools/make_table.py --data_dir data --ckpt "$CK" \
        --out paper/table_rmse.tex 2>&1 | tail -20
fi

if has heldout; then
    say "heldout combo3"
    rm -f paper/figs/*.png
    # 라벨: wind 는 "wind gust" 대신 pilot 과 같은 "sustained wind" (원웅 지정).
    # 창(7 s)이 좁아 6.5 pt 로는 글자가 음영 밖으로 삐져나가므로 5.5 pt.
    # payload 라벨은 7.5 -> 6.5 pt (1 pt 축소).
    python3 tools/make_figs.py --data_dir data --ckpt "$CK" --combo 3 \
        --smooth 0.25 --adapt-smooth 0.2 $FIGW $PAD \
        --wind-label "sustained wind" --wind-label-size 5.0 --label-size 6.5 \
        --outdir paper/figs > /dev/null 2>&1
    rm -f paper/figs/fig2_*.png paper/figs/fig3_*.png
fi

if has wind; then
    say "pilot wind — hair 4 (평행이동 x-1.3,y-1.8 / 본판 elev 32)"
    rm -f paper/figs_pilot_hair/*.png
    python3 tools/eval_manual.py --data_dir data/pilot_hair --ckpt "$CK" \
        --combo 4 $SM $FIGW $PAD \
        --outdir paper/figs_pilot_hair 2>&1 | grep -E "seeds|프로파일"
    # 시점은 mass 와 같은 기본값(elev 32) 하나로 통일 (원웅 확정).
    # 범례는 큐브 안 오른쪽 위 세로 상자(--legend-mode box). 위쪽 가로 띠를
    # 쓰지 않으므로 같은 캔버스에서 큐브를 더 크게 그린다 (--height 2.72).
    # x 평행이동 -1.3: -1.5 면 궤적 x 최솟값이 -0.19 m 라 축이 앵커 사각
    # (0..8) 밖으로 늘어나 노란 육면체가 눈금과 어긋난다.
    # 본판 2장(padded) + 세로 줄인 판 2장(_flat / _flatlow)
    for hl in "line::$LEGBOX $PAD" "none:_nodist:$LEGBOX $PAD" \
              "line:_flat:$FLAT" "line:_flatlow:$FLAT --elev 22"; do
        IFS=: read -r h sfx view <<<"$hl"
        python3 tools/plot_traj3d.py --data_dir data/pilot_hair --ckpt "$CK" \
            --traj 4 --no-zoom --no-title --anchor-z 3.0 --highlight $h \
            --shift-traj=-1.3,-1.8 $view \
            --filters EKF,UKF,FME,AFME ${sfx:+--suffix $sfx} \
            --outdir paper/figs_pilot_hair > /dev/null 2>&1
    done
    rm -f paper/figs_pilot_hair/manual*.png
fi

if has mass; then
    say "pilot mass — rect 18 (회전 auto / x-1.1,y-1 / trim 14.3)"
    rm -f paper/figs_pilot_mass_rect/*.png
    python3 tools/eval_manual.py --data_dir data/pilot_mass_rect --ckpt "$CK" \
        --combo 18 $SM $FIGW $PAD \
        --outdir paper/figs_pilot_mass_rect 2>&1 | grep -E "seeds|프로파일"
    # 본판 2장(padded) + 세로 줄인 판 2장(_flat / _flatlow)
    for hl in "line::$LEGBOX $PAD" "none:_nodist:$LEGBOX $PAD" \
              "line:_flat:$FLAT" "line:_flatlow:$FLAT --elev 22"; do
        IFS=: read -r h sfx view <<<"$hl"
        python3 tools/plot_traj3d.py --data_dir data/pilot_mass_rect --ckpt "$CK" \
            --traj 18 --no-zoom --no-title --anchor-z 3.0 --highlight $h \
            --rotate-traj auto --shift-traj=-1.1,-1 --trim-after 14.3 \
            $view \
            --filters EKF,UKF,FME,AFME ${sfx:+--suffix $sfx} \
            --outdir paper/figs_pilot_mass_rect > /dev/null 2>&1
    done
    rm -f paper/figs_pilot_mass_rect/manual*.png
fi

say "완료"
for d in figs figs_pilot_hair figs_pilot_mass_rect; do
    echo "  $d: $(ls paper/$d/*.png 2>/dev/null | wc -l)장 [$(ls paper/$d 2>/dev/null | tr '\n' ' ')]"
done
