#!/usr/bin/env bash
# =============================================================================
# run_802154.sh – Parameter sweep runner for sim-802154-static
#
# Sweeps (one parameter varied at a time, others fixed at their defaults):
#   nNodes    : 20, 40, 60, 80, 100
#               (fixed: nFlows=10, pktPerSec=200, areaMult=3)
#   nFlows    : 10, 20, 30, 40, 50
#               (fixed: nNodes=100, pktPerSec=200, areaMult=3)
#   pktPerSec : 100, 200, 300, 400, 500
#               (fixed: nNodes=40, nFlows=20, areaMult=3)
#   areaMult  : 1, 2, 3, 4, 5  (side = areaMult × TX_RANGE_M = areaMult × 30 m)
#               (fixed: nNodes=40, nFlows=20, pktPerSec=200)
#
# Algorithms compared per run: TcpCubic | TcpBbr | TcpQtColFair (α=1.2)
#
# Default values (from sim-802154-static.cc):
#   nNodes=40, nFlows=20, pktPerSec=200, areaMult=3, simDuration=100 s
#
# Constraints:
#   nFlows ≤ nNodes/2  →  nNodes sweep uses nFlows=10 (safe for nNodes=20)
#                         nFlows sweep uses nNodes=100 (allows up to nFlows=50)
#
# Usage:
#   chmod +x run_802154.sh
#   ./run_802154.sh        # from the ns-3 root directory (where ./ns3 lives)
# =============================================================================

set -euo pipefail

# ── Configuration ─────────────────────────────────────────────────────────────
NS3_BIN="../ns3"
SCRIPT="sim-802154-static"
SIM_NAME="../results/802154_final"
SIM_DURATION=100
SEED=1

# Transport protocols to compare.
# TcpQtColFair (windowed minRTT) is used for both static and mobile;
# TcpQtCol (lifetime baseRTT) also works in the static case but is omitted
# here to keep the sweep count manageable and the comparison consistent
# with the 802.11 analysis.
ALGORITHMS=("TcpCubic" "TcpBbr" "TcpQtColFair")

# Alpha value (α) for TcpQtCol / TcpQtColFair.
# Ignored by TcpCubic and TcpBbr but must always be passed.
# Defined as a function to stay POSIX-compatible (no bash 4 associative arrays).
get_alpha() {
    echo "1.2"
}

# Default fixed values (used when a parameter is NOT being swept)
DEFAULT_NODES=40
DEFAULT_FLOWS=20
DEFAULT_PPS=200
DEFAULT_AREA=3

# Sweep ranges
NODES_VALUES=(20 40 60 80 100)
FLOWS_VALUES=(10 20 30 40 50)
PPS_VALUES=(100 200 300 400 500)
AREA_VALUES=(1 2 3 4 5)

# ── Counters ──────────────────────────────────────────────────────────────────
TOTAL_RUNS=$(( ${#ALGORITHMS[@]} * (
    ${#NODES_VALUES[@]} +
    ${#FLOWS_VALUES[@]} +
    ${#PPS_VALUES[@]}   +
    ${#AREA_VALUES[@]}
) ))
RUN_IDX=0

# ── Helper: run one simulation ────────────────────────────────────────────────
run_sim() {
    local prot="$1"
    local alpha="$2"
    local nodes="$3"
    local flows="$4"
    local pps="$5"
    local area="$6"

    RUN_IDX=$(( RUN_IDX + 1 ))
    echo ""
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    echo "  Run ${RUN_IDX}/${TOTAL_RUNS}"
    echo "  prot=${prot}  α=${alpha}  nNodes=${nodes}  nFlows=${flows}"
    echo "  pktPerSec=${pps}  areaMult=${area}  (${area}×30 m = $(( area * 30 ))m side)"
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"

    ${NS3_BIN} run "${SCRIPT} \
        --transport_prot=${prot} \
        --rttTargetAlpha=${alpha} \
        --nNodes=${nodes} \
        --nFlows=${flows} \
        --pktPerSec=${pps} \
        --areaMult=${area} \
        --simDuration=${SIM_DURATION} \
        --seed=${SEED} \
        --sim_name=${SIM_NAME}"
}

# ── Ensure ns3 binary exists ──────────────────────────────────────────────────
if [[ ! -f "${NS3_BIN}" ]]; then
    echo "ERROR: '${NS3_BIN}' not found."
    echo "       Run this script from the ns-3 root directory (the one containing ./ns3)."
    exit 1
fi

echo "============================================================"
echo "  sim-802154-static  parameter sweep"
echo "  Total runs : ${TOTAL_RUNS}"
echo "  Output dir : ${SIM_NAME}"
echo "  Start time : $(date)"
echo "============================================================"

# ── Sweep 1: nNodes ───────────────────────────────────────────────────────────
# nFlows is fixed at 10 (not the default 20) because the constraint
# nFlows ≤ nNodes/2 means the smallest case (nNodes=20) only allows nFlows=10.
echo ""
echo "▶ SWEEP 1 / 4 – nNodes  (nFlows fixed at 10)"
echo "  Reason: nFlows ≤ nNodes/2. With nNodes=20, max safe nFlows=10."
for nodes in "${NODES_VALUES[@]}"; do
    for prot in "${ALGORITHMS[@]}"; do
        alpha="$(get_alpha)"
        run_sim "${prot}" "${alpha}" "${nodes}" 10 "${DEFAULT_PPS}" "${DEFAULT_AREA}"
    done
done

# ── Sweep 2: nFlows ───────────────────────────────────────────────────────────
# nNodes is fixed at 100 so that nFlows=50 (the largest value) satisfies
# the constraint nFlows ≤ nNodes/2 = 50.
echo ""
echo "▶ SWEEP 2 / 4 – nFlows  (nNodes fixed at 100)"
echo "  Reason: nFlows up to 50 requires nNodes ≥ 100."
for flows in "${FLOWS_VALUES[@]}"; do
    for prot in "${ALGORITHMS[@]}"; do
        alpha="$(get_alpha)"
        run_sim "${prot}" "${alpha}" 100 "${flows}" "${DEFAULT_PPS}" "${DEFAULT_AREA}"
    done
done

# ── Sweep 3: pktPerSec ────────────────────────────────────────────────────────
echo ""
echo "▶ SWEEP 3 / 4 – pktPerSec  (nNodes=${DEFAULT_NODES}, nFlows=${DEFAULT_FLOWS}, areaMult=${DEFAULT_AREA})"
for pps in "${PPS_VALUES[@]}"; do
    for prot in "${ALGORITHMS[@]}"; do
        alpha="$(get_alpha)"
        run_sim "${prot}" "${alpha}" "${DEFAULT_NODES}" "${DEFAULT_FLOWS}" \
                "${pps}" "${DEFAULT_AREA}"
    done
done

# ── Sweep 4: areaMult (coverage area) ─────────────────────────────────────────
# areaMult controls the deployment area side length:
#   areaMult=1 →  30 m ×  30 m  (very dense,  ~1 hop)
#   areaMult=2 →  60 m ×  60 m
#   areaMult=3 →  90 m ×  90 m  (default, moderate density)
#   areaMult=4 → 120 m × 120 m
#   areaMult=5 → 150 m × 150 m  (sparse, longer multi-hop paths)
echo ""
echo "▶ SWEEP 4 / 4 – areaMult  (nNodes=${DEFAULT_NODES}, nFlows=${DEFAULT_FLOWS}, pktPerSec=${DEFAULT_PPS})"
for area in "${AREA_VALUES[@]}"; do
    for prot in "${ALGORITHMS[@]}"; do
        alpha="$(get_alpha)"
        run_sim "${prot}" "${alpha}" "${DEFAULT_NODES}" "${DEFAULT_FLOWS}" \
                "${DEFAULT_PPS}" "${area}"
    done
done

echo ""
echo "============================================================"
echo "  All ${TOTAL_RUNS} runs complete!"
echo "  Results written to: ${SIM_NAME}/"
echo "  End time : $(date)"
echo "============================================================"