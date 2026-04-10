#!/usr/bin/env bash
# =============================================================================
# run_80211.sh – Parameter sweep runner for sim-80211-mobile
#
# Sweeps (one parameter varied at a time, others at their defaults):
#   nNodes    : 20, 40, 60, 80, 100   (fixed: nFlows=10,  pps=200, speed=15)
#   nFlows    : 10, 20, 30, 40, 50    (fixed: nNodes=100, pps=200, speed=15)
#   pktPerSec : 100, 200, 300, 400, 500 (fixed: nNodes=40, nFlows=20, speed=15)
#   nodeSpeed : 5, 10, 15, 20, 25 m/s  (fixed: nNodes=40, nFlows=20, pps=200)
#
# Algorithms compared per run: TcpCubic  |  TcpBbr  |  TcpQtColFair (α=1.2)
#
# Default values follow the paper comments in sim-80211-mobile.cc (Section 5.3):
#   nNodes=40, nFlows=20, pktPerSec=200, nodeSpeed=15 m/s, simDuration=100 s
#
# Constraint: nFlows ≤ nNodes/2  →  nNodes sweep uses nFlows=10 (safe for
# the smallest case nNodes=20).  nFlows sweep uses nNodes=100 so all 5 values
# (up to nFlows=50) satisfy the constraint.
#
# Usage:
#   chmod +x run_80211.sh
#   ./run_80211.sh            # from the ns-3 root directory (where ./ns3 lives)
# =============================================================================

set -euo pipefail

# ── Configuration ─────────────────────────────────────────────────────────────
NS3_BIN="../ns3"
SCRIPT="sim-80211-mobile"
SIM_NAME="../results/80211_final"
SIM_DURATION=100
SEED=1

# Transport protocols to compare
ALGORITHMS=("TcpCubic" "TcpBbr" "TcpQtColFair")

# Alpha value for each protocol (1.2 used for all; ignored by Cubic/Bbr)
# Defined as a plain function to avoid requiring bash 4 associative arrays.
get_alpha() {
    # All protocols use α=1.2; only TcpQtCol/TcpQtColFair actually read it.
    echo "1.2"
}

# Default fixed values (used when a parameter is NOT being swept)
DEFAULT_NODES=40
DEFAULT_FLOWS=20
DEFAULT_PPS=200
DEFAULT_SPEED=15

# Sweep ranges
NODES_VALUES=(20 40 60 80 100)
FLOWS_VALUES=(10 20 30 40 50)
PPS_VALUES=(100 200 300 400 500)
SPEED_VALUES=(5 10 15 20 25)

# ── Counters ──────────────────────────────────────────────────────────────────
TOTAL_RUNS=$(( ${#ALGORITHMS[@]} * (
    ${#NODES_VALUES[@]} +
    ${#FLOWS_VALUES[@]} +
    ${#PPS_VALUES[@]}   +
    ${#SPEED_VALUES[@]}
) ))
RUN_IDX=0

# ── Helper: run one simulation ────────────────────────────────────────────────
run_sim() {
    local prot="$1"
    local alpha="$2"
    local nodes="$3"
    local flows="$4"
    local pps="$5"
    local speed="$6"

    RUN_IDX=$(( RUN_IDX + 1 ))
    echo ""
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    echo "  Run ${RUN_IDX}/${TOTAL_RUNS}"
    echo "  prot=${prot}  α=${alpha}  nNodes=${nodes}  nFlows=${flows}"
    echo "  pktPerSec=${pps}  nodeSpeed=${speed}m/s"
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"

    ${NS3_BIN} run "${SCRIPT} \
        --transport_prot=${prot} \
        --rttTargetAlpha=${alpha} \
        --nNodes=${nodes} \
        --nFlows=${flows} \
        --pktPerSec=${pps} \
        --nodeSpeed=${speed} \
        --simDuration=${SIM_DURATION} \
        --seed=${SEED} \
        --sim_name=${SIM_NAME}"
}

# ── Ensure ns3 binary exists ──────────────────────────────────────────────────
if [[ ! -f "${NS3_BIN}" ]]; then
    echo "ERROR: '${NS3_BIN}' not found. Run this script from the ns-3 root directory."
    exit 1
fi

echo "============================================================"
echo "  sim-80211-mobile  parameter sweep"
echo "  Total runs : ${TOTAL_RUNS}"
echo "  Output dir : ${SIM_NAME}"
echo "  Start time : $(date)"
echo "============================================================"

# ── Sweep 1: nNodes (nFlows=10, safe for all nNodes ≥ 20) ────────────────────
echo ""
echo "▶ SWEEP 1 / 4 – nNodes  (nFlows=${DEFAULT_FLOWS%}  →  fixed at 10)"
echo "  Reason: nFlows must be ≤ nNodes/2. With nNodes=20, max nFlows=10."
for nodes in "${NODES_VALUES[@]}"; do
    for prot in "${ALGORITHMS[@]}"; do
        alpha="$(get_alpha)"
        # Use nFlows=10 (safe for the smallest nNodes=20)
        run_sim "${prot}" "${alpha}" "${nodes}" 10 "${DEFAULT_PPS}" "${DEFAULT_SPEED}"
    done
done

# ── Sweep 2: nFlows (nNodes=100, allows up to nFlows=50) ─────────────────────
echo ""
echo "▶ SWEEP 2 / 4 – nFlows  (nNodes=100)"
echo "  Reason: nFlows up to 50 requires nNodes ≥ 100."
for flows in "${FLOWS_VALUES[@]}"; do
    for prot in "${ALGORITHMS[@]}"; do
        alpha="$(get_alpha)"
        run_sim "${prot}" "${alpha}" 100 "${flows}" "${DEFAULT_PPS}" "${DEFAULT_SPEED}"
    done
done

# ── Sweep 3: pktPerSec ────────────────────────────────────────────────────────
echo ""
echo "▶ SWEEP 3 / 4 – pktPerSec  (nNodes=${DEFAULT_NODES}, nFlows=${DEFAULT_FLOWS})"
for pps in "${PPS_VALUES[@]}"; do
    for prot in "${ALGORITHMS[@]}"; do
        alpha="$(get_alpha)"
        run_sim "${prot}" "${alpha}" "${DEFAULT_NODES}" "${DEFAULT_FLOWS}" \
                "${pps}" "${DEFAULT_SPEED}"
    done
done

# ── Sweep 4: nodeSpeed ────────────────────────────────────────────────────────
echo ""
echo "▶ SWEEP 4 / 4 – nodeSpeed  (nNodes=${DEFAULT_NODES}, nFlows=${DEFAULT_FLOWS})"
for speed in "${SPEED_VALUES[@]}"; do
    for prot in "${ALGORITHMS[@]}"; do
        alpha="$(get_alpha)"
        run_sim "${prot}" "${alpha}" "${DEFAULT_NODES}" "${DEFAULT_FLOWS}" \
                "${DEFAULT_PPS}" "${speed}"
    done
done

echo ""
echo "============================================================"
echo "  All ${TOTAL_RUNS} runs complete!"
echo "  Results written to: ${SIM_NAME}/"
echo "  End time : $(date)"
echo "============================================================"