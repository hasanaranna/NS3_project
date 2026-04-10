#!/usr/bin/env bash
# =============================================================================
# run-all-sweeps.sh
#
# Full parameter sweep for both wireless scenarios.
# Runs 80 simulations in total (two scenarios × two algorithms × 20 runs each).
#
# Design:
#   - One-at-a-time sweep: vary one parameter across 5 values, hold the
#     remaining 3 at their defaults.  This gives clean, interpretable graphs:
#     one curve per algorithm per figure.
#   - Same RNG seed (1) for all runs of the same parameter value so that
#     all algorithms see identical node placements and mobility patterns.
#     This is essential for fair comparison.
#   - Every run writes stdout + stderr to a log file.
#     After the sweep, inspect logs/ for any error messages.
#   - Skips a run if its flowmon.xml already exists, so the script can be
#     safely re-run after a crash without repeating finished work.
#
# Default parameter values (held fixed when another parameter is swept):
#   802.15.4:  nNodes=40  nFlows=20  pktPerSec=200  areaMult=3
#   802.11:    nNodes=40  nFlows=20  pktPerSec=200  nodeSpeed=15
#
# Usage:
#   chmod +x run-all-sweeps.sh
#   ./run-all-sweeps.sh                        # all 80 runs
#   ./run-all-sweeps.sh 802154                 # only 802.15.4 scenario
#   ./run-all-sweeps.sh 80211                  # only 802.11 scenario
#   ./run-all-sweeps.sh 802154 TcpQtColFair    # one scenario, one algorithm
#
# Time estimate (per run, wall-clock):
#   802.15.4, nNodes=40,  simDuration=100: ~3–6 min
#   802.15.4, nNodes=100, simDuration=100: ~10–15 min
#   802.11,   nNodes=40,  simDuration=100: ~2–4 min
#   802.11,   nNodes=100, simDuration=100: ~8–12 min
#   Total for all 80 runs: approximately 6–10 hours.
#   Run overnight or use GNU parallel (see bottom of this file).
#
# =============================================================================

set -euo pipefail   # exit on error, undefined variable, or pipe failure

# ── Configuration ─────────────────────────────────────────────────────────────

NS3_ROOT="."                   # ns-3 root (run from here)
RESULTS_154="../results/802154" # --sim_name for 802.15.4 runs
RESULTS_11="../results/80211"   # --sim_name for 802.11  runs
LOGS_DIR="./logs"              # all stdout/stderr logs go here
SIM_DURATION=100               # seconds of traffic (same for all runs)
SEED=1                         # RNG seed (fixed for reproducibility)

# Algorithms to test
ALGOS=("TcpCubic" "TcpBbr" "TcpQtCol" "TcpQtColFair")

# Default parameter values
DEFAULT_NODES=40
DEFAULT_FLOWS=20
DEFAULT_PPS=200
DEFAULT_AREA=3       # 802.15.4 only
DEFAULT_SPEED=15     # 802.11 only

# Sweep values (5 per parameter, including the default)
NODES_SWEEP=(20 40 60 80 100)
FLOWS_SWEEP=(10 20 30 40 50)
PPS_SWEEP=(100 200 300 400 500)
AREA_SWEEP=(1 2 3 4 5)            # 802.15.4 only
SPEED_SWEEP=(5 10 15 20 25)       # 802.11 only (m/s)

# rttTargetAlpha for QtCol variants (must match what was used in verification)
ALPHA_QTCOL=1.2
ALPHA_QTCOLFAIR=1.2

# Filter arguments (optional – default to running everything)
SCENARIO_FILTER="${1:-all}"    # "802154", "80211", or "all"
ALGO_FILTER="${2:-all}"        # algorithm name or "all"

# ── Helpers ───────────────────────────────────────────────────────────────────

mkdir -p "$LOGS_DIR"

# Counters for progress reporting
TOTAL_RUNS=0
COMPLETED=0
SKIPPED=0
FAILED=0

# run_sim SCRIPT ARGS...
# Executes one simulation run.  Skips if flowmon.xml already exists.
# Logs all output; increments counters.
run_sim() {
    local script="$1"
    shift
    local args=("$@")

    # Build the expected flowmon.xml path from the arguments so we can
    # check if this run already completed.
    local sim_name=""
    local proto=""
    local alpha=""
    local nodes=""
    local flows=""
    local pps=""
    local area=""
    local speed=""

    for arg in "${args[@]}"; do
        case "$arg" in
            --sim_name=*)     sim_name="${arg#--sim_name=}" ;;
            --transport_prot=*) proto="${arg#--transport_prot=}" ;;
            --rttTargetAlpha=*) alpha="${arg#--rttTargetAlpha=}" ;;
            --nNodes=*)        nodes="${arg#--nNodes=}" ;;
            --nFlows=*)        flows="${arg#--nFlows=}" ;;
            --pktPerSec=*)     pps="${arg#--pktPerSec=}" ;;
            --areaMult=*)      area="${arg#--areaMult=}" ;;
            --nodeSpeed=*)     speed="${arg#--nodeSpeed=}" ;;
        esac
    done

    # Build protoLabel (mirrors logic in both .cc files)
    local protoLabel="$proto"
    if [[ "$proto" == "TcpQtCol" || "$proto" == "TcpQtColFair" ]]; then
        # Format: TcpQtCol_1.2minRTT
        local int_part="${alpha%.*}"
        local frac_part="${alpha#*.}"
        protoLabel="${proto}_${int_part}.${frac_part}minRTT"
    fi

    # Build expected output directory
    local expected_dir
    if [[ -n "$area" ]]; then
        # 802.15.4 path: sim_name/proto/Nnodes/Fflows/Ppps/AxTx/
        expected_dir="${sim_name}/${protoLabel}/${nodes}nodes/${flows}flows/${pps}pps/${area}xTx"
    else
        # 802.11 path: sim_name/proto/Nnodes/Fflows/Ppps/Sms/
        local speed_int="${speed%.*}"   # strip decimal (15.0 → 15)
        expected_dir="${sim_name}/${protoLabel}/${nodes}nodes/${flows}flows/${pps}pps/${speed_int}ms"
    fi

    local flowmon_path="${expected_dir}/flowmon.xml"
    local log_tag="${script}_${protoLabel}_n${nodes}_f${flows}_p${pps}"
    if [[ -n "$area" ]]; then
        log_tag+="_a${area}"
    else
        log_tag+="_s${speed%.*}"
    fi
    local log_file="${LOGS_DIR}/${log_tag}.log"

    TOTAL_RUNS=$((TOTAL_RUNS + 1))

    # Skip if already done
    if [[ -f "$flowmon_path" ]]; then
        echo "  [SKIP] Already done: $flowmon_path"
        SKIPPED=$((SKIPPED + 1))
        return 0
    fi

    echo "  [RUN ] $protoLabel  n=${nodes} f=${flows} p=${pps} ${area:+area=$area }${speed:+speed=$speed}"
    echo "         Log: $log_file"

    # Run the simulation, capturing all output
    if "${NS3_ROOT}/ns3" run "$script ${args[*]}" > "$log_file" 2>&1; then
        # Verify the flowmon.xml was actually created
        if [[ -f "$flowmon_path" ]]; then
            echo "  [OK  ] $flowmon_path"
            COMPLETED=$((COMPLETED + 1))
        else
            echo "  [WARN] Run completed but flowmon.xml not found at:"
            echo "         $flowmon_path"
            echo "         Check $log_file for the actual output path."
            FAILED=$((FAILED + 1))
        fi
    else
        echo "  [FAIL] Exit code $?  See: $log_file"
        echo "         Last 5 lines of log:"
        tail -5 "$log_file" | sed 's/^/           /'
        FAILED=$((FAILED + 1))
        # Do NOT exit — continue with remaining runs
    fi
}

# should_run SCENARIO ALGO
# Returns 0 (true) if this scenario/algo combination should run given filters
should_run() {
    local scenario="$1"
    local algo="$2"
    if [[ "$SCENARIO_FILTER" != "all" && "$SCENARIO_FILTER" != "$scenario" ]]; then
        return 1
    fi
    if [[ "$ALGO_FILTER" != "all" && "$ALGO_FILTER" != "$algo" ]]; then
        return 1
    fi
    return 0
}

# alpha_for ALGO
# Returns the rttTargetAlpha string for an algorithm
alpha_for() {
    case "$1" in
        TcpQtCol)     echo "$ALPHA_QTCOL" ;;
        TcpQtColFair) echo "$ALPHA_QTCOLFAIR" ;;
        *)            echo "1.2" ;;   # unused for Cubic/BBR but required by arg parser
    esac
}

# ── Sweep functions ───────────────────────────────────────────────────────────

# run_154 ALGO NODES FLOWS PPS AREA
# Runs one 802.15.4 simulation.
run_154() {
    local algo="$1" nodes="$2" flows="$3" pps="$4" area="$5"
    local alpha; alpha=$(alpha_for "$algo")
    run_sim "sim-802154-static" \
        "--transport_prot=${algo}" \
        "--rttTargetAlpha=${alpha}" \
        "--nNodes=${nodes}" \
        "--nFlows=${flows}" \
        "--pktPerSec=${pps}" \
        "--areaMult=${area}" \
        "--simDuration=${SIM_DURATION}" \
        "--seed=${SEED}" \
        "--sim_name=${RESULTS_154}"
}

# run_11 ALGO NODES FLOWS PPS SPEED
# Runs one 802.11 simulation.
run_11() {
    local algo="$1" nodes="$2" flows="$3" pps="$4" speed="$5"
    local alpha; alpha=$(alpha_for "$algo")
    run_sim "sim-80211-mobile" \
        "--transport_prot=${algo}" \
        "--rttTargetAlpha=${alpha}" \
        "--nNodes=${nodes}" \
        "--nFlows=${flows}" \
        "--pktPerSec=${pps}" \
        "--nodeSpeed=${speed}" \
        "--simDuration=${SIM_DURATION}" \
        "--seed=${SEED}" \
        "--sim_name=${RESULTS_11}"
}

# ── Print sweep plan ──────────────────────────────────────────────────────────

echo "============================================================"
echo " WIRELESS SIMULATION SWEEP"
echo "============================================================"
echo " Scenario filter : $SCENARIO_FILTER"
echo " Algorithm filter: $ALGO_FILTER"
echo " Results 802.15.4: $RESULTS_154"
echo " Results 802.11  : $RESULTS_11"
echo " Logs            : $LOGS_DIR"
echo " simDuration     : ${SIM_DURATION}s"
echo " Seed            : $SEED"
echo "============================================================"
echo ""

# ── 802.15.4 SWEEP ───────────────────────────────────────────────────────────

if [[ "$SCENARIO_FILTER" == "all" || "$SCENARIO_FILTER" == "802154" ]]; then
    echo "────────────────────────────────────────────────────────────"
    echo " 802.15.4 STATIC — Sweep 1/4: varying nNodes"
    echo " (nFlows=$DEFAULT_FLOWS  pktPerSec=$DEFAULT_PPS  areaMult=$DEFAULT_AREA)"
    echo "────────────────────────────────────────────────────────────"
    for ALGO in "${ALGOS[@]}"; do
        if ! should_run "802154" "$ALGO"; then continue; fi
        for N in "${NODES_SWEEP[@]}"; do
            run_154 "$ALGO" "$N" "$DEFAULT_FLOWS" "$DEFAULT_PPS" "$DEFAULT_AREA"
        done
    done

    echo ""
    echo "────────────────────────────────────────────────────────────"
    echo " 802.15.4 STATIC — Sweep 2/4: varying nFlows"
    echo " (nNodes=$DEFAULT_NODES  pktPerSec=$DEFAULT_PPS  areaMult=$DEFAULT_AREA)"
    echo "────────────────────────────────────────────────────────────"
    for ALGO in "${ALGOS[@]}"; do
        if ! should_run "802154" "$ALGO"; then continue; fi
        for F in "${FLOWS_SWEEP[@]}"; do
            # Skip the default combination (already run in sweep 1)
            [[ "$F" -eq "$DEFAULT_FLOWS" ]] && continue
            run_154 "$ALGO" "$DEFAULT_NODES" "$F" "$DEFAULT_PPS" "$DEFAULT_AREA"
        done
    done

    echo ""
    echo "────────────────────────────────────────────────────────────"
    echo " 802.15.4 STATIC — Sweep 3/4: varying pktPerSec"
    echo " (nNodes=$DEFAULT_NODES  nFlows=$DEFAULT_FLOWS  areaMult=$DEFAULT_AREA)"
    echo "────────────────────────────────────────────────────────────"
    for ALGO in "${ALGOS[@]}"; do
        if ! should_run "802154" "$ALGO"; then continue; fi
        for P in "${PPS_SWEEP[@]}"; do
            [[ "$P" -eq "$DEFAULT_PPS" ]] && continue
            run_154 "$ALGO" "$DEFAULT_NODES" "$DEFAULT_FLOWS" "$P" "$DEFAULT_AREA"
        done
    done

    echo ""
    echo "────────────────────────────────────────────────────────────"
    echo " 802.15.4 STATIC — Sweep 4/4: varying areaMult"
    echo " (nNodes=$DEFAULT_NODES  nFlows=$DEFAULT_FLOWS  pktPerSec=$DEFAULT_PPS)"
    echo "────────────────────────────────────────────────────────────"
    for ALGO in "${ALGOS[@]}"; do
        if ! should_run "802154" "$ALGO"; then continue; fi
        for A in "${AREA_SWEEP[@]}"; do
            [[ "$A" -eq "$DEFAULT_AREA" ]] && continue
            run_154 "$ALGO" "$DEFAULT_NODES" "$DEFAULT_FLOWS" "$DEFAULT_PPS" "$A"
        done
    done
fi

# ── 802.11 SWEEP ─────────────────────────────────────────────────────────────

if [[ "$SCENARIO_FILTER" == "all" || "$SCENARIO_FILTER" == "80211" ]]; then
    echo ""
    echo "────────────────────────────────────────────────────────────"
    echo " 802.11 MOBILE — Sweep 1/4: varying nNodes"
    echo " (nFlows=$DEFAULT_FLOWS  pktPerSec=$DEFAULT_PPS  nodeSpeed=$DEFAULT_SPEED)"
    echo "────────────────────────────────────────────────────────────"
    for ALGO in "${ALGOS[@]}"; do
        if ! should_run "80211" "$ALGO"; then continue; fi
        for N in "${NODES_SWEEP[@]}"; do
            run_11 "$ALGO" "$N" "$DEFAULT_FLOWS" "$DEFAULT_PPS" "$DEFAULT_SPEED"
        done
    done

    echo ""
    echo "────────────────────────────────────────────────────────────"
    echo " 802.11 MOBILE — Sweep 2/4: varying nFlows"
    echo " (nNodes=$DEFAULT_NODES  pktPerSec=$DEFAULT_PPS  nodeSpeed=$DEFAULT_SPEED)"
    echo "────────────────────────────────────────────────────────────"
    for ALGO in "${ALGOS[@]}"; do
        if ! should_run "80211" "$ALGO"; then continue; fi
        for F in "${FLOWS_SWEEP[@]}"; do
            [[ "$F" -eq "$DEFAULT_FLOWS" ]] && continue
            run_11 "$ALGO" "$DEFAULT_NODES" "$F" "$DEFAULT_PPS" "$DEFAULT_SPEED"
        done
    done

    echo ""
    echo "────────────────────────────────────────────────────────────"
    echo " 802.11 MOBILE — Sweep 3/4: varying pktPerSec"
    echo " (nNodes=$DEFAULT_NODES  nFlows=$DEFAULT_FLOWS  nodeSpeed=$DEFAULT_SPEED)"
    echo "────────────────────────────────────────────────────────────"
    for ALGO in "${ALGOS[@]}"; do
        if ! should_run "80211" "$ALGO"; then continue; fi
        for P in "${PPS_SWEEP[@]}"; do
            [[ "$P" -eq "$DEFAULT_PPS" ]] && continue
            run_11 "$ALGO" "$DEFAULT_NODES" "$DEFAULT_FLOWS" "$P" "$DEFAULT_SPEED"
        done
    done

    echo ""
    echo "────────────────────────────────────────────────────────────"
    echo " 802.11 MOBILE — Sweep 4/4: varying nodeSpeed"
    echo " (nNodes=$DEFAULT_NODES  nFlows=$DEFAULT_FLOWS  pktPerSec=$DEFAULT_PPS)"
    echo "────────────────────────────────────────────────────────────"
    for ALGO in "${ALGOS[@]}"; do
        if ! should_run "80211" "$ALGO"; then continue; fi
        for S in "${SPEED_SWEEP[@]}"; do
            [[ "$S" -eq "$DEFAULT_SPEED" ]] && continue
            run_11 "$ALGO" "$DEFAULT_NODES" "$DEFAULT_FLOWS" "$DEFAULT_PPS" "$S"
        done
    done
fi

# ── Final summary ─────────────────────────────────────────────────────────────

echo ""
echo "============================================================"
echo " SWEEP COMPLETE"
echo "============================================================"
echo " Total runs attempted : $TOTAL_RUNS"
echo " Completed (new)      : $COMPLETED"
echo " Skipped (existing)   : $SKIPPED"
echo " Failed               : $FAILED"
echo ""
if [[ "$FAILED" -gt 0 ]]; then
    echo " Failed run logs:"
    grep -l "Exit code\|FATAL\|Error" "$LOGS_DIR"/*.log 2>/dev/null \
        | sed 's/^/   /' || echo "   (none found by grep)"
fi
echo ""
echo " Results:"
echo "   802.15.4 → $RESULTS_154"
echo "   802.11   → $RESULTS_11"
echo ""
echo " Next step: python3 parse_results.py"
echo "============================================================"

# =============================================================================
# HOW TO RUN IN PARALLEL (optional, for faster completion)
#
# GNU parallel runs multiple ns-3 simulations simultaneously.
# Be careful: each simulation uses ~1 CPU core and ~500 MB RAM.
# With 8 cores you can run 8 simulations in parallel.
#
# Install:  sudo apt install parallel
#
# Usage:    Modify this script to print commands instead of executing them,
#           then pipe to parallel:
#
#   ./run-all-sweeps.sh --dry-run | parallel -j 8
#
# To add dry-run support, set DRY_RUN=1 and replace the ns3 run call:
#
#   if [[ "${DRY_RUN:-0}" == "1" ]]; then
#       echo "${NS3_ROOT}/ns3 run \"$script ${args[*]}\" > \"$log_file\" 2>&1"
#   else
#       "${NS3_ROOT}/ns3" run "$script ${args[*]}" > "$log_file" 2>&1
#   fi
# =============================================================================