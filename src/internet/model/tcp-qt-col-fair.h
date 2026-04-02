/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2024 Dumisa Ngwenya <dumisa@crocs.co.za; ngwenyad@sentech.co.za>
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Developed as part of PhD work on TCP Congestion Control.
 * Dumisa W. Ngwenya – University of Pretoria,
 * Department of Electrical, Electronic and Computer Engineering.
 * Adapted from TcpVegas (inherited from TcpNewReno).
 *
 * Paper reference:
 *   Ngwenya et al., "TCP Congestion Control Algorithm Using Queueing
 *   Theory-Based Optimality Equation", Electronics 2025, 14, 263.
 *   Section 4.3.2 – Practical Implementation (Algorithm 2, Figure 5).
 */

#ifndef TCP_QTCOLFAIR_H
#define TCP_QTCOLFAIR_H

#include "tcp-socket-base.h"             // needed for GetTxBuffer() in .cc
#include "ns3/sequence-number.h"
#include "ns3/tcp-congestion-ops.h"
#include "ns3/traced-value.h"

#include <cmath>

namespace ns3
{

class TcpSocketState;

/**
 * \ingroup tcp
 * \brief TcpQtColFair – practical (multi-scenario) implementation.
 *
 * Extends TcpQtCol with three mechanisms required for Scenarios 2 and 3:
 *
 * 1. Windowed minRTT with periodic probing  (Section 4.3.2)
 *    Unlike TcpQtCol which uses a lifetime baseRTT (Rmin never resets),
 *    TcpQtColFair uses a windowed minimum.  Every m_rttPropFilterLen
 *    seconds (default 10 s), m_rttProp is reset to Time::Max() and cwnd
 *    is reduced to 4 × MSS for m_probeRttDuration (≈ 1 × minRTT, set
 *    at probe entry).  This forces the network to drain and allows a
 *    fresh minRTT measurement.
 *
 * 2. Post-probe recovery  (m_usePriorInFlight flag, Algorithm 2)
 *    Immediately after probing, Lpred is set to 0.9 × priorCwnd rather
 *    than the full Equation 10 value.  This makes high-throughput flows
 *    back off temporarily, giving other flows room to grow → fairness.
 *
 * 3. Dynamic PropDelay handling  (UpdateRttProp, Scenario 2)
 *    UpdateRttProp() replaces m_rttProp whenever the current RTT is
 *    lower (or the filter has expired).  This lets the algorithm track
 *    a PropDelay decrease at runtime.  A PropDelay increase is handled
 *    by the 10 s probing cycle resetting the filter.
 *
 * Scenarios supported:
 *   Scenario 1 – Single-flow static   : use TcpQtCol (simpler)
 *   Scenario 2 – Single-flow non-static (varying BW / PropDelay)
 *   Scenario 3 – Multiple flows       (fairness, buffer sweep)
 *
 * Usage in simulation script:
 * \code
 *   Config::SetDefault("ns3::TcpL4Protocol::SocketType",
 *                      StringValue("ns3::TcpQtColFair"));
 *   Config::SetDefault("ns3::TcpQtColFair::RttTargetAlpha",
 *                      DoubleValue(1.2));
 * \endcode
 */
class TcpQtColFair : public TcpNewReno
{
  public:
    // ──────────────────────────────────────────────────────────────────── //
    //  ns-3 type registration
    // ──────────────────────────────────────────────────────────────────── //

    /**
     * Exposes two attributes:
     *   "RttTargetAlpha"   – α multiplier for Rtarget = α × minRTT (default 1.2)
     *   "RttWindowLength"  – minRTT filter window length (default 10 s)
     * and one trace source:
     *   "PredictedBytesInFlight" – Lpred in bytes, updated each RTT cycle
     */
    static TypeId GetTypeId();

    TcpQtColFair();
    TcpQtColFair(const TcpQtColFair& sock);
    ~TcpQtColFair() override;

    // ──────────────────────────────────────────────────────────────────── //
    //  TcpCongestionOps interface
    // ──────────────────────────────────────────────────────────────────── //

    std::string GetName() const override;

    /**
     * \brief Called on every ACK carrying a valid RTT sample.
     *
     * Updates the windowed minimum RTT (m_rttProp) and increments the
     * per-RTT sample counter used by IncreaseWindow.
     * Note: UpdateRttProp() is NOT called here; it is called from
     * IncreaseWindow() so the cwnd update and the minRTT update happen
     * in the same ACK-processing pass.
     */
    void PktsAcked(Ptr<TcpSocketState> tcb,
                   uint32_t            segmentsAcked,
                   const Time&         rtt) override;

    /**
     * \brief Called after every ACK; orchestrates the full per-RTT logic.
     *
     * Control flow (Algorithm 2, paper Figure 5):
     *
     *   1. Check if the minRTT filter window has expired → trigger probe.
     *   2. Call UpdateRttProp() to capture any new minimum RTT.
     *   3. If probe is active and has lasted ≥ probeRttDuration and the
     *      network has drained (inFlight ≤ 4×MSS), end probe and set the
     *      post-probe recovery flag (m_usePriorInFlight).
     *   4. If NOT probing and an RTT cycle has completed (Vegas gate),
     *      call ComputeCwnd() with enough RTT samples (>2).
     *   5. If cwnd < ssThresh and RTT < Rtarget, use TcpNewReno slow start.
     */
    void IncreaseWindow(Ptr<TcpSocketState> tcb,
                        uint32_t            segmentsAcked) override;

    Ptr<TcpCongestionOps> Fork() override;

    // ──────────────────────────────────────────────────────────────────── //
    //  Supporting methods
    // ──────────────────────────────────────────────────────────────────── //

    /**
     * \brief Update minRTT from the latest measured RTT.
     *
     * Called from IncreaseWindow() on every ACK.
     * Replaces m_rttProp with tcb->m_lastRtt when:
     *   (a) the new sample is lower than the current minimum, OR
     *   (b) the filter window has expired (m_rttPropExpired), OR
     *   (c) m_rttProp is zero or uninitialized (Time::Max).
     * This allows TcpQtColFair to track PropDelay decreases (Scenario 2).
     */
    void UpdateRttProp(Ptr<TcpSocketState> tcb);

    /**
     * \brief Diagnostic: compute sensitivity metrics between consecutive
     *        cwnd updates.  NOT called during normal operation.
     *
     * Computes three measures that characterise how the network responds
     * to cwnd changes — useful for offline debugging of the control loop.
     * All output goes to NS_LOG_DEBUG; enable with
     *   NS_LOG="TcpQtColFair=debug" ./ns3 run …
     *
     * measure1 = ΔL / Δ(W/R)   (in-flight sensitivity to rate change)
     * measure2 = ΔL / Δt       (in-flight rate of change)
     * measure3 = |R_cur − R_prev|  (RTT variation)
     */
    void MinRttChangeDetection(Ptr<TcpSocketState> tcb);

    // ──────────────────────────────────────────────────────────────────── //
    //  Traced value
    // ──────────────────────────────────────────────────────────────────── //

    /**
     * Predicted data-in-flight Lpred (bytes), computed each RTT cycle.
     * Connect a trace callback in your simulation script to log this.
     */
    TracedValue<uint32_t> m_predictedBytesInFlight{0};

  private:
    /**
     * \brief Core cwnd computation (Algorithm 2, paper Section 4.3.2).
     *
     * Implements the same Equations 10 and 12 as TcpQtCol, with two
     * additional cases:
     *
     *   (a) Post-probe recovery (m_usePriorInFlight == true):
     *       Lpred = 0.9 × priorCwnd / MSS
     *       This reduces Lpred below the Eq. 10 value so that
     *       high-throughput flows yield bandwidth to flows that were
     *       starved during the probe.  Flag is cleared after one use.
     *
     *   (b) Normal congestion avoidance:
     *       Lpred = max(L + W − ceil(W×R/Rt), MIN_CWND_PKTS)   [Eq. 10]
     *       Wnew  = max(W + ceil(Rmin×(Lpred−L)/R), MIN_CWND_PKTS) [Eq. 12]
     *
     * \return new cwnd in bytes.
     */
    uint32_t ComputeCwnd(Ptr<TcpSocketState> tcb);

    /**
     * \brief Attribute setter – called by the ns-3 attribute system.
     * \param alpha  α multiplier; must be > 1.  Paper uses 1.2 or 1.5.
     */
    void SetRttTargetAlpha(double alpha);

    // ──────────────────────────────────────────────────────────────────── //
    //  minRTT filter state  (maps to Algorithm 2 / Figure 5 members)
    // ──────────────────────────────────────────────────────────────────── //

    /** minRTT: windowed minimum over m_rttPropFilterLen.
     *  Reset to Time::Max() at the start of each probing phase.
     *  Paper notation: m_minRtt / Rmin. */
    Time m_rttProp{Time::Max()};

    /** True when Simulator::Now() > m_rttPropStamp + m_rttPropFilterLen.
     *  Triggers a new probing phase in IncreaseWindow(). */
    bool m_rttPropExpired{false};

    /** Duration of the minRTT filter window (default 10 s, paper Section 4.3.2).
     *  Exposed as attribute "RttWindowLength". */
    Time m_rttPropFilterLen{Seconds(10)};

    /** Timestamp of the last minRTT filter reset (probe start time). */
    Time m_rttPropStamp;

    /** Rtarget = m_rttTargetAlpha × m_rttProp.  Cached to avoid recomputing. */
    Time m_rttTarget;

    /** α multiplier: Rtarget = α × minRTT (default 1.2, paper Section 4.1).
     *  Exposed as attribute "RttTargetAlpha". */
    double m_rttTargetAlpha{1.2};

    // ──────────────────────────────────────────────────────────────────── //
    //  Probing phase state
    // ──────────────────────────────────────────────────────────────────── //

    /** Duration cwnd is held at MIN_CWND during a probe.
     *  Set to the current m_rttProp at probe entry so the probe lasts
     *  approximately one minRTT (paper: "200 ms" = 1 × minRTT for 20 ms link). */
    Time m_probeRttDuration{Seconds(0.2)};

    /** Simulation time when the current probing phase started. */
    Time m_probeRttPropStamp;

    /** Bytes in flight captured immediately before entering the probe.
     *  Used as priorCwnd in the post-probe Lpred calculation. */
    uint32_t m_priorInFlight{1024};

    /** True while cwnd is being held at MIN_CWND during a probe. */
    bool m_probeRtt{false};

    /** True for exactly one ComputeCwnd() call immediately after a probe ends.
     *  Causes Lpred = 0.9 × priorCwnd instead of Eq. 10 (fairness recovery). */
    bool m_usePriorInFlight{false};

    // ──────────────────────────────────────────────────────────────────── //
    //  Per-RTT cycle state  (shared with TcpQtCol logic)
    // ──────────────────────────────────────────────────────────────────── //

    /** Number of valid RTT samples collected in the current RTT window.
     *  cwnd is updated only when m_cntRtt > 2 (delayed-ACK guard). */
    uint32_t m_cntRtt{0};

    /** Right edge of the current RTT window (Vegas-style gate). */
    SequenceNumber32 m_begSndNxt;

    // ──────────────────────────────────────────────────────────────────── //
    //  State variables used only by MinRttChangeDetection() (diagnostic)
    // ──────────────────────────────────────────────────────────────────── //

    double m_prev_rtt{0.0};          //!< RTT at the previous measurement point
    double m_prev_pktsInFlight{0.0}; //!< In-flight packets at previous point
    double m_prev_cwndInPkts{0.0};   //!< cwnd (packets) at previous point
    double m_prev_time{0.0};         //!< Simulation time at previous point

    // ──────────────────────────────────────────────────────────────────── //
    //  Unused / reserved members (kept for ABI stability)
    // ──────────────────────────────────────────────────────────────────── //

    /** Counter for detecting RTT overshoot events.  Currently unused;
     *  reserved for a future dynamic-delay detection path. */
    uint32_t m_rttOvershootCnt{0};

    /** Timestamp of the last cwnd change.  Currently unused. */
    Time m_cwndChangeStamp{0};

    /** Flag set when a minRTT change has been confirmed.  Currently unused. */
    bool m_minRttChanged{false};
};

} // namespace ns3

#endif /* TCP_QTCOLFAIR_H */