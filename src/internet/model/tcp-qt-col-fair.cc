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

#include "tcp-qt-col-fair.h"

#include "ns3/log.h"
#include "ns3/simulator.h"
#include "ns3/tcp-socket-state.h"

#include <algorithm> // std::min, std::max
#include <cmath>     // std::ceil, std::abs

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("TcpQtColFair");
NS_OBJECT_ENSURE_REGISTERED(TcpQtColFair);

// Minimum cwnd in packets – used in all clamping operations.
// Paper Algorithm 2: m_minCwndAllowed = 4.
static constexpr uint32_t MIN_CWND_PKTS = 4;

// ========================================================================= //
//  Type registration
// ========================================================================= //

TypeId
TcpQtColFair::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::TcpQtColFair")
            .SetParent<TcpNewReno>()
            .AddConstructor<TcpQtColFair>()
            .SetGroupName("Internet")
            // α controls Rtarget = α × minRTT.
            // Paper uses α=1.2 (stable) or α=1.5 (higher queuing).
            // Must be > 1; ns-3 convention is PascalCase attribute names.
            .AddAttribute("RttTargetAlpha",
                          "Multiplier α for Rtarget = α × minRTT  (must be > 1).",
                          DoubleValue(1.2),
                          MakeDoubleAccessor(&TcpQtColFair::SetRttTargetAlpha),
                          MakeDoubleChecker<double>(1.0))
            // minRTT filter window: minRTT is refreshed every this many seconds
            // via a probe phase.  Paper Section 4.3.2: default 10 s.
            .AddAttribute("RttWindowLength",
                          "Duration of the minRTT filter window (probe interval).",
                          TimeValue(Seconds(10)),
                          MakeTimeAccessor(&TcpQtColFair::m_rttPropFilterLen),
                          MakeTimeChecker())
            // Expose Lpred for offline trace analysis.
            .AddTraceSource(
                "PredictedBytesInFlight",
                "Predicted data-in-flight Lpred (bytes), computed each RTT cycle "
                "(paper Eq. 10 / Algorithm 2).",
                MakeTraceSourceAccessor(&TcpQtColFair::m_predictedBytesInFlight),
                "ns3::TracedValueCallback::Uint32");
    return tid;
}

// ========================================================================= //
//  Constructors / Destructor
// ========================================================================= //

TcpQtColFair::TcpQtColFair()
    : TcpNewReno()
{
    NS_LOG_FUNCTION(this);
}

TcpQtColFair::TcpQtColFair(const TcpQtColFair& sock)
    : TcpNewReno(sock),
      m_rttProp(sock.m_rttProp),
      m_rttPropExpired(sock.m_rttPropExpired),
      m_rttPropFilterLen(sock.m_rttPropFilterLen),
      m_rttPropStamp(sock.m_rttPropStamp),
      m_rttTarget(sock.m_rttTarget),
      m_rttTargetAlpha(sock.m_rttTargetAlpha),
      m_probeRttDuration(sock.m_probeRttDuration),
      m_probeRttPropStamp(sock.m_probeRttPropStamp),
      m_priorInFlight(sock.m_priorInFlight),
      m_cntRtt(sock.m_cntRtt)
{
    NS_LOG_FUNCTION(this);
    // m_begSndNxt is intentionally reset to 0 for the new socket so that
    // IncreaseWindow() triggers a cwnd update on the very first RTT cycle.
}

TcpQtColFair::~TcpQtColFair()
{
    NS_LOG_FUNCTION(this);
}

// ========================================================================= //
//  Attribute setter
// ========================================================================= //

void
TcpQtColFair::SetRttTargetAlpha(double alpha)
{
    m_rttTargetAlpha = alpha;
}

// ========================================================================= //
//  PktsAcked – per-ACK minRTT tracking
// ========================================================================= //

void
TcpQtColFair::PktsAcked(Ptr<TcpSocketState> tcb,
                         uint32_t            segmentsAcked,
                         const Time&         rtt)
{
    NS_LOG_FUNCTION(this << tcb << segmentsAcked << rtt);

    // Delayed ACKs can produce rtt == 0; ignore those samples.
    if (rtt.IsZero())
    {
        return;
    }

    // Update the windowed minimum RTT.
    // Unlike TcpQtCol (which uses a lifetime baseRTT), TcpQtColFair
    // resets m_rttProp periodically via the probing mechanism, so this
    // running minimum is only over the current filter window.
    m_rttProp   = std::min(m_rttProp, rtt);
    m_rttTarget = m_rttTargetAlpha * m_rttProp;

    NS_LOG_DEBUG("minRTT=" << m_rttProp.GetSeconds()
                 << " Rtarget=" << m_rttTarget.GetSeconds());

    // Count valid samples per RTT window.  Used as a delayed-ACK guard
    // in IncreaseWindow(): cwnd is updated only when m_cntRtt > 2.
    ++m_cntRtt;
}

// ========================================================================= //
//  UpdateRttProp – minRTT refresh from IncreaseWindow
// ========================================================================= //

void
TcpQtColFair::UpdateRttProp(Ptr<TcpSocketState> tcb)
{
    NS_LOG_FUNCTION(this << tcb);

    // Replace m_rttProp if the new RTT sample is lower, or if the filter
    // has expired (m_rttPropExpired), or if m_rttProp is still unset.
    // This is what allows TcpQtColFair to respond to PropDelay decreases
    // in Scenario 2 (non-static) without waiting for the next probe cycle.
    bool shouldUpdate = tcb->m_lastRtt >= Seconds(0) &&
                        (tcb->m_lastRtt < m_rttProp ||
                         m_rttPropExpired              ||
                         m_rttProp == Seconds(0)       ||
                         m_rttProp == Time::Max());

    if (shouldUpdate)
    {
        m_rttProp   = tcb->m_lastRtt.Get();
        m_rttTarget = m_rttTargetAlpha * m_rttProp;
        // NOTE: m_rttPropStamp is intentionally NOT reset here.
        // The stamp is only reset when a full probing cycle begins
        // (inside IncreaseWindow), so the 10-s filter clock continues
        // ticking even when UpdateRttProp refreshes the value early.
    }
}

// ========================================================================= //
//  MinRttChangeDetection – diagnostic only, not called in normal operation
// ========================================================================= //

void
TcpQtColFair::MinRttChangeDetection(Ptr<TcpSocketState> tcb)
{
    NS_LOG_FUNCTION(this << tcb);

    // Snapshot current state
    double cur_rtt          = tcb->m_lastRtt.Get().GetSeconds();
    double cur_cwndInPkts   = static_cast<double>(tcb->m_cWnd) / tcb->m_segmentSize;
    double cur_pktsInFlight = static_cast<double>(tcb->m_bytesInFlight) / tcb->m_segmentSize;
    double cur_time         = Simulator::Now().GetSeconds();

    // ── measure1: in-flight sensitivity to sending rate (W/R) ────────── //
    // Approximates how tightly the network queue tracks the rate change.
    // A value near 1 means the queue is absorbing rate changes perfectly.
    double dRate = cur_cwndInPkts / cur_rtt - m_prev_cwndInPkts / m_prev_rtt;
    double dFlight = cur_pktsInFlight - m_prev_pktsInFlight;

    double measure1;
    if (dRate != 0.0)
        measure1 = dFlight / dRate;
    else if (dFlight == 0.0)
        measure1 = 1.0;           // both zero: steady state
    else
        measure1 = dFlight / dRate; // dRate==0, dFlight!=0: degenerate

    // ── measure2: rate of change of in-flight data over time ─────────── //
    double measure2 = (cur_time - m_prev_time > 0)
                          ? dFlight / (cur_time - m_prev_time)
                          : 1111.0; // sentinel for zero time delta

    // ── measure3: absolute RTT change ────────────────────────────────── //
    double measure3 = std::abs(cur_rtt - m_prev_rtt);

    NS_LOG_DEBUG("t=" << cur_time
                 << " measure1=" << measure1
                 << " measure2=" << measure2
                 << " measure3=" << measure3
                 << " cur_rtt=" << cur_rtt
                 << " minRTT=" << m_rttProp.GetSeconds()
                 << " Rtarget=" << m_rttTarget.GetSeconds()
                 << " cur_L=" << cur_pktsInFlight
                 << " prev_L=" << m_prev_pktsInFlight);

    // Update previous-cycle snapshots
    m_prev_cwndInPkts   = cur_cwndInPkts;
    m_prev_rtt          = cur_rtt;
    m_prev_pktsInFlight = cur_pktsInFlight;
    m_prev_time         = cur_time;
}

// ========================================================================= //
//  IncreaseWindow – main control loop (Algorithm 2)
// ========================================================================= //

void
TcpQtColFair::IncreaseWindow(Ptr<TcpSocketState> tcb, uint32_t segmentsAcked)
{
    NS_LOG_FUNCTION(this << tcb << segmentsAcked);

    // ------------------------------------------------------------------ //
    //  Step 1 – Check if the minRTT filter window has expired
    //
    //  Every m_rttPropFilterLen seconds (default 10 s) we enter a probe
    //  phase: cwnd is pinned to MIN_CWND packets for approximately one
    //  minRTT so the network drains and we can measure the true propagation
    //  delay without queueing contributions.
    //  Paper Section 4.3.2: "Every 10 s, cwnd is reduced to four packets
    //  for 200 ms to probe for the current minRTT."
    // ------------------------------------------------------------------ //
    m_rttPropExpired = (Simulator::Now() > m_rttPropStamp + m_rttPropFilterLen);

    if (m_rttPropExpired && !m_probeRtt)
    {
        m_probeRtt = true;

        // Record when the probe started (used to time the probe duration).
        m_probeRttPropStamp = Simulator::Now();

        // Save current in-flight so ComputeCwnd() can use it for the
        // post-probe Lpred recovery (0.9 × priorCwnd, Algorithm 2).
        m_priorInFlight = tcb->m_bytesInFlight;

        // Pin cwnd to MIN_CWND so the pipe drains and the true minRTT
        // can be observed in subsequent ACKs.
        tcb->m_cWnd = MIN_CWND_PKTS * tcb->m_segmentSize;

        // Set probe duration ≈ current minRTT (one round-trip).
        m_probeRttDuration = m_rttProp;

        // Reset the minRTT filter so fresh samples accumulate.
        m_rttProp      = Time::Max();
        m_rttPropStamp = Simulator::Now();

        NS_LOG_DEBUG("Probe started at t=" << Simulator::Now().GetSeconds()
                     << "  priorInFlight=" << m_priorInFlight / tcb->m_segmentSize
                     << " pkts  duration=" << m_probeRttDuration.GetSeconds() << " s");
    }

    // ------------------------------------------------------------------ //
    //  Step 2 – Refresh minRTT from the latest ACK
    //
    //  UpdateRttProp is called on every ACK (not just at RTT boundaries)
    //  so that a PropDelay *decrease* is picked up immediately without
    //  waiting for the next probe cycle (Scenario 2 requirement).
    // ------------------------------------------------------------------ //
    UpdateRttProp(tcb);

    // ------------------------------------------------------------------ //
    //  Step 3 – Detect end of probe phase
    //
    //  The probe ends when BOTH conditions hold:
    //    (a) The probe has lasted at least m_probeRttDuration.
    //    (b) The network has actually drained (inFlight ≤ MIN_CWND×MSS).
    //  Condition (b) prevents ending the probe prematurely if buffered
    //  data is still being delivered.
    //  On exit, set m_usePriorInFlight so ComputeCwnd() uses the fairness
    //  recovery path (Lpred = 0.9 × priorCwnd) for one cycle.
    // ------------------------------------------------------------------ //
    bool probeTimeExpired = (Simulator::Now() - m_probeRttPropStamp >= m_probeRttDuration);
    bool networkDrained   = (tcb->m_bytesInFlight <= MIN_CWND_PKTS * tcb->m_segmentSize);

    if (m_probeRtt && probeTimeExpired && networkDrained)
    {
        m_probeRtt         = false;
        m_usePriorInFlight = true;   // triggers Lpred = 0.9×priorCwnd next cycle

        NS_LOG_DEBUG("Probe ended at t=" << Simulator::Now().GetSeconds()
                     << "  new minRTT=" << m_rttProp.GetSeconds() << " s");
    }

    // ------------------------------------------------------------------ //
    //  Step 4 – cwnd update (congestion-avoidance phase)
    //
    //  Only runs when NOT probing.  Uses the same Vegas-style RTT gate as
    //  TcpQtCol: cwnd is updated once per RTT, when the last ACK has
    //  advanced past the right edge recorded at the start of this RTT.
    // ------------------------------------------------------------------ //
    if (m_probeRtt)
    {
        // Still probing: cwnd stays at MIN_CWND.  Nothing more to do.
        return;
    }

    if (tcb->m_lastAckedSeq >= m_begSndNxt)
    {
        NS_LOG_LOGIC("RTT cycle complete – running QtColFair cwnd update.");

        // Require > 2 RTT samples to avoid acting on delayed-ACK artefacts.
        if (m_cntRtt <= 2)
        {
            NS_LOG_LOGIC("Insufficient RTT samples (" << m_cntRtt << "), skipping.");
            m_begSndNxt = tcb->m_nextTxSequence;
            m_cntRtt    = 0;
            return;
        }

        // Advance the right edge for the next cycle.
        m_begSndNxt = tcb->m_nextTxSequence;

        double Rmin = m_rttProp.GetSeconds();
        double R    = tcb->m_lastRtt.Get().GetSeconds();

        // If RTT has risen more than 1% above minRTT, queueing is building.
        // Pull ssThresh down to 90% of current cwnd as a guard.
        if (R > 1.01 * Rmin)
        {
            tcb->m_ssThresh = std::max(
                std::min(tcb->m_ssThresh.Get(), 9 * tcb->m_cWnd.Get() / 10),
                2 * tcb->m_segmentSize);
        }

        tcb->m_cWnd = ComputeCwnd(tcb);
        m_cntRtt    = 0;
        return;
    }

    // ------------------------------------------------------------------ //
    //  Step 5 – Slow-start phase
    //
    //  While cwnd < ssThresh AND RTT is still below Rtarget, use
    //  TcpNewReno exponential growth.  Stops as soon as RTT reaches
    //  Rtarget to prevent cwnd from overshooting into the queueing region.
    // ------------------------------------------------------------------ //
    if (tcb->m_cWnd < tcb->m_ssThresh && tcb->m_lastRtt.Get() < m_rttTarget)
    {
        NS_LOG_LOGIC("Slow start: cwnd=" << tcb->GetCwndInSegments()
                     << " ssThresh=" << tcb->m_ssThresh / tcb->m_segmentSize);
        TcpNewReno::SlowStart(tcb, segmentsAcked);
        m_begSndNxt = tcb->m_nextTxSequence;
    }
}

// ========================================================================= //
//  ComputeCwnd – core equations (Algorithm 2 / paper Section 4.3.2)
// ========================================================================= //

uint32_t
TcpQtColFair::ComputeCwnd(Ptr<TcpSocketState> tcb)
{
    const uint32_t MSS = tcb->m_segmentSize;

    // ── Read current network state ────────────────────────────────────── //
    double   Rmin = m_rttProp.GetSeconds();        // minRTT (windowed)
    double   Rt   = m_rttTargetAlpha * Rmin;       // Rtarget = α × minRTT
    double   R    = tcb->m_lastRtt.Get().GetSeconds(); // latest measured RTT
    uint32_t L    = tcb->m_bytesInFlight / MSS;    // in-flight (packets)
    uint32_t W    = tcb->GetCwndInSegments();       // cwnd (packets)

    // Guard against uninitialized or degenerate state.
    if (Rmin <= 0.0 || R <= 0.0)
    {
        return tcb->m_cWnd;
    }

    // ── Equation 10: Lpred ──────────────────────────────────────────────
    //
    //   Lpred = L + W − ceil(W × R / Rtarget)
    //
    // Three cases handled below (normal, post-probe recovery, floor clamp).
    uint32_t Lpred;

    if (m_usePriorInFlight)
    {
        // ── Post-probe fairness recovery (Algorithm 2) ─────────────────
        // After a probe phase, Lpred is set proportionately lower than
        // the Eq. 10 value.  This ensures high-throughput flows yield
        // bandwidth so lower-throughput flows can catch up → fairness.
        // The flag is consumed here; normal Eq. 10 resumes next cycle.
        Lpred              = static_cast<uint32_t>(0.9 * m_priorInFlight / MSS);
        m_usePriorInFlight = false;

        NS_LOG_DEBUG("Post-probe recovery: priorInFlight="
                     << m_priorInFlight / MSS << " pkts  Lpred=" << Lpred);
    }
    else
    {
        // ── Normal congestion avoidance (Equation 10) ──────────────────
        uint32_t decrease = static_cast<uint32_t>(std::ceil(static_cast<double>(W) * R / Rt));
        Lpred = (L + W > decrease) ? (L + W - decrease) : MIN_CWND_PKTS;
    }

    // Floor at MIN_CWND_PKTS to keep the connection alive.
    Lpred = std::max(Lpred, MIN_CWND_PKTS);

    // Persistent excitation: ensure Lpred ≠ L so cwnd always changes.
    if (Lpred == L)
    {
        Lpred = L + 1;
    }

    // Update trace source (convert packets → bytes).
    m_predictedBytesInFlight = Lpred * MSS;

    // ── Equation 12: Wnew ───────────────────────────────────────────────
    //
    //   Wnew = W + ceil(Rmin × (Lpred − L) / R)
    //
    // The Rmin/R damper shrinks the per-step change as RTT rises above
    // minRTT, preventing overshoot.
    int32_t  delta = static_cast<int32_t>(Lpred) - static_cast<int32_t>(L);
    uint32_t Wnew  = static_cast<uint32_t>(
        std::max(static_cast<int32_t>(W) +
                     static_cast<int32_t>(std::ceil(Rmin * delta / R)),
                 static_cast<int32_t>(MIN_CWND_PKTS)));

    // Persistent excitation: cwnd must change by at least 1 segment.
    if (Wnew == W)
    {
        Wnew = W + 1;
    }

    NS_LOG_DEBUG("t=" << Simulator::Now().GetSeconds()
                 << " Rmin=" << Rmin << " R=" << R << " Rt=" << Rt
                 << " L=" << L << " W=" << W
                 << " Lpred=" << Lpred << " Wnew=" << Wnew);

    return Wnew * MSS;
}

// ========================================================================= //
//  Standard TcpCongestionOps overrides
// ========================================================================= //

std::string
TcpQtColFair::GetName() const
{
    return "TcpQtColFair";
}

Ptr<TcpCongestionOps>
TcpQtColFair::Fork()
{
    return CopyObject<TcpQtColFair>(this);
}

} // namespace ns3