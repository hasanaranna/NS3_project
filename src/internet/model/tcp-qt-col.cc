/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2024 Dumisa Ngwenya <dumisa@crocs.co.za; ngwenyad@sentech.co.za>
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Developed as part of PhD work on TCP Congestion Control.
 * Dumisa W. Ngwenya – University of Pretoria,
 * Department of Electrical, Electronic and Computer Engineering.
 *
 * Paper reference:
 *   Ngwenya et al., "TCP Congestion Control Algorithm Using Queueing
 *   Theory-Based Optimality Equation", Electronics 2025, 14, 263.
 *   Section 4.3.1 – Basic Implementation (Algorithm 1, Figure 4).
 */

#include "tcp-qt-col.h"

#include "ns3/log.h"
#include "ns3/simulator.h"
#include "ns3/tcp-socket-state.h"

#include <algorithm> // std::min, std::max
#include <cmath>     // std::ceil

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("TcpQtCol");
NS_OBJECT_ENSURE_REGISTERED(TcpQtCol);

// Minimum cwnd in packets.
// Paper Algorithm 1: m_minCwndAllowed = 4.
static constexpr uint32_t MIN_CWND_PKTS = 4;

// ========================================================================= //
//  Type registration
// ========================================================================= //

TypeId
TcpQtCol::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::TcpQtCol")
            .SetParent<TcpNewReno>()
            .AddConstructor<TcpQtCol>()
            .SetGroupName("Internet")
            // α: Rtarget = α × baseRTT.  Must be > 1.
            // Paper Section 4.1: α=1.2 gives stability; α=1.5 is the higher
            // comparison point used in Figures 9/10.
            // PascalCase matches ns-3 convention and the simulation script:
            //   Config::SetDefault("ns3::TcpQtCol::RttTargetAlpha", …)
            .AddAttribute("RttTargetAlpha",
                          "Multiplier α for Rtarget = α × baseRTT  (must be > 1).",
                          DoubleValue(1.2),
                          MakeDoubleAccessor(&TcpQtCol::SetRttTargetAlpha),
                          MakeDoubleChecker<double>(1.0))
            // Expose Lpred for offline trace analysis in Python notebooks.
            .AddTraceSource(
                "PredictedBytesInFlight",
                "Predicted data-in-flight Lpred (bytes), computed each RTT "
                "cycle by Algorithm 1 (paper Eq. 10).",
                MakeTraceSourceAccessor(&TcpQtCol::m_predictedBytesInFlight),
                "ns3::TracedValueCallback::Uint32");
    return tid;
}

// ========================================================================= //
//  Constructors / Destructor
// ========================================================================= //

TcpQtCol::TcpQtCol()
    : TcpNewReno()
{
    NS_LOG_FUNCTION(this);
}

TcpQtCol::TcpQtCol(const TcpQtCol& sock)
    : TcpNewReno(sock),
      m_baseRtt(sock.m_baseRtt),
      m_rttTarget(sock.m_rttTarget),
      m_rttTargetAlpha(sock.m_rttTargetAlpha),
      m_cntRtt(sock.m_cntRtt),
      m_begSndNxt(0) // reset for the new (forked) socket
{
    NS_LOG_FUNCTION(this);
}

TcpQtCol::~TcpQtCol()
{
    NS_LOG_FUNCTION(this);
}

// ========================================================================= //
//  Attribute setter
// ========================================================================= //

void
TcpQtCol::SetRttTargetAlpha(double alpha)
{
    m_rttTargetAlpha = alpha;
}

// ========================================================================= //
//  PktsAcked – per-ACK baseRTT tracking
// ========================================================================= //

void
TcpQtCol::PktsAcked(Ptr<TcpSocketState> tcb,
                    uint32_t            segmentsAcked,
                    const Time&         rtt)
{
    NS_LOG_FUNCTION(this << tcb << segmentsAcked << rtt);

    // Delayed ACKs can produce rtt == 0; ignore those samples.
    if (rtt.IsZero())
    {
        return;
    }

    // Update baseRTT: lifetime minimum of all RTT measurements.
    // Paper Section 4.3.1: "uses baseRTT instead of minRTT to define Rmin."
    // Unlike TcpQtColFair, this value is NEVER reset.  It is the correct
    // choice for Scenario 1 (constant PropDelay) because the smallest
    // ever-observed RTT is the best estimate of the true propagation delay.
    m_baseRtt   = std::min(m_baseRtt, rtt);
    m_rttTarget = m_rttTargetAlpha * m_baseRtt;   // Rtarget = α × baseRTT

    NS_LOG_DEBUG("baseRTT=" << m_baseRtt.GetSeconds()
                 << " s  Rtarget=" << m_rttTarget.GetSeconds() << " s");

    // Count valid RTT samples in this window.
    // IncreaseWindow() requires m_cntRtt > 2 before running ComputeCwnd()
    // to avoid acting on a delayed-ACK artefact (Vegas-style guard).
    ++m_cntRtt;
}

// ========================================================================= //
//  IncreaseWindow – cwnd update gate (once per RTT)
// ========================================================================= //

void
TcpQtCol::IncreaseWindow(Ptr<TcpSocketState> tcb, uint32_t segmentsAcked)
{
    NS_LOG_FUNCTION(this << tcb << segmentsAcked);

    // ------------------------------------------------------------------ //
    //  Path A – Congestion avoidance  (RTT-cycle gate, Vegas pattern)
    //
    //  Wait until the last ACK advances past the right edge recorded at
    //  the start of this RTT window.  This ensures ComputeCwnd() runs
    //  exactly once per RTT, not on every ACK.
    // ------------------------------------------------------------------ //
    if (tcb->m_lastAckedSeq >= m_begSndNxt)
    {
        NS_LOG_LOGIC("RTT cycle complete – running QtCol cwnd update.");

        // Require > 2 RTT samples to rule out delayed-ACK artefacts.
        // With fewer samples at least one measurement may reflect a delayed
        // ACK (which inflates RTT) rather than the true propagation delay.
        if (m_cntRtt <= 2)
        {
            NS_LOG_LOGIC("Insufficient RTT samples (" << m_cntRtt
                         << "), skipping update.");
            // Advance the right edge so the gate works correctly next RTT.
            m_begSndNxt = tcb->m_nextTxSequence;
            m_cntRtt    = 0;
            return;
        }

        // Advance the right edge for the next RTT cycle.
        m_begSndNxt = tcb->m_nextTxSequence;

        double Rmin = m_baseRtt.GetSeconds();
        double R    = tcb->m_lastRtt.Get().GetSeconds();

        // Early congestion signal: if RTT has risen more than 1% above
        // baseRTT, queueing is starting to build.  Pull ssThresh down to
        // 90% of current cwnd so that any future loss-recovery does not
        // re-fill the buffer aggressively.
        if (R > 1.01 * Rmin)
        {
            tcb->m_ssThresh = std::max(
                std::min(tcb->m_ssThresh.Get(), 9 * tcb->m_cWnd.Get() / 10),
                2 * tcb->m_segmentSize);
        }

        // Run Algorithm 1 (Equations 10 and 12).
        tcb->m_cWnd = ComputeCwnd(tcb);
        m_cntRtt    = 0;
        return;
    }

    // ------------------------------------------------------------------ //
    //  Path B – Slow start
    //
    //  Use TcpNewReno exponential growth while cwnd < ssThresh AND the
    //  measured RTT is still below Rtarget.  Stop as soon as RTT reaches
    //  Rtarget to avoid overshooting into the queueing region.
    // ------------------------------------------------------------------ //
    if (tcb->m_cWnd < tcb->m_ssThresh && tcb->m_lastRtt.Get() < m_rttTarget)
    {
        NS_LOG_LOGIC("Slow start: cwnd=" << tcb->GetCwndInSegments()
                     << " pkts  ssThresh="
                     << tcb->m_ssThresh / tcb->m_segmentSize << " pkts");
        TcpNewReno::SlowStart(tcb, segmentsAcked);
        // Update the right edge so the first post-slow-start cwnd update
        // starts from the correct RTT boundary.
        m_begSndNxt = tcb->m_nextTxSequence;
    }
}

// ========================================================================= //
//  ComputeCwnd – Algorithm 1 (paper Section 4.3.1)
// ========================================================================= //

uint32_t
TcpQtCol::ComputeCwnd(Ptr<TcpSocketState> tcb)
{
    const uint32_t MSS = tcb->m_segmentSize;

    // ── Read current network state (Block A in paper Figure 3) ────────── //
    double   Rmin = m_baseRtt.GetSeconds();            // baseRTT = Rmin
    double   Rt   = m_rttTargetAlpha * Rmin;           // Rtarget = α × Rmin
    double   R    = tcb->m_lastRtt.Get().GetSeconds(); // latest measured RTT
    uint32_t L    = tcb->m_bytesInFlight / MSS;        // in-flight (packets)
    uint32_t W    = tcb->GetCwndInSegments();           // cwnd (packets)

    // Guard: if baseRTT or lastRTT is invalid, do not update.
    if (Rmin <= 0.0 || R <= 0.0)
    {
        return tcb->m_cWnd;
    }

    // ── Equation 10: Lpred ──────────────────────────────────────────────
    //
    //   Lpred = max(L + W − ⌈W×R/Rtarget⌉, MIN_CWND_PKTS)
    //
    // Intuition:
    //   R < Rtarget  →  decrease term < W  →  Lpred > L  →  cwnd grows
    //   R > Rtarget  →  decrease term > W  →  Lpred < L  →  cwnd shrinks
    //   R = Rtarget  →  decrease term = W  →  Lpred = L  →  cwnd stable
    //
    // The ceiling (⌈⌉) ensures integer arithmetic does not undercount the
    // required reduction, keeping RTT conservatively below Rtarget.
    uint32_t decrease = static_cast<uint32_t>(std::ceil(static_cast<double>(W) * R / Rt));
    uint32_t Lpred    = (L + W > decrease) ? (L + W - decrease) : MIN_CWND_PKTS;

    // Floor at MIN_CWND_PKTS to keep the connection alive.
    Lpred = std::max(Lpred, MIN_CWND_PKTS);

    // Persistent excitation: Algorithm 1 requires Lpred ≠ L so that cwnd
    // always changes by at least 1 segment, preventing the control loop
    // from stalling at a fixed point.
    if (Lpred == L)
    {
        Lpred = L + 1;
    }

    // Update trace source (convert packets → bytes for the TracedValue).
    m_predictedBytesInFlight = Lpred * MSS;

    // ── Equation 12: Wnew ───────────────────────────────────────────────
    //
    //   Wnew = max(W + ⌈Rmin × (Lpred − L) / R⌉, MIN_CWND_PKTS)
    //
    // The Rmin/R factor is a damper: as R grows above Rmin the step size
    // per cycle shrinks, preventing cwnd from overshooting the optimal
    // operating point.  When R ≈ Rmin (no queueing) the full delta
    // Lpred − L is applied.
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

    NS_LOG_DEBUG("t="      << Simulator::Now().GetSeconds()
                 << " Rmin=" << Rmin  << " s"
                 << " R="    << R     << " s"
                 << " Rt="   << Rt    << " s"
                 << " L="    << L     << " pkts"
                 << " W="    << W     << " pkts"
                 << " Lpred=" << Lpred << " pkts"
                 << " Wnew="  << Wnew  << " pkts");

    return Wnew * MSS;
}

// ========================================================================= //
//  Standard TcpCongestionOps overrides
// ========================================================================= //

std::string
TcpQtCol::GetName() const
{
    return "TcpQtCol";
}

Ptr<TcpCongestionOps>
TcpQtCol::Fork()
{
    return CopyObject<TcpQtCol>(this);
}

} // namespace ns3