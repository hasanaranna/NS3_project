/*
 * Copyright (c) 2024 Dumisa Ngwenya <dumisa@crocs.co.za; ngwenyad@sentech.co.za>
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Developed as part of PhD work on TCP Congestion Control.
 * Dumisa W. Ngwenya – University of Pretoria,
 * Department of Electrical, Electronic and Computer Engineering.
 *
 * Paper reference: Ngwenya et al., "TCP Congestion Control Algorithm Using
 * Queueing Theory-Based Optimality Equation", Electronics 2025, 14, 263.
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

// ======================================================================== //
//  Type registration
// ======================================================================== //

TypeId
TcpQtCol::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::TcpQtCol")
            .SetParent<TcpNewReno>()
            .AddConstructor<TcpQtCol>()
            .SetGroupName("Internet")
            // Alpha controls how far above baseRTT the target sits.
            // Paper Section 4.1: alpha≈1.2 gives stability; higher values
            // increase allowed queuing but reduce oscillations during start-up.
            .AddAttribute("RttTargetAlpha",
                          "Multiplier alpha for Rtarget = alpha * baseRTT  (must be > 1).",
                          DoubleValue(1.2),
                          MakeDoubleAccessor(&TcpQtCol::SetRttTargetAlpha),
                          MakeDoubleChecker<double>(1.0))
            // Expose Lpred as a trace source so simulation scripts can log it
            // alongside cwnd and RTT without modifying this file.
            .AddTraceSource("PredictedBytesInFlight",
                            "Predicted data-in-flight Lpred (bytes), computed each RTT "
                            "by the optimality equation (paper Eq. 10).",
                            MakeTraceSourceAccessor(&TcpQtCol::m_predictedBytesInFlight),
                            "ns3::TracedValueCallback::Uint32");
    return tid;
}

// ======================================================================== //
//  Constructors / destructor
// ======================================================================== //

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
      m_begSndNxt(0) // reset right edge for the new (forked) socket
{
    NS_LOG_FUNCTION(this);
}

TcpQtCol::~TcpQtCol()
{
    NS_LOG_FUNCTION(this);
}

// ======================================================================== //
//  Attribute setter
// ======================================================================== //

void
TcpQtCol::SetRttTargetAlpha(double alpha)
{
    m_rttTargetAlpha = alpha;
}

// ======================================================================== //
//  PktsAcked – RTT tracking (called every ACK with a valid RTT sample)
// ======================================================================== //

void
TcpQtCol::PktsAcked(Ptr<TcpSocketState> tcb,
                    uint32_t            segmentsAcked,
                    const Time&         rtt)
{
    NS_LOG_FUNCTION(this << tcb << segmentsAcked << rtt);

    // Delayed ACKs can produce rtt == 0; skip those samples.
    if (rtt.IsZero())
    {
        return;
    }

    // Update baseRTT: running minimum over the entire connection lifetime.
    // This is Rmin in the paper (basic variant uses baseRTT, not windowed minRTT).
    m_baseRtt = std::min(m_baseRtt, rtt);

    // Cache Rtarget = alpha * baseRTT so ComputeCwnd does not recompute it.
    m_rttTarget = m_rttTargetAlpha * m_baseRtt;

    NS_LOG_DEBUG("baseRTT=" << m_baseRtt.GetSeconds()
                 << " Rtarget=" << m_rttTarget.GetSeconds());

    ++m_cntRtt; // count valid samples in this RTT window
}

// ======================================================================== //
//  IncreaseWindow – cwnd update gate (once per RTT)
// ======================================================================== //

void
TcpQtCol::IncreaseWindow(Ptr<TcpSocketState> tcb, uint32_t segmentsAcked)
{
    NS_LOG_FUNCTION(this << tcb << segmentsAcked);

    // ---- Slow-start phase ----
    // While cwnd < ssThresh AND RTT is still well below the target,
    // let TcpNewReno grow the window aggressively.  Once RTT approaches
    // Rtarget, we stop slow-start to prevent overshoot.
    if (tcb->m_cWnd < tcb->m_ssThresh)
    {
        if (tcb->m_lastRtt.Get() < m_rttTarget)
        {
            TcpNewReno::SlowStart(tcb, segmentsAcked);
            // Update the right-edge marker so the first post-slow-start
            // QtCol window update starts from the correct position.
            m_begSndNxt = tcb->m_nextTxSequence;
        }
        // If RTT has already reached Rtarget during slow-start, fall through
        // to the congestion-avoidance logic below (cwnd update via Eq. 12).
        return;
    }

    // ---- Congestion-avoidance phase ----
    // Mirror Vegas: update cwnd exactly once per RTT, gated by whether the
    // last ACK has advanced past the right edge recorded at the start of
    // this RTT window.
    if (tcb->m_lastAckedSeq < m_begSndNxt)
    {
        // Still within the same RTT window – nothing to do yet.
        return;
    }

    NS_LOG_LOGIC("RTT cycle complete, running QtCol cwnd update.");

    // Require at least 3 RTT samples so we are unlikely to act on a
    // delayed-ACK artefact (same guard as TCP Vegas).
    if (m_cntRtt <= 2)
    {
        NS_LOG_LOGIC("Insufficient RTT samples (" << m_cntRtt << "), skipping update.");
        // Advance the right edge so we try again next RTT.
        m_begSndNxt = tcb->m_nextTxSequence;
        m_cntRtt    = 0;
        return;
    }

    // ---- ssThresh update ----
    // If RTT has risen more than 1 % above baseRTT, queueing is building.
    // Pull ssThresh down to 90 % of current cwnd so that any future loss
    // recovery does not overshoot.  This is the paper's guard against
    // excessive buffering.
    double Rmin = m_baseRtt.GetSeconds();
    double R    = tcb->m_lastRtt.Get().GetSeconds();

    if (R > 1.01 * Rmin)
    {
        tcb->m_ssThresh = std::max(
            std::min(tcb->m_ssThresh.Get(), 9 * tcb->m_cWnd.Get() / 10),
            2 * tcb->m_segmentSize);
    }

    // ---- cwnd update via optimality equations ----
    tcb->m_cWnd = ComputeCwnd(tcb);

    // Advance right edge and reset sample counter for the next RTT.
    m_begSndNxt = tcb->m_nextTxSequence;
    m_cntRtt    = 0;
}

// ======================================================================== //
//  ComputeCwnd – core optimality equations (paper Section 4.2)
// ======================================================================== //

uint32_t
TcpQtCol::ComputeCwnd(Ptr<TcpSocketState> tcb)
{
    const uint32_t MSS = tcb->m_segmentSize;

    // ---- Read current state (all quantities in packets) ----
    double   Rmin = m_baseRtt.GetSeconds();         // Rmin (baseRTT)
    double   Rt   = m_rttTargetAlpha * Rmin;        // Rtarget = alpha * Rmin
    double   R    = tcb->m_lastRtt.Get().GetSeconds(); // latest measured RTT
    uint32_t L    = tcb->m_bytesInFlight / MSS;     // data-in-flight (packets)
    uint32_t W    = tcb->GetCwndInSegments();        // cwnd (packets)

    // Guard: if baseRTT has not been measured yet, do not update.
    if (Rmin <= 0.0 || R <= 0.0)
    {
        return tcb->m_cWnd;
    }

    // ---- Equation 10: predict desired data-in-flight ----
    //
    //   Lpred = L + W - ceil(W * R / Rtarget)
    //
    // Intuition:
    //   R < Rtarget  →  Lpred > L  →  cwnd increases (more data allowed)
    //   R > Rtarget  →  Lpred < L  →  cwnd decreases (drain the queue)
    //   R = Rtarget  →  Lpred = L  →  cwnd unchanged (steady state)
    //
    // Floor at m_minCwndAllowed (4 segments) to keep the connection alive.
    const uint32_t MIN_CWND_PKTS = 4;

    uint32_t Lpred;
    uint32_t decrease = static_cast<uint32_t>(std::ceil(static_cast<double>(W) * R / Rt));
    if (L + W > decrease)
        Lpred = L + W - decrease;
    else
        Lpred = MIN_CWND_PKTS;

    Lpred = std::max(Lpred, MIN_CWND_PKTS);

    // Persistent excitation: ensure Lpred != L so cwnd never freezes.
    if (Lpred == L)
    {
        Lpred = L + 1;
    }

    // Update the trace source (convert packets → bytes).
    m_predictedBytesInFlight = Lpred * MSS;

    // ---- Equation 12: compute new cwnd ----
    //
    //   Wnew = W + ceil(Rmin / R * (Lpred - L))
    //
    // The Rmin/R factor acts as a damper: as R grows above Rmin the
    // increase per step shrinks, preventing overshoot.
    int32_t delta = static_cast<int32_t>(Lpred) - static_cast<int32_t>(L);
    uint32_t Wnew = static_cast<uint32_t>(
        std::max(static_cast<int32_t>(W) +
                     static_cast<int32_t>(std::ceil(Rmin * delta / R)),
                 static_cast<int32_t>(MIN_CWND_PKTS)));

    // Persistent excitation: ensure cwnd always changes by at least 1 segment.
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

// ======================================================================== //
//  Standard TcpCongestionOps overrides
// ======================================================================== //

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