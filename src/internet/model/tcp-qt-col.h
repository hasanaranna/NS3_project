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

#ifndef TCP_QTCOL_H
#define TCP_QTCOL_H

#include "ns3/sequence-number.h"
#include "ns3/tcp-congestion-ops.h"
#include "ns3/traced-value.h"

#include <cmath>

namespace ns3
{

class TcpSocketState;

/**
 * \ingroup tcp
 * \brief TcpQtCol – basic (single-flow, static network) implementation.
 *
 * Implements the queueing-theory-based optimality equation described in
 * paper Section 4.3.1.  Designed for Scenario 1 (single-flow static),
 * but its simple structure also makes it a useful reference baseline
 * against TcpQtColFair in Scenarios 2 and 3.
 *
 * ── Key design decision: baseRTT vs minRTT ───────────────────────────────
 * TcpQtCol uses a **lifetime minimum** RTT (baseRTT / Rmin).  Unlike
 * TcpQtColFair, it never resets this value.  This is deliberate: the paper
 * states "this variant assumes constant network conditions without
 * considering fairness or varying PropDelay" (Section 4.3.1).  For a static
 * network, the lifetime minimum is the best available estimate of the true
 * propagation delay.  If PropDelay changes at runtime (Scenario 2), use
 * TcpQtColFair instead (windowed minRTT with periodic probing).
 *
 * ── Algorithm 1 (paper Section 4.3.1) ───────────────────────────────────
 *
 * Inputs  : W (cwnd), L (in-flight), R (lastRTT), Rmin (baseRTT), α
 * Outputs : Wnew (new cwnd in bytes)
 *
 *   Rtarget = α × Rmin                              ← target RTT
 *   Lpred   = max(L + W − W×R/Rtarget, 4)          ← Eq. 10
 *   if Lpred == L: Lpred = L + 1                   ← persistent excitation
 *   Wnew    = max(W + ⌈Rmin×(Lpred − L)/R⌉, 4)    ← Eq. 12
 *   if Wnew == W: Wnew = W + 1                     ← persistent excitation
 *
 * cwnd is updated once per RTT (Vegas-style gate), provided ≥ 3 valid
 * RTT samples were collected in the window (delayed-ACK guard).
 *
 * ── Scenario mapping ────────────────────────────────────────────────────
 *   Scenario 1 – Single-flow static   → use TcpQtCol  (this class)
 *   Scenario 2 – Single-flow non-static → use TcpQtColFair
 *   Scenario 3 – Multiple flows         → use TcpQtColFair
 *
 * ── Usage ────────────────────────────────────────────────────────────────
 * \code
 *   Config::SetDefault("ns3::TcpL4Protocol::SocketType",
 *                      StringValue("ns3::TcpQtCol"));
 *   Config::SetDefault("ns3::TcpQtCol::RttTargetAlpha",
 *                      DoubleValue(1.2));   // paper: 1.2 or 1.5
 * \endcode
 */
class TcpQtCol : public TcpNewReno
{
  public:
    // ──────────────────────────────────────────────────────────────────── //
    //  ns-3 type registration
    // ──────────────────────────────────────────────────────────────────── //

    /**
     * Exposes one attribute:
     *   "RttTargetAlpha" – α multiplier for Rtarget = α × baseRTT.
     *                      Must be > 1.  Paper uses 1.2 (stable) or 1.5.
     *                      Default: 1.2 (primary paper result).
     * And one trace source:
     *   "PredictedBytesInFlight" – Lpred in bytes, updated each RTT cycle.
     */
    static TypeId GetTypeId();

    TcpQtCol();
    TcpQtCol(const TcpQtCol& sock);
    ~TcpQtCol() override;

    // ──────────────────────────────────────────────────────────────────── //
    //  TcpCongestionOps interface
    // ──────────────────────────────────────────────────────────────────── //

    std::string GetName() const override;

    /**
     * \brief Called on every ACK carrying a valid RTT sample.
     *
     * Two responsibilities:
     *   1. Update baseRTT (m_baseRtt): running lifetime minimum of all RTT
     *      measurements.  This is Rmin in the paper.  It is never reset,
     *      which is correct for a static network (Scenario 1).
     *   2. Increment m_cntRtt: counts valid samples per RTT window.
     *      Used by IncreaseWindow() as a delayed-ACK guard.
     *
     * Delayed ACKs (rtt == 0) are silently ignored.
     */
    void PktsAcked(Ptr<TcpSocketState> tcb,
                   uint32_t            segmentsAcked,
                   const Time&         rtt) override;

    /**
     * \brief Called after every ACK; performs cwnd update once per RTT.
     *
     * Control flow:
     *
     *   ── Congestion avoidance (RTT-cycle gate) ──────────────────────────
     *   If m_lastAckedSeq >= m_begSndNxt (one full RTT elapsed):
     *     - Skip if m_cntRtt ≤ 2 (not enough samples, delayed-ACK guard).
     *     - If RTT > 1.01×baseRTT: pull ssThresh down to 90% of cwnd
     *       (early congestion signal – prevents excessive queueing).
     *     - Call ComputeCwnd() and apply Algorithm 1.
     *     - Advance m_begSndNxt and reset m_cntRtt for the next cycle.
     *
     *   ── Slow start ───────────────────────────────────────────────────
     *   If cwnd < ssThresh AND lastRTT < Rtarget:
     *     - Delegate to TcpNewReno::SlowStart() for exponential growth.
     *     - Stop slow start as soon as RTT reaches Rtarget to avoid
     *       overshooting into the queueing region.
     */
    void IncreaseWindow(Ptr<TcpSocketState> tcb,
                        uint32_t            segmentsAcked) override;

    Ptr<TcpCongestionOps> Fork() override;

    // ──────────────────────────────────────────────────────────────────── //
    //  Traced value
    // ──────────────────────────────────────────────────────────────────── //

    /**
     * Predicted data-in-flight Lpred (bytes), computed by Algorithm 1 each
     * RTT cycle.  Connect a trace callback in the simulation script to log
     * this alongside cwnd and RTT.
     */
    TracedValue<uint32_t> m_predictedBytesInFlight{0};

  private:
    /**
     * \brief Core cwnd computation – Algorithm 1 (paper Section 4.3.1).
     *
     * Implements Equations 10 and 12:
     *
     *   Lpred = max(L + W − ⌈W×R/Rtarget⌉, MIN_CWND_PKTS)   [Eq. 10]
     *   Wnew  = max(W + ⌈Rmin×(Lpred − L)/R⌉, MIN_CWND_PKTS) [Eq. 12]
     *
     * The Rmin/R factor in Eq. 12 acts as a damper: as measured RTT rises
     * above baseRTT the per-step cwnd change shrinks, preventing overshoot.
     *
     * \return new cwnd in bytes.
     */
    uint32_t ComputeCwnd(Ptr<TcpSocketState> tcb);

    /**
     * \brief Attribute setter – called by the ns-3 attribute system.
     * \param alpha  α multiplier; must be > 1.
     *               Config::SetDefault("ns3::TcpQtCol::RttTargetAlpha", …)
     */
    void SetRttTargetAlpha(double alpha);

    // ──────────────────────────────────────────────────────────────────── //
    //  State variables  (Figure 4 UML members)
    // ──────────────────────────────────────────────────────────────────── //

    /**
     * baseRTT – lifetime minimum of all RTT measurements (= Rmin in paper).
     * Never reset.  Correct for Scenario 1 (constant PropDelay).
     * Paper notation: m_baseRtt.  Initialised to Time::Max() so the first
     * real sample always replaces it.
     */
    Time m_baseRtt{Time::Max()};

    /**
     * Rtarget = α × baseRTT.
     * Cached here so it is not recomputed on every ACK.
     */
    Time m_rttTarget;

    /**
     * α multiplier: Rtarget = α × baseRTT.
     * Paper primary value: 1.2.  Secondary comparison: 1.5.
     * Exposed as attribute "RttTargetAlpha".
     */
    double m_rttTargetAlpha{1.2};

    /**
     * Number of valid RTT samples collected in the current RTT window.
     * cwnd is updated only when m_cntRtt > 2 (delayed-ACK guard, same
     * as TCP Vegas).
     */
    uint32_t m_cntRtt{0};

    /**
     * Sequence number of the right edge at the start of the current RTT
     * window.  When m_lastAckedSeq >= m_begSndNxt one full RTT has elapsed
     * and ComputeCwnd() may run.  Pattern from TCP Vegas.
     */
    SequenceNumber32 m_begSndNxt{0};
};

} // namespace ns3

#endif /* TCP_QTCOL_H */