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

#ifndef TCP_QTCOL_H
#define TCP_QTCOL_H

#include "ns3/sequence-number.h"
#include "ns3/tcp-congestion-ops.h"
#include "ns3/traced-value.h"

namespace ns3
{

class TcpSocketState;

/**
 * \ingroup tcp
 * \brief TcpQtCol – basic (single-flow, static network) implementation.
 *
 * Delay-based congestion control algorithm derived from Little's Law.
 * The algorithm continuously solves a closed-form optimality equation
 * (Eq. 5 in the paper) to drive the sender toward a target RTT:
 *
 *   Rtarget = alpha * Rmin       (alpha > 1, default 1.2 or 1.5)
 *
 * where Rmin is the lowest RTT ever observed (baseRTT in this variant).
 *
 * Key equations implemented (Section 4.2):
 *
 *   Lpred = L + W - ceil(W * R / Rtarget)        [Eq. 10]
 *   Wnew  = W + ceil(Rmin * (Lpred - L) / R)     [Eq. 12]
 *
 * where:
 *   L     = current data-in-flight (packets)
 *   W     = current congestion window (packets)
 *   R     = latest measured RTT (seconds)
 *   Rmin  = baseRTT – lowest RTT seen over the connection lifetime
 *
 * cwnd is updated once per RTT, mirroring the Vegas approach.
 * During slow-start, the algorithm defers to TcpNewReno::SlowStart
 * while RTT remains below Rtarget.
 *
 * This "basic" variant uses a running minimum (baseRTT) rather than
 * a windowed minimum (minRTT), so it does not perform periodic RTT
 * probing.  That is intentional for the static single-flow scenario
 * where PropDelay never changes.
 */
class TcpQtCol : public TcpNewReno
{
  public:
    /**
     * \brief ns3 type registration.
     * Exposes the "RttTargetAlpha" attribute so it can be set via
     * Config::SetDefault or the command line without recompiling.
     */
    static TypeId GetTypeId();

    TcpQtCol();
    TcpQtCol(const TcpQtCol& sock);
    ~TcpQtCol() override;

    // ------------------------------------------------------------------ //
    //  TcpCongestionOps interface
    // ------------------------------------------------------------------ //

    std::string GetName() const override;

    /**
     * \brief Called on every ACK that carries a valid RTT sample.
     *
     * Keeps a running minimum of all RTT measurements (baseRTT / Rmin)
     * and increments the per-RTT sample counter used by IncreaseWindow.
     */
    void PktsAcked(Ptr<TcpSocketState> tcb,
                   uint32_t            segmentsAcked,
                   const Time&         rtt) override;

    /**
     * \brief Called after each ACK; performs cwnd update once per RTT.
     *
     * Follows the Vegas-style gating: cwnd is adjusted only when the
     * ACK sequence number advances past the right edge recorded at the
     * start of the current RTT.  Requires at least 3 RTT samples in the
     * window before switching from slow-start to the QtCol equation.
     */
    void IncreaseWindow(Ptr<TcpSocketState> tcb,
                        uint32_t            segmentsAcked) override;

    Ptr<TcpCongestionOps> Fork() override;

    // ------------------------------------------------------------------ //
    //  Traced value – available for simulation script trace hooks
    // ------------------------------------------------------------------ //

    /**
     * Predicted data-in-flight (Lpred, in bytes) computed each RTT.
     * Connect a trace callback in your simulation script to record this.
     */
    TracedValue<uint32_t> m_predictedBytesInFlight{0};

  private:
    /**
     * \brief Compute the new cwnd according to the optimality equations.
     *
     * Implements Equations 10 and 12 from the paper.
     * \return new cwnd value in bytes.
     */
    uint32_t ComputeCwnd(Ptr<TcpSocketState> tcb);

    /**
     * \brief Attribute setter – called by the ns3 attribute system.
     * \param alpha  Multiplier for Rtarget; must be > 1.
     *               Paper recommends alpha = 1.2 for stability.
     */
    void SetRttTargetAlpha(double alpha);

    // ------------------------------------------------------------------ //
    //  State variables
    // ------------------------------------------------------------------ //

    /** baseRTT: lowest RTT ever observed on this connection (= Rmin). */
    Time m_baseRtt{Time::Max()};

    /**
     * Rtarget = m_rttTargetAlpha * m_baseRtt.
     * Cached here so it does not need to be recomputed on every ACK.
     */
    Time m_rttTarget;

    /** Alpha multiplier for Rtarget (default 1.2, paper Section 4.1). */
    double m_rttTargetAlpha{1.2};

    /** Number of valid RTT samples collected in the current RTT window. */
    uint32_t m_cntRtt{0};

    /**
     * Sequence number of the right edge at the start of the current RTT.
     * cwnd is updated when m_lastAckedSeq >= m_begSndNxt (Vegas style).
     */
    SequenceNumber32 m_begSndNxt{0};
};

} // namespace ns3

#endif /* TCP_QTCOL_H */