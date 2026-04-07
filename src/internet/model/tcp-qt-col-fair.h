#ifndef TCP_QTCOLFAIR_H
#define TCP_QTCOLFAIR_H

#include "tcp-socket-base.h" // needed for GetTxBuffer() in .cc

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
    static TypeId GetTypeId();

    TcpQtColFair();
    TcpQtColFair(const TcpQtColFair& sock);
    ~TcpQtColFair() override;

    std::string GetName() const override;

    void PktsAcked(Ptr<TcpSocketState> tcb, uint32_t segmentsAcked, const Time& rtt) override;

    void IncreaseWindow(Ptr<TcpSocketState> tcb, uint32_t segmentsAcked) override;

    Ptr<TcpCongestionOps> Fork() override;

    // Update minRTT from the latest measured RTT
    void UpdateRttProp(Ptr<TcpSocketState> tcb);

    // Diagnostic only: compute sensitivity metrics between consecutive cwnd updates
    void MinRttChangeDetection(Ptr<TcpSocketState> tcb);

    TracedValue<uint32_t> m_predictedBytesInFlight{0};

  private:
    // Post-probe recovery (m_usePriorInFlight == true):
    // Lpred = 0.9 × priorCwnd / MSS
    // This reduces Lpred below the Eq. 10 value so that
    // high-throughput flows yield bandwidth to flows that were
    // starved during the probe.  Flag is cleared after one use.
    uint32_t ComputeCwnd(Ptr<TcpSocketState> tcb);

    void SetRttTargetAlpha(double alpha);

    // minRTT: windowed minimum over m_rttPropFilterLen
    Time m_rttProp{Time::Max()};

    // True when Simulator::Now() > m_rttPropStamp + m_rttPropFilterLen.
    // Triggers a new probing phase in IncreaseWindow().
    bool m_rttPropExpired{false};

    // RttWindowLength: minRTT filter window length (default 10 s)
    Time m_rttPropFilterLen{Seconds(10)};

    // Timestamp of the last minRTT filter reset
    Time m_rttPropStamp;

    Time m_rttTarget;

    double m_rttTargetAlpha{1.2};

    // Duration of the probe phase (default 200 ms)
    Time m_probeRttDuration{Seconds(0.2)};

    // Current probe start time
    Time m_probeRttPropStamp;

    // Bytes in flight captured immediately before entering the probe
    uint32_t m_priorInFlight{1024};

    // True while cwnd is being held at MIN_CWND during a probe
    bool m_probeRtt{false};

    // True for exactly one ComputeCwnd() call immediately after a probe ends
    bool m_usePriorInFlight{false};

    uint32_t m_cntRtt{0};

    SequenceNumber32 m_begSndNxt;

    // State variables used only by MinRttChangeDetection() (diagnostic)
    double m_prev_rtt{0.0};
    double m_prev_pktsInFlight{0.0};
    double m_prev_cwndInPkts{0.0};
    double m_prev_time{0.0};

    // unused
    uint32_t m_rttOvershootCnt{0};
    Time m_cwndChangeStamp{0};
    bool m_minRttChanged{false};

    // CHANGE 2:
    // Time m_srtt{Time::Max()};

    // CHANGE 3:
    uint32_t m_aboveTargetCnt{0}; // consecutive RTT cycles with R > Rtarget
    uint32_t m_belowTargetCnt{0}; // consecutive RTT cycles with R < Rtarget
};

} // namespace ns3

#endif /* TCP_QTCOLFAIR_H */
