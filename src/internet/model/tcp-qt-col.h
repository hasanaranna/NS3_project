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
 * \ingroup tcp-congestion-control
 * \brief TCP QtCol congestion control algorithm.
 * - Usage
 * \code
 *   Config::SetDefault("ns3::TcpL4Protocol::SocketType",
 *                      StringValue("ns3::TcpQtCol"));
 *   Config::SetDefault("ns3::TcpQtCol::RttTargetAlpha",
 *                      DoubleValue(1.2));   
 * \endcode
 */
class TcpQtCol : public TcpNewReno
{
  public:
    static TypeId GetTypeId();

    TcpQtCol();
    TcpQtCol(const TcpQtCol& sock);
    ~TcpQtCol() override;

    std::string GetName() const override;

    void PktsAcked(Ptr<TcpSocketState> tcb,
                   uint32_t            segmentsAcked,
                   const Time&         rtt) override; 

    // slow start is used until cwnd >= ssThresh,
    // then congestion avoidance is used.  This is the same as TcpNewReno.
    void IncreaseWindow(Ptr<TcpSocketState> tcb,
                        uint32_t            segmentsAcked) override;

    Ptr<TcpCongestionOps> Fork() override;  // Congestion control algorithms must implement Fork() to be cloneable by the TCP implementation.

    TracedValue<uint32_t> m_predictedBytesInFlight{0};  // Lpred in bytes, updated each RTT cycle.

  private:
    // return the new congestion window size in bytes
    uint32_t ComputeCwnd(Ptr<TcpSocketState> tcb);

    void SetRttTargetAlpha(double alpha);

    Time m_baseRtt{Time::Max()};
    Time m_rttTarget;
    double m_rttTargetAlpha{1.2};

    uint32_t m_cntRtt{0};
    SequenceNumber32 m_begSndNxt{0};
};

} // namespace ns3

#endif /* TCP_QTCOL_H */