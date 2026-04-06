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

static constexpr uint32_t MIN_CWND_PKTS = 4;

TypeId
TcpQtCol::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::TcpQtCol")
            .SetParent<TcpNewReno>()
            .AddConstructor<TcpQtCol>()
            .SetGroupName("Internet")
            .AddAttribute("RttTargetAlpha",
                          "Multiplier α for Rtarget = α × baseRTT  (must be > 1).",
                          DoubleValue(1.2),
                          MakeDoubleAccessor(&TcpQtCol::SetRttTargetAlpha),
                          MakeDoubleChecker<double>(1.0))
            .AddTraceSource(
                "PredictedBytesInFlight",
                "Predicted data-in-flight Lpred (bytes), computed each RTT cycle",
                MakeTraceSourceAccessor(&TcpQtCol::m_predictedBytesInFlight),
                "ns3::TracedValueCallback::Uint32");
    return tid;
}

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

void
TcpQtCol::SetRttTargetAlpha(double alpha)
{
    m_rttTargetAlpha = alpha;
}

void
TcpQtCol::PktsAcked(Ptr<TcpSocketState> tcb,    // TcpSocketState holds the state info for a TCP connection
                    uint32_t            segmentsAcked,
                    const Time&         rtt)
{
    NS_LOG_FUNCTION(this << tcb << segmentsAcked << rtt);

    // Delayed ACKs can produce rtt == 0
    if (rtt.IsZero())
    {
        return;
    }

    // TcpQtCol uses baseRTT as minRTT
    m_baseRtt   = std::min(m_baseRtt, rtt);
    m_rttTarget = m_rttTargetAlpha * m_baseRtt;   

    NS_LOG_DEBUG("baseRTT=" << m_baseRtt.GetSeconds()
                 << " s  Rtarget=" << m_rttTarget.GetSeconds() << " s");

    // Count valid RTT samples in this window.
    ++m_cntRtt;
}

void
TcpQtCol::IncreaseWindow(Ptr<TcpSocketState> tcb, uint32_t segmentsAcked)
{
    NS_LOG_FUNCTION(this << tcb << segmentsAcked);

    if (tcb->m_lastAckedSeq >= m_begSndNxt)
    {
        NS_LOG_LOGIC("RTT cycle complete – running QtCol cwnd update.");

        // Require > 2 RTT samples to rule out delayed-ACK artefacts.
        if (m_cntRtt <= 2)
        {
            NS_LOG_LOGIC("Insufficient RTT samples (" << m_cntRtt
                         << "), skipping update.");
            // Advance the right edge for the next RTT cycle
            m_begSndNxt = tcb->m_nextTxSequence;
            m_cntRtt    = 0;
            return;
        }

        m_begSndNxt = tcb->m_nextTxSequence;

        double Rmin = m_baseRtt.GetSeconds();
        double R    = tcb->m_lastRtt.Get().GetSeconds();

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

    if (tcb->m_cWnd < tcb->m_ssThresh && tcb->m_lastRtt.Get() < m_rttTarget)
    {
        NS_LOG_LOGIC("Slow start: cwnd=" << tcb->GetCwndInSegments()
                     << " pkts  ssThresh="
                     << tcb->m_ssThresh / tcb->m_segmentSize << " pkts");
        TcpNewReno::SlowStart(tcb, segmentsAcked);
        
        m_begSndNxt = tcb->m_nextTxSequence;
    }
}

uint32_t
TcpQtCol::ComputeCwnd(Ptr<TcpSocketState> tcb)
{
    const uint32_t MSS = tcb->m_segmentSize;

    // current network conditions
    double   Rmin = m_baseRtt.GetSeconds();            
    double   Rt   = m_rttTargetAlpha * Rmin;           
    double   R    = tcb->m_lastRtt.Get().GetSeconds(); // latest measured RTT
    uint32_t L    = tcb->m_bytesInFlight / MSS;        // in-flight (packets)
    uint32_t W    = tcb->GetCwndInSegments();           

    if (Rmin <= 0.0 || R <= 0.0)
    {
        return tcb->m_cWnd;
    }

    uint32_t decrease = static_cast<uint32_t>(std::ceil(static_cast<double>(W) * R / Rt));
    uint32_t Lpred    = (L + W > decrease) ? (L + W - decrease) : MIN_CWND_PKTS;

    // Floor at MIN_CWND_PKTS to keep the connection alive.
    Lpred = std::max(Lpred, MIN_CWND_PKTS);

    // Persistent excitation
    if (Lpred == L)
    {
        Lpred = L + 1;
    }

    // convert packets to bytes
    m_predictedBytesInFlight = Lpred * MSS;

    int32_t  delta = static_cast<int32_t>(Lpred) - static_cast<int32_t>(L);
    uint32_t Wnew  = static_cast<uint32_t>(
        std::max(static_cast<int32_t>(W) +
                     static_cast<int32_t>(std::ceil(Rmin * delta / R)),
                 static_cast<int32_t>(MIN_CWND_PKTS)));

    // Persistent excitation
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

    return Wnew * MSS;  // convert packets to bytes for the congestion window size
}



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