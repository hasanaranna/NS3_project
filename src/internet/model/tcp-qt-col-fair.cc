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

static constexpr uint32_t MIN_CWND_PKTS = 4;

TypeId
TcpQtColFair::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::TcpQtColFair")
            .SetParent<TcpNewReno>()
            .AddConstructor<TcpQtColFair>()
            .SetGroupName("Internet")
            .AddAttribute("RttTargetAlpha",
                          "Multiplier α for Rtarget = α × minRTT  (must be > 1).",
                          DoubleValue(1.2),
                          MakeDoubleAccessor(&TcpQtColFair::SetRttTargetAlpha),
                          MakeDoubleChecker<double>(1.0))
            .AddAttribute("RttWindowLength",
                          "Duration of the minRTT filter window (probe interval).",
                          TimeValue(Seconds(10)),
                          MakeTimeAccessor(&TcpQtColFair::m_rttPropFilterLen),
                          MakeTimeChecker())
            .AddTraceSource("PredictedBytesInFlight",
                            "Predicted data-in-flight Lpred (bytes), computed each RTT cycle ",
                            MakeTraceSourceAccessor(&TcpQtColFair::m_predictedBytesInFlight),
                            "ns3::TracedValueCallback::Uint32");
    return tid;
}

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
}

TcpQtColFair::~TcpQtColFair()
{
    NS_LOG_FUNCTION(this);
}

void
TcpQtColFair::SetRttTargetAlpha(double alpha)
{
    m_rttTargetAlpha = alpha;
}

void
TcpQtColFair::PktsAcked(Ptr<TcpSocketState> tcb, uint32_t segmentsAcked, const Time& rtt)
{
    NS_LOG_FUNCTION(this << tcb << segmentsAcked << rtt);

    // Delayed ACKs can produce rtt == 0
    if (rtt.IsZero())
    {
        return;
    }

    // CHANGE 2: Exponentially Weighted Moving Average
    // constexpr double ALPHA = 0.125; // same gain as TCP's SRTT
    // if (m_srtt == Time::Max())
    // {
    //     m_srtt = rtt;
    // }
    // else
    // {
    //     m_srtt = Time::FromDouble((1.0 - ALPHA) * m_srtt.GetSeconds() + ALPHA * rtt.GetSeconds(),
    //                               Time::S);
    // }

    m_rttProp = std::min(m_rttProp, rtt);
    m_rttTarget = m_rttTargetAlpha * m_rttProp;

    NS_LOG_DEBUG("minRTT=" << m_rttProp.GetSeconds() << " Rtarget=" << m_rttTarget.GetSeconds());

    // Count valid samples per RTT window
    ++m_cntRtt;
}

void
TcpQtColFair::UpdateRttProp(Ptr<TcpSocketState> tcb)
{
    NS_LOG_FUNCTION(this << tcb);

    bool shouldUpdate = tcb->m_lastRtt >= Seconds(0) &&
                        (tcb->m_lastRtt < m_rttProp || // true propagation delay has decreased
                         m_rttPropExpired || m_rttProp == Seconds(0) || m_rttProp == Time::Max());

    if (shouldUpdate)
    {
        m_rttProp = tcb->m_lastRtt.Get();
        m_rttTarget = m_rttTargetAlpha * m_rttProp;
        // NOTE: m_rttPropStamp is intentionally NOT reset here.
        // The stamp is only reset when a full probing cycle begins
        // (inside IncreaseWindow), so the 10-s filter clock continues
        // ticking even when UpdateRttProp refreshes the value early.
    }
}

// Skip
void
TcpQtColFair::MinRttChangeDetection(Ptr<TcpSocketState> tcb)
{
    NS_LOG_FUNCTION(this << tcb);

    // Current state
    double cur_rtt = tcb->m_lastRtt.Get().GetSeconds();
    double cur_cwndInPkts = static_cast<double>(tcb->m_cWnd) / tcb->m_segmentSize;
    double cur_pktsInFlight = static_cast<double>(tcb->m_bytesInFlight) / tcb->m_segmentSize;
    double cur_time = Simulator::Now().GetSeconds();

    // dRate = rate of change of in-flight data (packets/s) between the previous and current
    // measurement points
    double dRate = cur_cwndInPkts / cur_rtt - m_prev_cwndInPkts / m_prev_rtt;
    // dFlight = change in in-flight data (packets) between the previous and current points
    double dFlight = cur_pktsInFlight - m_prev_pktsInFlight;

    double measure1;
    if (dRate != 0.0)
    {
        measure1 = dFlight / dRate;
    }
    else if (dFlight == 0.0)
    {
        measure1 = 1.0; // steady state
    }
    else
    {
        measure1 = dFlight / dRate; // dRate==0
    }

    // rate of change of in-flight data over time
    double measure2 = (cur_time - m_prev_time > 0) ? dFlight / (cur_time - m_prev_time)
                                                   : 1111.0; // sentinel for zero time delta

    // absolute RTT change
    double measure3 = std::abs(cur_rtt - m_prev_rtt);

    NS_LOG_DEBUG("t=" << cur_time << " measure1=" << measure1 << " measure2=" << measure2
                      << " measure3=" << measure3 << " cur_rtt=" << cur_rtt << " minRTT="
                      << m_rttProp.GetSeconds() << " Rtarget=" << m_rttTarget.GetSeconds()
                      << " cur_L=" << cur_pktsInFlight << " prev_L=" << m_prev_pktsInFlight);

    // Update previous-cycle snapshots
    m_prev_cwndInPkts = cur_cwndInPkts;
    m_prev_rtt = cur_rtt;
    m_prev_pktsInFlight = cur_pktsInFlight;
    m_prev_time = cur_time;
}

void
TcpQtColFair::IncreaseWindow(Ptr<TcpSocketState> tcb, uint32_t segmentsAcked)
{
    NS_LOG_FUNCTION(this << tcb << segmentsAcked);

    //  Every m_rttPropFilterLen seconds (default 10 s) we enter a probe
    //  phase: cwnd is pinned to MIN_CWND packets for approximately one
    //  minRTT so the network drains and we can measure the true propagation
    //  delay without queueing contributions.
    m_rttPropExpired = (Simulator::Now() > m_rttPropStamp + m_rttPropFilterLen);

    if (m_rttPropExpired && !m_probeRtt)
    {
        m_probeRtt = true;
        m_probeRttPropStamp = Simulator::Now();
        m_priorInFlight = tcb->m_bytesInFlight;
        tcb->m_cWnd = MIN_CWND_PKTS * tcb->m_segmentSize;

        // Set probe duration ≈ current minRTT
        m_probeRttDuration = m_rttProp;

        m_rttProp = Time::Max();
        m_rttPropStamp = Simulator::Now();

        NS_LOG_DEBUG("Probe started at t=" << Simulator::Now().GetSeconds() << "  priorInFlight="
                                           << m_priorInFlight / tcb->m_segmentSize
                                           << " pkts  duration=" << m_probeRttDuration.GetSeconds()
                                           << " s");
    }

    UpdateRttProp(tcb);

    bool probeTimeExpired = (Simulator::Now() - m_probeRttPropStamp >= m_probeRttDuration);
    bool networkDrained =
        (tcb->m_bytesInFlight <=
         MIN_CWND_PKTS *
             tcb->m_segmentSize); // prevents ending probe if buffered data is still being delivered

    if (m_probeRtt && probeTimeExpired && networkDrained)
    {
        m_probeRtt = false;
        m_usePriorInFlight = true; // triggers Lpred = 0.9×priorCwnd next cycle

        NS_LOG_DEBUG("Probe ended at t=" << Simulator::Now().GetSeconds()
                                         << "  new minRTT=" << m_rttProp.GetSeconds() << " s");
    }

    if (m_probeRtt)
    {
        return;
    }

    if (tcb->m_lastAckedSeq >= m_begSndNxt)
    {
        NS_LOG_LOGIC("RTT cycle complete – running QtColFair cwnd update.");

        if (m_cntRtt <= 2)
        {
            NS_LOG_LOGIC("Insufficient RTT samples (" << m_cntRtt << "), skipping.");
            m_begSndNxt = tcb->m_nextTxSequence;
            m_cntRtt = 0;
            return;
        }

        m_begSndNxt = tcb->m_nextTxSequence;

        double Rmin = m_rttProp.GetSeconds();
        double R = tcb->m_lastRtt.Get().GetSeconds();
        // CHANGE 2:
        // double R = m_srtt.GetSeconds();

        if (R > 1.01 * Rmin)
        {
            tcb->m_ssThresh = std::max(std::min(tcb->m_ssThresh.Get(), 9 * tcb->m_cWnd.Get() / 10),
                                       2 * tcb->m_segmentSize);
        }

        tcb->m_cWnd = ComputeCwnd(tcb);
        m_cntRtt = 0;
        return;
    }

    // Slow start phase
    if (tcb->m_cWnd < tcb->m_ssThresh && tcb->m_lastRtt.Get() < m_rttTarget)
    {
        NS_LOG_LOGIC("Slow start: cwnd=" << tcb->GetCwndInSegments()
                                         << " ssThresh=" << tcb->m_ssThresh / tcb->m_segmentSize);
        TcpNewReno::SlowStart(tcb, segmentsAcked);
        m_begSndNxt = tcb->m_nextTxSequence;
    }
}

uint32_t
TcpQtColFair::ComputeCwnd(Ptr<TcpSocketState> tcb)
{
    const uint32_t MSS = tcb->m_segmentSize;

    // Current state
    double Rmin = m_rttProp.GetSeconds();
    double Rt = m_rttTargetAlpha * Rmin;
    double R = tcb->m_lastRtt.Get().GetSeconds();

    // CHANGE 3: Adjust alpha --- START
    constexpr double ALPHA_STEP = 0.02;
    constexpr double ALPHA_MIN = 1.1;
    constexpr double ALPHA_MAX = 1.8;

    if (R > Rt)
    {
        ++m_aboveTargetCnt;
        m_belowTargetCnt = 0;
        if (m_aboveTargetCnt >= 3)
        {
            m_rttTargetAlpha = std::max(ALPHA_MIN, m_rttTargetAlpha - ALPHA_STEP);
            m_aboveTargetCnt = 0;
        }
    }
    else
    {
        ++m_belowTargetCnt;
        m_aboveTargetCnt = 0;
        if (m_belowTargetCnt >= 5)
        {
            m_rttTargetAlpha = std::min(ALPHA_MAX, m_rttTargetAlpha + ALPHA_STEP);
            m_belowTargetCnt = 0;
        }
    }
    Rt = m_rttTargetAlpha * Rmin; // recompute with updated alpha
    // CHANGE 3: Adjust alpha --- END 

    uint32_t L = tcb->m_bytesInFlight / MSS;
    uint32_t W = tcb->GetCwndInSegments(); // cwnd (packets)

    if (Rmin <= 0.0 || R <= 0.0)
    {
        return tcb->m_cWnd;
    }

    uint32_t Lpred;

    if (m_usePriorInFlight)
    {
        // post-probe recovery
        Lpred = static_cast<uint32_t>(0.9 * m_priorInFlight / MSS);
        m_usePriorInFlight = false;

        NS_LOG_DEBUG("Post-probe recovery: priorInFlight=" << m_priorInFlight / MSS
                                                           << " pkts  Lpred=" << Lpred);
    }
    else
    {
        // Normal congestion avoidance
        uint32_t decrease = static_cast<uint32_t>(std::ceil(static_cast<double>(W) * R / Rt));
        Lpred = (L + W > decrease) ? (L + W - decrease) : MIN_CWND_PKTS;
    }

    Lpred = std::max(Lpred, MIN_CWND_PKTS);

    if (Lpred == L)
    {
        Lpred = L + 1;
    }

    // CHANGE 1: for optimality: drive R towards Rt by ensuring Lpred moves in the right direction
    // if (Lpred == L)
    // {
    //     Lpred = (R < Rt) ? (L + 1) : (L > MIN_CWND_PKTS ? L - 1 : L + 1);
    // }

    m_predictedBytesInFlight = Lpred * MSS;

    int32_t delta = static_cast<int32_t>(Lpred) - static_cast<int32_t>(L);
    uint32_t Wnew = static_cast<uint32_t>(
        std::max(static_cast<int32_t>(W) + static_cast<int32_t>(std::ceil(Rmin * delta / R)),
                 static_cast<int32_t>(MIN_CWND_PKTS)));

    if (Wnew == W)
    {
        Wnew = W + 1;
    }

    NS_LOG_DEBUG("t=" << Simulator::Now().GetSeconds() << " Rmin=" << Rmin << " R=" << R << " Rt="
                      << Rt << " L=" << L << " W=" << W << " Lpred=" << Lpred << " Wnew=" << Wnew);

    return Wnew * MSS;
}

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
