#include "ns3/applications-module.h"
#include "ns3/config.h"
#include "ns3/core-module.h"
#include "ns3/data-rate.h"
#include "ns3/internet-module.h"
#include "ns3/my-dumbbell.h"
#include "ns3/network-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/tcp-header.h"
#include "ns3/traffic-control-module.h"

#include <cmath>
#include <fstream>
#include <iostream>
#include <map>
#include <string>
#include <vector>

using namespace ns3;

static std::string dir; // Output directory for traces
static bool firstAgg = true;
static std::map<uint32_t, bool> firstCwnd;
static std::map<uint32_t, bool> firstInFlight;
static std::map<uint32_t, bool> firstRtt;
static std::map<uint32_t, Ptr<OutputStreamWrapper>> cWndStream;
static Ptr<OutputStreamWrapper> AggStream;

static std::map<uint32_t, uint32_t> cWndValue;
static std::map<uint32_t, uint32_t> inFlightValue;
static std::map<uint32_t, double> RttValue;

static uint64_t AggTxPkts = 0;
static uint64_t AggRetransPkts = 0;
static uint32_t pktsize = 1448; 

static std::map<uint32_t, uint64_t> TxPkts;
static std::map<uint32_t, uint64_t> RetransPkts;

// Per-node flags to avoid duplicate callback registration while retrying
static std::map<uint32_t, bool> g_cwndTraceConnected;
static std::map<uint32_t, bool> g_rttTraceConnected;
static std::map<uint32_t, bool> g_inFlightTraceConnected;
static std::map<uint32_t, bool> g_txTraceConnected;

std::string transport_prot = "TcpWestwoodPlus";
double error_p = 0.0;
bool tracing = true;
bool DoFairness = false;
uint8_t num_flows = 1;
std::string queue_disc_type = "PfifoFastQueueDisc";
const uint32_t SEGMENT_SIZE = 1448; 

std::string btlBW = "10Mbps";
std::string accessBW = "10Gbps";
std::string btlDelay = "100ms";
std::string accessDelay = "0.01ms";
double BdpMultiplier = 5.0;  // Queue size as multiple of BDP
double sim_duration = 200.0; // Seconds
std::string sim_name = "default";
double rttTargetAlpha = 1.5; 

// Used by all trace callbacks to identify which sender/receiver is being traced
static uint32_t
GetNodeIdFromContext(const std::string& context)
{
    const std::size_t n1 = context.find_first_of('/', 1);
    const std::size_t n2 = context.find_first_of('/', n1 + 1);
    return std::stoul(context.substr(n1 + 1, n2 - n1 - 1));
}

// Computes throughput, goodput, and cost metrics
static void
CwndTracer(std::string context, uint32_t oldval [[maybe_unused]], uint32_t newval)
{
    uint32_t nodeId = GetNodeIdFromContext(context);

    static std::map<uint32_t, double> last_time;
    static double now_time;
    static double agg_last_time;
    static double last_aggcWnd;
    // Instantaneous Throughput: Calculates how many bits were sent since the last update, divided by the time interval, in Mbps.
    static std::map<uint32_t, double> insThroughput;
    static double insAggThroughput;
    // Average Throughput: Total bits sent so far divided by total time.
    static std::map<uint32_t, double> aveThroughput;
    static double aveAggThroughput;
    // Instantaneous Goodput: Like throughput, but only counts non-retransmitted packets.
    static std::map<uint32_t, double> insGoodput;
    static double insAggGoodput;
    // Average Goodput: Total non-retransmitted bits divided by total time.
    static std::map<uint32_t, double> aveGoodput;
    static double aveAggGoodput;
    static std::map<uint32_t, uint64_t> last_TxPkts;
    static uint64_t last_AggTxPkts;
    static std::map<uint32_t, uint64_t> last_RetransPkts;
    static uint64_t last_AggRetransPkts;
    static std::map<uint32_t, uint64_t> last_cWndValue;

    cWndValue[nodeId] = newval;
    now_time = Simulator::Now().GetSeconds();
    // If this is the first time for this node, 
    // initializes previous values and sets the firstCwnd flag to false.
    if (firstCwnd[nodeId])
    {
        last_time[nodeId] = now_time;
        insThroughput[nodeId] = 0;
        aveThroughput[nodeId] = 0;
        last_TxPkts[nodeId] = 0;
        last_RetransPkts[nodeId] = 0;
        firstCwnd[nodeId] = false;
        last_cWndValue[nodeId] = 0;
    }

    // Compute Per-Flow Throughput and Goodput
    if (now_time - last_time[nodeId] > 0)
    {
        insThroughput[nodeId] = (TxPkts[nodeId] - last_TxPkts[nodeId]) * 8 * pktsize * 1e-6 /
                                (now_time - last_time[nodeId]);
        aveThroughput[nodeId] = TxPkts[nodeId] * 8 * pktsize * 1e-6 / now_time;

        insGoodput[nodeId] = ((TxPkts[nodeId] - RetransPkts[nodeId]) -
                              (last_TxPkts[nodeId] - last_RetransPkts[nodeId])) *
                             8 * pktsize * 1e-6 / (now_time - last_time[nodeId]);
        aveGoodput[nodeId] = (TxPkts[nodeId] - RetransPkts[nodeId]) * 8 * pktsize * 1e-6 / now_time;

        last_TxPkts[nodeId] = TxPkts[nodeId];
        last_RetransPkts[nodeId] = RetransPkts[nodeId];
        last_time[nodeId] = now_time;
    }

    // Summed over all flows
    if (now_time - agg_last_time > 0)
    {
        insAggThroughput =
            (AggTxPkts - last_AggTxPkts) * 8 * pktsize * 1e-6 / (now_time - agg_last_time);
        aveAggThroughput = AggTxPkts * 8 * pktsize * 1e-6 / now_time;

        insAggGoodput = ((AggTxPkts - AggRetransPkts) - (last_AggTxPkts - last_AggRetransPkts)) *
                        8 * pktsize * 1e-6 / (now_time - agg_last_time);
        aveAggGoodput = (AggTxPkts - AggRetransPkts) * 8 * pktsize * 1e-6 / now_time;

        last_AggTxPkts = AggTxPkts;
        last_AggRetransPkts = AggRetransPkts;
        agg_last_time = now_time;
    }

    DataRate BW(btlBW);
    Time delay(btlDelay);
    double RTT = 2 * delay.GetSeconds();
    double Rt = rttTargetAlpha * RTT;
    double bdp = BW.GetBitRate() * Rt / 8 / 1448.0;

    double cost = ((inFlightValue[nodeId] / 1448.0 / bdp - 1) / inFlightValue.size()) *     // how far in-flight data is from BDP
                      ((inFlightValue[nodeId] / 1448.0 / bdp - 1) / inFlightValue.size()) +
                  (RttValue[nodeId] - Rt) * (RttValue[nodeId] - Rt) +   // How far the RTT is from the target RTT
                  ((cWndValue[nodeId] / 1448.0 - last_cWndValue[nodeId] / 1448.0) / bdp) *      // How much the cWnd changed
                      ((cWndValue[nodeId] / 1448.0 - last_cWndValue[nodeId] / 1448.0) / bdp);

    *cWndStream[nodeId]->GetStream()
        << now_time << " " << cWndValue[nodeId] << " " << inFlightValue[nodeId] << " "
        << RttValue[nodeId] << " " << insThroughput[nodeId] << " " << aveThroughput[nodeId] << " "
        << insGoodput[nodeId] << " " << aveGoodput[nodeId] << " " << TxPkts[nodeId] << " "
        << RetransPkts[nodeId] << " " << cost << std::endl;

    std::cout << now_time << " NodeId=" << nodeId
              << " inFlightValue=" << inFlightValue[nodeId] / 1448 << "pkts"
              << " RttValue=" << RttValue[nodeId] << "s"
              << " aveGoodput=" << std::ceil(100 * aveGoodput[nodeId]) / 100 << "Mbps"
              << " cost=" << std::ceil(1000 * cost) / 1000 << std::endl;

    double aggcWnd = 0;
    for (auto it = cWndValue.begin(); it != cWndValue.end(); it++)
    {
        aggcWnd = aggcWnd + it->second;
    }

    double agginFlight = 0;
    for (auto it = inFlightValue.begin(); it != inFlightValue.end(); it++)
    {
        agginFlight = agginFlight + it->second;
    }

    double sumRtt = 0;
    for (auto it = RttValue.begin(); it != RttValue.end(); it++)
    {
        sumRtt = sumRtt + it->second;
    }
    double aveRtt = sumRtt / RttValue.size();

    double fairness = 0.0;
    double sum_x = 0.0, sum_x2 = 0.0;
    for (auto it = aveThroughput.begin(); it != aveThroughput.end(); it++)
    {
        sum_x = sum_x + it->second;
        sum_x2 = sum_x2 + (it->second) * (it->second);
    }
    fairness = (sum_x * sum_x / sum_x2) / aveThroughput.size();
    if (isnan(fairness))
    {
        fairness = 0;
    }

    double aggcost = (agginFlight / 1448.0 / bdp - 1) * (agginFlight / 1448.0 / bdp - 1) +
                     (aveRtt - Rt) * (aveRtt - Rt) +
                     ((aggcWnd / 1448.0 - last_aggcWnd / 1448.0) / bdp) *
                         ((aggcWnd / 1448.0 - last_aggcWnd / 1448.0) / bdp);

    if (firstAgg)
    {
        *AggStream->GetStream() << "| now_time "
                                << "| aggcWnd "
                                << "| agginFlight "
                                << "| aveRtt "
                                << "| insAggThroughput "
                                << "| aveAggThroughput "
                                << "| insAggGoodput "
                                << "| aveAggGoodput "
                                << "| AggTxPkts "
                                << "| AggRetransPkts "
                                << "| fairness "
                                << "| aggcost |" << std::endl;
        firstAgg = false;
    }

    *AggStream->GetStream() << now_time << " " << aggcWnd << " " << agginFlight << " " << aveRtt
                            << " " << insAggThroughput << " " << aveAggThroughput << " "
                            << insAggGoodput << " " << aveAggGoodput << " " << AggTxPkts << " "
                            << AggRetransPkts << " " << fairness << " " << aggcost << std::endl;

    std::cout << now_time << " NodeId=" << nodeId << " agginFlight=" << agginFlight / 1448 << "pkts"
              << " aggcWnd=" << aggcWnd / 1448 << "pkts"
              << " aveRtt=" << aveRtt << "s"
              << " sumRtt=" << sumRtt << "s" << std::endl
              << " aveAggGoodput=" << std::ceil(100 * aveAggGoodput) / 100 << "Mbps"
              << " aveAggThroughput=" << std::ceil(100 * aveAggThroughput) / 100 << "Mbps"
              << std::endl
              << " fairness=" << std::ceil(100 * fairness) / 100 << std::endl;
    // getchar();

    last_cWndValue[nodeId] = cWndValue[nodeId];
    last_aggcWnd = aggcWnd;
}

static void
RttTracer(std::string context, Time oldval [[maybe_unused]], Time newval)
{
    uint32_t nodeId = GetNodeIdFromContext(context);

    RttValue[nodeId] = newval.GetSeconds();

    if (firstRtt[nodeId])
    {
        firstRtt[nodeId] = false;
    }
}

static void
InFlightTracer(std::string context, uint32_t old [[maybe_unused]], uint32_t inFlight)
{
    uint32_t nodeId = GetNodeIdFromContext(context);

    inFlightValue[nodeId] = inFlight;

    if (firstInFlight[nodeId])
    {
        firstInFlight[nodeId] = false;
    }
}

// Counts total transmitted packets and identifies retransmissions to compute goodput
static void
TcpTxDataTracer(std::string context,
                const Ptr<const Packet> packet,
                const TcpHeader& header [[maybe_unused]],
                const Ptr<const TcpSocketBase> socket)
{
    uint32_t nodeId = GetNodeIdFromContext(context);

    // Only count data segments (skip pure ACKs with payload < 100 bytes)
    if (packet->GetSize() > 100)
    {
        pktsize = packet->GetSize();
        AggTxPkts += 1;
        TxPkts[nodeId] += 1;

        // Count retransmissions
        if (socket->GetTxBuffer()->IsHeadRetransmitted())
        {
            AggRetransPkts += 1;
            RetransPkts[nodeId] += 1;
        }
    }
}

// Connect cwnd trace source to tracing callback
static void
TraceCwnd(const std::string& cwnd_tr_file_name, uint32_t nodeId)
{
    if (g_cwndTraceConnected[nodeId])
    {
        return;
    }
    if (!cWndStream[nodeId])
    {
        AsciiTraceHelper ascii;
        cWndStream[nodeId] = ascii.CreateFileStream(cwnd_tr_file_name);
    }

    const bool connected =
        Config::ConnectFailSafe("/NodeList/" + std::to_string(nodeId) +
                                    "/$ns3::TcpL4Protocol/SocketList/0/CongestionWindow",
                                MakeCallback(&CwndTracer));
    g_cwndTraceConnected[nodeId] = connected;
}

// Connect RTT trace source to tracing callback
static void
TraceRtt(std::string rtt_tr_file_name [[maybe_unused]], uint32_t nodeId)
{
    if (g_rttTraceConnected[nodeId])
    {
        return;
    }
    // RTT is cached for use in CwndTracer only
    g_rttTraceConnected[nodeId] = Config::ConnectFailSafe(
        "/NodeList/" + std::to_string(nodeId) + "/$ns3::TcpL4Protocol/SocketList/0/RTT",
        MakeCallback(&RttTracer));
}

// Connect bytes-in-flight trace source to tracing callback
static void
TraceInFlight(std::string in_flight_file_name [[maybe_unused]], uint32_t nodeId)
{
    if (g_inFlightTraceConnected[nodeId])
    {
        return;
    }
    // in-flight data is cached for use in CwndTracer only
    g_inFlightTraceConnected[nodeId] = Config::ConnectFailSafe(
        "/NodeList/" + std::to_string(nodeId) + "/$ns3::TcpL4Protocol/SocketList/0/BytesInFlight",
        MakeCallback(&InFlightTracer));
}

// Connect TCP transmission trace source to tracing callback
static void
TraceTcpTxData(uint32_t nodeId)
{
    if (g_txTraceConnected[nodeId])
    {
        return;
    }
    g_txTraceConnected[nodeId] = Config::ConnectFailSafe("/NodeList/" + std::to_string(nodeId) +
                                                             "/$ns3::TcpL4Protocol/SocketList/*/Tx",
                                                         MakeCallback(&TcpTxDataTracer));
}

static void
TryAttachSocketTraces(const std::string& cwndFile,
                      const std::string& rttFile,
                      const std::string& inFlightFile,
                      uint32_t nodeId,
                      uint32_t attempt)
{
    TraceCwnd(cwndFile, nodeId);
    TraceRtt(rttFile, nodeId);
    TraceInFlight(inFlightFile, nodeId);
    TraceTcpTxData(nodeId);

    const bool allConnected = g_cwndTraceConnected[nodeId] && g_rttTraceConnected[nodeId] &&
                              g_inFlightTraceConnected[nodeId] && g_txTraceConnected[nodeId];
    if (allConnected)
    {
        return;
    }

    if (attempt >= 5000)
    {
        NS_FATAL_ERROR("Failed to attach one or more socket traces for node " << nodeId);
    }

    // Retry until application/socket objects are instantiated.
    Simulator::Schedule(Seconds(0.001),
                        &TryAttachSocketTraces,
                        cwndFile,
                        rttFile,
                        inFlightFile,
                        nodeId,
                        attempt + 1);
}

// Output: Per-flow and aggregated trace files (cwnd, RTT, in-flight, throughput)
int
main(int argc, char* argv[])
{
    CommandLine cmd(__FILE__);
    cmd.AddValue("transport_prot",
                 "Transport protocol to use: TcpNewReno, TcpLinuxReno, "
                 "TcpHybla, TcpHighSpeed, TcpHtcp, TcpVegas, TcpScalable, TcpVeno, "
                 "TcpBic, TcpYeah, TcpIllinois, TcpWestwood, TcpWestwoodPlus, TcpLedbat, "
                 "TcpLp, TcpDctcp, TcpCubic, TcpBbr, TcpBbrV2, TcpQtCol, TcpQtColFair",
                 transport_prot);
    cmd.AddValue("error_p", "Packet error rate", error_p);
    cmd.AddValue("btlBW", "Bottleneck bandwidth", btlBW);
    cmd.AddValue("btlDelay", "Bottleneck delay", btlDelay);
    cmd.AddValue("accessBW", "Access link bandwidth", accessBW);
    cmd.AddValue("accessDelay", "Access link delay", accessDelay);
    cmd.AddValue("sim_name", "Prefix of output trace file", sim_name);
    cmd.AddValue("queue_disc_type", "Queue Disc Type", queue_disc_type);
    cmd.AddValue("BdpMultiplier", "Size of the Queue Disc", BdpMultiplier);
    cmd.AddValue("num_flows", "Number of flows", num_flows);
    cmd.AddValue("sim_duration", "simulation duration in seconds", sim_duration);
    cmd.AddValue("rttTargetAlpha", "simulation duration in seconds", rttTargetAlpha);
    cmd.AddValue("DoFairness", "Enable fairness analysis", DoFairness);
    cmd.Parse(argc, argv);

    // Ensure no hidden buffering on non-bottleneck links
    Config::SetDefault("ns3::DropTailQueue<Packet>::MaxSize", StringValue("1p"));
    
    TypeId tid;
    if (!TypeId::LookupByNameFailSafe("ns3::" + transport_prot, &tid))
    {
        NS_FATAL_ERROR("TCP variant '" << transport_prot << "' not found or not registered. "
                       << "Ensure it is compiled and linked with ns-3. "
                       << "If using TcpQtCol or TcpQtColFair, rebuild ns-3 with: './ns3 clean && ./ns3'");
    }
    Config::SetDefault("ns3::TcpL4Protocol::SocketType", StringValue("ns3::" + transport_prot));
    Config::SetDefault("ns3::TcpSocket::SndBufSize", UintegerValue(1073741824));
    Config::SetDefault("ns3::TcpSocket::RcvBufSize", UintegerValue(1073741824));
    Config::SetDefault("ns3::TcpSocket::InitialCwnd", UintegerValue(10));
    Config::SetDefault("ns3::TcpSocket::DelAckCount", UintegerValue(2));
    Config::SetDefault("ns3::TcpSocket::SegmentSize", UintegerValue(SEGMENT_SIZE));

    if (transport_prot == "TcpQtCol")
    {
        Config::SetDefault("ns3::TcpQtCol::RttTargetAlpha", DoubleValue(rttTargetAlpha));
        std::cout << " transport_prot = " << transport_prot << "_" << rttTargetAlpha << "minRTT"
                  << std::endl;
    }
    else if (transport_prot == "TcpQtColFair")
    {
        Config::SetDefault("ns3::TcpQtColFair::RttTargetAlpha", DoubleValue(rttTargetAlpha));
        std::cout << " transport_prot = " << transport_prot << "_" << rttTargetAlpha << "minRTT"
                  << std::endl;
    }
    else
    {
        std::cout << " transport_prot = " << transport_prot << std::endl;
    }

    double start_time = 0.1;
    double stop_time = start_time + sim_duration;

    DataRate access_b(accessBW);
    DataRate bottle_b(btlBW);
    Time access_d(accessDelay);
    Time bottle_d(btlDelay);

    // Calculate queue size in packets:
    // BDP = BW * 2*PropDelay / (8 * MSS); queue = BdpMultiplier * BDP
    double rtt_seconds = 2.0 * bottle_d.GetSeconds();
    uint32_t queueSize_bytes = static_cast<uint32_t>(
        BdpMultiplier * (std::min(access_b, bottle_b).GetBitRate() / 8.0) * rtt_seconds);
    uint32_t queueSize_pkts = queueSize_bytes / SEGMENT_SIZE;

    dumbbell dumbbellSim(num_flows,
                         btlBW,
                         btlDelay,
                         accessBW,
                         accessDelay,
                         queue_disc_type,
                         queueSize_pkts,
                         error_p,
                         start_time,
                         stop_time);

    std::cout << "[topo] Dumbbell created: " << static_cast<uint32_t>(num_flows) << " flow(s), "
              << "queue = " << queueSize_pkts << " pkts" << std::endl;

    std::string file_transport_prot = transport_prot;
    if (transport_prot == "TcpQtCol" || transport_prot == "TcpQtColFair")
    {
        uint32_t num1 = rttTargetAlpha * 10;
        uint32_t num2 = num1 / 10;
        uint32_t num3 = num1 % 10;
        file_transport_prot = file_transport_prot + "_" + std::to_string(num2) + "." +
                              std::to_string(num3) + "minRTT";
    }

    std::string file_prefix = file_transport_prot + "-" + std::to_string(num_flows) + "-flows-" +
                              btlBW + "-" + btlDelay + "-" + std::to_string(queueSize_pkts) + "p";

    dir = sim_name + "/" + file_transport_prot + "/" + std::to_string(num_flows) + "-flows/" +
          btlBW + "-" + btlDelay + "/" + std::to_string(queueSize_pkts) + "p-btlqueue/";
    std::string dirToSave = "mkdir -p " + dir;

    if (system(dirToSave.c_str()) == -1)
    {
        exit(1);
    }

    if (tracing)
    {
        AsciiTraceHelper ascii;
        std::string cwnd_tr_file_name = dir + file_prefix + "-Agg" + "-cwnd.data";
        AggStream = ascii.CreateFileStream(cwnd_tr_file_name);

        for (uint16_t index = 0; index < num_flows; index++)
        {
            uint32_t source_nodeId = dumbbellSim.GetLeftLeaf(index)->GetId();

            std::string flowString;

            flowString = "-flow" + std::to_string(index);

            TxPkts[source_nodeId] = 0;
            RetransPkts[source_nodeId] = 0;
            cWndValue[source_nodeId] = 0;
            inFlightValue[source_nodeId] = 0;
            RttValue[source_nodeId] = 0;
            g_cwndTraceConnected[source_nodeId] = false;
            g_rttTraceConnected[source_nodeId] = false;
            g_inFlightTraceConnected[source_nodeId] = false;
            g_txTraceConnected[source_nodeId] = false;

            Simulator::Schedule(Seconds(start_time * index + 0.00001),
                                &TryAttachSocketTraces,
                                dir + file_prefix + flowString + "-cwnd.data",
                                dir + file_prefix + flowString + "-rtt.data",
                                dir + file_prefix + flowString + "-inflight.data",
                                source_nodeId,
                                0);
        }
    }
    std::cout << "[sim] Trace scheduled for " << static_cast<uint32_t>(num_flows) << " flow(s)"
              << std::endl;

    Simulator::Stop(Seconds(sim_duration));
    std::cout << "[sim] Running simulation for " << Seconds(sim_duration).GetSeconds() << " seconds"
              << std::endl;
    Simulator::Run();
    std::cout << "[sim] Completed. Traces written to: " << dir << std::endl;

    Simulator::Destroy();
    return 0;
}
