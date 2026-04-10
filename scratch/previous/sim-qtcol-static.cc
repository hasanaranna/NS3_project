/*
 * sim-qtcol-static.cc
 *
 * Single-flow static scenario – Section 5.2 of:
 *   Ngwenya et al., "TCP Congestion Control Algorithm Using Queueing
 *   Theory-Based Optimality Equation", Electronics 2025, 14, 263.
 *
 * Topology (all via my-dumbbell helper):
 *
 *   sender ──(1Gbps/0.1ms)── leftRouter ══(100Mbps/20ms)══ rightRouter ──(1Gbps/0.1ms)── sink
 *                                          bottleneck
 *
 * What is measured (written to files under <output_dir>/):
 *   - cwnd (bytes)         – one value per cwnd change event
 *   - RTT (seconds)        – one value per RTT update event
 *   - bytes-in-flight      – one value per in-flight change event
 *   - Tx packet counters   – used to derive goodput / utilisation
 *
 * FILE PLACEMENT
 * --------------
 * Place this file in:
 *   ns-3.xx/scratch/sim-qtcol-static.cc
 *
 * Why scratch and not examples/?
 *   - scratch/ is for user simulation scripts.  ns-3 compiles every .cc
 *     file in scratch/ automatically; no CMakeLists.txt edit is needed.
 *   - examples/ is for officially contributed, documented example programs
 *     that are part of a module.  Files there require a CMakeLists.txt
 *     entry and are expected to stay stable across ns-3 releases.
 *   - Because this script depends on the custom my-dumbbell and tcp-qt-col
 *     modules (contrib/my-dumbbell and src/internet), scratch/ is the
 *     correct, low-friction location during development.
 *
 * Build & run (from the ns-3 root):
 *   ./ns3 build
 *   ./ns3 run "sim-qtcol-static"
 *   ./ns3 run "sim-qtcol-static --alpha=1.2 --sim_duration=50 --output_dir=results"
 */

// ── Custom modules ──────────────────────────────────────────────────────── //
#include "ns3/my-dumbbell.h"   // dumbbell topology helper

// ── ns-3 modules ────────────────────────────────────────────────────────── //
#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/flow-monitor-helper.h"
#include "ns3/internet-module.h"
#include "ns3/network-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/traffic-control-module.h"

// ── Standard library ────────────────────────────────────────────────────── //
#include <cmath>
#include <fstream>
#include <iostream>
#include <string>

using namespace ns3;

// ======================================================================== //
//  Global trace state
//  These maps are keyed by ns-3 node ID so the same tracer functions work
//  unchanged if you later add more flows.
// ======================================================================== //

// ---- Per-node output file streams ----------------------------------------
static std::map<uint32_t, Ptr<OutputStreamWrapper>> g_cwndStream;
static std::map<uint32_t, Ptr<OutputStreamWrapper>> g_rttStream;
static std::map<uint32_t, Ptr<OutputStreamWrapper>> g_inFlightStream;

// ---- Per-node "first sample" flags (write an initial t=0 row) ------------
static std::map<uint32_t, bool> g_firstCwnd;
static std::map<uint32_t, bool> g_firstRtt;
static std::map<uint32_t, bool> g_firstInFlight;

// ---- Latest cached values (shared between tracers for cross-column logs) --
static std::map<uint32_t, uint32_t> g_cwndValue;
static std::map<uint32_t, uint32_t> g_inFlightValue;
static std::map<uint32_t, double>   g_rttValue;

// ---- Packet counters (for goodput / utilisation computation) --------------
static std::map<uint32_t, uint64_t> g_txPkts;       // total transmitted packets
static std::map<uint32_t, uint64_t> g_retransPkts;  // retransmitted packets
static uint32_t g_pktSize = 1448;                    // updated on first Tx event

// ======================================================================== //
//  Helper: extract node ID from an ns-3 trace context string
//  Context format: "/NodeList/<id>/$ns3::..."
// ======================================================================== //
static uint32_t
GetNodeId(const std::string& context)
{
    const std::size_t n1 = context.find_first_of('/', 1);
    const std::size_t n2 = context.find_first_of('/', n1 + 1);
    return std::stoul(context.substr(n1 + 1, n2 - n1 - 1));
}

// ======================================================================== //
//  Trace callbacks
// ======================================================================== //

/**
 * \brief Fires on every cwnd change.
 *
 * Writes one row per event:
 *   time(s)  cwnd(bytes)  inFlight(bytes)  RTT(s)  txPkts  retransPkts  goodput(Mbps)
 *
 * Goodput here is the running average: useful data delivered / elapsed time.
 */
static void
CwndTracer(std::string context, uint32_t /*oldval*/, uint32_t newval)
{
    uint32_t nodeId = GetNodeId(context);
    g_cwndValue[nodeId] = newval;

    double now = Simulator::Now().GetSeconds();

    // Write a t=0 baseline row on the very first call.
    if (g_firstCwnd[nodeId])
    {
        *g_cwndStream[nodeId]->GetStream()
            << "# time(s) cwnd(B) inFlight(B) RTT(s) txPkts retransPkts aveGoodput(Mbps)\n";
        g_firstCwnd[nodeId] = false;
    }

    // Average goodput = useful bytes delivered / elapsed time (Mbps).
    double aveGoodput = 0.0;
    if (now > 0.0)
    {
        uint64_t usefulPkts = g_txPkts[nodeId] - g_retransPkts[nodeId];
        aveGoodput = static_cast<double>(usefulPkts) * 8.0 * g_pktSize * 1e-6 / now;
    }

    *g_cwndStream[nodeId]->GetStream()
        << now
        << " " << g_cwndValue[nodeId]
        << " " << g_inFlightValue[nodeId]
        << " " << g_rttValue[nodeId]
        << " " << g_txPkts[nodeId]
        << " " << g_retransPkts[nodeId]
        << " " << aveGoodput
        << "\n";
}

/**
 * \brief Fires on every RTT update.
 *
 * Writes: time(s)  RTT(s)
 * Also caches the latest RTT so CwndTracer and InFlightTracer can reference it.
 */
static void
RttTracer(std::string context, Time /*oldval*/, Time newval)
{
    uint32_t nodeId = GetNodeId(context);

    if (g_firstRtt[nodeId])
    {
        *g_rttStream[nodeId]->GetStream() << "# time(s) RTT(s)\n";
        g_firstRtt[nodeId] = false;
    }

    g_rttValue[nodeId] = newval.GetSeconds();
    *g_rttStream[nodeId]->GetStream()
        << Simulator::Now().GetSeconds() << " " << newval.GetSeconds() << "\n";
}

/**
 * \brief Fires on every bytes-in-flight change.
 *
 * Writes: time(s)  inFlight(bytes)  cwnd(bytes)  RTT(s)
 * Caches the latest in-flight value for CwndTracer.
 */
static void
InFlightTracer(std::string context, uint32_t /*old*/, uint32_t inFlight)
{
    uint32_t nodeId = GetNodeId(context);

    if (g_firstInFlight[nodeId])
    {
        *g_inFlightStream[nodeId]->GetStream()
            << "# time(s) inFlight(B) cwnd(B) RTT(s)\n";
        g_firstInFlight[nodeId] = false;
    }

    g_inFlightValue[nodeId] = inFlight;
    *g_inFlightStream[nodeId]->GetStream()
        << Simulator::Now().GetSeconds()
        << " " << inFlight
        << " " << g_cwndValue[nodeId]
        << " " << g_rttValue[nodeId]
        << "\n";
}

/**
 * \brief Fires on every TCP segment transmission.
 *
 * Counts total and retransmitted packets.  Skips ACK-only packets
 * (payload < 100 bytes) to avoid inflating the counter.
 */
static void
TcpTxTracer(std::string context,
            const Ptr<const Packet>     packet,
            const TcpHeader&            /*header*/,
            const Ptr<const TcpSocketBase> socket)
{
    // Only count data segments (ignore pure ACKs).
    if (packet->GetSize() <= 100)
    {
        return;
    }

    uint32_t nodeId = GetNodeId(context);
    g_pktSize = packet->GetSize(); // update in case MSS differs from default

    ++g_txPkts[nodeId];
    if (socket->GetTxBuffer()->IsHeadRetransmitted())
    {
        ++g_retransPkts[nodeId];
    }
}

// ======================================================================== //
//  Trace connection functions
//  These are scheduled at sim_start+epsilon so sockets exist before we
//  attempt to connect to their trace sources.
// ======================================================================== //

static void
TraceCwnd(std::string filename, uint32_t nodeId)
{
    AsciiTraceHelper ascii;
    g_cwndStream[nodeId] = ascii.CreateFileStream(filename);
    Config::Connect(
        "/NodeList/" + std::to_string(nodeId) +
            "/$ns3::TcpL4Protocol/SocketList/0/CongestionWindow",
        MakeCallback(&CwndTracer));
}

static void
TraceRtt(std::string filename, uint32_t nodeId)
{
    AsciiTraceHelper ascii;
    g_rttStream[nodeId] = ascii.CreateFileStream(filename);
    Config::Connect(
        "/NodeList/" + std::to_string(nodeId) +
            "/$ns3::TcpL4Protocol/SocketList/0/RTT",
        MakeCallback(&RttTracer));
}

static void
TraceInFlight(std::string filename, uint32_t nodeId)
{
    AsciiTraceHelper ascii;
    g_inFlightStream[nodeId] = ascii.CreateFileStream(filename);
    Config::Connect(
        "/NodeList/" + std::to_string(nodeId) +
            "/$ns3::TcpL4Protocol/SocketList/0/BytesInFlight",
        MakeCallback(&InFlightTracer));
}

static void
TraceTcpTx(uint32_t nodeId)
{
    Config::Connect(
        "/NodeList/" + std::to_string(nodeId) +
            "/$ns3::TcpL4Protocol/SocketList/*/Tx",
        MakeCallback(&TcpTxTracer));
}

// ======================================================================== //
//  main
// ======================================================================== //

int
main(int argc, char* argv[])
{
    // ------------------------------------------------------------------ //
    //  Simulation parameters – all match paper Section 5.1 defaults.
    //  Every parameter is exposed on the command line so you can sweep
    //  values without recompiling.
    // ------------------------------------------------------------------ //

    // Network topology
    std::string btlBW      = "100Mbps"; // bottleneck bandwidth
    std::string btlDelay   = "20ms";    // one-way propagation delay → baseRTT ≈ 40ms
    std::string accessBW   = "1Gbps";   // access link (never the bottleneck)
    std::string accessDelay = "0.1ms";  // access link delay (negligible)

    // Buffer: paper uses 5×BDP = 5 × 345 = 1725 packets as default.
    // BdpMultiplier lets you scale it from the command line for future tests.
    double   bdpMultiplier = 5.0;
    uint32_t segmentSize   = 1448; // bytes (Ethernet MTU 1500 − 52 B headers)

    // TcpQtCol alpha: paper recommends 1.2 for stability (Section 4.1).
    double alpha = 1.2;

    // Simulation time
    double simDuration = 50.0; // seconds – long enough to reach steady state
    double startTime   = 0.1;  // small offset so trace hooks attach before traffic

    // Output
    std::string outputDir = "qtcol-static-results";

    CommandLine cmd(__FILE__);
    cmd.AddValue("btlBW",        "Bottleneck bandwidth",              btlBW);
    cmd.AddValue("btlDelay",     "Bottleneck one-way propagation delay", btlDelay);
    cmd.AddValue("accessBW",     "Access link bandwidth",             accessBW);
    cmd.AddValue("accessDelay",  "Access link delay",                 accessDelay);
    cmd.AddValue("bdpMultiplier","Buffer size as a multiple of BDP",  bdpMultiplier);
    cmd.AddValue("alpha",        "TcpQtCol RTT target multiplier α",  alpha);
    cmd.AddValue("simDuration",  "Simulation duration (seconds)",     simDuration);
    cmd.AddValue("outputDir",    "Directory for output trace files",  outputDir);
    cmd.Parse(argc, argv);

    double stopTime = startTime + simDuration;

    // ------------------------------------------------------------------ //
    //  Queue size calculation
    //  BDP (packets) = BtlBW * 2*PropDelay / (8 * MSS)
    //  Paper uses 5×BDP ≈ 1725 packets for a 100Mbps / 20ms link.
    // ------------------------------------------------------------------ //
    DataRate btlRate(btlBW);
    Time     propDelay(btlDelay);

    uint32_t bdp_pkts = static_cast<uint32_t>(
        btlRate.GetBitRate() * 2.0 * propDelay.GetSeconds() / (8.0 * segmentSize));

    uint32_t queueSize_pkts = static_cast<uint32_t>(bdpMultiplier * bdp_pkts);

    std::cout << "[sim] BDP = " << bdp_pkts << " pkts"
              << "  queue = " << queueSize_pkts << " pkts"
              << "  alpha = " << alpha << "\n";

    // ------------------------------------------------------------------ //
    //  Global TCP defaults
    // ------------------------------------------------------------------ //

    // Select TcpQtCol as the congestion control algorithm.
    Config::SetDefault("ns3::TcpL4Protocol::SocketType",
                       StringValue("ns3::TcpQtCol"));

    // α for the RTT target: Rtarget = α × baseRTT.
    Config::SetDefault("ns3::TcpQtCol::RttTargetAlpha", DoubleValue(alpha));

    // TCP segment size (must match dumbbell helper).
    Config::SetDefault("ns3::TcpSocket::SegmentSize", UintegerValue(segmentSize));

    // Send/receive buffers large enough to never limit cwnd.
    // Paper Section 5.1: > 3795 packets = 11×BDP×MSS ≈ 55 MB.
    Config::SetDefault("ns3::TcpSocket::SndBufSize", UintegerValue(62914560));
    Config::SetDefault("ns3::TcpSocket::RcvBufSize", UintegerValue(62914560));

    // Initial cwnd = 10 segments (RFC 6928 default).
    Config::SetDefault("ns3::TcpSocket::InitialCwnd", UintegerValue(10));

    // Delayed ACK count = 2 (standard Linux default).
    Config::SetDefault("ns3::TcpSocket::DelAckCount", UintegerValue(2));

    // Access and edge queues hold at most 1 packet so they never add
    // unexpected buffering on the non-bottleneck links.
    Config::SetDefault("ns3::DropTailQueue<Packet>::MaxSize", StringValue("1p"));

    // ------------------------------------------------------------------ //
    //  Build the dumbbell topology
    //  1 flow, no packet errors (ideal static channel).
    // ------------------------------------------------------------------ //
    dumbbell topo(1,             // num_flows
                  btlBW,
                  btlDelay,
                  accessBW,
                  accessDelay,
                  "PfifoFastQueueDisc",
                  queueSize_pkts,
                  0.0,           // error_p = 0.0 → ideal channel
                  startTime,
                  stopTime);

    topo.printTopologyConfirmation();

    // ------------------------------------------------------------------ //
    //  Output directory
    // ------------------------------------------------------------------ //
    std::string dir = outputDir + "/TcpQtCol_" +
                      std::to_string(static_cast<int>(alpha * 10)) + "/";
    if (system(("mkdir -p " + dir).c_str()) != 0)
    {
        NS_FATAL_ERROR("Could not create output directory: " << dir);
    }

    // ------------------------------------------------------------------ //
    //  Schedule trace connections
    //  Scheduled slightly after startTime so sockets are fully created.
    // ------------------------------------------------------------------ //
    uint32_t senderNodeId = topo.GetLeftLeaf(0)->GetId();

    // Initialise per-node maps so tracers don't read uninitialised values.
    g_firstCwnd[senderNodeId]     = true;
    g_firstRtt[senderNodeId]      = true;
    g_firstInFlight[senderNodeId] = true;
    g_cwndValue[senderNodeId]     = 0;
    g_inFlightValue[senderNodeId] = 0;
    g_rttValue[senderNodeId]      = 0.0;
    g_txPkts[senderNodeId]        = 0;
    g_retransPkts[senderNodeId]   = 0;

    double traceStart = startTime + 1e-5; // just after app start

    Simulator::Schedule(Seconds(traceStart), &TraceCwnd,
                        dir + "cwnd.data", senderNodeId);

    Simulator::Schedule(Seconds(traceStart), &TraceRtt,
                        dir + "rtt.data", senderNodeId);

    Simulator::Schedule(Seconds(traceStart), &TraceInFlight,
                        dir + "inflight.data", senderNodeId);

    Simulator::Schedule(Seconds(traceStart), &TraceTcpTx, senderNodeId);

    // ------------------------------------------------------------------ //
    //  Run
    // ------------------------------------------------------------------ //
    Simulator::Stop(Seconds(stopTime));
    Simulator::Run();
    Simulator::Destroy();

    std::cout << "[sim] Done. Trace files written to: " << dir << "\n";
    return 0;
}