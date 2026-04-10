// AODV  (reactive ad-hoc routing, handles topology changes)
// TcpQtColFair (not TcpQtCol) for mobile scenarios

#include "ns3/aodv-module.h"
#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/energy-module.h"
#include "ns3/flow-monitor-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/wifi-module.h"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>
#include <vector>

using namespace ns3;
using namespace ns3::energy;

static constexpr double   TX_RANGE_M  = 100.0; // TX range (metres)
static constexpr uint32_t TCP_MSS     = 1448;  
static constexpr uint32_t PKT_PAYLOAD = 512;   // OnOff application payload (bytes)

static std::string g_transportProt  = "TcpCubic"; 
static double      g_rttTargetAlpha = 1.2;         
static uint32_t    g_nNodes         = 40;           
static uint32_t    g_nFlows         = 20;           
static uint32_t    g_pktPerSec      = 200;          // OnOff packet rate per source
static double      g_nodeSpeed      = 15.0;         // in m/s
static double      g_simDuration    = 100.0;        
static uint32_t    g_seed           = 1;            // RNG seed for reproducibility
static std::string g_simName        = "../results/80211"; 

static std::string g_dir;
// Per-flow cwnd trace output streams
static std::map<uint32_t, Ptr<OutputStreamWrapper>> g_cwndStream;

// Per-node state for trace callbacks (indexed by node ID)
static std::map<uint32_t, uint32_t> g_cwndValue;
static std::map<uint32_t, uint32_t> g_inFlightValue;
static std::map<uint32_t, double>   g_rttValue;

// Packet counters (updated by TcpTxTracer, used for goodput calculation)
static std::map<uint32_t, uint64_t> g_txPkts;
static std::map<uint32_t, uint64_t> g_retransPkts;

// Write a column header on the very first callback
static std::map<uint32_t, bool> g_firstCwnd;

// Guard flags: prevent duplicate trace connection attempts
static std::map<uint32_t, bool> g_cwndConnected;
static std::map<uint32_t, bool> g_rttConnected;
static std::map<uint32_t, bool> g_inFlightConnected;
static std::map<uint32_t, bool> g_txConnected;

//  Helper: extract node ID from an ns-3 trace context string
static uint32_t
GetNodeId(const std::string& context)
{
    const std::size_t n1 = context.find_first_of('/', 1);
    const std::size_t n2 = context.find_first_of('/', n1 + 1);
    return std::stoul(context.substr(n1 + 1, n2 - n1 - 1));
}

// Congestion window trace callback: writes a row to the per-flow cwnd file for each cwnd update event.
static void
CwndTracer(std::string context, uint32_t /*oldval*/, uint32_t newval)
{
    uint32_t nodeId = GetNodeId(context);
    g_cwndValue[nodeId] = newval;

    static std::map<uint32_t, double>   lastTime;
    static std::map<uint32_t, uint64_t> lastTxPkts;
    static std::map<uint32_t, uint64_t> lastRetransPkts;

    double now = Simulator::Now().GetSeconds();

    // First call for this node: write header and initialise accumulators 
    if (g_firstCwnd[nodeId])
    {
        *g_cwndStream[nodeId]->GetStream()
            << "# time(s) cwnd(B) inflight(B) RTT(s)"
            << " insThroughput(Mbps) aveThroughput(Mbps)"
            << " insGoodput(Mbps) aveGoodput(Mbps)"
            << " txPkts retransPkts\n";
        lastTime[nodeId]        = now;
        lastTxPkts[nodeId]      = 0;
        lastRetransPkts[nodeId] = 0;
        g_firstCwnd[nodeId]     = false;
    }

    double insThroughput = 0.0;
    double aveThroughput = 0.0;
    double insGoodput    = 0.0;
    double aveGoodput    = 0.0;

    double dt = now - lastTime[nodeId];
    if (dt > 0.0)
    {
        // Instantaneous = packets sent in interval × payload × 8 / elapsed time
        insThroughput = (g_txPkts[nodeId] - lastTxPkts[nodeId]) *
                        8.0 * PKT_PAYLOAD * 1e-6 / dt;   // Mbps

        // Average since t=0
        aveThroughput = (now > 0.0)
                            ? g_txPkts[nodeId] * 8.0 * PKT_PAYLOAD * 1e-6 / now
                            : 0.0;

        // Goodput excludes retransmissions
        uint64_t usefulNow  = g_txPkts[nodeId]  - g_retransPkts[nodeId];
        uint64_t usefulLast = lastTxPkts[nodeId] - lastRetransPkts[nodeId];
        insGoodput = (usefulNow - usefulLast) * 8.0 * PKT_PAYLOAD * 1e-6 / dt;
        aveGoodput = (now > 0.0)
                         ? usefulNow * 8.0 * PKT_PAYLOAD * 1e-6 / now
                         : 0.0;

        lastTxPkts[nodeId]      = g_txPkts[nodeId];
        lastRetransPkts[nodeId] = g_retransPkts[nodeId];
        lastTime[nodeId]        = now;
    }

    *g_cwndStream[nodeId]->GetStream()
        << now
        << " " << g_cwndValue[nodeId]
        << " " << g_inFlightValue[nodeId]
        << " " << g_rttValue[nodeId]
        << " " << insThroughput
        << " " << aveThroughput
        << " " << insGoodput
        << " " << aveGoodput
        << " " << g_txPkts[nodeId]
        << " " << g_retransPkts[nodeId]
        << "\n";
}

// RTT trace callback: caches the latest RTT for CwndTracer. 
static void
RttTracer(std::string context, Time /*oldval*/, Time newval)
{
    g_rttValue[GetNodeId(context)] = newval.GetSeconds();
}

//  Trace callback: bytes-in-flight update
static void
InFlightTracer(std::string context, uint32_t /*old*/, uint32_t inFlight)
{
    g_inFlightValue[GetNodeId(context)] = inFlight;
}

//  Trace callback: TCP segment transmitted
static void
TcpTxTracer(std::string context,
            const Ptr<const Packet>        packet,
            const TcpHeader&               /*header*/,
            const Ptr<const TcpSocketBase> socket)
{
    if (packet->GetSize() < 10)
    {
        return; // skip pure ACKs
    }

    uint32_t nodeId = GetNodeId(context);
    ++g_txPkts[nodeId];

    if (socket->GetTxBuffer()->IsHeadRetransmitted())
    {
        ++g_retransPkts[nodeId];
    }
}

// Trace Connection Helpers: each function connects one trace source for one node
static void
ConnectCwnd(const std::string& filename, uint32_t nodeId)
{
    if (g_cwndConnected[nodeId])
    {
        return;
    }
    AsciiTraceHelper ascii;
    g_cwndStream[nodeId] = ascii.CreateFileStream(filename);
    g_cwndConnected[nodeId] = Config::ConnectFailSafe(
        "/NodeList/" + std::to_string(nodeId) +
            "/$ns3::TcpL4Protocol/SocketList/0/CongestionWindow",
        MakeCallback(&CwndTracer));
}

static void
ConnectRtt(uint32_t nodeId)
{
    if (g_rttConnected[nodeId])
    {
        return;
    }
    g_rttConnected[nodeId] = Config::ConnectFailSafe(
        "/NodeList/" + std::to_string(nodeId) +
            "/$ns3::TcpL4Protocol/SocketList/0/RTT",
        MakeCallback(&RttTracer));
}

static void
ConnectInFlight(uint32_t nodeId)
{
    if (g_inFlightConnected[nodeId])
    {
        return;
    }
    g_inFlightConnected[nodeId] = Config::ConnectFailSafe(
        "/NodeList/" + std::to_string(nodeId) +
            "/$ns3::TcpL4Protocol/SocketList/0/BytesInFlight",
        MakeCallback(&InFlightTracer));
}

static void
ConnectTcpTx(uint32_t nodeId)
{
    if (g_txConnected[nodeId])
    {
        return;
    }
    g_txConnected[nodeId] = Config::ConnectFailSafe(
        "/NodeList/" + std::to_string(nodeId) +
            "/$ns3::TcpL4Protocol/SocketList/*/Tx",
        MakeCallback(&TcpTxTracer));
}

//  Attempts to connect all four trace sources for one sender node
static void
TryAttachSocketTraces(const std::string& cwndFile,
                      uint32_t           nodeId,
                      uint32_t           attempt)
{
    ConnectCwnd(cwndFile, nodeId);
    ConnectRtt(nodeId);
    ConnectInFlight(nodeId);
    ConnectTcpTx(nodeId);

    bool allConnected = g_cwndConnected[nodeId]    &&
                        g_rttConnected[nodeId]      &&
                        g_inFlightConnected[nodeId] &&
                        g_txConnected[nodeId];

    if (allConnected)
    {
        std::cout << "[trace] All traces attached for node " << nodeId << "\n";
        return;
    }

    if (attempt >= 5000)
    {
        NS_FATAL_ERROR("Could not attach TCP traces for node " << nodeId
                       << " after 5000 attempts. Check that the TCP socket "
                       << "was created and the CCA is registered.");
    }

    Simulator::Schedule(Seconds(0.001),
                        &TryAttachSocketTraces,
                        cwndFile,
                        nodeId,
                        attempt + 1);
}

//  Called at end of simulation.  Reads remaining energy from each
//  BasicEnergySource and writes a CSV with per-node consumption.
static void
WriteEnergyResults(const EnergySourceContainer& sources,
                   const std::string&            filepath)
{
    std::ofstream ofs(filepath);
    ofs << "nodeId,initialEnergyJ,remainingEnergyJ,consumedEnergyJ\n";

    for (uint32_t i = 0; i < sources.GetN(); ++i)
    {
        Ptr<BasicEnergySource> src =
            DynamicCast<BasicEnergySource>(sources.Get(i));
        if (!src)
        {
            continue;
        }

        double initial   = src->GetInitialEnergy();
        double remaining = src->GetRemainingEnergy();
        double consumed  = initial - remaining;

        ofs << src->GetNode()->GetId()
            << "," << std::fixed << std::setprecision(6)
            << initial   << ","
            << remaining << ","
            << consumed  << "\n";
    }

    std::cout << "[energy] Written: " << filepath << "\n";
}

//  Records the parameters of this simulation run 
static void
WriteConfigResults(const std::string& filepath)
{
    std::ofstream ofs(filepath);
    ofs << "scenario,transport_prot,rttTargetAlpha,nNodes,nFlows,"
           "pktPerSec,nodeSpeed,simDuration,seed\n";
    ofs << "80211,"
        << g_transportProt   << ","
        << g_rttTargetAlpha  << ","
        << g_nNodes          << ","
        << g_nFlows          << ","
        << g_pktPerSec       << ","
        << g_nodeSpeed       << ","
        << g_simDuration     << ","
        << g_seed            << "\n";
    std::cout << "[config] Written: " << filepath << "\n";
}

//  Serialises the FlowMonitor XML and prints a human-readable summary.
static void
WriteFlowMonitorResults(Ptr<FlowMonitor>         flowmon,
                        FlowMonitorHelper&        flowmonHelper,
                        const std::string&        xmlPath)
{
    flowmon->CheckForLostPackets();

    Ptr<Ipv4FlowClassifier> classifier =
        DynamicCast<Ipv4FlowClassifier>(flowmonHelper.GetClassifier());

    const auto& stats = flowmon->GetFlowStats();

    double totalTxPkts  = 0;
    double totalRxPkts  = 0;
    double totalDelayS  = 0;
    double totalTxBytes = 0;

    std::cout << "\n[flowmon] Per-flow summary:\n";
    std::cout << std::setw(8)  << "FlowID"
              << std::setw(12) << "TxPkts"
              << std::setw(12) << "RxPkts"
              << std::setw(14) << "Delay(ms)"
              << std::setw(14) << "Tput(Mbps)"
              << "\n";

    for (const auto& [id, st] : stats)
    {
        double avgDelayMs = (st.rxPackets > 0)
                                ? st.delaySum.GetSeconds() * 1000.0 / st.rxPackets
                                : 0.0;
        
        double throughputMbps = (g_simDuration > 0)
                                    ? st.rxBytes * 8.0 * 1e-6 / g_simDuration
                                    : 0.0;

        std::cout << std::setw(8)  << id
                  << std::setw(12) << st.txPackets
                  << std::setw(12) << st.rxPackets
                  << std::setw(14) << std::fixed << std::setprecision(2) << avgDelayMs
                  << std::setw(14) << throughputMbps
                  << "\n";

        totalTxPkts  += st.txPackets;
        totalRxPkts  += st.rxPackets;
        totalDelayS  += st.delaySum.GetSeconds();
        totalTxBytes += st.txBytes;
    }

    double pdr         = (totalTxPkts > 0) ? totalRxPkts / totalTxPkts : 0.0;
    double pdrp        = 1.0 - pdr;
    double avgDelay    = (totalRxPkts > 0)
                             ? totalDelayS * 1000.0 / totalRxPkts
                             : 0.0;
    double netThroughput = (g_simDuration > 0)
                               ? totalTxBytes * 8.0 * 1e-6 / g_simDuration
                               : 0.0;

    std::cout << "\n[flowmon] Aggregate:\n"
              << "  Total TX pkts       : " << totalTxPkts  << "\n"
              << "  Total RX pkts       : " << totalRxPkts  << "\n"
              << "  PDR                 : " << std::fixed << std::setprecision(4) << pdr   << "\n"
              << "  Packet drop ratio   : " << pdrp          << "\n"
              << "  Avg E2E delay       : " << avgDelay      << " ms\n"
              << "  Net throughput      : " << netThroughput << " Mbps\n\n";

    flowmon->SerializeToXmlFile(xmlPath, true, true);
    std::cout << "[flowmon] Written: " << xmlPath << "\n";
}

int
main(int argc, char* argv[])
{
    CommandLine cmd(__FILE__);

    cmd.AddValue("transport_prot",
                 "TCP CCA: TcpCubic, TcpBbr, TcpQtCol, TcpQtColFair. "
                 "Prefer TcpQtColFair for mobile (windowed minRTT adapts to "
                 "path changes; TcpQtCol's lifetime baseRTT does not).",
                 g_transportProt);
    cmd.AddValue("rttTargetAlpha",
                 "α multiplier for TcpQtCol/TcpQtColFair: Rtarget = α × minRTT",
                 g_rttTargetAlpha);
    cmd.AddValue("nNodes",
                 "Total number of mobile nodes: 20 / 40 / 60 / 80 / 100. "
                 "Area scales as side = TX_RANGE × sqrt(nNodes) so density "
                 "remains constant across the sweep.",
                 g_nNodes);
    cmd.AddValue("nFlows",
                 "Number of simultaneous TCP flows: 10 / 20 / 30 / 40 / 50. "
                 "Must be ≤ nNodes / 2 (sources and sinks are distinct nodes).",
                 g_nFlows);
    cmd.AddValue("pktPerSec",
                 "OnOff packet rate per source (packets/second): "
                 "100 / 200 / 300 / 400 / 500. "
                 "Each packet = PKT_PAYLOAD bytes.",
                 g_pktPerSec);
    cmd.AddValue("nodeSpeed",
                 "Node speed for RandomWaypointMobilityModel (m/s): "
                 "5 / 10 / 15 / 20 / 25. "
                 "Zero pause time (continuous motion).",
                 g_nodeSpeed);
    cmd.AddValue("simDuration",
                 "Traffic duration in seconds (excluding AODV warm-up).",
                 g_simDuration);
    cmd.AddValue("seed",
                 "RNG seed (vary for independent statistical replications).",
                 g_seed);
    cmd.AddValue("sim_name",
                 "Root directory for output files.",
                 g_simName);

    cmd.Parse(argc, argv);

    if (g_nFlows > g_nNodes / 2)
    {
        NS_FATAL_ERROR("nFlows (" << g_nFlows << ") must be ≤ nNodes/2 ("
                       << g_nNodes / 2 << "). "
                       << "Each flow needs a distinct source and sink node.");
    }

    TypeId tid;
    if (!TypeId::LookupByNameFailSafe("ns3::" + g_transportProt, &tid))
    {
        NS_FATAL_ERROR("TCP variant '" << g_transportProt << "' is not registered. "
                       << "Rebuild ns-3 after placing tcp-qt-col.cc and "
                          "tcp-qt-col-fair.cc in src/internet/model/.");
    }

    // Reproducibility
    RngSeedManager::SetSeed(g_seed);
    RngSeedManager::SetRun(g_seed);

    //  DelAckCount = 2: WiFi RTT is very short (~1 ms), so delayed ACKs
    //  (which add up to 200 ms delay) would massively inflate RTT estimates.
    //  Using DelAckCount=2 (ACK every 2nd segment) keeps the RTT measurement
    //  accurate while reducing ACK traffic overhead by 50%.

    Config::SetDefault("ns3::TcpL4Protocol::SocketType",
                       StringValue("ns3::" + g_transportProt));
    Config::SetDefault("ns3::TcpSocket::SegmentSize",  UintegerValue(TCP_MSS)); // SegmentSize = 1448 bytes.  WiFi supports standard Ethernet frames
    Config::SetDefault("ns3::TcpSocket::SndBufSize",   UintegerValue(1 << 23)); // 8 MB
    Config::SetDefault("ns3::TcpSocket::RcvBufSize",   UintegerValue(1 << 23));
    Config::SetDefault("ns3::TcpSocket::InitialCwnd",  UintegerValue(10));
    Config::SetDefault("ns3::TcpSocket::DelAckCount",  UintegerValue(2));

    // Algorithm-specific attributes
    if (g_transportProt == "TcpQtCol")
    {
        Config::SetDefault("ns3::TcpQtCol::RttTargetAlpha",
                           DoubleValue(g_rttTargetAlpha));
    }
    else if (g_transportProt == "TcpQtColFair")
    {
        Config::SetDefault("ns3::TcpQtColFair::RttTargetAlpha",
                           DoubleValue(g_rttTargetAlpha));
    }

    // Label string for directory names
    std::string protoLabel = g_transportProt;
    if (g_transportProt == "TcpQtCol" || g_transportProt == "TcpQtColFair")
    {
        uint32_t intPart  = static_cast<uint32_t>(g_rttTargetAlpha * 10) / 10;
        uint32_t fracPart = static_cast<uint32_t>(g_rttTargetAlpha * 10) % 10;
        protoLabel += "_" + std::to_string(intPart) + "." +
                      std::to_string(fracPart) + "minRTT";
    }

    std::cout << "[sim] transport_prot = " << protoLabel << "\n"
              << "[sim] nNodes="     << g_nNodes     << "  nFlows="    << g_nFlows
              << "  pktPerSec="      << g_pktPerSec  << "  nodeSpeed=" << g_nodeSpeed << "m/s"
              << "  seed="           << g_seed        << "\n";

    //  Output directory
    //  The "ms" suffix stands for "m/s" (speed unit), not milliseconds.
    g_dir = g_simName + "/" + protoLabel + "/" +
            std::to_string(g_nNodes)             + "nodes/"  +
            std::to_string(g_nFlows)             + "flows/"  +
            std::to_string(g_pktPerSec)          + "pps/"    +
            std::to_string(static_cast<uint32_t>(g_nodeSpeed)) + "ms/";

    if (system(("mkdir -p " + g_dir).c_str()) != 0)
    {
        NS_FATAL_ERROR("Could not create output directory: " << g_dir);
    }

    NodeContainer nodes;
    nodes.Create(g_nNodes);

    //  Mobility model – RandomWaypointMobilityModel
    //  Area side = TX_RANGE_M × sqrt(nNodes).
    double sideLength = TX_RANGE_M * std::sqrt(static_cast<double>(g_nNodes));

    // Build the position allocator as a reusable object (needed by both
    // SetPositionAllocator and the RandomWaypoint mobility model)
    ObjectFactory posFactory;
    posFactory.SetTypeId("ns3::RandomRectanglePositionAllocator");
    posFactory.Set("X", StringValue(
        "ns3::UniformRandomVariable[Min=0|Max=" + std::to_string(sideLength) + "]"));
    posFactory.Set("Y", StringValue(
        "ns3::UniformRandomVariable[Min=0|Max=" + std::to_string(sideLength) + "]"));
    Ptr<PositionAllocator> posAlloc =
        posFactory.Create()->GetObject<PositionAllocator>();

    MobilityHelper mobility;
    mobility.SetPositionAllocator(posAlloc); // initial placement

    // Speed = constant (g_nodeSpeed m/s), Pause = 0 (continuous motion), PositionAllocator = posAlloc
    mobility.SetMobilityModel(
        "ns3::RandomWaypointMobilityModel",
        "Speed",             StringValue("ns3::ConstantRandomVariable[Constant="
                                         + std::to_string(g_nodeSpeed) + "]"),
        "Pause",             StringValue("ns3::ConstantRandomVariable[Constant=0]"),
        "PositionAllocator", PointerValue(posAlloc));

    mobility.Install(nodes);

    std::cout << "[topo] " << g_nNodes << " nodes in "
              << sideLength << "m × " << sideLength << "m  "
              << "speed=" << g_nodeSpeed << " m/s\n";

    // WiFi PHY and MAC configuration:
    YansWifiChannelHelper wifiChannel = YansWifiChannelHelper::Default();

    YansWifiPhyHelper wifiPhy;
    wifiPhy.SetChannel(wifiChannel.Create());
    // Set TX power to 16.0206 dBm (~40 mW), giving ~100m range with exp=3
    wifiPhy.Set("TxPowerStart", DoubleValue(16.0206));
    wifiPhy.Set("TxPowerEnd",   DoubleValue(16.0206));

    WifiHelper wifi;
    wifi.SetStandard(WIFI_STANDARD_80211g);
    wifi.SetRemoteStationManager(
        "ns3::ConstantRateWifiManager",
        "DataMode",    StringValue("ErpOfdmRate54Mbps"),
        "ControlMode", StringValue("ErpOfdmRate6Mbps"));

    // Ad-hoc MAC: no BSS, no AP, nodes communicate directly
    WifiMacHelper wifiMac;
    wifiMac.SetType("ns3::AdhocWifiMac");

    NetDeviceContainer wifiDevices = wifi.Install(wifiPhy, wifiMac, nodes);

    std::cout << "[phy] 802.11g ad-hoc installed on " << g_nNodes << " nodes\n";

    // Internet stack (IPv4) with AODV routing
    AodvHelper aodv;
    aodv.Set("HelloInterval", TimeValue(Seconds(1.0)));

    InternetStackHelper internet;
    internet.SetRoutingHelper(aodv);
    internet.Install(nodes);

    //  With 100 nodes the addresses run 10.0.0.1 .. 10.0.0.100.
    Ipv4AddressHelper ipv4Helper;
    ipv4Helper.SetBase("10.0.0.0", "255.0.0.0");
    Ipv4InterfaceContainer ipv4Interfaces = ipv4Helper.Assign(wifiDevices);

    std::cout << "[net] IPv4 addresses assigned.  "
              << "Subnet: 10.0.0.0/8  "
              << "Range: 10.0.0.1 – 10.0.0." << g_nNodes << "\n";

    //  Energy model – WifiRadioEnergyModel
    //  In ad-hoc mode, nodes spend most time in IDLE (carrier sense),
    //  so the absolute energy difference between algorithms is small.
    //  The meaningful comparison is in TX energy: algorithms that cause
    //  fewer retransmissions consume less TX energy.  

    BasicEnergySourceHelper energySourceHelper;
    energySourceHelper.Set("BasicEnergySourceInitialEnergyJ", DoubleValue(100.0));
    EnergySourceContainer energySources = energySourceHelper.Install(nodes);

    WifiRadioEnergyModelHelper radioEnergyHelper;
    DeviceEnergyModelContainer energyModels =
        radioEnergyHelper.Install(wifiDevices, energySources);
    (void)energyModels; 

    std::cout << "[energy] WifiRadioEnergyModel installed on "
              << g_nNodes << " nodes\n";

    //  APP_START_S = 5 s: to allow AODV Hello messages to propagate and build neighbour tables
    //  before TCP connections start.
    const double   APP_START_S = 5.0;  
    const double   APP_STOP_S  = APP_START_S + g_simDuration - 3.0;
    const uint16_t TCP_PORT    = 9;

    // Data rate string: pktPerSec × PKT_PAYLOAD × 8 bits
    std::string onoffDataRate =
        std::to_string(g_pktPerSec * PKT_PAYLOAD * 8) + "bps";

    ApplicationContainer sinkApps;
    ApplicationContainer sourceApps;

    for (uint32_t f = 0; f < g_nFlows; ++f)
    {
        uint32_t srcIdx  = f;                        // source node index
        uint32_t sinkIdx = g_nNodes - g_nFlows + f; // sink node index

        Ipv4Address sinkAddr = ipv4Interfaces.GetAddress(sinkIdx);

        PacketSinkHelper sinkHelper(
            "ns3::TcpSocketFactory",
            InetSocketAddress(Ipv4Address::GetAny(), TCP_PORT));
        ApplicationContainer sinkApp = sinkHelper.Install(nodes.Get(sinkIdx));
        sinkApp.Start(Seconds(APP_START_S));
        sinkApp.Stop(Seconds(APP_STOP_S + 5.0)); 
        sinkApps.Add(sinkApp);

        // OnOffHelper generates traffic
        OnOffHelper onOffHelper(
            "ns3::TcpSocketFactory",
            InetSocketAddress(sinkAddr, TCP_PORT));
        onOffHelper.SetAttribute("DataRate",   StringValue(onoffDataRate));
        onOffHelper.SetAttribute("PacketSize", UintegerValue(PKT_PAYLOAD));
        // Always ON
        onOffHelper.SetAttribute("OnTime",
            StringValue("ns3::ConstantRandomVariable[Constant=1]"));
        onOffHelper.SetAttribute("OffTime",
            StringValue("ns3::ConstantRandomVariable[Constant=0]"));

        ApplicationContainer srcApp = onOffHelper.Install(nodes.Get(srcIdx));
        srcApp.Start(Seconds(APP_START_S));
        srcApp.Stop(Seconds(APP_STOP_S));
        sourceApps.Add(srcApp);
    }

    std::cout << "[app] " << g_nFlows << " TCP flows: "
              << "nodes[0.."   << g_nFlows - 1
              << "] → nodes["  << g_nNodes - g_nFlows
              << ".."          << g_nNodes - 1 << "]\n"
              << "[app] DataRate per flow = " << onoffDataRate
              << "  start=" << APP_START_S << "s  stop=" << APP_STOP_S << "s\n";

    //  FlowMonitor
    //  Ipv4FlowClassifier classifies flows by
    //  {srcAddr, dstAddr, srcPort, dstPort, protocol}.
    FlowMonitorHelper flowmonHelper;
    flowmonHelper.SetMonitorAttribute("MaxPerHopDelay", TimeValue(Seconds(10)));
    Ptr<FlowMonitor> flowmon = flowmonHelper.InstallAll();

    //  Per-flow TCP trace hooks
    for (uint32_t f = 0; f < g_nFlows; ++f)
    {
        uint32_t srcNodeId = nodes.Get(f)->GetId();

        // Initialise per-node state
        g_cwndValue[srcNodeId]        = 0;
        g_inFlightValue[srcNodeId]    = 0;
        g_rttValue[srcNodeId]         = 0.0;
        g_txPkts[srcNodeId]           = 0;
        g_retransPkts[srcNodeId]      = 0;
        g_firstCwnd[srcNodeId]        = true;
        g_cwndConnected[srcNodeId]    = false;
        g_rttConnected[srcNodeId]     = false;
        g_inFlightConnected[srcNodeId]= false;
        g_txConnected[srcNodeId]      = false;

        std::string cwndFile = g_dir + "cwnd-flow" + std::to_string(f) + ".data";

        Simulator::Schedule(Seconds(APP_START_S + 0.001),
                            &TryAttachSocketTraces,
                            cwndFile,
                            srcNodeId,
                            0);
    }

    double totalSimTime = APP_START_S + g_simDuration;
    Simulator::Stop(Seconds(totalSimTime));

    std::cout << "[sim] Running for " << totalSimTime << " s  "
              << "(AODV warm-up: " << APP_START_S << " s + "
              << "traffic: " << g_simDuration << " s)\n";

    Simulator::Run();

    std::cout << "[sim] Completed.\n";

    // FlowMonitor XML 
    WriteFlowMonitorResults(flowmon, flowmonHelper, g_dir + "flowmon.xml");

    // Per-node energy consumption
    WriteEnergyResults(energySources, g_dir + "energy.csv");

    // Configuration record
    WriteConfigResults(g_dir + "config.csv");

    std::cout << "[sim] All results written to: " << g_dir << "\n";

    Simulator::Destroy();
    return 0;
}