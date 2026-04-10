//  PHY rate       : 250 kbps (IEEE 802.15.4-2015, O-QPSK, 2.4 GHz)
//  After MAC strip: 104 bytes available for 6LoWPAN + payload
//  TCP MSS        : 512 bytes (6LoWPAN fragments into ~6 frames per segment)

#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/energy-module.h"
#include "ns3/flow-monitor-module.h"
#include "ns3/internet-module.h"
#include "ns3/lr-wpan-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/propagation-module.h"
#include "ns3/sixlowpan-module.h"
#include "ns3/spectrum-module.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using namespace ns3;
using namespace ns3::energy;
using namespace ns3::lrwpan;

static constexpr double   TX_RANGE_M  = 30.0;   // nominal TX range (metres)
static constexpr uint32_t TCP_MSS     = 512;     // TCP segment size (bytes)
static constexpr uint32_t PKT_PAYLOAD = 100;     // OnOff application payload (bytes)

static std::string g_transportProt  = "TcpCubic"; 
static double      g_rttTargetAlpha = 1.2;         
static uint32_t    g_nNodes         = 40;           
static uint32_t    g_nFlows         = 20;          
static uint32_t    g_pktPerSec      = 200;          
static uint32_t    g_areaMult       = 3;            // area side = areaMult × TX_RANGE_M
static double      g_simDuration    = 100.0;        
static uint32_t    g_seed           = 1;            
static std::string g_simName        = "../results/802154"; 

static std::string g_dir; 

// Per-flow cwnd trace output streams
static std::map<uint32_t, Ptr<OutputStreamWrapper>> g_cwndStream;

// Latest cached per-node values 
// read by CwndTracer to write a complete row per cwnd event
static std::map<uint32_t, uint32_t> g_cwndValue;
static std::map<uint32_t, uint32_t> g_inFlightValue;
static std::map<uint32_t, double>   g_rttValue;

// Packet counters (updated by TcpTxTracer, used for goodput calculation)
static std::map<uint32_t, uint64_t> g_txPkts;
static std::map<uint32_t, uint64_t> g_retransPkts;

// First-event flags: write a column header on the very first callback
static std::map<uint32_t, bool> g_firstCwnd;

// Guard flags: prevent duplicate trace connection attempts
static std::map<uint32_t, bool> g_cwndConnected;
static std::map<uint32_t, bool> g_rttConnected;
static std::map<uint32_t, bool> g_inFlightConnected;
static std::map<uint32_t, bool> g_txConnected;

// Helper to extract nodeId from a trace context string like:
static uint32_t
GetNodeId(const std::string& context)
{
    const std::size_t n1 = context.find_first_of('/', 1);
    const std::size_t n2 = context.find_first_of('/', n1 + 1);
    return std::stoul(context.substr(n1 + 1, n2 - n1 - 1));
}

// Throughput is in Kbps (not Mbps) because 802.15.4 is a low-rate network
static void
CwndTracer(std::string context, uint32_t /*oldval*/, uint32_t newval)
{
    uint32_t nodeId = GetNodeId(context);
    g_cwndValue[nodeId] = newval;

    // Static per-node accumulators (persist between calls for same nodeId)
    static std::map<uint32_t, double>   lastTime;
    static std::map<uint32_t, uint64_t> lastTxPkts;
    static std::map<uint32_t, uint64_t> lastRetransPkts;

    double now = Simulator::Now().GetSeconds();

    // First call for this node: write header and initialise accumulators 
    if (g_firstCwnd[nodeId])
    {
        *g_cwndStream[nodeId]->GetStream()
            << "# time(s) cwnd(B) inflight(B) RTT(s)"
            << " insThroughput(Kbps) aveThroughput(Kbps)"
            << " insGoodput(Kbps) aveGoodput(Kbps)"
            << " txPkts retransPkts\n";
        lastTime[nodeId]        = now;
        lastTxPkts[nodeId]      = 0;
        lastRetransPkts[nodeId] = 0;
        g_firstCwnd[nodeId]     = false;
    }

    // Instantaneous and average throughput / goodput (Kbps)
    double insThroughput  = 0.0;
    double aveThroughput  = 0.0;
    double insGoodput     = 0.0;
    double aveGoodput     = 0.0;

    double dt = now - lastTime[nodeId];
    if (dt > 0.0)
    {
        // Instantaneous = packets sent in interval × payload × 8 / elapsed time
        insThroughput = (g_txPkts[nodeId] - lastTxPkts[nodeId]) *
                        8.0 * PKT_PAYLOAD * 1e-3 / dt;

        // Average since t=0
        aveThroughput = (now > 0.0)
                            ? g_txPkts[nodeId] * 8.0 * PKT_PAYLOAD * 1e-3 / now
                            : 0.0;

        // Goodput excludes retransmissions
        uint64_t usefulNow  = g_txPkts[nodeId]   - g_retransPkts[nodeId];
        uint64_t usefulLast = lastTxPkts[nodeId]  - lastRetransPkts[nodeId];
        insGoodput  = (usefulNow - usefulLast) * 8.0 * PKT_PAYLOAD * 1e-3 / dt;
        aveGoodput  = (now > 0.0)
                          ? usefulNow * 8.0 * PKT_PAYLOAD * 1e-3 / now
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

// Trace callback: fired on every RTT change.  Caches the latest RTT value 
static void
RttTracer(std::string context, Time /*oldval*/, Time newval)
{
    g_rttValue[GetNodeId(context)] = newval.GetSeconds();
}

// Trace callback: bytes-in-flight update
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

// 
//  Trace connection helpers
//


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


//  PHY-state energy helpers
//  Attach a SimpleDeviceEnergyModel to each BasicEnergySource.
//  Connect a callback to the PHY "TrxStateValue" trace source.
//  In that callback, update the current draw on the SimpleDeviceEnergyModel.
//  SimpleDeviceEnergyModel integrates I(t) × V(t) to compute energy consumed.

// Returns the supply current (Amperes) for a given 802.15.4 PHY state.
static double
CurrentForPhyState(PhyEnumeration state)
{
    switch (state)
    {
    case IEEE_802_15_4_PHY_BUSY_TX:
        return 0.0174; // transmitting
    case IEEE_802_15_4_PHY_BUSY_RX:
    case IEEE_802_15_4_PHY_RX_ON:
        return 0.0188; // receiving / listen
    case IEEE_802_15_4_PHY_TRX_OFF:
        return 0.000020; // sleep / off
    default:
        return 0.000426; // idle 
    }
}

// Trace callback: fired on every LrWpanPhy "TrxStateValue" change.
// Updates the current draw on the SimpleDeviceEnergyModel so that
// BasicEnergySource::GetRemainingEnergy() reflects the correct depletion.
static void
HandlePhyStateChange(Ptr<SimpleDeviceEnergyModel> model,
                     PhyEnumeration               /*oldState*/,
                     PhyEnumeration               newState)
{
    model->SetCurrentA(CurrentForPhyState(newState));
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

static void
WriteEnergyResults(const EnergySourceContainer& sources,
                   const std::string&            filepath)
{
    std::ofstream ofs(filepath);
    ofs << "nodeId,initialEnergyJ,remainingEnergyJ,consumedEnergyJ\n";

    for (uint32_t i = 0; i < sources.GetN(); ++i)
    {
        Ptr<EnergySource> src = sources.Get(i);

        src->UpdateEnergySource();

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

static void
WriteConfigResults(const std::string& filepath)
{
    std::ofstream ofs(filepath);
    ofs << "scenario,transport_prot,rttTargetAlpha,nNodes,nFlows,"
           "pktPerSec,areaMult,simDuration,seed\n";
    ofs << "802154,"
        << g_transportProt   << ","
        << g_rttTargetAlpha  << ","
        << g_nNodes          << ","
        << g_nFlows          << ","
        << g_pktPerSec       << ","
        << g_areaMult        << ","
        << g_simDuration     << ","
        << g_seed            << "\n";
    std::cout << "[config] Written: " << filepath << "\n";
}

static void
WriteFlowMonitorResults(Ptr<FlowMonitor>         flowmon,
                        FlowMonitorHelper&        flowmonHelper,
                        const std::string&        xmlPath)
{
    flowmon->CheckForLostPackets();
    Ptr<Ipv6FlowClassifier> classifier =
        DynamicCast<Ipv6FlowClassifier>(flowmonHelper.GetClassifier6());

    const auto& stats = flowmon->GetFlowStats();

    double totalTxPkts   = 0;
    double totalRxPkts   = 0;
    double totalDelayS   = 0;
    double totalTxBytes  = 0;

    std::cout << "\n[flowmon] Per-flow summary:\n";
    std::cout << std::setw(8)  << "FlowID"
              << std::setw(12) << "TxPkts"
              << std::setw(12) << "RxPkts"
              << std::setw(14) << "Delay(ms)"
              << std::setw(14) << "Throughput(Kbps)"
              << "\n";

    for (const auto& [id, st] : stats)
    {
        double avgDelayMs = (st.rxPackets > 0)
                                ? st.delaySum.GetSeconds() * 1000.0 / st.rxPackets
                                : 0.0;
        double throughputKbps = (g_simDuration > 0)
                                    ? st.rxBytes * 8.0 * 1e-3 / g_simDuration
                                    : 0.0;

        std::cout << std::setw(8)  << id
                  << std::setw(12) << st.txPackets
                  << std::setw(12) << st.rxPackets
                  << std::setw(14) << std::fixed << std::setprecision(2) << avgDelayMs
                  << std::setw(14) << throughputKbps
                  << "\n";

        totalTxPkts  += st.txPackets;
        totalRxPkts  += st.rxPackets;
        totalDelayS  += st.delaySum.GetSeconds();
        totalTxBytes += st.txBytes;
    }

    double pdr  = (totalTxPkts > 0) ? totalRxPkts / totalTxPkts : 0.0;
    double pdrp = 1.0 - pdr;
    double avgDelay = (totalRxPkts > 0)
                          ? totalDelayS * 1000.0 / totalRxPkts
                          : 0.0;
    double netThroughput = (g_simDuration > 0)
                               ? totalTxBytes * 8.0 * 1e-3 / g_simDuration
                               : 0.0;

    std::cout << "\n[flowmon] Aggregate:\n"
              << "  Total TX pkts       : " << totalTxPkts       << "\n"
              << "  Total RX pkts       : " << totalRxPkts       << "\n"
              << "  PDR                 : " << std::fixed << std::setprecision(4) << pdr   << "\n"
              << "  Packet drop ratio   : " << pdrp  << "\n"
              << "  Avg E2E delay       : " << avgDelay  << " ms\n"
              << "  Net throughput      : " << netThroughput << " Kbps\n\n";

    flowmon->SerializeToXmlFile(xmlPath, true, true);
    std::cout << "[flowmon] Written: " << xmlPath << "\n";
}

int
main(int argc, char* argv[])
{
    CommandLine cmd(__FILE__);

    cmd.AddValue("transport_prot",
                 "TCP CCA: TcpCubic, TcpBbr, TcpQtCol, TcpQtColFair",
                 g_transportProt);
    cmd.AddValue("rttTargetAlpha",
                 "α multiplier for TcpQtCol/TcpQtColFair: Rtarget = α × baseRTT",
                 g_rttTargetAlpha);
    cmd.AddValue("nNodes",
                 "Total number of wireless nodes (sources + sinks + relays): "
                 "20 / 40 / 60 / 80 / 100",
                 g_nNodes);
    cmd.AddValue("nFlows",
                 "Number of simultaneous TCP flows (source-sink pairs): "
                 "10 / 20 / 30 / 40 / 50",
                 g_nFlows);
    cmd.AddValue("pktPerSec",
                 "OnOff packet rate per source node (packets/second): "
                 "100 / 200 / 300 / 400 / 500",
                 g_pktPerSec);
    cmd.AddValue("areaMult",
                 "Deployment area side = areaMult × TX_RANGE_M (30m): "
                 "1 / 2 / 3 / 4 / 5",
                 g_areaMult);
    cmd.AddValue("simDuration",
                 "Simulation duration in seconds",
                 g_simDuration);
    cmd.AddValue("seed",
                 "RNG seed (vary for statistical replication)",
                 g_seed);
    cmd.AddValue("sim_name",
                 "Root directory for output files",
                 g_simName);

    cmd.Parse(argc, argv);

    if (g_nFlows > g_nNodes / 2)
    {
        // Each flow needs a distinct source and sink.
        NS_FATAL_ERROR("nFlows (" << g_nFlows << ") must be ≤ nNodes/2 ("
                       << g_nNodes / 2 << ").");
    }

    TypeId tid;
    if (!TypeId::LookupByNameFailSafe("ns3::" + g_transportProt, &tid))
    {
        NS_FATAL_ERROR("TCP variant '" << g_transportProt << "' is not registered. "
                       << "Rebuild ns-3 after placing tcp-qt-col.cc and "
                          "tcp-qt-col-fair.cc in src/internet/model/.");
    }

    RngSeedManager::SetSeed(g_seed);
    RngSeedManager::SetRun(g_seed);

    
    Config::SetDefault("ns3::TcpL4Protocol::SocketType",
                       StringValue("ns3::" + g_transportProt));
    Config::SetDefault("ns3::TcpSocket::SegmentSize",   UintegerValue(TCP_MSS));
    Config::SetDefault("ns3::TcpSocket::SndBufSize",    UintegerValue(1 << 22)); // 4 MB
    Config::SetDefault("ns3::TcpSocket::RcvBufSize",    UintegerValue(1 << 22));
    Config::SetDefault("ns3::TcpSocket::InitialCwnd",   UintegerValue(2));
    
    Config::SetDefault("ns3::TcpSocket::DelAckCount",   UintegerValue(1));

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

    // Label string used in directory names 
    std::string protoLabel = g_transportProt;
    if (g_transportProt == "TcpQtCol" || g_transportProt == "TcpQtColFair")
    {
        uint32_t intPart  = static_cast<uint32_t>(g_rttTargetAlpha * 10) / 10;
        uint32_t fracPart = static_cast<uint32_t>(g_rttTargetAlpha * 10) % 10;
        protoLabel += "_" + std::to_string(intPart) + "." +
                      std::to_string(fracPart) + "minRTT";
    }

    std::cout << "[sim] transport_prot = " << protoLabel << "\n"
              << "[sim] nNodes="   << g_nNodes   << "  nFlows="   << g_nFlows
              << "  pktPerSec="    << g_pktPerSec << "  areaMult=" << g_areaMult
              << "  seed="         << g_seed      << "\n";

    g_dir = g_simName + "/" + protoLabel + "/" +
            std::to_string(g_nNodes)   + "nodes/"  +
            std::to_string(g_nFlows)   + "flows/"  +
            std::to_string(g_pktPerSec)+ "pps/"    +
            std::to_string(g_areaMult) + "xTx/";

    if (system(("mkdir -p " + g_dir).c_str()) != 0)
    {
        NS_FATAL_ERROR("Could not create output directory: " << g_dir);
    }

    NodeContainer nodes;
    nodes.Create(g_nNodes);

    //  Mobility model – ConstantPosition
    double sideLengthM = g_areaMult * TX_RANGE_M;

    MobilityHelper mobility;
    mobility.SetPositionAllocator(
        "ns3::RandomRectanglePositionAllocator",
        "X", StringValue("ns3::UniformRandomVariable[Min=0|Max="
                         + std::to_string(sideLengthM) + "]"),
        "Y", StringValue("ns3::UniformRandomVariable[Min=0|Max="
                         + std::to_string(sideLengthM) + "]"));
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobility.Install(nodes);

    std::cout << "[topo] " << g_nNodes << " nodes placed in "
              << sideLengthM << "m × " << sideLengthM << "m area\n";

    //  SingleModelSpectrumChannel: one shared channel for all nodes.
    Ptr<SingleModelSpectrumChannel> channel =
        CreateObject<SingleModelSpectrumChannel>();

    Ptr<LogDistancePropagationLossModel> propLoss =
        CreateObject<LogDistancePropagationLossModel>();
    propLoss->SetAttribute("Exponent",        DoubleValue(3.0));
    propLoss->SetAttribute("ReferenceDistance", DoubleValue(1.0));
    propLoss->SetAttribute("ReferenceLoss",   DoubleValue(40.0)); 

    Ptr<ConstantSpeedPropagationDelayModel> propDelay =
        CreateObject<ConstantSpeedPropagationDelayModel>();

    channel->AddPropagationLossModel(propLoss);
    channel->SetPropagationDelayModel(propDelay);

    // Install 802.15.4 MAC/PHY on all nodes
    LrWpanHelper lrWpanHelper;
    lrWpanHelper.SetChannel(channel);
    NetDeviceContainer lrWpanDevices = lrWpanHelper.Install(nodes);

    // Assign short 802.15.4 addresses and associate all nodes to PAN 0.
    lrWpanHelper.CreateAssociatedPan(lrWpanDevices, 0);

    std::cout << "[phy] 802.15.4 devices installed on " << g_nNodes << " nodes\n";

    //  6LoWPAN adaptation layer
    SixLowPanHelper sixLowPanHelper;
    NetDeviceContainer sixLowPanDevices = sixLowPanHelper.Install(lrWpanDevices);

    std::cout << "[6lo] 6LoWPAN installed (" << sixLowPanDevices.GetN() << " devices)\n";

    //  Internet stack (IPv6) with RIPng routing
    //  The simulation starts traffic at APP_START_S = 40 s to allow
    //  routing tables to stabilise first.
    RipNgHelper ripNgHelper;
    Ipv6StaticRoutingHelper staticRoutingHelper;
    Ipv6ListRoutingHelper listRouting;
    listRouting.Add(staticRoutingHelper, 10); 
    listRouting.Add(ripNgHelper, 0);         

    InternetStackHelper internetV6;
    internetV6.SetIpv4StackInstall(false); 
    internetV6.SetRoutingHelper(listRouting);
    internetV6.Install(nodes);

    //  IPv6 address assignment
    //  All nodes share the same /64 prefix (2001:db8::/64).
    //  The Ipv6AddressHelper assigns sequential addresses;
    //  the 6LoWPAN/IPv6 stack then handles routing between them.
    Ipv6AddressHelper ipv6Helper;
    ipv6Helper.SetBase(Ipv6Address("2001:db8::"), Ipv6Prefix(64));
    Ipv6InterfaceContainer ipv6Interfaces = ipv6Helper.Assign(sixLowPanDevices);

    // Enable forwarding on all interfaces so intermediate nodes relay packets
    for (uint32_t i = 0; i < g_nNodes; ++i)
    {
        ipv6Interfaces.SetForwarding(i, true);
        ipv6Interfaces.SetDefaultRouteInAllNodes(i);
    }

    std::cout << "[net] IPv6 addresses assigned.  "
              << "Prefix: 2001:db8::/64\n";

    //  BasicEnergySource: models a 100 J battery per node.
    BasicEnergySourceHelper energySourceHelper;
    energySourceHelper.Set("BasicEnergySourceInitialEnergyJ", DoubleValue(100.0));
    EnergySourceContainer energySources = energySourceHelper.Install(nodes);

    // Attach one SimpleDeviceEnergyModel per node and wire it to the PHY state trace 
    for (uint32_t i = 0; i < lrWpanDevices.GetN(); ++i)
    {
        Ptr<EnergySource> source = energySources.Get(i);

        // SimpleDeviceEnergyModel integrates I(t)×V(t) over time.
        Ptr<SimpleDeviceEnergyModel> model = CreateObject<SimpleDeviceEnergyModel>();
        model->SetNode(nodes.Get(i));
        model->SetEnergySource(source);
        source->AppendDeviceEnergyModel(model);
        // Start in IDLE-equivalent state
        model->SetCurrentA(CurrentForPhyState(IEEE_802_15_4_PHY_TRX_OFF));

        // Connect PHY state changes to the current-draw updater callback.
        Ptr<lrwpan::LrWpanNetDevice> dev =
            DynamicCast<lrwpan::LrWpanNetDevice>(lrWpanDevices.Get(i));
        NS_ABORT_MSG_UNLESS(dev, "Expected LrWpanNetDevice at index " << i);
        dev->GetPhy()->TraceConnectWithoutContext(
            "TrxStateValue",
            MakeBoundCallback(&HandlePhyStateChange, model));
    }

    std::cout << "[energy] Energy model installed on " << g_nNodes << " nodes\n";

    //  APP_START_S = 40 s:  allows RIPng routing to converge before traffic
    //  APP_STOP_S  = start + simDuration - 5 s:  sender stops early 
    const double APP_START_S = 40.0; // RIPng needs ~30s to converge for 40+ nodes
    const double APP_STOP_S  = APP_START_S + g_simDuration - 5.0;
    const uint16_t TCP_PORT  = 9;

    // Data rate string: pktPerSec × PKT_PAYLOAD bytes × 8 bits
    std::string onoffDataRate =
        std::to_string(g_pktPerSec * PKT_PAYLOAD * 8) + "bps";

    ApplicationContainer sinkApps;
    ApplicationContainer sourceApps;

    for (uint32_t f = 0; f < g_nFlows; ++f)
    {
        uint32_t srcIdx  = f;                           
        uint32_t sinkIdx = g_nNodes - g_nFlows + f;    

        // Retrieve the global IPv6 address of the sink 
        Ipv6Address sinkAddr =
            ipv6Interfaces.GetAddress(sinkIdx, 1); 

        // Sink application
        PacketSinkHelper sinkHelper(
            "ns3::TcpSocketFactory",
            Inet6SocketAddress(Ipv6Address::GetAny(), TCP_PORT));
        ApplicationContainer sinkApp = sinkHelper.Install(nodes.Get(sinkIdx));
        sinkApp.Start(Seconds(APP_START_S));
        sinkApp.Stop(Seconds(APP_STOP_S + 5.0)); // sink stays up a little longer
        sinkApps.Add(sinkApp);

        // Source application 
        OnOffHelper onOffHelper(
            "ns3::TcpSocketFactory",
            Inet6SocketAddress(sinkAddr, TCP_PORT));
        onOffHelper.SetAttribute("DataRate",   StringValue(onoffDataRate));
        onOffHelper.SetAttribute("PacketSize", UintegerValue(PKT_PAYLOAD));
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
              << "nodes[0.." << g_nFlows-1 << "] → "
              << "nodes[" << g_nNodes-g_nFlows << ".." << g_nNodes-1 << "]\n"
              << "[app] DataRate per flow = " << onoffDataRate
              << "  start=" << APP_START_S << "s  stop=" << APP_STOP_S << "s\n";

    //  FlowMonitor
    //  Ipv6FlowClassifier classifies flows by {srcAddr, dstAddr, srcPort,
    //  dstPort, protocol}.  Results are written to flowmon.xml at the end.
    FlowMonitorHelper flowmonHelper;
    flowmonHelper.SetMonitorAttribute("MaxPerHopDelay", TimeValue(Seconds(10)));
    Ptr<FlowMonitor> flowmon = flowmonHelper.InstallAll();

    //  Per-flow TCP trace hooks
    for (uint32_t f = 0; f < g_nFlows; ++f)
    {
        uint32_t srcNodeId = nodes.Get(f)->GetId();

        // Initialise per-node state
        g_cwndValue[srcNodeId]     = 0;
        g_inFlightValue[srcNodeId] = 0;
        g_rttValue[srcNodeId]      = 0.0;
        g_txPkts[srcNodeId]        = 0;
        g_retransPkts[srcNodeId]   = 0;
        g_firstCwnd[srcNodeId]     = true;
        g_cwndConnected[srcNodeId]    = false;
        g_rttConnected[srcNodeId]     = false;
        g_inFlightConnected[srcNodeId]= false;
        g_txConnected[srcNodeId]      = false;

        std::string cwndFile = g_dir + "cwnd-flow" + std::to_string(f) + ".data";

        // Schedule 1 ms after app start to guarantee socket is created
        Simulator::Schedule(Seconds(APP_START_S + 0.001),
                            &TryAttachSocketTraces,
                            cwndFile,
                            srcNodeId,
                            0);
    }

    double totalSimTime = APP_START_S + g_simDuration;
    Simulator::Stop(Seconds(totalSimTime));

    std::cout << "[sim] Running for " << totalSimTime << " s "
              << "(routing warm-up: " << APP_START_S << " s + "
              << "traffic: " << g_simDuration << " s)\n";

    Simulator::Run();

    std::cout << "[sim] Completed.\n";

    // FlowMonitor XML 
    WriteFlowMonitorResults(flowmon, flowmonHelper, g_dir + "flowmon.xml");

    // Per-node energy consumption
    WriteEnergyResults(energySources, g_dir + "energy.csv");

    // Run configuration record
    WriteConfigResults(g_dir + "config.csv");

    std::cout << "[sim] All results written to: " << g_dir << "\n";

    Simulator::Destroy();
    return 0;
}