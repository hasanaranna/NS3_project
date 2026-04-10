#include "my-dumbbell.h"

#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/ipv4-global-routing-helper.h"
#include "ns3/network-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/traffic-control-module.h"

#include <iostream>
#include <string>

namespace ns3
{

dumbbell::dumbbell()  {}
dumbbell::~dumbbell() {}

void
dumbbell::BuildTopology(uint8_t     flows,
                        std::string btlBW,
                        std::string btlDelay,
                        std::string accessBW,
                        std::string accessDelay,
                        std::string queueDisc,
                        uint32_t    queueDiscSize,
                        double      error_p)
{
    queueDisc = "ns3::" + queueDisc;

    Ptr<UniformRandomVariable> uv = CreateObject<UniformRandomVariable>();
    uv->SetStream(50);  // fixed RNG stream for reproducibility
    m_error_model.SetRandomVariable(uv);
    m_error_model.SetUnit(RateErrorModel::ERROR_UNIT_PACKET);
    m_error_model.SetRate(error_p);

    m_bottleNeckLink.SetDeviceAttribute ("DataRate", StringValue(btlBW));
    m_bottleNeckLink.SetChannelAttribute("Delay",    StringValue(btlDelay));
    m_bottleNeckLink.SetDeviceAttribute ("ReceiveErrorModel",
                                         PointerValue(&m_error_model)); // apply error model to bottleneck devices

    PointToPointHelper accessLink;
    accessLink.SetDeviceAttribute ("DataRate", StringValue(accessBW));
    accessLink.SetChannelAttribute("Delay",    StringValue(accessDelay));

    m_routers.Create(2);
    m_leftLeaf.Create(flows);
    m_rightLeaf.Create(flows);

    m_routerDevices = m_bottleNeckLink.Install(m_routers);

    // Left access links
    for (uint32_t i = 0; i < flows; ++i)
    {
        NetDeviceContainer c = accessLink.Install(m_routers.Get(0),
                                                  m_leftLeaf.Get(i));
        m_leftRouterDevices.Add(c.Get(0));
        m_leftLeafDevices.Add(c.Get(1));
    }

    // Right access links
    for (uint32_t i = 0; i < flows; ++i)
    {
        NetDeviceContainer c = accessLink.Install(m_routers.Get(1),
                                                  m_rightLeaf.Get(i));
        m_rightRouterDevices.Add(c.Get(0));
        m_rightLeafDevices.Add(c.Get(1));
    }

    InternetStackHelper stack;
    stack.Install(m_routers);
    stack.Install(m_leftLeaf);
    stack.Install(m_rightLeaf);

    if (queueDiscSize > 0)
    {
        TrafficControlHelper tch;
        tch.SetRootQueueDisc(queueDisc, "MaxSize",
                             StringValue(std::to_string(queueDiscSize) + "p"));
        m_btl_queueDiscs = tch.Install(m_routerDevices);
    }

    Ipv4AddressHelper leftIp  ("10.1.0.0", "255.255.255.0");
    Ipv4AddressHelper rightIp ("10.2.0.0", "255.255.255.0");
    Ipv4AddressHelper routerIp("10.3.0.0", "255.255.255.0");
    AssignIpv4Addresses(leftIp, rightIp, routerIp);

    Ipv4GlobalRoutingHelper::PopulateRoutingTables();
}

// uniform start/stop times for all flows
dumbbell::dumbbell(uint8_t     flows,
                   std::string btlBW,
                   std::string btlDelay,
                   std::string accessBW,
                   std::string accessDelay,
                   std::string queueDisc,
                   uint32_t    queueDiscSize,
                   double      error_p,
                   double      app_start,
                   double      app_stop)
{
    BuildTopology(flows, btlBW, btlDelay, accessBW, accessDelay,
                  queueDisc, queueDiscSize, error_p);

    const uint16_t port = 50000;
    Config::SetDefault("ns3::TcpSocket::SegmentSize", UintegerValue(1448));
    PacketSinkHelper sinkHelper("ns3::TcpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), port)); // all sinks listen on the same port

    for (uint16_t i = 0; i < LeftCount(); ++i)
    {
        // Sender: BulkSend toward sink_i.
        AddressValue remoteAddress(
            InetSocketAddress(m_rightLeafInterfaces.GetAddress(i, 0), port));

        BulkSendHelper ftp("ns3::TcpSocketFactory", Address()); 
        ftp.SetAttribute("Remote",   remoteAddress);
        ftp.SetAttribute("SendSize", UintegerValue(1448));
        ftp.SetAttribute("MaxBytes", UintegerValue(0)); // unlimited (flow runs until app_stop)

        ApplicationContainer src = ftp.Install(m_leftLeaf.Get(i));
        src.Start(Seconds(app_start));
        src.Stop (Seconds(app_stop - 3.0)); 

        sinkHelper.SetAttribute("Protocol",
                                TypeIdValue(TcpSocketFactory::GetTypeId())); // sets TCP for the sink
        ApplicationContainer snk = sinkHelper.Install(m_rightLeaf.Get(i));
        snk.Start(Seconds(app_start));
        snk.Stop (Seconds(app_stop));
    }

    std::cout << "[dumbbell] Scenario 1 or 2 ready: "
              << static_cast<int>(flows) << " flow(s), "
              << "btl=" << btlBW << "/" << btlDelay << ", "
              << "queue=" << queueDiscSize << " pkts, "
              << "error_p=" << error_p << "\n";
}

// per-flow start/stop times
dumbbell::dumbbell(uint8_t                    flows,
                   std::string                btlBW,
                   std::string                btlDelay,
                   std::string                accessBW,
                   std::string                accessDelay,
                   std::string                queueDisc,
                   uint32_t                   queueDiscSize,
                   double                     error_p,
                   const std::vector<double>& app_start,
                   const std::vector<double>& app_stop)
{
    NS_ASSERT_MSG(app_start.size() == flows,
                  "app_start vector length must equal flows");
    NS_ASSERT_MSG(app_stop.size()  == flows,
                  "app_stop  vector length must equal flows");

    BuildTopology(flows, btlBW, btlDelay, accessBW, accessDelay,
                  queueDisc, queueDiscSize, error_p);

    const uint16_t port = 50000;

    Config::SetDefault("ns3::TcpSocket::SegmentSize", UintegerValue(1448));

    PacketSinkHelper sinkHelper("ns3::TcpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), port));

    for (uint16_t i = 0; i < LeftCount(); ++i)
    {
        AddressValue remoteAddress(
            InetSocketAddress(m_rightLeafInterfaces.GetAddress(i, 0), port));

        BulkSendHelper ftp("ns3::TcpSocketFactory", Address());
        ftp.SetAttribute("Remote",   remoteAddress);
        ftp.SetAttribute("SendSize", UintegerValue(1448));
        ftp.SetAttribute("MaxBytes", UintegerValue(0));

        ApplicationContainer src = ftp.Install(m_leftLeaf.Get(i));
        src.Start(Seconds(app_start[i]));
        src.Stop (Seconds(app_stop[i] - 3.0)); 

        sinkHelper.SetAttribute("Protocol",
                                TypeIdValue(TcpSocketFactory::GetTypeId()));
        ApplicationContainer snk = sinkHelper.Install(m_rightLeaf.Get(i));
        snk.Start(Seconds(app_start[i]));
        snk.Stop (Seconds(app_stop[i]));
    }

    std::cout << "[dumbbell] Scenario 3 ready: "
              << static_cast<int>(flows) << " flow(s), "
              << "btl=" << btlBW << "/" << btlDelay << ", "
              << "queue=" << queueDiscSize << " pkts\n";
}

void
dumbbell::ChangeBtlBW(const std::string& newBW)
{
    auto* dev = dynamic_cast<PointToPointNetDevice*>(
        PeekPointer(m_routerDevices.Get(0)));
    NS_ASSERT_MSG(dev, "ChangeBtlBW: device is not a PointToPointNetDevice");
    dev->SetDataRate(DataRate(newBW));

    std::cout << "[dumbbell] BtlBW changed to " << newBW
              << " at t=" << Simulator::Now().GetSeconds() << " s\n";
}

void
dumbbell::ChangePropDelay(const std::string& newDelay)
{
    // The propagation delay lives on the PointToPointChannel, not the device.
    auto* dev = dynamic_cast<PointToPointNetDevice*>(
        PeekPointer(m_routerDevices.Get(0)));
    NS_ASSERT_MSG(dev, "ChangePropDelay: device is not a PointToPointNetDevice");

    Ptr<PointToPointChannel> ch =
        DynamicCast<PointToPointChannel>(dev->GetChannel());
    NS_ASSERT_MSG(ch, "ChangePropDelay: channel is not a PointToPointChannel");

    ch->SetAttribute("Delay", TimeValue(Time(newDelay)));

    std::cout << "[dumbbell] PropDelay changed to " << newDelay
              << " at t=" << Simulator::Now().GetSeconds() << " s\n";
}

void
dumbbell::InstallStack(InternetStackHelper stack)
{
    stack.Install(m_routers);
    stack.Install(m_leftLeaf);
    stack.Install(m_rightLeaf);
}

void
dumbbell::AssignIpv4Addresses(Ipv4AddressHelper leftIp,
                               Ipv4AddressHelper rightIp,
                               Ipv4AddressHelper routerIp)
{
    // Router-to-router bottleneck link (one shared /24 subnet).
    m_routerInterfaces = routerIp.Assign(m_routerDevices);

    // Left (sender) access links: one /24 subnet per flow.
    for (uint32_t i = 0; i < LeftCount(); ++i)
    {
        NetDeviceContainer ndc;
        ndc.Add(m_leftLeafDevices.Get(i));
        ndc.Add(m_leftRouterDevices.Get(i));
        Ipv4InterfaceContainer ifc = leftIp.Assign(ndc);
        m_leftLeafInterfaces.Add(ifc.Get(0));
        m_leftRouterInterfaces.Add(ifc.Get(1));
        leftIp.NewNetwork();
    }

    // Right (receiver) access links: one /24 subnet per flow.
    for (uint32_t i = 0; i < RightCount(); ++i)
    {
        NetDeviceContainer ndc;
        ndc.Add(m_rightLeafDevices.Get(i));
        ndc.Add(m_rightRouterDevices.Get(i));
        Ipv4InterfaceContainer ifc = rightIp.Assign(ndc);
        m_rightLeafInterfaces.Add(ifc.Get(0));
        m_rightRouterInterfaces.Add(ifc.Get(1));
        rightIp.NewNetwork();
    }
}

void
dumbbell::printTopologyConfirmation()
{
    std::cout << "[dumbbell] Topology:\n"
              << "  Routers           : " << RoutersCount()           << "\n"
              << "  Senders (left)    : " << LeftCount()              << "\n"
              << "  Receivers (right) : " << RightCount()             << "\n"
              << "  Btl router devs   : " << RouterDevicesCount()     << "\n"
              << "  Left router devs  : " << LeftRouterDevicesCount()  << "\n"
              << "  Left leaf devs    : " << LeftLeafDevicesCount()    << "\n"
              << "  Right router devs : " << RightRouterDevicesCount() << "\n"
              << "  Right leaf devs   : " << RightLeafDevicesCount()   << "\n";
}

void
dumbbell::printAssignConfirmation()
{
    std::cout << "[dumbbell] IP addresses:\n";
    for (uint32_t i = 0; i < 2; ++i)
        std::cout << "  Router[" << i << "]   : " << GetRouterIpv4Address(i) << "\n";
    for (uint32_t i = 0; i < LeftCount(); ++i)
        std::cout << "  Sender[" << i << "]   : " << GetLeftLeafIpv4Address(i)
                  << "  ←→  LeftRouter[" << i << "]: "
                  << GetLeftRouterIpv4Address(i) << "\n";
    for (uint32_t i = 0; i < RightCount(); ++i)
        std::cout << "  Receiver[" << i << "] : " << GetRightLeafIpv4Address(i)
                  << "  ←→  RightRouter[" << i << "]: "
                  << GetRightRouterIpv4Address(i) << "\n";
}

} // namespace ns3