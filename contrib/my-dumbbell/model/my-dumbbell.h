#ifndef MY_DUMBBELL_H
#define MY_DUMBBELL_H

#include "ns3/applications-module.h"
#include "ns3/error-model.h"
#include "ns3/internet-module.h"
#include "ns3/ipv4-address-helper.h"
#include "ns3/ipv4-interface-container.h"
#include "ns3/network-module.h"
#include "ns3/point-to-point-helper.h"
#include "ns3/traffic-control-module.h"

#include <string>
#include <vector>

namespace ns3
{

class dumbbell
{
  public:
    // constructors and destructor
    dumbbell();
    ~dumbbell();

    // Constructor A: uniform start/stop
    /**
     * All flows share a single start and stop time.
     *
     * \param flows         Number of sender-receiver pairs.
     * \param btlBW         
     * \param btlDelay      One-way PropDelay string, e.g. "20ms".
     *                      baseRTT ≈ 2 × btlDelay.
     * \param accessBW      
     * \param accessDelay   
     * \param queueDisc     "PfifoFastQueueDisc"
     * \param queueDiscSize 
     * \param error_p       0.0 = ideal channel
     * \param app_start     
     * \param app_stop      BulkSend sender stops 3 s early so in-flight
     *                      data and ACKs can drain before Simulator::Stop.
     */
    dumbbell(uint8_t     flows,
             std::string btlBW,
             std::string btlDelay,
             std::string accessBW,
             std::string accessDelay,
             std::string queueDisc,
             uint32_t    queueDiscSize,
             double      error_p,
             double      app_start,
             double      app_stop);

    // Constructor B: per-flow vectors of start/stop times
    /**
     * \param app_start  
     * \param app_stop   
     *
     * All other parameters are identical to Constructor A.
     */
    dumbbell(uint8_t                    flows,
             std::string                btlBW,
             std::string                btlDelay,
             std::string                accessBW,
             std::string                accessDelay,
             std::string                queueDisc,
             uint32_t                   queueDiscSize,
             double                     error_p,
             const std::vector<double>& app_start,
             const std::vector<double>& app_stop);

    /**
     * Change the bottleneck data rate at simulation time.
     * Applies the new rate to the left-router net-device immediately.
     *
     * \param newBW  
     */
    void ChangeBtlBW(const std::string& newBW);

    /**
     * Change the bottleneck propagation delay at simulation time.
     * TcpQtColFair detects the change via minRTT probing and adjusts cwnd.
     *
     * \param newDelay  
     */
    void ChangePropDelay(const std::string& newDelay);

    // Install internet stack on all nodes. 
    void InstallStack(InternetStackHelper stack);

    /**
     * Assign IPv4 addresses to all interfaces.
     * Subnets:
     *   10.1.x.0/24  – left (sender) access links   (one /24 per flow)
     *   10.2.x.0/24  – right (receiver) access links (one /24 per flow)
     *   10.3.0.0/24  – router-to-router bottleneck link
     */
    void AssignIpv4Addresses(Ipv4AddressHelper leftIp,
                             Ipv4AddressHelper rightIp,
                             Ipv4AddressHelper routerIp);

    // Print node and device counts to stdout.  Call after construction. 
    void printTopologyConfirmation();

    // Print all assigned IPv4 addresses.
    void printAssignConfirmation();

    
    // Accessors – counts
    uint32_t RoutersCount()            const { return m_routers.GetN(); }
    uint32_t LeftCount()               const { return m_leftLeaf.GetN(); }
    uint32_t RightCount()              const { return m_rightLeaf.GetN(); }
    uint32_t RouterDevicesCount()      const { return m_routerDevices.GetN(); }
    uint32_t LeftRouterDevicesCount()  const { return m_leftRouterDevices.GetN(); }
    uint32_t LeftLeafDevicesCount()    const { return m_leftLeafDevices.GetN(); }
    uint32_t RightRouterDevicesCount() const { return m_rightRouterDevices.GetN(); }
    uint32_t RightLeafDevicesCount()   const { return m_rightLeafDevices.GetN(); }

    // Accessors – nodes
    Ptr<Node> GetLeftRouter()          const { return m_routers.Get(0); }
    Ptr<Node> GetRightRouter()         const { return m_routers.Get(1); }
    Ptr<Node> GetLeftLeaf(uint32_t i)  const { return m_leftLeaf.Get(i); }
    Ptr<Node> GetRightLeaf(uint32_t i) const { return m_rightLeaf.Get(i); }

    // Accessors – IPv4 addresses
    Ipv4Address GetRouterIpv4Address(uint32_t i)      const
        { return m_routerInterfaces.GetAddress(i); }
    Ipv4Address GetLeftLeafIpv4Address(uint32_t i)    const
        { return m_leftLeafInterfaces.GetAddress(i); }
    Ipv4Address GetRightLeafIpv4Address(uint32_t i)   const
        { return m_rightLeafInterfaces.GetAddress(i); }
    Ipv4Address GetLeftRouterIpv4Address(uint32_t i)  const
        { return m_leftRouterInterfaces.GetAddress(i); }
    Ipv4Address GetRightRouterIpv4Address(uint32_t i) const
        { return m_rightRouterInterfaces.GetAddress(i); }

    // Bottleneck queue disc
    Ptr<QueueDisc> GetBtlQueueDisc(uint32_t i) const
        { return m_btl_queueDiscs.Get(i); }
    uint16_t GetBtlQueueDiscCount()             const
        { return m_btl_queueDiscs.GetN(); }

    // Bottleneck net-device (PointToPointNetDevice)
    Ptr<NetDevice> GetRouterDevice(uint32_t i) const
        { return m_routerDevices.Get(i); }
    uint32_t GetRouterDeviceCount()            const
        { return m_routerDevices.GetN(); }

    // Bottleneck link helper (PointToPointHelper)
    PointToPointHelper m_bottleNeckLink;

    // Per-packet error model applied to bottleneck RX side
    RateErrorModel m_error_model;

  private:
    // Private shared build helper
    void BuildTopology(uint8_t     flows,
                       std::string btlBW,
                       std::string btlDelay,
                       std::string accessBW,
                       std::string accessDelay,
                       std::string queueDisc,
                       uint32_t    queueDiscSize,
                       double      error_p);

    NodeContainer m_routers;   // [0] = left edge router, [1] = right edge router
    NodeContainer m_leftLeaf;  // Sender nodes  
    NodeContainer m_rightLeaf; // Receiver nodes 

    NetDeviceContainer m_routerDevices;       // Bottleneck net-devices (one per router)
    NetDeviceContainer m_leftRouterDevices;   // Left-router side of access links
    NetDeviceContainer m_leftLeafDevices;     // Sender side of access links
    NetDeviceContainer m_rightRouterDevices;  // Right-router side of access links
    NetDeviceContainer m_rightLeafDevices;    // Receiver side of access links

    Ipv4InterfaceContainer m_routerInterfaces;       // Bottleneck link interfaces
    Ipv4InterfaceContainer m_leftLeafInterfaces;     // Sender IP interfaces
    Ipv4InterfaceContainer m_leftRouterInterfaces;   // Left-router IP interfaces
    Ipv4InterfaceContainer m_rightLeafInterfaces;    // Receiver IP interfaces
    Ipv4InterfaceContainer m_rightRouterInterfaces;  // Right-router IP interfaces

    // Queue discs on the bottleneck net-devices.
    QueueDiscContainer m_btl_queueDiscs;
};

} // namespace ns3

#endif /* MY_DUMBBELL_H */