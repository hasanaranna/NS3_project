# =============================================================================
# CMakeLists.txt
# Location: src/contrib/my-dumbbell/CMakeLists.txt
#
# Registers the my-dumbbell module with the ns-3.41 build system.
#
# Expected directory layout on disk:
#
#   src/contrib/my-dumbbell/
#   ├── CMakeLists.txt          ← this file
#   └── model/
#       ├── my-dumbbell.h
#       └── my-dumbbell.cc
#
# After placing this file, rebuild from the ns-3 root:
#   ./ns3 configure
#   ./ns3 build
#
# Then use in simulation scripts with:
#   #include "ns3/my-dumbbell.h"
# =============================================================================

build_lib(
    LIBNAME my-dumbbell

    SOURCE_FILES
        model/my-dumbbell.cc

    HEADER_FILES
        model/my-dumbbell.h

    # Every ns-3 module whose headers are #included by my-dumbbell.h
    # or my-dumbbell.cc must appear here.  Missing entries produce
    # "undefined symbol" linker errors.
    LIBRARIES_TO_LINK
        ${libcore}              # Simulator, Time, StringValue, Seconds, …
        ${libnetwork}           # Node, NetDevice, NodeContainer, …
        ${libinternet}          # InternetStackHelper, Ipv4, TcpSocket, …
        ${libapplications}      # BulkSendHelper, PacketSinkHelper
        ${libpoint-to-point}    # PointToPointHelper, PointToPointNetDevice,
                                #   PointToPointChannel, DataRate
        ${libtraffic-control}   # TrafficControlHelper, QueueDiscContainer
        ${libflow-monitor}      # FlowMonitorHelper (included transitively
                                #   by internet-module.h)
        ${libinternet-apps}     # Pulled in by internet-apps-module.h
)