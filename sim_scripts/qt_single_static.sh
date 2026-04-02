#!/bin/bash
cd ..
ls -la

./ns3 run "scratch/tcp_qt_static --transport_prot="TcpBbr" --sim_name="../results/qt_single_static" --num_flows=1 --btlBW="100Mbps" --btlDelay="20ms" --BdpMultiplier=5 --sim_duration=100"
./ns3 run "scratch/tcp_qt_static --transport_prot="TcpCubic" --sim_name="../results/qt_single_static" --num_flows=1 --btlBW="100Mbps" --btlDelay="20ms" --BdpMultiplier=5 --sim_duration=100"
./ns3 run "scratch/tcp_qt_static --transport_prot="TcpQtCol" --sim_name="../results/qt_single_static" --num_flows=1 --btlBW="100Mbps" --btlDelay="20ms" --BdpMultiplier=5 --rttTargetAlpha=1.2 --sim_duration=100"
./ns3 run "scratch/tcp_qt_static --transport_prot="TcpQtCol" --sim_name="../results/qt_single_static" --num_flows=1 --btlBW="100Mbps" --btlDelay="20ms" --BdpMultiplier=5 --rttTargetAlpha=1.5 --sim_duration=100"

// Haven't implemented TcpQtColFair yet, so these will fail until I do. But leaving here as a reminder to run once it's implemented.

./ns3 run "scratch/tcp_qt_static --transport_prot="TcpQtColFair" --sim_name="../results/qt_single_static" --num_flows=1 --btlBW="100Mbps" --btlDelay="20ms" --BdpMultiplier=5 --rttTargetAlpha=1.2 --sim_duration=100"
./ns3 run "scratch/tcp_qt_static --transport_prot="TcpQtColFair" --sim_name="../results/qt_single_static" --num_flows=1 --btlBW="100Mbps" --btlDelay="20ms" --BdpMultiplier=5 --rttTargetAlpha=1.5 --sim_duration=100"