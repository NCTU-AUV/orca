# 只編 ardupilot_gazebo 的 ArduPilotPlugin。它自己的 CMakeLists 在設定階段就要 OpenCV、GStreamer
#（給相機外掛用），這裡用不到，所以不走它的。由 ../install.sh 呼叫。
cmake_minimum_required(VERSION 3.16)
project(orca_mac_ardupilot_plugin LANGUAGES CXX)

find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)

add_library(ArduPilotPlugin SHARED
  ${ARDUPILOT_GAZEBO}/src/ArduPilotPlugin.cc
  ${ARDUPILOT_GAZEBO}/src/SocketUDP.cc
  ${ARDUPILOT_GAZEBO}/src/Util.cc)
set_target_properties(ArduPilotPlugin PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(ArduPilotPlugin PRIVATE ${ARDUPILOT_GAZEBO}/include)
target_link_libraries(ArduPilotPlugin PRIVATE gz-sim8::gz-sim8 gz-plugin2::register)
