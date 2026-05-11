target_sources(${CMAKE_PROJECT_NAME} PRIVATE test_gimbal_packet_flow.cpp)

target_include_directories(${CMAKE_PROJECT_NAME}
                           PRIVATE ../../Src/App/RobotModules/Gimbal/PcLink
                                   ../../Src/App/RobotModules/RadarReferee
                                   ../../Src/System/Comm
                                   ../../Src/Common/Extensions/Motor/Core
                                   ../../Src/Utils/Mathematica/CRC)

target_sources(${CMAKE_PROJECT_NAME}
               PRIVATE ../../Src/Utils/Mathematica/CRC/Crc.cpp)

add_test(NAME pc_packet_helpers COMMAND ${CMAKE_PROJECT_NAME} "[pc packet]")
