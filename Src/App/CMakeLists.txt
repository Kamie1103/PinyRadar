include(${CMAKE_SOURCE_DIR}/tools/cmake/FindInclude.cmake)

if(NOT DEFINED DAC8563_ENABLE_DEBUG)
  if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    set(DAC8563_ENABLE_DEBUG ON)
  else()
    set(DAC8563_ENABLE_DEBUG OFF)
  endif()
endif()
set(DAC8563_ENABLE_DEBUG ${DAC8563_ENABLE_DEBUG}
    CACHE BOOL "Build DAC8563 debug waveform helpers" FORCE)

file(GLOB_RECURSE SOURCES CONFIGURE_DEPENDS "AppManager.cpp")

if(NOT DEFINED APP_USE_RADAR_REFEREE)
  if(APP_USE_COMM AND APP_USE_GIMBAL AND EXTENSION_REFEREE)
    set(APP_USE_RADAR_REFEREE "y")
  else()
    unset(APP_USE_RADAR_REFEREE)
  endif()
endif()

# chassis type
if(APP_USE_MECANUM)
  set(CHASSIS_TYPE "Mecanum")
elseif(APP_USE_OMNI)
  set(CHASSIS_TYPE "Omni")
elseif(APP_USE_BIPEDAL)
  set(CHASSIS_TYPE "Bipedal")
elseif(APP_USE_SWERVE)
  set(CHASSIS_TYPE "Swerve")
endif()

if(APP_USE_CHASSIS)
  file(GLOB_RECURSE CHASSIS_SOURCES CONFIGURE_DEPENDS
      "RobotModules/Chassis/Actuators/${CHASSIS_TYPE}/*.cpp")
  list(APPEND SOURCES ${CHASSIS_SOURCES})
endif()

# chassis power control
if(APP_USE_POWERCTRL)
  file(GLOB_RECURSE POWERCTRL_SOURCES CONFIGURE_DEPENDS
       "RobotModules/Chassis/PowerCtrl/*.cpp")
  list(APPEND SOURCES ${POWERCTRL_SOURCES})
endif()

# gimbal type
if(APP_USE_STANDARD)
  set(GIMBAL_TYPE "Standard")
elseif(APP_USE_STACKED)
  set(GIMBAL_TYPE "Stacked")
endif()

if(APP_USE_GIMBAL)
  file(GLOB_RECURSE GIMBAL_SOURCES CONFIGURE_DEPENDS
    "RobotModules/Gimbal/Actuators/${GIMBAL_TYPE}/*.cpp")
  # Galvanometer/DAC8563 disabled: SPI3 conflicts with UART5 (SBUS)
  # file(GLOB GIMBAL_COMMON_SOURCES CONFIGURE_DEPENDS
  #   "RobotModules/Gimbal/Galvanometer/*.cpp")
  file(GLOB_RECURSE GIMBAL_PCLINK_SOURCES CONFIGURE_DEPENDS
    "RobotModules/Gimbal/PcLink/*.cpp")
  list(APPEND SOURCES ${GIMBAL_SOURCES})
  # list(APPEND SOURCES ${GIMBAL_COMMON_SOURCES})
  list(APPEND SOURCES ${GIMBAL_PCLINK_SOURCES})
endif()

if(APP_USE_RADAR_REFEREE)
  file(GLOB_RECURSE RADAR_REFEREE_SOURCES CONFIGURE_DEPENDS
       "RobotModules/RadarReferee/*.cpp")
  list(APPEND SOURCES ${RADAR_REFEREE_SOURCES})
endif()

# ui
if(APP_USE_UI)
  file(GLOB_RECURSE UI_SOURCES CONFIGURE_DEPENDS "UI/*.cpp")
  list(APPEND SOURCES ${UI_SOURCES})
endif()

# test
if(APP_USE_TEST)
  file(GLOB_RECURSE TEST_SOURCES CONFIGURE_DEPENDS "Test/*.cpp")
  list(APPEND SOURCES ${TEST_SOURCES})
endif()

# daemons
if(APP_USE_DAEMONS)
  file(GLOB_RECURSE DAEMONS_SOURCES CONFIGURE_DEPENDS "Daemons/*.cpp")
  list(APPEND SOURCES ${DAEMONS_SOURCES})
endif()

if(NOT DAC8563_ENABLE_DEBUG)
  list(FILTER SOURCES EXCLUDE REGEX
       "RobotModules/Gimbal/Galvanometer/Dac8563Debug\\.cpp$")
endif()

target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${SOURCES})

if(DAC8563_ENABLE_DEBUG)
  target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE DAC8563_ENABLE_DEBUG=1)
else()
  target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE DAC8563_ENABLE_DEBUG=0)
endif()

find_include_dir(HEADERS ${CMAKE_CURRENT_SOURCE_DIR})
target_include_directories(${CMAKE_PROJECT_NAME} PUBLIC ${HEADERS})
