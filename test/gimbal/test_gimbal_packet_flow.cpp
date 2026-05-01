#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cstddef>
#include <type_traits>

#include "../../Src/App/RobotModules/Gimbal/Actuators/Standard/Standard.hpp"
#include "RadarPacketImpl.hpp"
#include "VisionPacketImpl.hpp"

TEST_CASE("pc packets expose embedded-side direction aliases", "[pc packet]")
{
    STATIC_REQUIRE(std::is_same_v<PcTxPacket, RadarTxPacket>);
    STATIC_REQUIRE(std::is_same_v<PcRxPacket, RadarRxPacket>);
    STATIC_REQUIRE(RadarTxPacket::ID == 0xA5);
    STATIC_REQUIRE(RadarRxPacket::ID == 0x5A);
}

TEST_CASE("pc packet helpers reject malformed receive data", "[pc packet]")
{
    RadarRxPacket::Data_u frame{};
    RadarRxPacket::ProtoData_s parsed{};

    REQUIRE_FALSE(RadarRxPacket::validate(frame));

    frame.content.header = RadarTxPacket::ID;
    REQUIRE_FALSE(RadarRxPacket::validate(frame));
    RadarRxPacket::decompress(frame, parsed);
    REQUIRE_FALSE(parsed.radar_cmd);
}

TEST_CASE("pc packet helpers round trip a radar tx packet with checksum", "[pc packet]")
{
    RadarTxPacket::ProtoData_s tx{};
    tx.stage_remain_time = 90;
    tx.ally_1_robot_HP = 100;
    tx.double_vulnerability_active = true;

    RadarTxPacket::Data_u frame{};
    RadarTxPacket::compress(tx, frame);

    RadarTxPacket::ProtoData_s parsed{};
    REQUIRE(RadarTxPacket::validate(frame));
    RadarTxPacket::decompress(frame, parsed);
    REQUIRE(parsed.stage_remain_time == 90);
    REQUIRE(parsed.ally_1_robot_HP == 100);
    REQUIRE(parsed.double_vulnerability_active);
}

TEST_CASE("pc rx stream assembler accepts a packet split across USB chunks", "[pc packet]")
{
    PcRxPacket::ProtoData_s command{};
    command.radar_cmd = true;
    command.opponent_hero_position_x = 123;

    PcRxPacket::Data_u frame{};
    PcRxPacket::compress(command, frame);

    GIMBAL::PacketStreamAssembler<PcRxPacket> assembler{};
    PcRxPacket::Data_u parsed{};

    for (size_t i = 0; i < 64; ++i) {
        REQUIRE_FALSE(assembler.push(frame.bytes[i], parsed));
    }

    bool completed = false;
    for (size_t i = 64; i < PcRxPacket::LEN; ++i) {
        completed = assembler.push(frame.bytes[i], parsed);
    }

    REQUIRE(completed);
    REQUIRE(PcRxPacket::validate(parsed));
    REQUIRE(parsed.content.radar_cmd);
    REQUIRE(parsed.content.opponent_hero_position_x == 123);
}

TEST_CASE("gimbal debug namespace exposes watch-friendly packet snapshots", "[debug]")
{
    STATIC_REQUIRE(std::is_same_v<decltype(GIMBAL::DebugData::visionRx),
                                  VisionRxPacket::ProtoData_s>);
    STATIC_REQUIRE(std::is_same_v<decltype(GIMBAL::DebugData::visionTx),
                                  VisionTxPacket::ProtoData_s>);
    STATIC_REQUIRE(std::is_same_v<decltype(GIMBAL::DebugData::radarRx),
                                  PcRxPacket::ProtoData_s>);
    STATIC_REQUIRE(std::is_same_v<decltype(GIMBAL::DebugData::radarTx),
                                  PcTxPacket::ProtoData_s>);
}

TEST_CASE("gimbal debug namespace exposes PID auto sync state", "[debug]")
{
    STATIC_REQUIRE(std::is_same_v<decltype(GIMBAL::DebugData::motorPidAutoSyncEnable),
                                  volatile bool>);
    STATIC_REQUIRE(std::is_same_v<decltype(GIMBAL::DebugData::motorPidSyncBusy),
                                  volatile bool>);
    STATIC_REQUIRE(std::is_same_v<decltype(GIMBAL::DebugData::motorPidSyncFailed),
                                  volatile bool>);
    STATIC_REQUIRE(std::is_same_v<decltype(GIMBAL::DebugData::motorPidSyncAxis), uint8_t>);
    STATIC_REQUIRE(std::is_same_v<decltype(GIMBAL::DebugData::motorPidSyncIndex), uint8_t>);
    STATIC_REQUIRE(std::is_same_v<decltype(GIMBAL::DebugData::motorPidSyncTimestamp),
                                  uint32_t>);
}

TEST_CASE("gimbal debug namespace exposes motor reset requests", "[debug]")
{
    STATIC_REQUIRE(std::is_same_v<decltype(GIMBAL::DebugData::yawMotorResetRequest),
                                  volatile bool>);
    STATIC_REQUIRE(std::is_same_v<decltype(GIMBAL::DebugData::pitchMotorResetRequest),
                                  volatile bool>);
}

TEST_CASE("vision enable command enters auto while recent receive is alive", "[gimbal]")
{
    STATIC_REQUIRE(GIMBAL::resolveVisionControlState(true, 0U, 1U) ==
                   GIMBAL::FSMState_e::AUTO);
    STATIC_REQUIRE(GIMBAL::resolveVisionControlState(true, 0U, 0U) ==
                   GIMBAL::FSMState_e::STOP);
    STATIC_REQUIRE(GIMBAL::resolveVisionControlState(false, 0U, 1U) ==
                   GIMBAL::FSMState_e::STOP);
    STATIC_REQUIRE(GIMBAL::resolveVisionControlState(true, 1U, 1U) ==
                   GIMBAL::FSMState_e::STOP);
}

TEST_CASE("inspect limiter clamps yaw linearly around the configured zero", "[gimbal]")
{
    REQUIRE_THAT(GIMBAL::clampInspectAxisTarget(3.13f, GIMBAL::YAW_LIMIT_RIGHT_RAD,
                                                GIMBAL::YAW_LIMIT_LEFT_RAD),
                 Catch::Matchers::WithinAbs(GIMBAL::YAW_LIMIT_LEFT_RAD, 1.0e-5f));
    REQUIRE_THAT(GIMBAL::clampInspectAxisTarget(-3.13f, GIMBAL::YAW_LIMIT_RIGHT_RAD,
                                                GIMBAL::YAW_LIMIT_LEFT_RAD),
                 Catch::Matchers::WithinAbs(GIMBAL::YAW_LIMIT_RIGHT_RAD, 1.0e-5f));
}

TEST_CASE("gimbal software limits are symmetric around zero", "[gimbal]")
{
    STATIC_REQUIRE(GIMBAL::YAW_LIMIT_RIGHT_RAD < GIMBAL::YAW_LIMIT_LEFT_RAD);
    STATIC_REQUIRE(GIMBAL::YAW_LIMIT_LEFT_RAD == -GIMBAL::YAW_LIMIT_RIGHT_RAD);
    STATIC_REQUIRE(GIMBAL::PITCH_LIMIT_MIN_RAD < GIMBAL::PITCH_LIMIT_MAX_RAD);
    STATIC_REQUIRE(GIMBAL::PITCH_LIMIT_MAX_RAD == -GIMBAL::PITCH_LIMIT_MIN_RAD);
}

TEST_CASE("inspect endpoint target reverses only after feedback reaches the endpoint", "[gimbal]")
{
    const auto pitchHold = GIMBAL::resolveInspectAxisEndpointTarget(
            true, 0.0f, GIMBAL::PITCH_LIMIT_MIN_RAD,
            GIMBAL::PITCH_LIMIT_MAX_RAD, GIMBAL::INSPECT_ARRIVE_TOL_RAD);
    REQUIRE(pitchHold.toUpper);
    REQUIRE_THAT(pitchHold.targetRad,
                 Catch::Matchers::WithinAbs(GIMBAL::PITCH_LIMIT_MAX_RAD, 1.0e-5f));

    const auto pitchReverse = GIMBAL::resolveInspectAxisEndpointTarget(
            true, GIMBAL::PITCH_LIMIT_MAX_RAD - 0.005f,
            GIMBAL::PITCH_LIMIT_MIN_RAD, GIMBAL::PITCH_LIMIT_MAX_RAD,
            GIMBAL::INSPECT_ARRIVE_TOL_RAD);
    REQUIRE_FALSE(pitchReverse.toUpper);
    REQUIRE_THAT(pitchReverse.targetRad,
                 Catch::Matchers::WithinAbs(GIMBAL::PITCH_LIMIT_MIN_RAD, 1.0e-5f));

    const auto pitchOvershoot = GIMBAL::resolveInspectAxisEndpointTarget(
            false, GIMBAL::PITCH_LIMIT_MIN_RAD - 0.02f,
            GIMBAL::PITCH_LIMIT_MIN_RAD, GIMBAL::PITCH_LIMIT_MAX_RAD,
            GIMBAL::INSPECT_ARRIVE_TOL_RAD);
    REQUIRE(pitchOvershoot.toUpper);
    REQUIRE_THAT(pitchOvershoot.targetRad,
                 Catch::Matchers::WithinAbs(GIMBAL::PITCH_LIMIT_MAX_RAD, 1.0e-5f));

    const auto yawHold = GIMBAL::resolveInspectAxisEndpointTarget(
            true, 0.0f, GIMBAL::YAW_LIMIT_RIGHT_RAD,
            GIMBAL::YAW_LIMIT_LEFT_RAD, GIMBAL::INSPECT_ARRIVE_TOL_RAD);
    REQUIRE(yawHold.toUpper);
    REQUIRE_THAT(yawHold.targetRad,
                 Catch::Matchers::WithinAbs(GIMBAL::YAW_LIMIT_LEFT_RAD, 1.0e-5f));

    const auto yawReverse = GIMBAL::resolveInspectAxisEndpointTarget(
            true, GIMBAL::YAW_LIMIT_LEFT_RAD - 0.005f,
            GIMBAL::YAW_LIMIT_RIGHT_RAD, GIMBAL::YAW_LIMIT_LEFT_RAD,
            GIMBAL::INSPECT_ARRIVE_TOL_RAD);
    REQUIRE_FALSE(yawReverse.toUpper);
    REQUIRE_THAT(yawReverse.targetRad,
                 Catch::Matchers::WithinAbs(GIMBAL::YAW_LIMIT_RIGHT_RAD, 1.0e-5f));
}
