#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cstddef>
#include <type_traits>
#include <utility>

#include "../../Src/App/RobotModules/Gimbal/Actuators/Standard/Standard.hpp"
#include "../../Src/Common/Extensions/Referee/RefereeProt.hpp"
#include "RadarPacketImpl.hpp"
#include "RadioPacketImpl.hpp"
#include "VisionPacketImpl.hpp"
#include "Imp/MAITA/MTMotor.hpp"

TEST_CASE("pc packets expose embedded-side direction aliases", "[pc packet]")
{
    STATIC_REQUIRE(std::is_same_v<PcTxPacket, RadarTxPacket>);
    STATIC_REQUIRE(std::is_same_v<PcRxPacket, RadarRxPacket>);
    STATIC_REQUIRE(RadarTxPacket::ID == 0x5B);
    STATIC_REQUIRE(RadarRxPacket::ID == 0xB5);
    STATIC_REQUIRE(RadarTxPacket::LEN == 29);
    STATIC_REQUIRE(RadarRxPacket::LEN == 52);
}

TEST_CASE("radio packets expose protocol-sized frames", "[pc packet][radio]")
{
    STATIC_REQUIRE(RadioModeTxPacket::ID == 0x5C);
    STATIC_REQUIRE(RadioJammingKeyRxPacket::ID == 0xC5);
    STATIC_REQUIRE(RadioInfoWaveRxPacket::ID == 0xD5);
    STATIC_REQUIRE(RadioModeTxPacket::LEN == 8);
    STATIC_REQUIRE(RadioJammingKeyRxPacket::LEN == 10);
    STATIC_REQUIRE(RadioInfoWaveRxPacket::LEN == 94);
}

TEST_CASE("radio mode packet carries upper-computer demodulation config", "[pc packet][radio]")
{
    const auto mode = RadioModeTxPacket::fromRefereeData(109U, 0x3E);
    REQUIRE(mode.type == 0x01U);
    REQUIRE(mode.team == 1U);
    REQUIRE(mode.jamLevel == 3U);
    REQUIRE(mode.robotId == 109U);
    REQUIRE(mode.radarInfo == 0x3E);

    RadioModeTxPacket::Data_u frame{};
    RadioModeTxPacket::compress(mode, frame);

    RadioModeTxPacket::ProtoData_s parsed{};
    REQUIRE(RadioModeTxPacket::validate(frame));
    RadioModeTxPacket::decompress(frame, parsed);
    REQUIRE(parsed.type == 0x01U);
    REQUIRE(parsed.team == 1U);
    REQUIRE(parsed.jamLevel == 3U);
    REQUIRE(parsed.robotId == 109U);
    REQUIRE(parsed.radarInfo == 0x3E);
}

TEST_CASE("radio jamming key packet carries the cracked key command", "[pc packet][radio]")
{
    RadioJammingKeyRxPacket::ProtoData_s key{};
    key.passwordCmd = 2U;
    key.password1 = 'A';
    key.password2 = 'B';
    key.password3 = 'C';
    key.password4 = 'D';
    key.password5 = 'E';
    key.password6 = 'F';

    RadioJammingKeyRxPacket::Data_u frame{};
    RadioJammingKeyRxPacket::compress(key, frame);

    RadioJammingKeyRxPacket::ProtoData_s parsed{};
    REQUIRE(RadioJammingKeyRxPacket::validate(frame));
    RadioJammingKeyRxPacket::decompress(frame, parsed);
    REQUIRE(parsed.passwordCmd == 2U);
    REQUIRE(parsed.password1 == 'A');
    REQUIRE(parsed.password6 == 'F');
}

TEST_CASE("radio info wave packet carries decoded wireless data", "[pc packet][radio]")
{
    RadioInfoWaveRxPacket::ProtoData_s info{};
    info.validMask = RadioInfoWaveRxPacket::POSITION_VALID |
                     RadioInfoWaveRxPacket::HP_VALID |
                     RadioInfoWaveRxPacket::MACRO_STATUS_VALID;
    info.opponentHeroX = 123U;
    info.opponentHeroY = 456U;
    info.opponentSentryHP = 700U;
    info.opponentCoinRemain = 42U;
    info.opponentMacroStatus = 0x0000ABCDU;
    info.opponentSentryPosture = 3U;

    RadioInfoWaveRxPacket::Data_u frame{};
    RadioInfoWaveRxPacket::compress(info, frame);

    RadioInfoWaveRxPacket::ProtoData_s parsed{};
    REQUIRE(RadioInfoWaveRxPacket::validate(frame));
    RadioInfoWaveRxPacket::decompress(frame, parsed);
    REQUIRE(parsed.validMask == info.validMask);
    REQUIRE(parsed.opponentHeroX == 123U);
    REQUIRE(parsed.opponentHeroY == 456U);
    REQUIRE(parsed.opponentSentryHP == 700U);
    REQUIRE(parsed.opponentMacroStatus == 0x0000ABCDU);
    REQUIRE(parsed.opponentSentryPosture == 3U);
}

TEST_CASE("standard gimbal owns the radar pc link", "[pc packet][radar]")
{
    REQUIRE(GIMBAL_ENABLE_RADAR_LINK == 1);
#if GIMBAL_ENABLE_RADAR_LINK
    STATIC_REQUIRE(std::is_same_v<decltype(std::declval<GIMBAL::Standard &>().radarLink),
                                  GIMBAL::PcLink>);
#endif
}

TEST_CASE("referee radar autonomous command reserves the full 0x0121 payload",
          "[referee][radar]")
{
    REFEREE::RadarAutonomousCmd_s cmd{};
    cmd.radarCmd = 2U;
    cmd.passwordCmd = '1';
    cmd.password1 = 'A';
    cmd.password6 = 'F';

    STATIC_REQUIRE(sizeof(REFEREE::RadarAutonomousCmd_s) == 8);
    REQUIRE(cmd.radarCmd == 2U);
    REQUIRE(cmd.passwordCmd == '1');
    REQUIRE(cmd.password1 == 'A');
    REQUIRE(cmd.password6 == 'F');
}

TEST_CASE("pc packet helpers reject malformed receive data", "[pc packet]")
{
    RadarRxPacket::Data_u frame{};
    RadarRxPacket::ProtoData_s parsed{};

    REQUIRE_FALSE(RadarRxPacket::validate(frame));

    frame.content.header = RadarTxPacket::ID;
    REQUIRE_FALSE(RadarRxPacket::validate(frame));
    RadarRxPacket::decompress(frame, parsed);
    REQUIRE_FALSE(parsed.radarCmd);
}

TEST_CASE("pc packet helpers round trip a radar tx packet with checksum", "[pc packet]")
{
    RadarTxPacket::ProtoData_s tx{};
    tx.stageRemainTime = 90;
    tx.ally1RobotHP = 100;
    tx.doubleVulnerabilityActive = 1U;

    RadarTxPacket::Data_u frame{};
    RadarTxPacket::compress(tx, frame);

    RadarTxPacket::ProtoData_s parsed{};
    REQUIRE(RadarTxPacket::validate(frame));
    RadarTxPacket::decompress(frame, parsed);
    REQUIRE(parsed.stageRemainTime == 90);
    REQUIRE(parsed.ally1RobotHP == 100);
    REQUIRE(parsed.doubleVulnerabilityActive == 1U);
}

TEST_CASE("pc rx stream assembler accepts a packet split across USB chunks", "[pc packet]")
{
    PcRxPacket::ProtoData_s command{};
    command.radarCmd = 1U;
    command.enemyHeroPositionX = 123U;

    PcRxPacket::Data_u frame{};
    PcRxPacket::compress(command, frame);

    GIMBAL::PacketStreamAssembler<PcRxPacket> assembler{};
    PcRxPacket::Data_u parsed{};

    const size_t split = PcRxPacket::LEN / 2U;
    for (size_t i = 0; i < split; ++i) {
        REQUIRE_FALSE(assembler.push(frame.bytes[i], parsed));
    }

    bool completed = false;
    for (size_t i = split; i < PcRxPacket::LEN; ++i) {
        completed = assembler.push(frame.bytes[i], parsed);
    }

    REQUIRE(completed);
    REQUIRE(PcRxPacket::validate(parsed));
    REQUIRE(parsed.content.radarCmd == 1U);
    REQUIRE(parsed.content.enemyHeroPositionX == 123U);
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

TEST_CASE("gimbal debug namespace exposes motor PID targets", "[debug]")
{
    STATIC_REQUIRE(std::is_same_v<decltype(GIMBAL::DebugData::pitchPid),
                                  GIMBAL::MotorPidDebug_s>);
    STATIC_REQUIRE(std::is_same_v<decltype(GIMBAL::DebugData::yawPid),
                                  GIMBAL::MotorPidDebug_s>);
}

TEST_CASE("gimbal debug namespace exposes vision control speed limit", "[debug]")
{
    STATIC_REQUIRE(std::is_same_v<decltype(GIMBAL::DebugData::visionCtrlMaxSpeedRadps),
                                  float>);
}

TEST_CASE("gimbal debug namespace exposes grouped motor error state", "[debug]")
{
    STATIC_REQUIRE(std::is_same_v<decltype(GIMBAL::DebugData::gimbalError),
                                  GIMBAL::GimbalErrorDebug_s>);
}

TEST_CASE("gimbal debug namespace exposes motor reset requests", "[debug]")
{
    STATIC_REQUIRE(std::is_same_v<decltype(GIMBAL::DebugData::yawMotorResetRequest),
                                  volatile bool>);
    STATIC_REQUIRE(std::is_same_v<decltype(GIMBAL::DebugData::pitchMotorResetRequest),
                                  volatile bool>);
}

TEST_CASE("vision rx packet carries a motor software reset request", "[vision packet]")
{
    VisionRxPacket::ProtoData_s command{};
    command.enable = 1U;
    command.motorReset = 1U;
    command.pitch = 1.5f;
    command.yaw = -2.0f;
    command.timestamp = 42U;

    VisionRxPacket::Data_u frame{};
    VisionRxPacket::compress(command, frame);

    VisionRxPacket::ProtoData_s parsed{};
    REQUIRE(VisionRxPacket::validate(frame));
    VisionRxPacket::decompress(frame, parsed);
    REQUIRE(parsed.enable == 1U);
    REQUIRE(parsed.motorReset == 1U);
    REQUIRE(parsed.timestamp == 42U);
}

TEST_CASE("vision motor reset request is consumed on a fresh rising edge", "[gimbal]")
{
    bool lastRequest = false;

    REQUIRE_FALSE(GIMBAL::consumeVisionMotorResetRequest(true, 0U, lastRequest));
    REQUIRE_FALSE(lastRequest);

    REQUIRE(GIMBAL::consumeVisionMotorResetRequest(true, 1U, lastRequest));
    REQUIRE(lastRequest);

    REQUIRE_FALSE(GIMBAL::consumeVisionMotorResetRequest(true, 1U, lastRequest));
    REQUIRE(lastRequest);

    REQUIRE_FALSE(GIMBAL::consumeVisionMotorResetRequest(true, 0U, lastRequest));
    REQUIRE_FALSE(lastRequest);

    REQUIRE_FALSE(GIMBAL::consumeVisionMotorResetRequest(false, 1U, lastRequest));
    REQUIRE_FALSE(lastRequest);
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

TEST_CASE("maita error states map to alert levels and beep counts", "[motor][maita]")
{
    using PINYMOTOR::MTMOTOR::ErrorFlag_e;
    using PINYMOTOR::MTMOTOR::MTMotor;

    STATIC_REQUIRE(MTMotor::classifyErrorState(0x0000) ==
                   MTMotor::ErrorAlertLevel_e::NONE);
    STATIC_REQUIRE(MTMotor::classifyErrorState(static_cast<uint16_t>(
                           ErrorFlag_e::LOW_VOLTAGE)) ==
                   MTMotor::ErrorAlertLevel_e::LEVEL1);
    STATIC_REQUIRE(MTMotor::classifyErrorState(static_cast<uint16_t>(
                           ErrorFlag_e::POWER_LIMIT)) ==
                   MTMotor::ErrorAlertLevel_e::LEVEL1);
    STATIC_REQUIRE(MTMotor::classifyErrorState(static_cast<uint16_t>(
                           ErrorFlag_e::OVER_CURRENT)) ==
                   MTMotor::ErrorAlertLevel_e::LEVEL2);
    STATIC_REQUIRE(MTMotor::classifyErrorState(
                           static_cast<uint16_t>(ErrorFlag_e::LOW_VOLTAGE) |
                           static_cast<uint16_t>(ErrorFlag_e::MOTOR_STALL)) ==
                   MTMotor::ErrorAlertLevel_e::LEVEL2);

    STATIC_REQUIRE(MTMotor::beepCountForAlert(MTMotor::ErrorAlertLevel_e::NONE) == 0);
    STATIC_REQUIRE(MTMotor::beepCountForAlert(MTMotor::ErrorAlertLevel_e::LEVEL1) == 1);
    STATIC_REQUIRE(MTMotor::beepCountForAlert(MTMotor::ErrorAlertLevel_e::LEVEL2) == 2);
}

TEST_CASE("maita multi-turn angle feedback keeps centidegree precision", "[motor][maita]")
{
    using PINYMOTOR::MTMOTOR::MTMotor;

    REQUIRE_THAT(static_cast<float>(MTMotor::multiTurnAngleRawToDegrees(12345)),
                 Catch::Matchers::WithinAbs(123.45f, 1.0e-5f));
    REQUIRE_THAT(static_cast<float>(MTMotor::multiTurnAngleRawToDegrees(-12345)),
                 Catch::Matchers::WithinAbs(-123.45f, 1.0e-5f));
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
