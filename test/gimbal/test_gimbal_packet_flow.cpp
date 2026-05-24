#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <array>
#include <cstddef>
#include <cstring>
#include <limits>
#include <type_traits>
#include <utility>

#include "../../Src/App/RobotModules/Gimbal/Actuators/Standard/Standard.hpp"
#include "../../Src/Common/Extensions/Referee/RefereeProt.hpp"
#include "PacketStreamAssembler.hpp"
#include "RadarPacketImpl.hpp"
#include "RadarReferee.hpp"
#include "RadioPacketImpl.hpp"
#include "VisionPacketImpl.hpp"
#include "Imp/MAITA/MTMotor.hpp"

TEST_CASE("pc packets expose embedded-side direction aliases", "[pc packet]")
{
    STATIC_REQUIRE(std::is_same_v<PcTxPacket, RadarTxPacket>);
    STATIC_REQUIRE(std::is_same_v<PcRxPacket, RadarRxPacket>);
    STATIC_REQUIRE(RadarTxPacket::ID == 0x5B);
    STATIC_REQUIRE(RadarRxPacket::ID == 0xB5);
    STATIC_REQUIRE(RadarTxPacket::LEN == 30);
    STATIC_REQUIRE(RadarRxPacket::LEN == 52);
}

TEST_CASE("radio packets expose protocol-sized frames", "[pc packet][radio]")
{
    STATIC_REQUIRE(RadioModeTxPacket::ID == 0x5C);
    STATIC_REQUIRE(RadarConfigTxPacket::ID == 0x5D);
    STATIC_REQUIRE(RefereeStatusTxPacket::ID == 0x5E);
    STATIC_REQUIRE(RadioJammingKeyRxPacket::ID == 0xC5);
    STATIC_REQUIRE(RadioInfoWaveRxPacket::ID == 0xD5);
    STATIC_REQUIRE(RadioModeTxPacket::LEN == 8);
    STATIC_REQUIRE(RadarConfigTxPacket::LEN == 16);
    STATIC_REQUIRE(RefereeStatusTxPacket::LEN == 38);
    REQUIRE(RadioJammingKeyRxPacket::LEN == 9);
    STATIC_REQUIRE(std::is_same_v<RadioJammingKeyRxPacket::ProtoData_s,
                                  REFEREE::RadarAutonomousCmd_s>);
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

TEST_CASE("radar config packet carries guarded referee status for upper computer",
          "[pc packet][radio]")
{
    RadarConfigTxPacket::ProtoData_s config{};
    config.protocolVersion = RadarConfigTxPacket::PROTOCOL_VERSION;
    config.validMask = RADAR_REFEREE::RADAR_CONFIG_VALID_ROBOT_ID |
                       RADAR_REFEREE::RADAR_CONFIG_VALID_TEAM |
                       RADAR_REFEREE::RADAR_CONFIG_VALID_JAM_LEVEL |
                       RADAR_REFEREE::RADAR_CONFIG_VALID_RADAR_INFO |
                       RADAR_REFEREE::RADAR_CONFIG_VALID_GAME_STATUS;
    config.seq = 7U;
    config.team = 1U;
    config.jamLevel = 3U;
    config.robotId = 109U;
    config.radarInfo = 0x3EU;
    config.gameType = 1U;
    config.gameProgress = 4U;
    config.stageRemainTime = 88U;

    RadarConfigTxPacket::Data_u frame{};
    RadarConfigTxPacket::compress(config, frame);

    RadarConfigTxPacket::ProtoData_s parsed{};
    REQUIRE(RadarConfigTxPacket::validate(frame));
    RadarConfigTxPacket::decompress(frame, parsed);
    REQUIRE(parsed.protocolVersion == RadarConfigTxPacket::PROTOCOL_VERSION);
    REQUIRE(parsed.validMask == config.validMask);
    REQUIRE(parsed.seq == 7U);
    REQUIRE(parsed.team == 1U);
    REQUIRE(parsed.jamLevel == 3U);
    REQUIRE(parsed.robotId == 109U);
    REQUIRE(parsed.radarInfo == 0x3EU);
    REQUIRE(parsed.gameType == 1U);
    REQUIRE(parsed.gameProgress == 4U);
    REQUIRE(parsed.stageRemainTime == 88U);
}

TEST_CASE("radar config valid mask prevents startup defaults from becoming valid",
          "[referee][radar]")
{
    REFEREE::RefereeProt_s data{};
    data.gameRobotStatus.robotId = 0U;
    data.radarInfo.radarInfo = 0U;

    const auto config = RADAR_REFEREE::makeRadarConfigFromReferee(
            data, 0U, 3U);

    REQUIRE(config.protocolVersion == RadarConfigTxPacket::PROTOCOL_VERSION);
    REQUIRE(config.seq == 3U);
    REQUIRE(config.validMask == 0U);
    REQUIRE(config.robotId == 0U);
    REQUIRE(config.team == 0U);
    REQUIRE(config.radarInfo == 0U);
}

TEST_CASE("referee data populates radar feedback packet for upper computer",
          "[referee][radar]")
{
    REFEREE::RefereeProt_s data{};
    data.gameStatus.stageRemainTime = 123U;
    data.gameRobotHP.ally1RobotHP = 101U;
    data.gameRobotHP.ally2RobotHP = 202U;
    data.gameRobotHP.ally3RobotHP = 303U;
    data.gameRobotHP.ally4RobotHP = 404U;
    data.gameRobotHP.ally7RobotHP = 707U;
    data.gameRobotHP.allyOutpostHP = 1500U;
    data.gameRobotHP.allyBaseHP = 5000U;
    data.dartRemainingTime.dartRemainingTime = 9U;
    data.dartRemainingTime.dartInfo = static_cast<uint16_t>(3U << 6U);
    data.radarMarkData.markProgress = static_cast<uint16_t>(
            (1U << 0U) | (1U << 1U) | (1U << 5U));
    data.radarInfo.radarInfo = static_cast<uint8_t>(
            0x03U | (1U << 2U) | (2U << 3U) | (1U << 5U));

    const uint32_t mask =
            REFEREE::receivedMaskForCmd(REFEREE::CmdId_e::GAME_STATE) |
            REFEREE::receivedMaskForCmd(REFEREE::CmdId_e::GAME_ROBOT_HP) |
            REFEREE::receivedMaskForCmd(REFEREE::CmdId_e::DART_COUNTDOWN) |
            REFEREE::receivedMaskForCmd(
                    REFEREE::CmdId_e::RADAR_MARKING_DATA) |
            REFEREE::receivedMaskForCmd(
                    REFEREE::CmdId_e::RADAR_AUTONOMOUS_SYN);

    const auto feedback =
            RADAR_REFEREE::makeRadarFeedbackFromReferee(data, mask);

    REQUIRE(feedback.stageRemainTime == 123U);
    REQUIRE(feedback.ally1RobotHP == 101U);
    REQUIRE(feedback.ally7RobotHP == 707U);
    REQUIRE(feedback.allyBaseHP == 5000U);
    REQUIRE(feedback.dartRemainingTime == 9U);
    REQUIRE(feedback.dartIsAttackTarget == 3U);
    REQUIRE(feedback.opponentHeroIsMarked == 1U);
    REQUIRE(feedback.opponentEngineerIsMarked == 1U);
    REQUIRE(feedback.opponentInfantry3IsMarked == 0U);
    REQUIRE(feedback.opponentSentryIsMarked == 1U);
    REQUIRE(feedback.doubleVulnerabilityChance == 3U);
    REQUIRE(feedback.doubleVulnerabilityActive == 1U);
    REQUIRE(feedback.operatorRequest == 1U);
}

TEST_CASE("radio jamming key packet accepts upper-computer 9-byte key facts",
          "[pc packet][radio]")
{
    constexpr std::array<uint8_t, RadioJammingKeyRxPacket::LEN> raw = {
        0xC5, 0x7A, 0x42, 0x30, 0x6F, 0x7A, 0x4F, 0xAD, 0x4D,
    };

    RadioJammingKeyRxPacket::Data_u frame{};
    std::memcpy(frame.bytes, raw.data(), raw.size());

    RadioJammingKeyRxPacket::ProtoData_s parsed{};
    REQUIRE(RadioJammingKeyRxPacket::validate(frame));
    RadioJammingKeyRxPacket::decompress(frame, parsed);
    REQUIRE(parsed.radarCmd == 0U);
    REQUIRE(parsed.passwordCmd ==
            RADAR_REFEREE::OPPONENT_JAMMING_KEY_VERIFY_CMD);
    REQUIRE(parsed.password1 == 'z');
    REQUIRE(parsed.password2 == 'B');
    REQUIRE(parsed.password3 == '0');
    REQUIRE(parsed.password4 == 'o');
    REQUIRE(parsed.password5 == 'z');
    REQUIRE(parsed.password6 == 'O');
}

TEST_CASE("radio jamming key packet compresses only key fact bytes",
          "[pc packet][radio]")
{
    RadioJammingKeyRxPacket::ProtoData_s command{};
    command.radarCmd = 9U;
    command.passwordCmd = RADAR_REFEREE::OWN_JAMMING_KEY_UPDATE_CMD;
    command.password1 = 'A';
    command.password2 = 'B';
    command.password3 = 'C';
    command.password4 = '1';
    command.password5 = '2';
    command.password6 = '3';

    RadioJammingKeyRxPacket::Data_u frame{};
    RadioJammingKeyRxPacket::compress(command, frame);

    RadioJammingKeyRxPacket::ProtoData_s parsed{};
    constexpr std::array<uint8_t, RadioJammingKeyRxPacket::LEN> expected = {
        0xC5, 0x41, 0x42, 0x43, 0x31, 0x32, 0x33, 0x65, 0x7A,
    };

    REQUIRE(RadioJammingKeyRxPacket::validate(frame));
    REQUIRE(std::memcmp(frame.bytes, expected.data(), expected.size()) == 0);
    RadioJammingKeyRxPacket::decompress(frame, parsed);
    REQUIRE(parsed.radarCmd == 0U);
    REQUIRE(parsed.passwordCmd ==
            RADAR_REFEREE::OPPONENT_JAMMING_KEY_VERIFY_CMD);
    REQUIRE(parsed.password1 == 'A');
    REQUIRE(parsed.password6 == '3');
}

TEST_CASE("radio jamming key stream rejects legacy command-shaped key frames",
          "[pc packet][radio]")
{
    std::array<uint8_t, 10U> legacy = {
        0xC5, RADAR_REFEREE::OPPONENT_JAMMING_KEY_VERIFY_CMD,
        'A',  'B',
        'C',  '1',
        '2',  '3',
        0x00, 0x00,
    };
    const uint16_t crc = Get_CRC16_Check_Sum(
            legacy.data(), static_cast<uint32_t>(legacy.size() - 2U),
            CRC16_INIT);
    legacy[8] = static_cast<uint8_t>(crc & 0x00FFU);
    legacy[9] = static_cast<uint8_t>((crc >> 8U) & 0x00FFU);

    COMM::PacketStreamAssembler<RadioJammingKeyRxPacket> assembler{};
    RadioJammingKeyRxPacket::Data_u parsed{};
    bool completed = false;
    bool rejected = false;
    for (const auto byte : legacy) {
        completed = assembler.push(byte, parsed);
        rejected = rejected || assembler.lastRejected();
    }

    REQUIRE_FALSE(completed);
    REQUIRE(rejected);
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

TEST_CASE("radar referee owns the radar link", "[pc packet][radar]")
{
    STATIC_REQUIRE(std::is_same_v<decltype(std::declval<RADAR_REFEREE::RadarReferee &>().radarLink),
                                  RADAR_REFEREE::RadarLink>);
}

TEST_CASE("radar referee owns the radio link", "[pc packet][radio]")
{
    STATIC_REQUIRE(std::is_same_v<decltype(std::declval<RADAR_REFEREE::RadarReferee &>().radioLink),
                                  RADAR_REFEREE::RadioLink>);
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

TEST_CASE("radar referee route maps radar coordinates to 0x0305 map data",
          "[referee][radar]")
{
    PcRxPacket::ProtoData_s radar{};
    radar.enemyHeroPositionX = 100U;
    radar.enemyHeroPositionY = 200U;
    radar.enemySentryPositionX = 700U;
    radar.enemySentryPositionY = 800U;
    radar.allyHeroPositionX = 900U;
    radar.allyHeroPositionY = 1000U;
    radar.allySentryPositionX = 1500U;
    radar.allySentryPositionY = 1600U;

    const auto map = RADAR_REFEREE::makeRadarMapRobotData(radar);

    STATIC_REQUIRE(sizeof(REFEREE::MapRobotData_s) == 48U);
    REQUIRE(map.enemyHeroPositionX == 100U);
    REQUIRE(map.enemySentryPositionY == 800U);
    REQUIRE(map.allyHeroPositionY == 1000U);
    REQUIRE(map.allySentryPositionX == 1500U);
}

TEST_CASE("stable radio positions override radar opponent coordinates",
          "[referee][radar][radio]")
{
    PcRxPacket::ProtoData_s radar{};
    radar.enemyHeroPositionX = 100U;
    radar.enemyHeroPositionY = 200U;
    radar.enemySentryPositionX = 700U;
    radar.enemySentryPositionY = 800U;
    radar.allyHeroPositionX = 900U;
    radar.allyHeroPositionY = 1000U;

    RadioInfoWaveRxPacket::ProtoData_s radio{};
    radio.validMask = RadioInfoWaveRxPacket::POSITION_VALID;
    radio.opponentHeroX = 110U;
    radio.opponentHeroY = 210U;
    radio.opponentEngineerX = 310U;
    radio.opponentEngineerY = 410U;
    radio.opponentSentryX = 710U;
    radio.opponentSentryY = 810U;

    auto map = RADAR_REFEREE::makeRadarMapRobotData(radar);
    RADAR_REFEREE::applyRadioPositionFusion(map, radio, true);

    REQUIRE(map.enemyHeroPositionX == 110U);
    REQUIRE(map.enemyHeroPositionY == 210U);
    REQUIRE(map.enemyEngineerPositionX == 310U);
    REQUIRE(map.enemyEngineerPositionY == 410U);
    REQUIRE(map.enemySentryPositionX == 710U);
    REQUIRE(map.enemySentryPositionY == 810U);
    REQUIRE(map.allyHeroPositionX == 900U);
    REQUIRE(map.allyHeroPositionY == 1000U);
}

TEST_CASE("radio positions fill radar opponent coordinate gaps",
          "[referee][radar][radio]")
{
    PcRxPacket::ProtoData_s radar{};
    radar.enemyHeroPositionX = 100U;
    radar.enemyHeroPositionY = 200U;
    radar.enemySentryPositionX = 700U;
    radar.enemySentryPositionY = 800U;
    radar.allySentryPositionX = 1500U;
    radar.allySentryPositionY = 1600U;

    RadioInfoWaveRxPacket::ProtoData_s radio{};
    radio.validMask = RadioInfoWaveRxPacket::POSITION_VALID;
    radio.opponentHeroX = 110U;
    radio.opponentHeroY = 210U;
    radio.opponentEngineerX = 310U;
    radio.opponentEngineerY = 410U;
    radio.opponentInfantry3X = 510U;
    radio.opponentInfantry3Y = 610U;
    radio.opponentInfantry4X = 520U;
    radio.opponentInfantry4Y = 620U;
    radio.opponentAerialX = 530U;
    radio.opponentAerialY = 630U;
    radio.opponentSentryX = 710U;
    radio.opponentSentryY = 810U;

    auto map = RADAR_REFEREE::makeRadarMapRobotData(radar);
    RADAR_REFEREE::applyRadioPositionFusion(map, radio, false);

    REQUIRE(map.enemyHeroPositionX == 100U);
    REQUIRE(map.enemyHeroPositionY == 200U);
    REQUIRE(map.enemyEngineerPositionX == 310U);
    REQUIRE(map.enemyEngineerPositionY == 410U);
    REQUIRE(map.enemyInfantry3PositionX == 510U);
    REQUIRE(map.enemyInfantry3PositionY == 610U);
    REQUIRE(map.enemyInfantry4PositionX == 520U);
    REQUIRE(map.enemyInfantry4PositionY == 620U);
    REQUIRE(map.enemyDronePositionX == 530U);
    REQUIRE(map.enemyDronePositionY == 630U);
    REQUIRE(map.enemySentryPositionX == 700U);
    REQUIRE(map.enemySentryPositionY == 800U);
    REQUIRE(map.allySentryPositionX == 1500U);
    REQUIRE(map.allySentryPositionY == 1600U);
}

TEST_CASE("radio info relay strips coordinates and fits a 0x0301 payload",
          "[referee][radio]")
{
    RadioInfoWaveRxPacket::ProtoData_s info{};
    info.validMask = RadioInfoWaveRxPacket::POSITION_VALID |
                     RadioInfoWaveRxPacket::HP_VALID |
                     RadioInfoWaveRxPacket::BULLET_REMAINING_VALID |
                     RadioInfoWaveRxPacket::MACRO_STATUS_VALID |
                     RadioInfoWaveRxPacket::BUFF_VALID;
    info.opponentHeroX = 123U;
    info.opponentHeroHP = 600U;
    info.opponentSentryBulletRemaining = 42U;
    info.opponentMacroStatus = 0x0000ABCDU;
    info.opponentSentryPosture = 3U;

    const auto relay = RADAR_REFEREE::makeRadioInfoRelayData(info);
    const auto interaction = RADAR_REFEREE::makeRadioInfoInteractionData(9U, 3U, relay);

    STATIC_REQUIRE(sizeof(RADAR_REFEREE::RadioInfoRelayData_s) <=
                   sizeof(REFEREE::RobotInteractionData_s::userData));
    REQUIRE((relay.validMask & RadioInfoWaveRxPacket::POSITION_VALID) == 0U);
    REQUIRE((relay.validMask & RadioInfoWaveRxPacket::HP_VALID) != 0U);
    REQUIRE(relay.opponentHeroHP == 600U);
    REQUIRE(relay.opponentSentryBulletRemaining == 42U);
    REQUIRE(relay.opponentMacroStatus == 0x0000ABCDU);
    REQUIRE(interaction.dataCmdId == RADAR_REFEREE::RADIO_INFO_RELAY_CMD_ID);
    REQUIRE(interaction.senderId == 9U);
    REQUIRE(interaction.receiverId == 3U);
}

TEST_CASE("radio relay receiver list follows the radar alliance",
          "[referee][radio]")
{
    const auto red = RADAR_REFEREE::friendlyRobotReceiversForRadar(9U);
    const auto blue = RADAR_REFEREE::friendlyRobotReceiversForRadar(109U);

    STATIC_REQUIRE(RADAR_REFEREE::FRIENDLY_ROBOT_RECEIVER_COUNT == 7U);
    REQUIRE(red[0] == 1U);
    REQUIRE(red[6] == 7U);
    REQUIRE(blue[0] == 101U);
    REQUIRE(blue[6] == 107U);
}

TEST_CASE("radar autonomous interaction targets the referee server",
          "[referee][radar][radio]")
{
    PcRxPacket::ProtoData_s radar{};
    radar.radarCmd = 2U;
    RadioJammingKeyRxPacket::ProtoData_s key{};
    key.password1 = 'A';
    key.password6 = 'F';

    const auto cmd = RADAR_REFEREE::makeOpponentJammingKeyVerifyCmd(radar, key);
    const auto interaction = RADAR_REFEREE::makeRadarAutonomousInteractionData(109U, cmd);

    REQUIRE(cmd.radarCmd == 2U);
    REQUIRE(cmd.passwordCmd == '2');
    REQUIRE(cmd.password1 == 'A');
    REQUIRE(cmd.password6 == 'F');
    REQUIRE(interaction.dataCmdId == REFEREE::RADAR_AUTONOMOUS_CMD_ID);
    REQUIRE(interaction.senderId == 109U);
    REQUIRE(interaction.receiverId == REFEREE::REFEREE_SERVER_ID);
    REQUIRE(interaction.userData[0] == 2U);
    REQUIRE(interaction.userData[1] == '2');
    STATIC_REQUIRE(RADAR_REFEREE::robotInteractionDataLen<REFEREE::RadarAutonomousCmd_s>() ==
                   offsetof(REFEREE::RobotInteractionData_s, userData) +
                           sizeof(REFEREE::RadarAutonomousCmd_s));
}

TEST_CASE("radar autonomous command only accepts monotonic plus-one changes",
          "[referee][radar]")
{
    REQUIRE(RADAR_REFEREE::isLegalRadarCmdTransition(false, 0U, 0U));
    REQUIRE(RADAR_REFEREE::isLegalRadarCmdTransition(false, 0U, 1U));
    REQUIRE_FALSE(RADAR_REFEREE::isLegalRadarCmdTransition(false, 0U, 2U));

    REQUIRE(RADAR_REFEREE::isLegalRadarCmdTransition(true, 1U, 2U));
    REQUIRE_FALSE(RADAR_REFEREE::isLegalRadarCmdTransition(true, 1U, 3U));
    REQUIRE_FALSE(RADAR_REFEREE::isLegalRadarCmdTransition(true, 2U, 1U));
}

TEST_CASE("opponent key sender emits verify command and suppresses duplicates",
          "[referee][radar][radio]")
{
    RadioJammingKeyRxPacket::ProtoData_s key{};
    key.passwordCmd = RADAR_REFEREE::OPPONENT_JAMMING_KEY_VERIFY_CMD;
    key.password1 = 'A';
    key.password2 = 'B';
    key.password3 = 'C';
    key.password4 = '1';
    key.password5 = '2';
    key.password6 = '3';

    RADAR_REFEREE::OpponentJammingKeyThrottle throttle{};
    REQUIRE_FALSE(throttle.verificationCooldownActive(5000U));

    REQUIRE(throttle.nextVerificationCmd(key, 1000U) ==
            RADAR_REFEREE::OPPONENT_JAMMING_KEY_VERIFY_CMD);
    throttle.rememberVerified(key, 1000U);

    REQUIRE(throttle.verificationCooldownActive(5000U));
    REQUIRE(throttle.nextVerificationCmd(key, 5000U) == 0U);

    REQUIRE(throttle.nextVerificationCmd(key, 11001U) ==
            RADAR_REFEREE::OPPONENT_JAMMING_KEY_VERIFY_CMD);
}

TEST_CASE("opponent key duplicate check compares only key bytes",
          "[referee][radar][radio]")
{
    RadioJammingKeyRxPacket::ProtoData_s key{};
    key.passwordCmd = RADAR_REFEREE::OPPONENT_JAMMING_KEY_VERIFY_CMD;
    key.password1 = 'A';
    key.password2 = 'B';
    key.password3 = 'C';
    key.password4 = '1';
    key.password5 = '2';
    key.password6 = '3';

    RADAR_REFEREE::OpponentJammingKeyThrottle throttle{};
    auto verified = key;
    throttle.rememberVerified(verified, 1000U);

    REQUIRE(throttle.nextVerificationCmd(key, 5000U) == 0U);
}

TEST_CASE("radar autonomous command carries jamming key only for fresh key updates",
          "[referee][radar][radio]")
{
    PcRxPacket::ProtoData_s radar{};
    radar.radarCmd = 1U;
    RadioJammingKeyRxPacket::ProtoData_s key{};
    key.passwordCmd = RADAR_REFEREE::OWN_JAMMING_KEY_UPDATE_CMD;
    key.password1 = 'A';
    key.password6 = 'F';

    const auto withKey = RADAR_REFEREE::makeOpponentJammingKeyVerifyCmd(radar, key);
    const auto withoutKey = RADAR_REFEREE::makeRadarAutonomousCmd(radar, key, false);
    const auto ownKey = RADAR_REFEREE::makeRadarAutonomousCmd(radar, key, true);

    REQUIRE(withKey.radarCmd == 1U);
    REQUIRE(withKey.passwordCmd == '2');
    REQUIRE(withKey.password1 == 'A');
    REQUIRE(withKey.password6 == 'F');

    REQUIRE(withoutKey.radarCmd == 1U);
    REQUIRE(withoutKey.passwordCmd == 0U);
    REQUIRE(withoutKey.password1 == 0U);
    REQUIRE(withoutKey.password6 == 0U);

    REQUIRE(ownKey.radarCmd == 1U);
    REQUIRE(ownKey.passwordCmd == '1');
    REQUIRE(ownKey.password1 == 'A');
    REQUIRE(ownKey.password6 == 'F');
}

TEST_CASE("radar autonomous key-only frames preserve the last legal radar command",
          "[referee][radar][radio]")
{
    REQUIRE(RADAR_REFEREE::radarCmdForAutonomousFrame(
            true, true, true, 3U, 2U) == 3U);
    REQUIRE(RADAR_REFEREE::radarCmdForAutonomousFrame(
            true, false, true, 3U, 2U) == 2U);
    REQUIRE(RADAR_REFEREE::radarCmdForAutonomousFrame(
            false, false, true, 0U, 2U) == 2U);
    REQUIRE(RADAR_REFEREE::radarCmdForAutonomousFrame(
            false, false, false, 0U, 0U) == 0U);
}

TEST_CASE("radar autonomous cracked key requires six ASCII alnum bytes",
          "[referee][radar][radio]")
{
    RadioJammingKeyRxPacket::ProtoData_s key{};
    key.passwordCmd = RADAR_REFEREE::OPPONENT_JAMMING_KEY_VERIFY_CMD;
    key.password1 = 'A';
    key.password2 = 'b';
    key.password3 = '9';
    key.password4 = '0';
    key.password5 = 'Z';
    key.password6 = 'x';

    REQUIRE(RADAR_REFEREE::isValidOpponentJammingKey(key));
    REQUIRE(RADAR_REFEREE::isValidRadarAutonomousPasswordCommand(key));

    key.passwordCmd = RADAR_REFEREE::OWN_JAMMING_KEY_UPDATE_CMD;
    REQUIRE_FALSE(RADAR_REFEREE::isValidOpponentJammingKey(key));
    REQUIRE(RADAR_REFEREE::isValidOwnJammingKeyUpdate(key));
    REQUIRE(RADAR_REFEREE::isValidRadarAutonomousPasswordCommand(key));

    key.passwordCmd = RADAR_REFEREE::OPPONENT_JAMMING_KEY_VERIFY_CMD;
    key.password4 = '-';
    REQUIRE_FALSE(RADAR_REFEREE::isValidOpponentJammingKey(key));

    key.password4 = 0U;
    REQUIRE_FALSE(RADAR_REFEREE::isValidOpponentJammingKey(key));
}

TEST_CASE("radar autonomous own key update uses command 1 and six ASCII alnum bytes",
          "[referee][radar]")
{
    PcRxPacket::ProtoData_s radar{};
    radar.radarCmd = 2U;
    constexpr std::array<uint8_t, RADAR_REFEREE::OWN_JAMMING_KEY_LEN> key = {
        'A', 'b', '9', '0', 'Z', 'x',
    };

    const auto cmd = RADAR_REFEREE::makeOwnJammingKeyUpdateCmd(radar, key);

    REQUIRE(cmd.radarCmd == 2U);
    REQUIRE(cmd.passwordCmd == '1');
    REQUIRE(cmd.password1 == 'A');
    REQUIRE(cmd.password2 == 'b');
    REQUIRE(cmd.password3 == '9');
    REQUIRE(cmd.password4 == '0');
    REQUIRE(cmd.password5 == 'Z');
    REQUIRE(cmd.password6 == 'x');

    REQUIRE(RADAR_REFEREE::isAsciiAlnum(cmd.password1));
    REQUIRE(RADAR_REFEREE::isAsciiAlnum(cmd.password2));
    REQUIRE(RADAR_REFEREE::isAsciiAlnum(cmd.password3));
    REQUIRE(RADAR_REFEREE::isAsciiAlnum(cmd.password4));
    REQUIRE(RADAR_REFEREE::isAsciiAlnum(cmd.password5));
    REQUIRE(RADAR_REFEREE::isAsciiAlnum(cmd.password6));
}

TEST_CASE("radar autonomous generated own keys are six ASCII alnum bytes",
          "[referee][radar]")
{
    constexpr auto key = RADAR_REFEREE::makeOwnJammingKeyFromSeed(0x12345678U);

    STATIC_REQUIRE(key.size() == RADAR_REFEREE::OWN_JAMMING_KEY_LEN);
    for (const auto byte : key) {
        REQUIRE(RADAR_REFEREE::isAsciiAlnum(byte));
    }
}

TEST_CASE("radar autonomous own key update follows 0x020E allow flag and level",
          "[referee][radar]")
{
    constexpr uint8_t level1 = static_cast<uint8_t>(1U << 3U);
    constexpr uint8_t level2 = static_cast<uint8_t>(2U << 3U);
    constexpr uint8_t canUpdate = static_cast<uint8_t>(1U << 5U);

    REQUIRE_FALSE(RADAR_REFEREE::shouldSendOwnJammingKeyUpdate(
            false, 0U, level1));
    REQUIRE(RADAR_REFEREE::shouldSendOwnJammingKeyUpdate(
            false, 0U, static_cast<uint8_t>(level1 | canUpdate)));
    REQUIRE_FALSE(RADAR_REFEREE::shouldSendOwnJammingKeyUpdate(
            true, 1U, static_cast<uint8_t>(level1 | canUpdate)));
    REQUIRE(RADAR_REFEREE::shouldSendOwnJammingKeyUpdate(
            true, 1U, static_cast<uint8_t>(level2 | canUpdate)));
    REQUIRE_FALSE(RADAR_REFEREE::shouldSendOwnJammingKeyUpdate(
            true, 1U, level2));
}

TEST_CASE("referee transmitter frame sequence increments and wraps",
          "[referee]")
{
    STATIC_REQUIRE(REFEREE::nextFrameSeq(0x00U) == 0x01U);
    STATIC_REQUIRE(REFEREE::nextFrameSeq(0x7FU) == 0x80U);
    STATIC_REQUIRE(REFEREE::nextFrameSeq(0xFFU) == 0x00U);
}

TEST_CASE("referee helpers validate complete raw A5 frames", "[referee]")
{
    constexpr std::array<uint8_t, 23U> frame = {
        0xA5, 0x0E, 0x00, 0x00, 0x37, 0x01, 0x03, 0x21,
        0x01, 0x09, 0x00, 0x80, 0x80, 0x00, 0x02, 0x41,
        0x42, 0x43, 0x31, 0x32, 0x33, 0x94, 0x5D,
    };

    REQUIRE(REFEREE::validateRawFrame(frame.data(), frame.size()));
    REQUIRE(REFEREE::rawFrameCmdId(frame.data(), frame.size()) ==
            static_cast<uint16_t>(REFEREE::CmdId_e::ROBOT_INTERACTION_DATA));
    REQUIRE(REFEREE::rawFrameDataLen(frame.data(), frame.size()) == 14U);

    auto corrupted = frame;
    corrupted[8] ^= 0x01U;
    REQUIRE_FALSE(REFEREE::validateRawFrame(corrupted.data(),
                                            corrupted.size()));
}

TEST_CASE("referee raw stream assembler accepts an official frame split across bytes",
          "[referee][radar]")
{
    constexpr std::array<uint8_t, 23U> frame = {
        0xA5, 0x0E, 0x00, 0x00, 0x37, 0x01, 0x03, 0x21,
        0x01, 0x09, 0x00, 0x80, 0x80, 0x00, 0x02, 0x41,
        0x42, 0x43, 0x31, 0x32, 0x33, 0x94, 0x5D,
    };

    RADAR_REFEREE::RefereeRawFrameStreamAssembler assembler{};
    RADAR_REFEREE::RefereeRawFrame_s parsed{};
    bool completed = false;
    for (const auto byte : frame) {
        completed = assembler.push(byte, parsed);
    }

    REQUIRE(completed);
    REQUIRE(parsed.len == frame.size());
    REQUIRE(std::memcmp(parsed.bytes.data(), frame.data(), frame.size()) == 0);
}

TEST_CASE("referee status packet reports accepted rejected and UART health",
          "[pc packet][radio]")
{
    RefereeStatusTxPacket::ProtoData_s status{};
    status.protocolVersion = RefereeStatusTxPacket::PROTOCOL_VERSION;
    status.seq = 9U;
    status.refereeSerialConnected = 1U;
    status.acceptedCount = 10U;
    status.rejectedCount = 2U;
    status.lastPacketType = REFEREE::SOF;
    status.lastCmdId =
            static_cast<uint16_t>(REFEREE::CmdId_e::ROBOT_INTERACTION_DATA);
    status.lastError = static_cast<uint8_t>(
            RADAR_REFEREE::RefereeTxError_e::RATE_LIMITED);
    status.queueDepth = 1U;
    status.txCount = 8U;
    status.dropCount = 1U;
    status.serialWriteErrorCount = 3U;
    status.rateLimitedCount = 4U;
    status.lastTxLatencyMs = 12U;

    RefereeStatusTxPacket::Data_u frame{};
    RefereeStatusTxPacket::compress(status, frame);

    RefereeStatusTxPacket::ProtoData_s parsed{};
    REQUIRE(RefereeStatusTxPacket::validate(frame));
    RefereeStatusTxPacket::decompress(frame, parsed);
    REQUIRE(parsed.protocolVersion ==
            RefereeStatusTxPacket::PROTOCOL_VERSION);
    REQUIRE(parsed.seq == 9U);
    REQUIRE(parsed.acceptedCount == 10U);
    REQUIRE(parsed.rejectedCount == 2U);
    REQUIRE(parsed.lastPacketType == REFEREE::SOF);
    REQUIRE(parsed.lastCmdId == status.lastCmdId);
    REQUIRE(parsed.lastError == status.lastError);
    REQUIRE(parsed.queueDepth == 1U);
    REQUIRE(parsed.txCount == 8U);
    REQUIRE(parsed.dropCount == 1U);
    REQUIRE(parsed.serialWriteErrorCount == 3U);
    REQUIRE(parsed.rateLimitedCount == 4U);
    REQUIRE(parsed.lastTxLatencyMs == 12U);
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
    tx.operatorRequest = 2U;

    RadarTxPacket::Data_u frame{};
    RadarTxPacket::compress(tx, frame);

    RadarTxPacket::ProtoData_s parsed{};
    REQUIRE(RadarTxPacket::validate(frame));
    RadarTxPacket::decompress(frame, parsed);
    REQUIRE(parsed.stageRemainTime == 90);
    REQUIRE(parsed.ally1RobotHP == 100);
    REQUIRE(parsed.doubleVulnerabilityActive == 1U);
    REQUIRE(parsed.operatorRequest == 2U);
}

TEST_CASE("pc rx stream assembler accepts a packet split across USB chunks", "[pc packet]")
{
    PcRxPacket::ProtoData_s command{};
    command.radarCmd = 1U;
    command.enemyHeroPositionX = 123U;

    PcRxPacket::Data_u frame{};
    PcRxPacket::compress(command, frame);

    COMM::PacketStreamAssembler<PcRxPacket> assembler{};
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

TEST_CASE("radar referee debug namespace exposes packet snapshots", "[debug]")
{
    STATIC_REQUIRE(std::is_same_v<decltype(RADAR_REFEREE::DebugData::radarRx),
                                  PcRxPacket::ProtoData_s>);
    STATIC_REQUIRE(std::is_same_v<decltype(RADAR_REFEREE::DebugData::radarTx),
                                  PcTxPacket::ProtoData_s>);
    STATIC_REQUIRE(std::is_same_v<decltype(RADAR_REFEREE::DebugData::radioModeTx),
                                  RadioModeTxPacket::ProtoData_s>);
}

TEST_CASE("radar referee debug namespace exposes USB raw receive diagnostics",
          "[debug][radar]")
{
    STATIC_REQUIRE(RADAR_REFEREE::USB_RAW_DEBUG_BYTES == 128U);
    STATIC_REQUIRE(std::is_same_v<decltype(RADAR_REFEREE::DebugData::usbRxRaw),
                                  RADAR_REFEREE::UsbRxRawDebug_s>);

    RADAR_REFEREE::UsbRxRawDebug_s debug{};
    REQUIRE(debug.lastBytes.size() == RADAR_REFEREE::USB_RAW_DEBUG_BYTES);
    REQUIRE(debug.lastRadarFrame.size() == PcRxPacket::LEN);
    REQUIRE(debug.lastRadioJammingKeyFrame.size() == RadioJammingKeyRxPacket::LEN);
    REQUIRE(debug.lastRadioInfoWaveFrame.size() == RadioInfoWaveRxPacket::LEN);
    REQUIRE(debug.callbackCount == 0U);
    REQUIRE(debug.radarFrameCount == 0U);
    REQUIRE(debug.radarRejectCount == 0U);
}

TEST_CASE("referee debug namespace exposes UART10 TX and RX raw diagnostics",
          "[debug][referee]")
{
    STATIC_REQUIRE(REFEREE::UART10_DEBUG_BYTES >=
                   REFEREE::REFEREE_TX_BUFFER_LEN);
    STATIC_REQUIRE(std::is_same_v<decltype(REFEREE::DebugData::uart10),
                                  REFEREE::Uart10Debug_s>);

    REFEREE::Uart10Debug_s debug{};
    REQUIRE(debug.lastTxFrame.size() == REFEREE::UART10_DEBUG_BYTES);
    REQUIRE(debug.lastRxFrame.size() == REFEREE::UART10_DEBUG_BYTES);
    REQUIRE(debug.txAttemptCount == 0U);
    REQUIRE(debug.txSuccessCount == 0U);
    REQUIRE(debug.rxFrameCount == 0U);
    REQUIRE(debug.rxCrcFailCount == 0U);
    REQUIRE(debug.rxSnapshotCount == 0U);
    REQUIRE(debug.rxSnapshotDropCount == 0U);
    REQUIRE(debug.rxPendingCount == 0U);
    REQUIRE(debug.rxRestartDmaFailCount == 0U);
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

TEST_CASE("vision data can promote a stopped gimbal into auto without rc", "[gimbal]")
{
    STATIC_REQUIRE(GIMBAL::resolveVisionPromotedState(
                           GIMBAL::FSMState_e::STOP, true, 0U, 1U) ==
                   GIMBAL::FSMState_e::AUTO);
    STATIC_REQUIRE(GIMBAL::resolveVisionPromotedState(
                           GIMBAL::FSMState_e::STOP, false, 0U, 1U) ==
                   GIMBAL::FSMState_e::STOP);
    STATIC_REQUIRE(GIMBAL::resolveVisionPromotedState(
                           GIMBAL::FSMState_e::STOP, true, 0U, 0U) ==
                   GIMBAL::FSMState_e::STOP);
    STATIC_REQUIRE(GIMBAL::resolveVisionPromotedState(
                           GIMBAL::FSMState_e::AUTO, false, 0U, 1U) ==
                   GIMBAL::FSMState_e::STOP);
    STATIC_REQUIRE(GIMBAL::resolveVisionPromotedState(
                           GIMBAL::FSMState_e::RUN, true, 0U, 1U) ==
                   GIMBAL::FSMState_e::AUTO);
}

TEST_CASE("vision target command rejects non-finite upper-computer angles",
          "[gimbal][safety]")
{
    const auto valid = GIMBAL::resolveVisionTargetCommand(
            -10.0f, 1.0f, GIMBAL::YAW_LIMIT_RIGHT_RAD,
            GIMBAL::YAW_LIMIT_LEFT_RAD, GIMBAL::PITCH_LIMIT_MIN_RAD,
            GIMBAL::PITCH_LIMIT_MAX_RAD);
    REQUIRE(valid.accepted);
    REQUIRE_FALSE(valid.rejected);
    REQUIRE(valid.reasonFlags == GIMBAL::VISION_TARGET_REASON_NONE);

    const auto nanYaw = GIMBAL::resolveVisionTargetCommand(
            std::numeric_limits<float>::quiet_NaN(), 0.0f,
            GIMBAL::YAW_LIMIT_RIGHT_RAD, GIMBAL::YAW_LIMIT_LEFT_RAD,
            GIMBAL::PITCH_LIMIT_MIN_RAD, GIMBAL::PITCH_LIMIT_MAX_RAD);
    REQUIRE_FALSE(nanYaw.accepted);
    REQUIRE(nanYaw.rejected);
    REQUIRE((nanYaw.reasonFlags & GIMBAL::VISION_TARGET_REASON_NON_FINITE) != 0U);

    const auto infPitch = GIMBAL::resolveVisionTargetCommand(
            0.0f, std::numeric_limits<float>::infinity(),
            GIMBAL::YAW_LIMIT_RIGHT_RAD, GIMBAL::YAW_LIMIT_LEFT_RAD,
            GIMBAL::PITCH_LIMIT_MIN_RAD, GIMBAL::PITCH_LIMIT_MAX_RAD);
    REQUIRE_FALSE(infPitch.accepted);
    REQUIRE((infPitch.reasonFlags & GIMBAL::VISION_TARGET_REASON_NON_FINITE) != 0U);
}

TEST_CASE("vision target command clamps finite angles to software limits",
          "[gimbal][safety]")
{
    const auto limited = GIMBAL::resolveVisionTargetCommand(
            -90.0f, 90.0f, GIMBAL::YAW_LIMIT_RIGHT_RAD,
            GIMBAL::YAW_LIMIT_LEFT_RAD, GIMBAL::PITCH_LIMIT_MIN_RAD,
            GIMBAL::PITCH_LIMIT_MAX_RAD);

    REQUIRE(limited.accepted);
    REQUIRE_FALSE(limited.rejected);
    REQUIRE(limited.clamped);
    REQUIRE((limited.reasonFlags & GIMBAL::VISION_TARGET_REASON_CLAMPED) != 0U);
    REQUIRE_THAT(limited.yawRad,
                 Catch::Matchers::WithinAbs(GIMBAL::YAW_LIMIT_RIGHT_RAD, 1.0e-5f));
    REQUIRE_THAT(limited.pitchRad,
                 Catch::Matchers::WithinAbs(GIMBAL::PITCH_LIMIT_MAX_RAD, 1.0e-5f));
}

TEST_CASE("axis target clamp keeps yaw within software limits", "[gimbal]")
{
    REQUIRE_THAT(GIMBAL::clampAxisTarget(3.13f, GIMBAL::YAW_LIMIT_RIGHT_RAD,
                                         GIMBAL::YAW_LIMIT_LEFT_RAD),
                 Catch::Matchers::WithinAbs(GIMBAL::YAW_LIMIT_LEFT_RAD, 1.0e-5f));
    REQUIRE_THAT(GIMBAL::clampAxisTarget(-3.13f, GIMBAL::YAW_LIMIT_RIGHT_RAD,
                                         GIMBAL::YAW_LIMIT_LEFT_RAD),
                 Catch::Matchers::WithinAbs(GIMBAL::YAW_LIMIT_RIGHT_RAD, 1.0e-5f));
}

TEST_CASE("rc knobs map raw ET08A endpoints to gimbal software limits", "[gimbal][rc]")
{
    constexpr uint16_t rawMin = 353U;
    constexpr uint16_t rawMid = 1024U;
    constexpr uint16_t rawMax = 1694U;

    REQUIRE_THAT(GIMBAL::mapRcKnobToTarget(rawMin, rawMin, rawMax,
                                           GIMBAL::YAW_LIMIT_RIGHT_RAD,
                                           GIMBAL::YAW_LIMIT_LEFT_RAD),
                 Catch::Matchers::WithinAbs(GIMBAL::YAW_LIMIT_RIGHT_RAD, 1.0e-5f));
    REQUIRE_THAT(GIMBAL::mapRcKnobToTarget(rawMax, rawMin, rawMax,
                                           GIMBAL::YAW_LIMIT_RIGHT_RAD,
                                           GIMBAL::YAW_LIMIT_LEFT_RAD),
                 Catch::Matchers::WithinAbs(GIMBAL::YAW_LIMIT_LEFT_RAD, 1.0e-5f));
    REQUIRE_THAT(GIMBAL::mapRcKnobToTarget(rawMid, rawMin, rawMax,
                                           GIMBAL::PITCH_LIMIT_MIN_RAD,
                                           GIMBAL::PITCH_LIMIT_MAX_RAD),
                 Catch::Matchers::WithinAbs(0.0f, 5.0e-5f));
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

TEST_CASE("maita active angle reply policy retries and expires stale feedback",
          "[motor][maita]")
{
    using PINYMOTOR::MTMOTOR::MTMotor;

    REQUIRE_FALSE(MTMotor::activeAngleReplyRefreshDue(499U, 0U, 500U));
    REQUIRE(MTMotor::activeAngleReplyRefreshDue(500U, 0U, 500U));
    REQUIRE(MTMotor::activeAngleReplyRefreshDue(100U, 0xFFFF'FFF0U, 100U));

    REQUIRE_FALSE(MTMotor::multiTurnAngleFeedbackExpired(799U, 600U, 200U));
    REQUIRE(MTMotor::multiTurnAngleFeedbackExpired(800U, 600U, 200U));
    REQUIRE(MTMotor::multiTurnAngleFeedbackExpired(100U, 0xFFFF'FFF0U, 100U));
}
