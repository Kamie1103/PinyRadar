// Copyright (c) 2022 ChenJun
// Licensed under the Apache-2.0 License.

#ifndef RM_SERIAL_DRIVER__PACKET_HPP_
#define RM_SERIAL_DRIVER__PACKET_HPP_

#include <algorithm>
#include <cstdint>
#include <vector>

namespace rm_serial_driver
{
struct ReceivePacket
{
  uint8_t header = 0xA5;
  int stage_remain_time;              // 当前阶段剩余时间，单位：秒
  int ally_1_robot_HP;                // 己方 1 号英雄机器人血量
  int ally_2_robot_HP;                // 己方 2 号工程机器人血量
  int ally_3_robot_HP;                // 己方 3 号步兵机器人血量
  int ally_4_robot_HP;                // 己方 4 号步兵机器人血量
  int ally_7_robot_HP;                // 己方 7 号哨兵机器人血量
  int ally_outpost_HP;                // 己方前哨站血量
  int ally_base_HP;                   // 己方基地血量
  int  dart_remaining_time;           // 己方飞镖发射剩余时间，单位：秒
  bool dart_is_attack_target;         // 己方飞镖是否击中任意目标
  bool opponent_hero_is_marked;       // 对方英雄机器人是否被标记（1:标记进度>=100）
  bool opponent_engineer_is_marked;   // 对方工程机器人是否被标记
  bool opponent_infantry_3_is_marked; // 对方 3 号步兵机器人是否被标记
  bool opponent_infantry_4_is_marked; // 对方 4 号步兵机器人是否被标记
  bool opponent_sentry_is_marked;     // 对方哨兵机器人是否被标记
  int  double_vulnerability_chance;   // 雷达拥有触发双倍易伤的机会，开局0，至多为2
  bool double_vulnerability_active;   // 对方是否正在被触发双倍易伤
  uint16_t checksum = 0;
} __attribute__((packed));

struct SendPacket
{
  uint8_t header = 0x5A;
  bool  radar_cmd;                      // 雷达是否触发双倍易伤命令
  int opponent_hero_position_x;         // 对方英雄机器人位置 X 坐标，单位：cm
  int opponent_hero_position_y;         // 对方英雄机器人位置 Y 坐标，单位：cm
  int opponent_engineer_position_x;     // 对方工程机器人位置 X 坐标，单位：cm
  int opponent_engineer_position_y;     // 对方工程机器人位置 Y 坐标，单位：cm
  int opponent_infantry_3_position_x;   // 对方步兵机器人位置 X 坐标，单位：cm
  int opponent_infantry_3_position_y;   // 对方步兵机器人位置 Y 坐标，单位：cm
  int opponent_infantry_4_position_x;   // 对方步兵机器人位置 X 坐标，单位：cm
  int opponent_infantry_4_position_y;   // 对方步兵机器人位置 Y 坐标，单位：cm
  int opponent_aerial_position_x;       // 对方空中机器人位置 X 坐标，单位：cm
  int opponent_aerial_position_y;       // 对方空中机器人位置 Y 坐标，单位：cm
  int opponent_sentry_position_x;       // 对方哨兵机器人位置 X 坐标，单位：cm
  int opponent_sentry_position_y;       // 对方哨兵机器人位置 Y 坐标，单位：cm
  int ally_hero_position_x;             // 己方英雄机器人位置 X 坐标，单位：cm
  int ally_hero_position_y;             // 己方英雄机器人位置 Y 坐标，单位：cm
  int ally_engineer_position_x;         // 己方工程机器人位置 X 坐标，单位：cm
  int ally_engineer_position_y;         // 己方工程机器人位置 Y 坐标，单位：cm
  int ally_infantry_3_position_x;       // 己方步兵机器人位置 X 坐标，单位：cm
  int ally_infantry_3_position_y;       // 己方步兵机器人位置 Y 坐标，单位：cm
  int ally_infantry_4_position_x;       // 己方步兵机器人位置 X 坐标，单位：cm
  int ally_infantry_4_position_y;       // 己方步兵机器人位置 Y 坐标，单位：cm
  int ally_aerial_position_x;           // 己方空中机器人位置 X 坐标，单位：cm
  int ally_aerial_position_y;           // 己方空中机器人位置 Y 坐标，单位：cm
  int ally_sentry_position_x;           // 己方哨兵机器人位置 X 坐标，单位：cm
  int ally_sentry_position_y;           // 己方哨兵机器人位置 Y 坐标，单位：cm
  uint16_t checksum = 0;
} __attribute__((packed));

inline ReceivePacket fromVector(const std::vector<uint8_t> & data)
{
  ReceivePacket packet;
  std::copy(data.begin(), data.end(), reinterpret_cast<uint8_t *>(&packet));
  return packet;
}

inline std::vector<uint8_t> toVector(const SendPacket & data)
{
  std::vector<uint8_t> packet(sizeof(SendPacket));
  std::copy(
    reinterpret_cast<const uint8_t *>(&data),
    reinterpret_cast<const uint8_t *>(&data) + sizeof(SendPacket), packet.begin());
  return packet;
}

}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__PACKET_HPP_
