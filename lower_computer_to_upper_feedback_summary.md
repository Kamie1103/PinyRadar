# 下位机和上位机雷达/裁判链路说明

本文对照 `lower_computer_to_upper_feedback_requirements.md` 和 `lower_computer_ros2_tx_topic.md`，说明当前固件已经支持的上下行包、字段含义和保护规则。

## 当前结论

固件已经补齐比赛联调需要的主链路：

| 方向 | 包/帧 | 状态 | 作用 |
| :--- | :--- | :--- | :--- |
| 下位机 -> 上位机 | `0x5B` | 已实现 | 从裁判系统填充比赛时间、己方血量、飞镖、雷达标记、双倍易伤状态 |
| 下位机 -> 上位机 | `0x5C` | 已实现 | 兼容模式包，发送 `team / jam_level / robot_id / radar_info` |
| 下位机 -> 上位机 | `0x5D` | 已实现 | 扩展配置包，带 `valid_mask / seq / game_status`，避免启动默认值误覆盖 |
| 下位机 -> 上位机 | `0x5E` | 已实现 | 裁判串口写入状态/ACK 统计 |
| 上位机 -> 下位机 | `0xB5` | 已实现 | 雷达坐标和 `radar_cmd`，用于 `0x0305` 和 `0x0301/0x0121` |
| 上位机 -> 下位机 | `0xC5` | 已实现 | 旧版破解密钥包，校验 `password_cmd=2` 和 6 位 ASCII 字母/数字 |
| 上位机 -> 下位机 | `0xC6` | 已实现 | 新版雷达命令扩展包，携带 `radar_cmd + password_cmd + key` |
| 上位机 -> 下位机 | `0xD5` | 已实现 | 无线信息波聚合包，非坐标数据通过 `0x0301` 转发给友方机器人 |
| 上位机 -> 下位机 -> 裁判系统 | 官方 `0xA5` | 已实现 | 校验完整官方帧 CRC 后原样写 UART10，不改 `seq/cmd_id/payload/CRC` |

## 启动保护

`0x5C` 仍然只在 `robot_id` 为有效雷达 ID 时发送：红雷达 `9`，蓝雷达 `109`。裁判系统尚未给到有效 ID 时，`0x5C` 默认包不会发给上位机。

`0x5D` 会通过 `valid_mask` 标明字段是否可信。启动初期如果尚未收到对应裁判系统帧，字段值即使是默认 `0`，对应 bit 也不会置位，上位机不应使用这些字段覆盖缓存。

`0x5D valid_mask`：

| bit | mask | 字段 |
| :--- | :--- | :--- |
| 0 | `0x0001` | `robot_id` |
| 1 | `0x0002` | `team` |
| 2 | `0x0004` | `jam_level` |
| 3 | `0x0008` | `radar_info` |
| 4 | `0x0010` | `game_type / game_progress / stage_remain_time` |

## 新增包格式

### `0x5D` 扩展配置包

总长 16 bytes，CRC16 覆盖 `packet_id + payload`。

| 偏移 | 字段 | 类型 |
| :--- | :--- | :--- |
| 0 | `packet_id = 0x5D` | `uint8` |
| 1 | `protocol_version = 1` | `uint8` |
| 2 | `valid_mask` | `uint16_le` |
| 4 | `seq` | `uint16_le` |
| 6 | `team` | `uint8` |
| 7 | `jam_level` | `uint8` |
| 8 | `robot_id` | `uint8` |
| 9 | `radar_info` | `uint8` |
| 10 | `game_type` | `uint8` |
| 11 | `game_progress` | `uint8` |
| 12 | `stage_remain_time` | `uint16_le` |
| 14 | `crc16_le` | `uint16_le` |

### `0x5E` 裁判串口状态包

总长 38 bytes，包含 `accepted_count / rejected_count / last_packet_type / last_cmd_id / last_error / tx_count / drop_count / serial_write_error_count / rate_limited_count / last_tx_latency_ms`。

`last_error` 当前枚举：

| 值 | 含义 |
| :--- | :--- |
| 0 | 无错误 |
| 1 | 裁判系统对象未初始化 |
| 2 | 官方帧非法 |
| 3 | 帧过长 |
| 4 | 限频 |
| 5 | UART 忙或 DMA 写入失败 |
| 6 | 10 秒内重复提交同一破解密钥 |
| 7 | 本地包语义非法 |

### `0xC6` 雷达命令扩展包

总长 12 bytes。`protocol_version` 固定为 `1`。`password_cmd=0` 表示只携带 `radar_cmd`，此时 6 字节 key 必须全 0；`password_cmd=2` 表示验证破解出的对方密钥，6 字节 key 必须全是 ASCII 字母或数字。

## 裁判系统发送规则

- `0x0305` 雷达小地图坐标：5 Hz 上限。
- `0x0301/0x0121` 雷达自主决策：模块内按 30 Hz 总上限和 10 ms UART 发送保护控制。
- `radar_cmd` 本地强制检查单调 `+1`，非法跳变不会发送。
- `password_cmd=1` 的己方密钥由下位机在 `0x020E` 允许修改密钥且加密等级提升时随机生成 6 位 ASCII 字母/数字。
- `password_cmd=2` 的对方破解密钥会做 10 秒同 key 去重，避免重复触发无效验证。
- 官方 `0xA5` 透传帧只在 CRC8/CRC16 全部通过、长度不超过当前 UART TX buffer 时写入裁判系统串口。
