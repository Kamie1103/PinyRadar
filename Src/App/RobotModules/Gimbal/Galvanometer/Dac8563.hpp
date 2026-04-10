#pragma once

#include "Soc.hpp"
#include HAL_INCLUDE
#include "Singleton.hpp"

class DAC8563 : public Singleton<DAC8563> {
public:
  // 命令定义 (DB21-DB19)
  enum COMMAND : uint8_t {
    WRITE_INPUT_REG = 0x00,
    UPDATE_DAC_REG = 0x01,
    WRITE_INPUT_UPDATE_ALL = 0x02,
    WRITE_INPUT_UPDATE_N = 0x03,
    POWER_UP_DOWN = 0x04,
    SOFTWARE_RESET = 0x05,
    SET_LDAC_REG = 0x06,
    ENABLE_DISABLE_REF = 0x07
  };

  // 通道地址 (DB18-DB16)
  enum CHANNEL : uint8_t {
    CHANNEL_A = 0x00,
    CHANNEL_B = 0x01,
    GAIN_REG = 0x02,
    CHANNEL_ALL = 0x07
  };

  // 核心操作
  void init(SPI_HandleTypeDef *_hspi, GPIO_TypeDef *_syncPort,
            uint16_t _syncPin, float _vref = 5.0f);
  void task();
  void reset();
  void setInternalRef(bool _enable);

  // 设置电压
  void writeRaw(CHANNEL _chan, uint16_t _value);
  void setVoltage(CHANNEL _chan, float _voltage);

private:
  static constexpr uint8_t CMD_MASK = 0x07u;
  static constexpr uint8_t ADDR_MASK = 0x07u;
  static constexpr float DAC_MAX_CODE = 65535.0f;
  static constexpr uint16_t SPI_TIMEOUT = 0xFFFFu;

  DAC8563();

  SPI_HandleTypeDef *_hspi = nullptr;
  GPIO_TypeDef *_syncPort = nullptr;
  uint16_t _syncPin = 0u;
  float _vref = 5.0f;

  bool _hasShadowState = false;
  bool _shadowRefEnable = false;
  float _shadowTargetA = 0.0f;
  float _shadowTargetB = 0.0f;

  friend class Singleton<DAC8563>;

  void transmit24Bit(COMMAND _cmd, uint8_t _addr, uint16_t _data);
  void select();
  void deselect();
};

/**
 * @brief DAC8563 global shared data
 * @note Current SPI is TX-only, feedback fields are software shadow values.
 */
struct DAC8563Data_s {
  struct Command_s {
    float targetVoltageA = 0.0f;
    float targetVoltageB = 0.0f;
    uint16_t targetRawA = 0u;
    uint16_t targetRawB = 0u;
    bool internalRefEnable = false;
  } cmd;

  struct Feedback_s {
    float outputVoltageA = 0.0f;
    float outputVoltageB = 0.0f;
    uint16_t outputRawA = 0u;
    uint16_t outputRawB = 0u;
    bool initialized = false;
    bool txReady = false;
    bool internalRefEnable = false;
    uint8_t lastCmd = 0u;
    uint8_t lastAddr = 0u;
    uint16_t lastData = 0u;
    uint32_t txCount = 0u;
    uint32_t lastTick = 0u;
  } fb;
};

extern DAC8563Data_s g_dac8563Data;
