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

  // 调试输出模式
  enum DEBUG_MODE : uint8_t {
    DEBUG_MODE_DISABLED = 0x00,
    DEBUG_MODE_FIXED = 0x01,
    DEBUG_MODE_SINE = 0x02,
    DEBUG_MODE_LINEAR = 0x03,
    DEBUG_MODE_TRIANGLE = 0x04,
    DEBUG_MODE_SQUARE = 0x05
  };

  // 核心操作
  // 默认使用稳定版软件 bit-bang；需要时可切换为硬件 SPI。
  void init(SPI_HandleTypeDef *_hspi, GPIO_TypeDef *_syncPort,
            uint16_t _syncPin, float _vref = 5.0f);
  void task();
  void reset();
  void setInternalRef(bool _enable);

  // 设置电压
  void writeRaw(CHANNEL _chan, uint16_t _value);
  void setVoltage(CHANNEL _chan, float _voltage);

  // Debug 接口
  void enableDebug(bool _enable);
  void disableDebug();
  void setDebugMode(DEBUG_MODE _mode);
  void setDebugSamplesPerCycle(float _samplesPerCycle);
  void setDebugFixedRatio(float _ratioA, float _ratioB);
  void setDebugSine(float _amplitudeRatio,
                    float _offsetRatioA = 0.0f, float _offsetRatioB = 0.0f,
                    float _phaseRadA = 0.0f,
                    float _phaseRadB = DEBUG_QUADRATURE_PHASE_RAD);
  void setDebugLinear(float _startRatioA, float _endRatioA,
                      float _startRatioB, float _endRatioB,
                      float _phaseRadA = 0.0f, float _phaseRadB = 0.0f);
  void setDebugTriangle(float _amplitudeRatio,
                        float _offsetRatioA = 0.0f, float _offsetRatioB = 0.0f,
                        float _phaseRadA = 0.0f, float _phaseRadB = 0.0f);
  void setDebugSquare(float _amplitudeRatio,
                      float _offsetRatioA = 0.0f, float _offsetRatioB = 0.0f,
                      float _phaseRadA = 0.0f, float _phaseRadB = 0.0f);

private:
  static constexpr uint8_t CMD_MASK = 0x07u;
  static constexpr uint8_t ADDR_MASK = 0x07u;
  static constexpr float DAC_MAX_CODE = 65535.0f;
  static constexpr float DEBUG_QUADRATURE_PHASE_RAD = 1.5707964f;
  static constexpr uint32_t SPI_TX_TIMEOUT_MS = 2u;
  static constexpr uint16_t SCK_PIN = GPIO_PIN_10;
  static constexpr uint16_t SYNC_PIN = GPIO_PIN_11;
  static constexpr uint16_t MOSI_PIN = GPIO_PIN_12;

  DAC8563();

  bool _pinsConfigured = false;
  bool _useHardwareSpi = false;
  SPI_HandleTypeDef *_hspi = nullptr;
  GPIO_TypeDef *_syncPort = nullptr;
  uint16_t _syncPin = 0u;
  float _vref = 5.0f;

  bool _hasShadowState = false;
  bool _shadowRefEnable = false;
  float _shadowTargetA = 0.0f;
  float _shadowTargetB = 0.0f;
  uint16_t _shadowRawA = 0u;
  uint16_t _shadowRawB = 0u;
  float _lastOutputUpdateTimeSec = 0.0f;
  float _debugPhase01 = 0.0f;

  friend class Singleton<DAC8563>;

  void writeRawInternal(CHANNEL _chan, uint16_t _value, bool _updateCommand);
  void setVoltageInternal(CHANNEL _chan, float _voltage, bool _updateCommand);
  bool evaluateDebugTargets(float _phase01, float &_targetA, float &_targetB) const;
  float getNowTimeSec() const;
  void invalidateOutputTiming();

  void transmit24Bit(COMMAND _cmd, uint8_t _addr, uint16_t _data);
  void configureBitBangPins();
  void pulseClock();
  void writeMosi(bool _high);
  void select();
  void deselect();
};

/**
 * @brief DAC8563 global shared data
 * @note Current driver uses GPIO bit-bang TX-only mode, feedback fields are software shadow values.
 */
struct DAC8563Data_s {
  struct Command_s {
    float targetVoltageA = 0.0f;
    float targetVoltageB = 0.0f;
    uint16_t targetRawA = 0u;
    uint16_t targetRawB = 0u;
    bool internalRefEnable = false;

    struct DebugCommand_s {
      static constexpr float DEFAULT_SAMPLES_PER_CYCLE = 64.0f;
      static constexpr float MIN_SAMPLES_PER_CYCLE = 4.0f;
      static constexpr float DEFAULT_AMPLITUDE_RATIO = 0.95f;
      static constexpr float QUADRATURE_PHASE_RAD = 1.5707964f;
      static constexpr float DEFAULT_LINE_START_RATIO = -0.95f;
      static constexpr float DEFAULT_LINE_END_RATIO = 0.95f;

      bool enable = false;
      // 可直接通过全局变量 g_dac8563Data.cmd.debug.mode 切换模式。
      uint8_t mode = DAC8563::DEBUG_MODE_DISABLED;
      // 唯一主调节参数：每周期离散点数。越大越平滑，但周期越慢。
      float samplesPerCycle = DEFAULT_SAMPLES_PER_CYCLE;
      float amplitudeRatio = DEFAULT_AMPLITUDE_RATIO;
      float phaseRadA = 0.0f;
      float phaseRadB = QUADRATURE_PHASE_RAD;
      float offsetRatioA = 0.0f;
      float offsetRatioB = 0.0f;
      float fixedRatioA = 0.0f;
      float fixedRatioB = 0.0f;
      float lineStartRatioA = DEFAULT_LINE_START_RATIO;
      float lineEndRatioA = DEFAULT_LINE_END_RATIO;
      float lineStartRatioB = DEFAULT_LINE_START_RATIO;
      float lineEndRatioB = DEFAULT_LINE_END_RATIO;
    } debug;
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
    uint32_t taskCount = 0u;
    uint32_t reconfigCount = 0u;
    bool pinModeOk = false;
    bool pinModeConflict = false;
    bool mosiReadbackHigh = false;
    bool mosiReadbackLow = false;
    bool debugActive = false;
    uint8_t activeDebugMode = DAC8563::DEBUG_MODE_DISABLED;
    float debugOutputVoltageA = 0.0f;
    float debugOutputVoltageB = 0.0f;
    float actualSampleRateHz = 0.0f;
    float effectiveFrequencyHz = 0.0f;
    float requestedSamplesPerCycle = 0.0f;
    float effectiveSamplesPerCycle = 0.0f;
  } fb;
};

extern DAC8563Data_s g_dac8563Data;
