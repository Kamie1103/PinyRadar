#pragma once

#include "Dac8563Calibration.hpp"
#include "Soc.hpp"
#include HAL_INCLUDE
#include "Singleton.hpp"

#ifndef DAC8563_ENABLE_DEBUG
#if defined(DEBUG)
#define DAC8563_ENABLE_DEBUG 1
#else
#define DAC8563_ENABLE_DEBUG 0
#endif
#endif

class DAC8563 : public Singleton<DAC8563> {
public:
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

  enum CHANNEL : uint8_t {
    CHANNEL_A = 0x00,
    CHANNEL_B = 0x01,
    GAIN_REG = 0x02,
    CHANNEL_ALL = 0x07
  };

#if DAC8563_ENABLE_DEBUG
  enum DEBUG_MODE : uint8_t {
    DEBUG_MODE_DISABLED = 0x00,
    DEBUG_MODE_FIXED = 0x01,
    DEBUG_MODE_SINE = 0x02,
    DEBUG_MODE_LINEAR = 0x03,
    DEBUG_MODE_TRIANGLE = 0x04,
    DEBUG_MODE_SQUARE = 0x05,
    DEBUG_MODE_TEXT = 0x06
  };
#endif

  void init(SPI_HandleTypeDef *_hspi, GPIO_TypeDef *_syncPort,
            uint16_t _syncPin, float _vref = 5.0f);
  void task();
  void reset();
  void setInternalRef(bool _enable);

  void writeRaw(CHANNEL _chan, uint16_t _value);
  bool writeRawPair(uint16_t _valueA, uint16_t _valueB);
  void setVoltage(CHANNEL _chan, float _voltage);
  bool setVoltagePair(float _voltageA, float _voltageB);
  bool outputVoltagePair(float _voltageA, float _voltageB);
  void setVoltageCalibration(CHANNEL _chan, float _gain,
                             float _offsetVoltage);
  void clearVoltageCalibration(CHANNEL _chan);
  bool canQueueOutputPair() const;
  void service();

#if DAC8563_ENABLE_DEBUG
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
  void setDebugText(const char *_text);
#endif

  void onTxCompleteFromIsr();
  void onTxErrorFromIsr();

private:
  static constexpr uint8_t CMD_MASK = 0x07u;
  static constexpr uint8_t ADDR_MASK = 0x07u;
  static constexpr float DAC_MAX_CODE = 65535.0f;
#if DAC8563_ENABLE_DEBUG
  static constexpr float DEBUG_QUADRATURE_PHASE_RAD = 1.5707964f;
#endif
  static constexpr uint8_t TX_FRAME_BYTES = 3u;
  static constexpr uint8_t TX_QUEUE_DEPTH = 16u;

  struct TxFrame {
    uint8_t bytes[TX_FRAME_BYTES] = {};
  };

  DAC8563();

  bool _initialized = false;
  SPI_HandleTypeDef *_hspi = nullptr;
  GPIO_TypeDef *_syncPort = nullptr;
  uint16_t _syncPin = 0u;
  float _vref = 5.0f;
  uint8_t *_txDmaBuf = nullptr;
  TxFrame _txQueue[TX_QUEUE_DEPTH] = {};
  TxFrame _activeTx = {};
  volatile uint8_t _txHead = 0u;
  volatile uint8_t _txTail = 0u;
  volatile uint8_t _txQueuedCount = 0u;
  volatile bool _txBusy = false;

  bool _hasShadowState = false;
  bool _shadowRefEnable = false;
  float _shadowTargetA = 0.0f;
  float _shadowTargetB = 0.0f;
  float _lastOutputUpdateTimeSec = 0.0f;
#if DAC8563_ENABLE_DEBUG
  float _debugPhase01 = 0.0f;
#endif

  friend class Singleton<DAC8563>;

  bool writeRawInternal(CHANNEL _chan, uint16_t _value, bool _updateCommand);
  bool writeRawPairInternal(uint16_t _valueA, uint16_t _valueB,
                            bool _updateCommand);
  bool setVoltageInternal(CHANNEL _chan, float _voltage, bool _updateCommand);
  bool setVoltagePairInternal(float _voltageA, float _voltageB,
                              bool _updateCommand);
  uint16_t voltageToRaw(float &_voltage) const;
  float calibratedCommandVoltage(CHANNEL _chan, float _targetVoltage) const;
  bool queueInternalRef(bool _enable);
#if DAC8563_ENABLE_DEBUG
  bool prepareDebugTargets(float _nowTimeSec, float &_targetA, float &_targetB,
                           bool &_debugActive);
  bool evaluateDebugTargets(float _phase01, float &_targetA, float &_targetB) const;
  void setDebugPeriodicMode(DEBUG_MODE _mode, float _amplitudeRatio,
                            float _offsetRatioA, float _offsetRatioB,
                            float _phaseRadA, float _phaseRadB);
  void invalidateOutputTiming();
#endif
  float getNowTimeSec() const;

  bool transmit24Bit(COMMAND _cmd, uint8_t _addr, uint16_t _data);
  TxFrame makeFrame(COMMAND _cmd, uint8_t _addr, uint16_t _data) const;
  bool enqueueFrame(const TxFrame &_frame);
  bool enqueueFrames(const TxFrame *_frames, uint8_t _frameCount);
  bool canQueueFrameCount(uint8_t _frameCount) const;
  bool startNextDmaTransfer();
  void pumpTxQueue();
  void resetTxQueue();
  uint8_t nextQueueIndex(uint8_t _index) const;
  void select();
  void deselect();
};

struct DAC8563Data_s {
  struct Command_s {
    float targetVoltageA = 0.0f;
    float targetVoltageB = 0.0f;
    bool internalRefEnable = false;
    Dac8563VoltageCalibration calibrationA;
    Dac8563VoltageCalibration calibrationB;

#if DAC8563_ENABLE_DEBUG
    struct DebugCommand_s {
      static constexpr float DEFAULT_SAMPLES_PER_CYCLE = 64.0f;
      static constexpr float MIN_SAMPLES_PER_CYCLE = 4.0f;
      static constexpr float DEFAULT_AMPLITUDE_RATIO = 0.95f;
      static constexpr float QUADRATURE_PHASE_RAD = 1.5707964f;
      static constexpr float DEFAULT_LINE_START_RATIO = -0.95f;
      static constexpr float DEFAULT_LINE_END_RATIO = 0.95f;
      static constexpr uint8_t TEXT_MAX_LENGTH = 64u;
      static constexpr float DEFAULT_TEXT_SCALE = 1.0f;
      static constexpr float MIN_TEXT_SCALE = 0.05f;
      static constexpr float MAX_TEXT_SCALE = 10.0f;

      bool enable = false;
      uint8_t mode = DAC8563::DEBUG_MODE_DISABLED;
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
      char text[TEXT_MAX_LENGTH] = "PINY";
      float textScale = DEFAULT_TEXT_SCALE;
      float textOriginVoltageA = -4.0f;
      float textOriginVoltageB = -1.0f;
      float textGlyphWidthVoltage = 0.6f;
      float textGlyphHeightVoltage = 1.0f;
      float textGlyphSpacingVoltage = 0.2f;
      float textLineSpacingVoltage = 1.4f;
      float textVoltageLimit = 10.0f;
      float textSampleRateHz = 5000.0f;
      uint8_t textPointsPerStroke = 4u;
    } debug;
#endif
  } cmd;

};

extern DAC8563Data_s g_dac8563Data;
