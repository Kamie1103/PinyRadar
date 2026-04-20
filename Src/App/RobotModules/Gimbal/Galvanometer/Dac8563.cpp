#include "Dac8563.hpp"

#include <algorithm>
#include <cmath>

#if defined(USE_DWT) && USE_DWT
#include "Dwt.hpp"
#endif

namespace {
constexpr uint32_t GPIO_RESET_SHIFT = 16u;
constexpr uint32_t SCK_INDEX = 10u;
constexpr uint32_t SYNC_INDEX = 11u;
constexpr uint32_t MOSI_INDEX = 12u;
constexpr uint16_t SCK_PIN_MASK = GPIO_PIN_10;
constexpr uint16_t SYNC_PIN_MASK = GPIO_PIN_11;
constexpr uint16_t MOSI_PIN_MASK = GPIO_PIN_12;

constexpr uint32_t MODE_MASK =
  (0x3u << (SCK_INDEX * 2u)) |
  (0x3u << (SYNC_INDEX * 2u)) |
  (0x3u << (MOSI_INDEX * 2u));

constexpr uint32_t MODE_OUTPUT_BITS =
  (0x1u << (SCK_INDEX * 2u)) |
  (0x1u << (SYNC_INDEX * 2u)) |
  (0x1u << (MOSI_INDEX * 2u));

constexpr uint32_t SPEED_VERY_HIGH =
  (0x3u << (SCK_INDEX * 2u)) |
  (0x3u << (SYNC_INDEX * 2u)) |
  (0x3u << (MOSI_INDEX * 2u));

constexpr uint32_t AFR_MASK =
  (0xFu << ((SCK_INDEX - 8u) * 4u)) |
  (0xFu << ((SYNC_INDEX - 8u) * 4u)) |
  (0xFu << ((MOSI_INDEX - 8u) * 4u));
// Proven-stable timing profile for DAC8563 software SPI on this board.
constexpr uint32_t EDGE_HOLD_NOP = 8000u;
constexpr uint32_t PREAMBLE_HOLD_NOP = 24000u;
constexpr bool ENABLE_TX_PREAMBLE_MARKER = false;
constexpr bool FORCE_SOFTWARE_SPI = true;

constexpr float NON_DEBUG_UPDATE_INTERVAL_MS = 1.0f;
constexpr float PI_F = 3.14159265358979323846f;
constexpr float TWO_PI_F = 2.0f * PI_F;
constexpr float MIN_DEBUG_SAMPLES_PER_CYCLE =
  DAC8563Data_s::Command_s::DebugCommand_s::MIN_SAMPLES_PER_CYCLE;
constexpr float MS_TO_S = 0.001f;
constexpr float MIN_PHASE_DT_S = 1.0e-6f;
constexpr float MIN_RATIO = -1.0f;
constexpr float MAX_RATIO = 1.0f;
constexpr float VOLTAGE_CHANGE_EPSILON = 0.0001f;

inline void setPinHigh(GPIO_TypeDef *_port, uint16_t _pin) {
  _port->BSRR = _pin;
}

inline void setPinLow(GPIO_TypeDef *_port, uint16_t _pin) {
  _port->BSRR = static_cast<uint32_t>(_pin) << GPIO_RESET_SHIFT;
}

inline bool readPin(GPIO_TypeDef *_port, uint16_t _pin) {
  return (_port->IDR & _pin) != 0u;
}

inline bool isPinOutput(GPIO_TypeDef *_port, uint16_t _pin) {
  const uint32_t pinIndex = __builtin_ctz(static_cast<uint32_t>(_pin));
  const uint32_t mode = (_port->MODER >> (pinIndex * 2u)) & 0x03u;
  return mode == 0x01u;
}

inline void smallEdgeHold() {
  for (uint32_t i = 0; i < EDGE_HOLD_NOP; ++i) {
    __NOP();
  }
}

inline void preambleHold() {
  for (uint32_t i = 0; i < PREAMBLE_HOLD_NOP; ++i) {
    __NOP();
  }
}

inline float clampf(float _value, float _low, float _high) {
  return std::max(_low, std::min(_value, _high));
}

inline float wrapUnitPhase(float _phase) {
  const float wrapped = _phase - std::floor(_phase);
  return (wrapped < 0.0f) ? (wrapped + 1.0f) : wrapped;
}

inline float phaseShiftToUnit(float _phaseRad) {
  return _phaseRad / TWO_PI_F;
}

inline float waveformSine(float _phase01, float _phaseRad) {
  return std::sin((TWO_PI_F * _phase01) + _phaseRad);
}

inline float waveformLinear(float _phase01, float _startRatio, float _endRatio,
                            float _phaseRad) {
  const float shifted = wrapUnitPhase(_phase01 + phaseShiftToUnit(_phaseRad));
  const float pingPongPhase =
      (shifted < 0.5f) ? (shifted * 2.0f) : ((1.0f - shifted) * 2.0f);
  return _startRatio + ((_endRatio - _startRatio) * pingPongPhase);
}

inline float waveformTriangle(float _phase01, float _phaseRad) {
  const float shifted = wrapUnitPhase(_phase01 + phaseShiftToUnit(_phaseRad));
  return (shifted < 0.5f) ? (-1.0f + (4.0f * shifted))
                          : (3.0f - (4.0f * shifted));
}

inline float waveformSquare(float _phase01, float _phaseRad) {
  const float shifted = wrapUnitPhase(_phase01 + phaseShiftToUnit(_phaseRad));
  return (shifted < 0.5f) ? 1.0f : -1.0f;
}

inline float ratioToVoltage(float _ratio, float _vref) {
  return clampf(_ratio, MIN_RATIO, MAX_RATIO) * _vref;
}

inline bool voltageChanged(float _lhs, float _rhs) {
  return std::fabs(_lhs - _rhs) > VOLTAGE_CHANGE_EPSILON;
}

inline void configureDacPinsByRegisters() {
  RCC->AHB4ENR |= RCC_AHB4ENR_GPIOCEN;
  (void)RCC->AHB4ENR;

  GPIOC->MODER = (GPIOC->MODER & ~MODE_MASK) | MODE_OUTPUT_BITS;
  GPIOC->OTYPER &= ~(SCK_PIN_MASK | SYNC_PIN_MASK | MOSI_PIN_MASK);
  GPIOC->OSPEEDR = (GPIOC->OSPEEDR & ~MODE_MASK) | SPEED_VERY_HIGH;
  GPIOC->PUPDR &= ~MODE_MASK;
  GPIOC->AFR[1] &= ~AFR_MASK;

  __DSB();
  __ISB();
}
}  // namespace

DAC8563Data_s g_dac8563Data;

DAC8563::DAC8563() : _lastOutputUpdateTimeSec(getNowTimeSec()) {
  g_dac8563Data.fb.txReady = false;
  g_dac8563Data.fb.initialized = false;
  const uint32_t nowTick = HAL_GetTick();
  g_dac8563Data.fb.lastTick = nowTick;
}

void DAC8563::init(SPI_HandleTypeDef *_hspi,
                   GPIO_TypeDef *_syncPort,
                   uint16_t _syncPin,
                   float _vref) {
  this->_hspi = _hspi;
  this->_syncPort = _syncPort;
  this->_syncPin = _syncPin;
  this->_useHardwareSpi =
      !FORCE_SOFTWARE_SPI &&
      (_hspi != nullptr) && (_syncPort != nullptr) && (_syncPin != 0u);

  this->_vref = _vref;
  this->_hasShadowState = false;
  this->_pinsConfigured = false;
  this->_shadowRawA = 0u;
  this->_shadowRawB = 0u;

  if (_useHardwareSpi) {
    _pinsConfigured = true;
    g_dac8563Data.fb.pinModeOk = true;
    g_dac8563Data.fb.pinModeConflict = false;
  } else {
    configureBitBangPins();
    setPinHigh(GPIOC, SCK_PIN);
    setPinLow(GPIOC, MOSI_PIN);
  }

  deselect();

  reset();
  g_dac8563Data.fb.txReady = true;
  g_dac8563Data.fb.initialized = true;
  const uint32_t nowTick = HAL_GetTick();
  g_dac8563Data.fb.lastTick = nowTick;
  _lastOutputUpdateTimeSec = getNowTimeSec();
  _debugPhase01 = 0.0f;
  g_dac8563Data.fb.debugActive = false;
  g_dac8563Data.fb.activeDebugMode = DEBUG_MODE_DISABLED;
}

void DAC8563::task() {
  g_dac8563Data.fb.taskCount++;

  if (!_pinsConfigured || !g_dac8563Data.fb.initialized) {
    return;
  }

  if (!_useHardwareSpi) {
    const bool pinModeOk =
        isPinOutput(GPIOC, SCK_PIN) &&
        isPinOutput(GPIOC, SYNC_PIN) &&
        isPinOutput(GPIOC, MOSI_PIN);

    g_dac8563Data.fb.pinModeOk = pinModeOk;

    if (!pinModeOk) {
      g_dac8563Data.fb.pinModeConflict = true;
      g_dac8563Data.fb.reconfigCount++;
      configureBitBangPins();
      return;
    }
  } else {
    g_dac8563Data.fb.pinModeOk = true;
    g_dac8563Data.fb.pinModeConflict = false;
  }

  const bool refEnable = g_dac8563Data.cmd.internalRefEnable;

  if (!_hasShadowState || refEnable != _shadowRefEnable) {
    setInternalRef(refEnable);
    _shadowRefEnable = refEnable;
    _hasShadowState = true;
    return;
  }

  const float nowTimeSec = getNowTimeSec();
  // Keep legacy enable flag synchronized with mode for debugger visibility.
  g_dac8563Data.cmd.debug.enable =
      (g_dac8563Data.cmd.debug.mode != DEBUG_MODE_DISABLED);

  const DEBUG_MODE debugMode =
      static_cast<DEBUG_MODE>(g_dac8563Data.cmd.debug.mode);
  const bool debugWaveMode =
      (debugMode != DEBUG_MODE_DISABLED) && (debugMode != DEBUG_MODE_FIXED);

  const float updateIntervalSec =
      (debugMode == DEBUG_MODE_DISABLED)
          ? (NON_DEBUG_UPDATE_INTERVAL_MS * MS_TO_S)
          : 0.0f;
  if (updateIntervalSec > 0.0f &&
      (nowTimeSec - _lastOutputUpdateTimeSec) < updateIntervalSec) {
    return;
  }

  const float elapsedSec = std::max(nowTimeSec - _lastOutputUpdateTimeSec, 0.0f);
  g_dac8563Data.fb.actualSampleRateHz =
      (elapsedSec > 0.0f) ? (1.0f / elapsedSec) : 0.0f;
  _lastOutputUpdateTimeSec = nowTimeSec;

  float targetA = g_dac8563Data.cmd.targetVoltageA;
  float targetB = g_dac8563Data.cmd.targetVoltageB;
  bool debugActive = false;

  g_dac8563Data.fb.effectiveFrequencyHz = 0.0f;
  g_dac8563Data.fb.requestedSamplesPerCycle =
      g_dac8563Data.cmd.debug.samplesPerCycle;
  g_dac8563Data.fb.effectiveSamplesPerCycle = 0.0f;

  if (debugMode != DEBUG_MODE_DISABLED) {
    if (debugWaveMode) {
      const float requestedSamplesPerCycle =
          std::max(g_dac8563Data.cmd.debug.samplesPerCycle,
                   MIN_DEBUG_SAMPLES_PER_CYCLE);
      const float phaseStep01 = 1.0f / requestedSamplesPerCycle;
      const float phaseDtSec = std::max(elapsedSec, MIN_PHASE_DT_S);
      const float effectiveFrequencyHz =
          (1.0f / phaseDtSec) / requestedSamplesPerCycle;

      _debugPhase01 = wrapUnitPhase(_debugPhase01 + phaseStep01);

      // Wave modes run at the fastest task rate; point density is the only knob.
      g_dac8563Data.fb.effectiveFrequencyHz = effectiveFrequencyHz;
      g_dac8563Data.fb.requestedSamplesPerCycle = requestedSamplesPerCycle;
      g_dac8563Data.fb.effectiveSamplesPerCycle = requestedSamplesPerCycle;
    } else {
      g_dac8563Data.fb.effectiveFrequencyHz = 0.0f;
      g_dac8563Data.fb.requestedSamplesPerCycle =
          std::max(g_dac8563Data.cmd.debug.samplesPerCycle,
                   MIN_DEBUG_SAMPLES_PER_CYCLE);
      g_dac8563Data.fb.effectiveSamplesPerCycle =
          g_dac8563Data.fb.requestedSamplesPerCycle;
    }

    debugActive = evaluateDebugTargets(_debugPhase01, targetA, targetB);
  }

  if (!_hasShadowState || voltageChanged(targetA, _shadowTargetA)) {
    setVoltageInternal(CHANNEL_A, targetA, !debugActive);
  }

  if (!_hasShadowState || voltageChanged(targetB, _shadowTargetB)) {
    setVoltageInternal(CHANNEL_B, targetB, !debugActive);
  }

  g_dac8563Data.fb.debugActive = debugActive;
  g_dac8563Data.fb.activeDebugMode =
      debugActive ? g_dac8563Data.cmd.debug.mode
            : static_cast<uint8_t>(DEBUG_MODE_DISABLED);
  g_dac8563Data.fb.debugOutputVoltageA = targetA;
  g_dac8563Data.fb.debugOutputVoltageB = targetB;

  _shadowTargetA = targetA;
  _shadowTargetB = targetB;
  _shadowRawA = g_dac8563Data.fb.outputRawA;
  _shadowRawB = g_dac8563Data.fb.outputRawB;

  _hasShadowState = true;
}

void DAC8563::reset() {
  transmit24Bit(SOFTWARE_RESET, 0x00u, 0x0001u);
}

void DAC8563::setInternalRef(bool _enable) {
  g_dac8563Data.cmd.internalRefEnable = _enable;
  g_dac8563Data.fb.internalRefEnable = _enable;
  transmit24Bit(ENABLE_DISABLE_REF, 0x00u, _enable ? 0x0001u : 0x0000u);
}

void DAC8563::enableDebug(bool _enable) {
  auto &debug = g_dac8563Data.cmd.debug;
  if (!_enable) {
    debug.mode = DEBUG_MODE_DISABLED;
    debug.enable = false;
  } else if (debug.mode == DEBUG_MODE_DISABLED) {
    debug.mode = DEBUG_MODE_FIXED;
    debug.enable = true;
  } else {
    debug.enable = true;
  }

  invalidateOutputTiming();
}

void DAC8563::disableDebug() {
  enableDebug(false);
}

void DAC8563::setDebugMode(DEBUG_MODE _mode) {
  auto &debug = g_dac8563Data.cmd.debug;
  debug.mode = static_cast<uint8_t>(_mode);
  debug.enable = (_mode != DEBUG_MODE_DISABLED);
  invalidateOutputTiming();
}

void DAC8563::setDebugSamplesPerCycle(float _samplesPerCycle) {
  auto &debug = g_dac8563Data.cmd.debug;
  debug.samplesPerCycle =
      std::max(_samplesPerCycle, MIN_DEBUG_SAMPLES_PER_CYCLE);
  invalidateOutputTiming();
}

void DAC8563::setDebugFixedRatio(float _ratioA, float _ratioB) {
  auto &debug = g_dac8563Data.cmd.debug;
  debug.fixedRatioA = clampf(_ratioA, MIN_RATIO, MAX_RATIO);
  debug.fixedRatioB = clampf(_ratioB, MIN_RATIO, MAX_RATIO);
  setDebugMode(DEBUG_MODE_FIXED);
}

void DAC8563::setDebugSine(float _amplitudeRatio,
                           float _offsetRatioA, float _offsetRatioB,
                           float _phaseRadA, float _phaseRadB) {
  auto &debug = g_dac8563Data.cmd.debug;
  debug.amplitudeRatio = clampf(_amplitudeRatio, 0.0f, 1.0f);
  debug.offsetRatioA = clampf(_offsetRatioA, MIN_RATIO, MAX_RATIO);
  debug.offsetRatioB = clampf(_offsetRatioB, MIN_RATIO, MAX_RATIO);
  debug.phaseRadA = _phaseRadA;
  debug.phaseRadB = _phaseRadB;
  setDebugMode(DEBUG_MODE_SINE);
}

void DAC8563::setDebugLinear(float _startRatioA,
                             float _endRatioA, float _startRatioB,
                             float _endRatioB, float _phaseRadA,
                             float _phaseRadB) {
  auto &debug = g_dac8563Data.cmd.debug;
  debug.lineStartRatioA = clampf(_startRatioA, MIN_RATIO, MAX_RATIO);
  debug.lineEndRatioA = clampf(_endRatioA, MIN_RATIO, MAX_RATIO);
  debug.lineStartRatioB = clampf(_startRatioB, MIN_RATIO, MAX_RATIO);
  debug.lineEndRatioB = clampf(_endRatioB, MIN_RATIO, MAX_RATIO);
  debug.phaseRadA = _phaseRadA;
  debug.phaseRadB = _phaseRadB;
  setDebugMode(DEBUG_MODE_LINEAR);
}

void DAC8563::setDebugTriangle(float _amplitudeRatio,
                               float _offsetRatioA, float _offsetRatioB,
                               float _phaseRadA, float _phaseRadB) {
  auto &debug = g_dac8563Data.cmd.debug;
  debug.amplitudeRatio = clampf(_amplitudeRatio, 0.0f, 1.0f);
  debug.offsetRatioA = clampf(_offsetRatioA, MIN_RATIO, MAX_RATIO);
  debug.offsetRatioB = clampf(_offsetRatioB, MIN_RATIO, MAX_RATIO);
  debug.phaseRadA = _phaseRadA;
  debug.phaseRadB = _phaseRadB;
  setDebugMode(DEBUG_MODE_TRIANGLE);
}

void DAC8563::setDebugSquare(float _amplitudeRatio,
                             float _offsetRatioA, float _offsetRatioB,
                             float _phaseRadA, float _phaseRadB) {
  auto &debug = g_dac8563Data.cmd.debug;
  debug.amplitudeRatio = clampf(_amplitudeRatio, 0.0f, 1.0f);
  debug.offsetRatioA = clampf(_offsetRatioA, MIN_RATIO, MAX_RATIO);
  debug.offsetRatioB = clampf(_offsetRatioB, MIN_RATIO, MAX_RATIO);
  debug.phaseRadA = _phaseRadA;
  debug.phaseRadB = _phaseRadB;
  setDebugMode(DEBUG_MODE_SQUARE);
}

void DAC8563::invalidateOutputTiming() {
  _lastOutputUpdateTimeSec = getNowTimeSec();
}

float DAC8563::getNowTimeSec() const {
#if defined(USE_DWT) && USE_DWT
  const uint32_t nowCounter = dwtRead();
  static bool counterInitialized = false;
  static uint32_t lastCounter = 0u;
  static uint64_t accumulatedCounter = 0u;

  if (!counterInitialized) {
    counterInitialized = true;
    lastCounter = nowCounter;
  }

  const uint32_t deltaCounter = nowCounter - lastCounter;
  accumulatedCounter += static_cast<uint64_t>(deltaCounter);
  lastCounter = nowCounter;

  const float sysClockHz = static_cast<float>(HAL_RCC_GetSysClockFreq());
  if (sysClockHz > 0.0f) {
    const double elapsedSec =
        static_cast<double>(accumulatedCounter) / static_cast<double>(sysClockHz);
    return static_cast<float>(elapsedSec);
  }
#endif
  return static_cast<float>(HAL_GetTick()) * MS_TO_S;
}

bool DAC8563::evaluateDebugTargets(float _phase01, float &_targetA,
                                   float &_targetB) const {
  const auto &debug = g_dac8563Data.cmd.debug;

  const DEBUG_MODE mode = static_cast<DEBUG_MODE>(debug.mode);
  if (mode == DEBUG_MODE_DISABLED) {
    return false;
  }

  if (_vref <= 0.0f) {
    _targetA = 0.0f;
    _targetB = 0.0f;
    return true;
  }

  const float phase01 = wrapUnitPhase(_phase01);
  const float amplitudeRatio = clampf(debug.amplitudeRatio, 0.0f, 1.0f);

  auto composePeriodicRatio = [&](float _waveform, float _offsetRatio) {
    return clampf((_waveform * amplitudeRatio) + _offsetRatio, MIN_RATIO,
                  MAX_RATIO);
  };

  float ratioA = 0.0f;
  float ratioB = 0.0f;

  switch (mode) {
    case DEBUG_MODE_FIXED:
      ratioA = debug.fixedRatioA;
      ratioB = debug.fixedRatioB;
      break;

    case DEBUG_MODE_SINE:
      ratioA = composePeriodicRatio(
          waveformSine(phase01, debug.phaseRadA), debug.offsetRatioA);
      ratioB = composePeriodicRatio(
          waveformSine(phase01, debug.phaseRadB), debug.offsetRatioB);
      break;

    case DEBUG_MODE_LINEAR:
      ratioA = waveformLinear(
          phase01, clampf(debug.lineStartRatioA, MIN_RATIO, MAX_RATIO),
          clampf(debug.lineEndRatioA, MIN_RATIO, MAX_RATIO), debug.phaseRadA);
      ratioB = waveformLinear(
          phase01, clampf(debug.lineStartRatioB, MIN_RATIO, MAX_RATIO),
          clampf(debug.lineEndRatioB, MIN_RATIO, MAX_RATIO), debug.phaseRadB);
      break;

    case DEBUG_MODE_TRIANGLE:
      ratioA = composePeriodicRatio(
          waveformTriangle(phase01, debug.phaseRadA), debug.offsetRatioA);
      ratioB = composePeriodicRatio(
          waveformTriangle(phase01, debug.phaseRadB), debug.offsetRatioB);
      break;

    case DEBUG_MODE_SQUARE:
      ratioA = composePeriodicRatio(
          waveformSquare(phase01, debug.phaseRadA), debug.offsetRatioA);
      ratioB = composePeriodicRatio(
          waveformSquare(phase01, debug.phaseRadB), debug.offsetRatioB);
      break;

    default:
      return false;
  }

  _targetA = ratioToVoltage(ratioA, _vref);
  _targetB = ratioToVoltage(ratioB, _vref);
  return true;
}

void DAC8563::writeRaw(CHANNEL _chan, uint16_t _value) {
  writeRawInternal(_chan, _value, true);
}

void DAC8563::writeRawInternal(CHANNEL _chan, uint16_t _value,
                               bool _updateCommand) {
  transmit24Bit(WRITE_INPUT_UPDATE_N, static_cast<uint8_t>(_chan), _value);

  const float outputVoltage =
  (_vref > 0.0f) ? ((static_cast<float>(_value) / DAC_MAX_CODE) * 2.0f - 1.0f) * _vref : 0.0f;

  if (_chan == CHANNEL_A) {
    if (_updateCommand) {
      g_dac8563Data.cmd.targetRawA = _value;
    }
    g_dac8563Data.fb.outputRawA = _value;
    g_dac8563Data.fb.outputVoltageA = outputVoltage;
  } else if (_chan == CHANNEL_B) {
    if (_updateCommand) {
      g_dac8563Data.cmd.targetRawB = _value;
    }
    g_dac8563Data.fb.outputRawB = _value;
    g_dac8563Data.fb.outputVoltageB = outputVoltage;
  }
}

void DAC8563::setVoltage(CHANNEL _chan, float _voltage) {
  setVoltageInternal(_chan, _voltage, true);
}

void DAC8563::setVoltageInternal(CHANNEL _chan, float _voltage,
                                 bool _updateCommand) {
  if (_vref <= 0.0f) {
    writeRawInternal(_chan, static_cast<uint16_t>(DAC_MAX_CODE * 0.5f),
                     _updateCommand);
    return;
  }

  _voltage = clampf(_voltage, -_vref, _vref);

  if (_updateCommand) {
    if (_chan == CHANNEL_A) {
      g_dac8563Data.cmd.targetVoltageA = _voltage;
    } else if (_chan == CHANNEL_B) {
      g_dac8563Data.cmd.targetVoltageB = _voltage;
    }
  }

  const float normalized = ((_voltage + _vref) / (2.0f * _vref)) * DAC_MAX_CODE;
  const auto code = static_cast<uint16_t>(std::lroundf(normalized));

  writeRawInternal(_chan, code, _updateCommand);
}

void DAC8563::transmit24Bit(COMMAND _cmd, uint8_t _addr, uint16_t _data) {
  if (!_pinsConfigured) {
    g_dac8563Data.fb.txReady = false;
    return;
  }

  if (_useHardwareSpi) {
    const uint32_t frame =
        (static_cast<uint32_t>(_cmd & CMD_MASK) << 19u) |
        (static_cast<uint32_t>(_addr & ADDR_MASK) << 16u) |
        static_cast<uint32_t>(_data);

    uint8_t txBuf8[3] = {
        static_cast<uint8_t>((frame >> 16u) & 0xFFu),
        static_cast<uint8_t>((frame >> 8u) & 0xFFu),
        static_cast<uint8_t>(frame & 0xFFu)};
    uint32_t txWord24 = frame;

    select();
    HAL_StatusTypeDef status = HAL_OK;
    if (_hspi->Init.DataSize == SPI_DATASIZE_24BIT) {
      status = HAL_SPI_Transmit(_hspi, reinterpret_cast<uint8_t *>(&txWord24),
                                1u, SPI_TX_TIMEOUT_MS);
    } else {
      status = HAL_SPI_Transmit(_hspi, txBuf8,
                                static_cast<uint16_t>(sizeof(txBuf8)),
                                SPI_TX_TIMEOUT_MS);
    }
    deselect();

    if (status != HAL_OK) {
      g_dac8563Data.fb.txReady = false;
      return;
    }
  } else {
    const uint32_t frame =
        (static_cast<uint32_t>(_cmd & CMD_MASK) << 19u) |
        (static_cast<uint32_t>(_addr & ADDR_MASK) << 16u) |
        static_cast<uint32_t>(_data);

    const uint32_t sckSet = SCK_PIN;
    const uint32_t sckReset =
        static_cast<uint32_t>(SCK_PIN) << GPIO_RESET_SHIFT;
    const uint32_t syncSet = SYNC_PIN;
    const uint32_t syncReset =
        static_cast<uint32_t>(SYNC_PIN) << GPIO_RESET_SHIFT;
    const uint32_t mosiSet = MOSI_PIN;
    const uint32_t mosiReset =
        static_cast<uint32_t>(MOSI_PIN) << GPIO_RESET_SHIFT;

    // Register-level edge driving: data prepared first, then clock edge.
    if (ENABLE_TX_PREAMBLE_MARKER) {
      GPIOC->BSRR = mosiSet;
      preambleHold();
      GPIOC->BSRR = mosiReset;
      preambleHold();
    }

    GPIOC->BSRR = sckSet;
    GPIOC->BSRR = syncReset;
    smallEdgeHold();

    for (int bit = 23; bit >= 0; --bit) {
      GPIOC->BSRR = ((frame >> bit) & 0x01u) ? mosiSet : mosiReset;
      smallEdgeHold();
      GPIOC->BSRR = sckReset;
      smallEdgeHold();
      GPIOC->BSRR = sckSet;
    }

    GPIOC->BSRR = syncSet;
    smallEdgeHold();
    GPIOC->BSRR = mosiReset;
  }

  g_dac8563Data.fb.txReady = true;
  g_dac8563Data.fb.lastCmd = static_cast<uint8_t>(_cmd);
  g_dac8563Data.fb.lastAddr = _addr;
  g_dac8563Data.fb.lastData = _data;
  g_dac8563Data.fb.txCount++;
  g_dac8563Data.fb.lastTick = HAL_GetTick();
}

void DAC8563::configureBitBangPins() {
  configureDacPinsByRegisters();

  setPinHigh(GPIOC, SCK_PIN);
  setPinHigh(GPIOC, SYNC_PIN);
  setPinHigh(GPIOC, MOSI_PIN);

  setPinHigh(GPIOC, MOSI_PIN);
  g_dac8563Data.fb.mosiReadbackHigh = readPin(GPIOC, MOSI_PIN);
  setPinLow(GPIOC, MOSI_PIN);
  g_dac8563Data.fb.mosiReadbackLow = !readPin(GPIOC, MOSI_PIN);
  setPinLow(GPIOC, MOSI_PIN);
  g_dac8563Data.fb.pinModeOk = true;

  _pinsConfigured = true;
}

void DAC8563::pulseClock() {
  // Falling edge latches DIN, matching original DAC8563 bit-bang example.
  setPinLow(GPIOC, SCK_PIN);
}

void DAC8563::writeMosi(bool _high) {
  if (_high) {
    setPinHigh(GPIOC, MOSI_PIN);
  } else {
    setPinLow(GPIOC, MOSI_PIN);
  }
}

void DAC8563::select() {
  if (_useHardwareSpi && _syncPort != nullptr && _syncPin != 0u) {
    setPinLow(_syncPort, _syncPin);
  } else {
    setPinLow(GPIOC, SYNC_PIN);
  }
}

void DAC8563::deselect() {
  if (_useHardwareSpi && _syncPort != nullptr && _syncPin != 0u) {
    setPinHigh(_syncPort, _syncPin);
  } else {
    setPinHigh(GPIOC, SYNC_PIN);
  }
}
