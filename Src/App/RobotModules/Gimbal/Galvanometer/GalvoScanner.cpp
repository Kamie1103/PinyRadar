#include "GalvoScanner.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace {
constexpr size_t DEBUG_TEXT_TRAJECTORY_CAPACITY = 512u;

void galvoScannerTimerCallback(TIM_HandleTypeDef *_htim) {
  GalvoScanner::instance().onTimerElapsedFromIsr(_htim);
}

float clampf(float _value, float _low, float _high) {
  return std::max(_low, std::min(_value, _high));
}

uint32_t getApb1TimerClockHz() {
  uint32_t timerClockHz = HAL_RCC_GetPCLK1Freq();
#if defined(RCC_D2CFGR_D2PPRE1) && defined(RCC_D2CFGR_D2PPRE1_DIV1)
  if ((RCC->D2CFGR & RCC_D2CFGR_D2PPRE1) != RCC_D2CFGR_D2PPRE1_DIV1) {
    timerClockHz *= 2u;
  }
#endif
  return timerClockHz;
}

uint32_t enterCriticalSection() {
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  __DSB();
  return primask;
}

void leaveCriticalSection(uint32_t _primask) {
  __DSB();
  if ((_primask & 0x01u) == 0u) {
    __enable_irq();
  }
}

#if DAC8563_ENABLE_DEBUG
using DebugCommand_s = DAC8563Data_s::Command_s::DebugCommand_s;

struct DebugTextPlayback {
  GalvoScanner::LaserPoint points[DEBUG_TEXT_TRAJECTORY_CAPACITY] = {};
  char cachedText[DebugCommand_s::TEXT_MAX_LENGTH] = {};
  float cachedOriginVoltageA = 0.0f;
  float cachedOriginVoltageB = 0.0f;
  float cachedTextScale = 0.0f;
  float cachedGlyphWidthVoltage = 0.0f;
  float cachedGlyphHeightVoltage = 0.0f;
  float cachedGlyphSpacingVoltage = 0.0f;
  float cachedLineSpacingVoltage = 0.0f;
  float cachedVoltageLimit = 0.0f;
  uint8_t cachedPointsPerStroke = 0u;
  size_t pointCount = 0u;
  bool valid = false;
  bool overflow = false;
};

DebugTextPlayback debugTextPlayback;

float boundedTextVoltageLimit(float _requestedLimit) {
  return std::max(_requestedLimit, 0.0f);
}

float boundedTextScale(float _requestedScale) {
  if (!std::isfinite(_requestedScale)) {
    return DebugCommand_s::DEFAULT_TEXT_SCALE;
  }

  return clampf(_requestedScale, DebugCommand_s::MIN_TEXT_SCALE,
                DebugCommand_s::MAX_TEXT_SCALE);
}

bool debugTextNeedsRebuild(const DebugCommand_s &_debug,
                           float _voltageLimit) {
  const float textScale = boundedTextScale(_debug.textScale);

  return
      !debugTextPlayback.valid ||
      (std::strncmp(debugTextPlayback.cachedText, _debug.text,
                    DebugCommand_s::TEXT_MAX_LENGTH) != 0) ||
      (debugTextPlayback.cachedOriginVoltageA != _debug.textOriginVoltageA) ||
      (debugTextPlayback.cachedOriginVoltageB != _debug.textOriginVoltageB) ||
      (debugTextPlayback.cachedTextScale != textScale) ||
      (debugTextPlayback.cachedGlyphWidthVoltage != _debug.textGlyphWidthVoltage) ||
      (debugTextPlayback.cachedGlyphHeightVoltage != _debug.textGlyphHeightVoltage) ||
      (debugTextPlayback.cachedGlyphSpacingVoltage != _debug.textGlyphSpacingVoltage) ||
      (debugTextPlayback.cachedLineSpacingVoltage != _debug.textLineSpacingVoltage) ||
      (debugTextPlayback.cachedVoltageLimit != _voltageLimit) ||
      (debugTextPlayback.cachedPointsPerStroke != _debug.textPointsPerStroke);
}

void copyText(char *_dst, size_t _dstSize, const char *_src) {
  if (_dst == nullptr || _dstSize == 0u) {
    return;
  }

  size_t i = 0u;
  if (_src != nullptr) {
    for (; i + 1u < _dstSize && _src[i] != '\0'; ++i) {
      _dst[i] = _src[i];
    }
  }
  _dst[i] = '\0';
}

void rebuildDebugText(DebugCommand_s &_debug, float _voltageLimit) {
  _debug.text[DebugCommand_s::TEXT_MAX_LENGTH - 1u] = '\0';
  const float textScale = boundedTextScale(_debug.textScale);

  GalvoScanner::TextTrajectoryConfig config{};
  config.originVoltageA = _debug.textOriginVoltageA;
  config.originVoltageB = _debug.textOriginVoltageB;
  config.glyphWidthVoltage = _debug.textGlyphWidthVoltage * textScale;
  config.glyphHeightVoltage = _debug.textGlyphHeightVoltage * textScale;
  config.glyphSpacingVoltage = _debug.textGlyphSpacingVoltage * textScale;
  config.lineSpacingVoltage = _debug.textLineSpacingVoltage * textScale;
  config.voltageLimit = _voltageLimit;
  config.pointsPerStroke = std::max<uint8_t>(_debug.textPointsPerStroke, 2u);

  const size_t requiredPoints =
      GalvoScanner::buildTextTrajectory(_debug.text, debugTextPlayback.points,
                                        DEBUG_TEXT_TRAJECTORY_CAPACITY, config);

  debugTextPlayback.pointCount =
      std::min(requiredPoints, DEBUG_TEXT_TRAJECTORY_CAPACITY);
  debugTextPlayback.overflow = requiredPoints > DEBUG_TEXT_TRAJECTORY_CAPACITY;
  debugTextPlayback.cachedOriginVoltageA = _debug.textOriginVoltageA;
  debugTextPlayback.cachedOriginVoltageB = _debug.textOriginVoltageB;
  debugTextPlayback.cachedTextScale = textScale;
  debugTextPlayback.cachedGlyphWidthVoltage = _debug.textGlyphWidthVoltage;
  debugTextPlayback.cachedGlyphHeightVoltage = _debug.textGlyphHeightVoltage;
  debugTextPlayback.cachedGlyphSpacingVoltage = _debug.textGlyphSpacingVoltage;
  debugTextPlayback.cachedLineSpacingVoltage = _debug.textLineSpacingVoltage;
  debugTextPlayback.cachedVoltageLimit = _voltageLimit;
  debugTextPlayback.cachedPointsPerStroke = _debug.textPointsPerStroke;
  copyText(debugTextPlayback.cachedText, sizeof(debugTextPlayback.cachedText),
           _debug.text);
  debugTextPlayback.valid = true;
}
#endif
}  // namespace

GalvoScannerData_s g_galvoScannerData;

void GalvoScanner::init(TIM_HandleTypeDef *_scanTimer) {
  this->_scanTimer = _scanTimer;
  _initialized = true;
  _timerReady = false;
  _timerRunning = false;
  _enabled = false;
  _useTimer = g_galvoScannerData.cmd.useTimer;
  _sampleRateHz = clampf(g_galvoScannerData.cmd.sampleRateHz,
                         MIN_SAMPLE_RATE_HZ, MAX_SAMPLE_RATE_HZ);
  _pointsPerLine = std::clamp(g_galvoScannerData.cmd.pointsPerLine,
                              MIN_POINTS_PER_LINE, MAX_POINTS_PER_LINE);
  resetLinePhase();

  bool configured = false;
  bool callbackReady = false;
  if (_scanTimer != nullptr && _scanTimer->Instance == TIM7) {
    configured = configureTimer(_sampleRateHz);
#if (USE_HAL_TIM_REGISTER_CALLBACKS == 1UL)
    callbackReady =
        (HAL_TIM_RegisterCallback(_scanTimer, HAL_TIM_PERIOD_ELAPSED_CB_ID,
                                  galvoScannerTimerCallback) == HAL_OK);
#else
    callbackReady = true;
#endif
  }

  _timerReady = configured && callbackReady;

  auto &fb = g_galvoScannerData.fb;
  fb.initialized = true;
  fb.enabled = false;
  fb.timerReady = _timerReady;
  fb.timerRunning = false;
  fb.timerDriven = false;
  fb.trajectoryMode = false;
  fb.laserOn = false;
  fb.configuredSampleRateHz = effectiveSampleRateHz();
  fb.effectiveRefreshRateHz =
      fb.configuredSampleRateHz / static_cast<float>(std::max<uint16_t>(
                                    _pointsPerLine - 1u, 1u));
  fb.pointsPerLine = _pointsPerLine;
  fb.trajectoryPointIndex = 0u;
  fb.trajectoryPointCount = 0u;
}

void GalvoScanner::task() {
#if DAC8563_ENABLE_DEBUG
  syncDebugTextMode();
#endif
  applyCommand();

  if (!_enabled) {
    DAC8563::instance().task();
    return;
  }

  if (_timerRunning) {
    DAC8563::instance().service();
    return;
  }

  emitNextPoint();
  DAC8563::instance().service();
}

void GalvoScanner::enable(bool _enable) {
  g_galvoScannerData.cmd.enable = _enable;
  applyCommand();
}

void GalvoScanner::setLine(float _startVoltageA, float _startVoltageB,
                           float _endVoltageA, float _endVoltageB) {
  auto &cmd = g_galvoScannerData.cmd;
  cmd.startVoltageA = _startVoltageA;
  cmd.startVoltageB = _startVoltageB;
  cmd.endVoltageA = _endVoltageA;
  cmd.endVoltageB = _endVoltageB;
  _lineChanged = true;
}

void GalvoScanner::setSampleRateHz(float _sampleRateHz) {
  g_galvoScannerData.cmd.sampleRateHz =
      clampf(_sampleRateHz, MIN_SAMPLE_RATE_HZ, MAX_SAMPLE_RATE_HZ);
  applyCommand();
}

void GalvoScanner::setPointsPerLine(uint16_t _pointsPerLine) {
  g_galvoScannerData.cmd.pointsPerLine =
      std::clamp(_pointsPerLine, MIN_POINTS_PER_LINE, MAX_POINTS_PER_LINE);
  applyCommand();
}

void GalvoScanner::useTimer(bool _enable) {
  g_galvoScannerData.cmd.useTimer = _enable;
  applyCommand();
}

void GalvoScanner::setTrajectory(const LaserPoint *_points, size_t _pointCount,
                                 bool _loop) {
  const uint32_t primask = enterCriticalSection();
  _trajectory = _points;
  _trajectoryCount = (_points != nullptr) ? _pointCount : 0u;
  _trajectoryIndex = 0u;
  _trajectoryLoop = _loop;
  leaveCriticalSection(primask);

  auto &fb = g_galvoScannerData.fb;
  fb.trajectoryMode = _trajectoryCount > 0u;
  fb.trajectoryPointIndex = 0u;
  fb.trajectoryPointCount = static_cast<uint16_t>(
      std::min<size_t>(_trajectoryCount, UINT16_MAX));
}

void GalvoScanner::clearTrajectory() {
  setTrajectory(nullptr, 0u, true);
}

void GalvoScanner::onTimerElapsedFromIsr(TIM_HandleTypeDef *_htim) {
  if (_htim != _scanTimer) {
    return;
  }

  g_galvoScannerData.fb.timerTickCount++;

  if (!_enabled || !_timerRunning) {
    return;
  }

  emitNextPoint();
}

void GalvoScanner::applyCommand() {
  if (!_initialized) {
    return;
  }

  auto &cmd = g_galvoScannerData.cmd;
  auto &fb = g_galvoScannerData.fb;

  const float requestedSampleRate =
      clampf(cmd.sampleRateHz, MIN_SAMPLE_RATE_HZ, MAX_SAMPLE_RATE_HZ);
  const uint16_t requestedPoints =
      std::clamp(cmd.pointsPerLine, MIN_POINTS_PER_LINE, MAX_POINTS_PER_LINE);
  const bool sampleRateChanged =
      std::fabs(requestedSampleRate - _sampleRateHz) > 0.5f;
  const bool pointsChanged = requestedPoints != _pointsPerLine;
  const bool useTimerChanged = cmd.useTimer != _useTimer;

  cmd.sampleRateHz = requestedSampleRate;
  cmd.pointsPerLine = requestedPoints;

  if (pointsChanged || _lineChanged) {
    _pointsPerLine = requestedPoints;
    resetLinePhase();
    _lineChanged = false;
  }

  if (sampleRateChanged || useTimerChanged) {
    const bool restartTimer = _timerRunning;
    stopTimer();
    _sampleRateHz = requestedSampleRate;
    _useTimer = cmd.useTimer;
    _timerReady = (_scanTimer != nullptr && _scanTimer->Instance == TIM7) &&
                  configureTimer(_sampleRateHz);
    if (restartTimer && cmd.enable && _useTimer && _timerReady) {
      startTimer();
    }
  }

  if (!cmd.enable && _enabled) {
    stopTimer();
  }

  _enabled = cmd.enable;
  _useTimer = cmd.useTimer;

  if (_enabled && _useTimer && _timerReady && !_timerRunning) {
    startTimer();
  }

  fb.enabled = _enabled;
  fb.timerReady = _timerReady;
  fb.timerRunning = _timerRunning;
  fb.timerDriven = _enabled && _timerRunning;
  fb.trajectoryMode = _trajectoryCount > 0u;
  fb.configuredSampleRateHz = effectiveSampleRateHz();
  fb.effectiveRefreshRateHz =
      (_trajectoryCount > 0u)
          ? (fb.configuredSampleRateHz /
             static_cast<float>(std::max<size_t>(_trajectoryCount, 1u)))
          : (fb.configuredSampleRateHz /
             static_cast<float>(std::max<uint16_t>(_pointsPerLine - 1u, 1u)));
  fb.pointsPerLine = _pointsPerLine;
  fb.trajectoryPointCount = static_cast<uint16_t>(
      std::min<size_t>(_trajectoryCount, UINT16_MAX));
}

#if DAC8563_ENABLE_DEBUG
void GalvoScanner::syncDebugTextMode() {
  auto &debug = g_dac8563Data.cmd.debug;
  const bool textMode =
      static_cast<DAC8563::DEBUG_MODE>(debug.mode) == DAC8563::DEBUG_MODE_TEXT;

  if (!textMode) {
    if (_debugTextOwnsScanner) {
      clearTrajectory();
      g_galvoScannerData.cmd.enable = false;
      _debugTextOwnsScanner = false;
    }
    return;
  }

  debug.enable = true;
  const float voltageLimit = boundedTextVoltageLimit(debug.textVoltageLimit);
  if (debugTextNeedsRebuild(debug, voltageLimit)) {
    rebuildDebugText(debug, voltageLimit);
    setTrajectory(debugTextPlayback.points, debugTextPlayback.pointCount, true);
  } else if (!_debugTextOwnsScanner) {
    setTrajectory(debugTextPlayback.points, debugTextPlayback.pointCount, true);
  }

  _debugTextOwnsScanner = true;
  g_galvoScannerData.cmd.enable = true;
  g_galvoScannerData.cmd.useTimer = true;
  g_galvoScannerData.cmd.sampleRateHz =
      clampf(debug.textSampleRateHz, MIN_SAMPLE_RATE_HZ, MAX_SAMPLE_RATE_HZ);

}
#endif

bool GalvoScanner::configureTimer(float _sampleRateHz) {
  if (_scanTimer == nullptr || _scanTimer->Instance != TIM7) {
    return false;
  }

  HAL_TIM_Base_Stop_IT(_scanTimer);

  const uint32_t timerClockHz = getApb1TimerClockHz();
  if (timerClockHz == 0u) {
    return false;
  }

  const uint32_t targetCounterHz = static_cast<uint32_t>(TIMER_COUNTER_HZ);
  uint32_t prescaler = (timerClockHz / targetCounterHz);
  if (prescaler == 0u) {
    prescaler = 1u;
  }
  prescaler -= 1u;

  const uint32_t counterHz = timerClockHz / (prescaler + 1u);
  uint32_t period =
      static_cast<uint32_t>((static_cast<float>(counterHz) / _sampleRateHz) + 0.5f);
  if (period < 2u) {
    period = 2u;
  }
  period -= 1u;

  _scanTimer->Init.Prescaler = prescaler;
  _scanTimer->Init.CounterMode = TIM_COUNTERMODE_UP;
  _scanTimer->Init.Period = period;
  _scanTimer->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  if (HAL_TIM_Base_Init(_scanTimer) != HAL_OK) {
    return false;
  }

  __HAL_TIM_SET_COUNTER(_scanTimer, 0u);
  return true;
}

bool GalvoScanner::startTimer() {
  if (!_timerReady || _scanTimer == nullptr) {
    return false;
  }

  __HAL_TIM_SET_COUNTER(_scanTimer, 0u);
  _timerRunning = (HAL_TIM_Base_Start_IT(_scanTimer) == HAL_OK);
  return _timerRunning;
}

void GalvoScanner::stopTimer() {
  if (_scanTimer != nullptr && _timerRunning) {
    HAL_TIM_Base_Stop_IT(_scanTimer);
  }
  _timerRunning = false;
}

void GalvoScanner::resetLinePhase() {
  _pointIndex = 0u;
  _direction = 1;
}

bool GalvoScanner::emitNextPoint() {
  if (_trajectoryCount > 0u) {
    return emitNextTrajectoryPoint();
  }

  return emitNextLinePoint();
}

bool GalvoScanner::emitNextTrajectoryPoint() {
  auto &fb = g_galvoScannerData.fb;

  if (_trajectory == nullptr || _trajectoryCount == 0u) {
    return false;
  }

  if (!DAC8563::instance().canQueueOutputPair()) {
    fb.dacBackpressure = true;
    fb.backpressureCount++;
    return false;
  }

  const size_t pointIndex = std::min(_trajectoryIndex, _trajectoryCount - 1u);
  const LaserPoint point = _trajectory[pointIndex];

  if (!DAC8563::instance().outputVoltagePair(point.voltageA, point.voltageB)) {
    fb.droppedOutputCount++;
    return false;
  }

  fb.dacBackpressure = false;
  fb.trajectoryMode = true;
  fb.laserOn = point.laserOn;
  fb.outputVoltageA = point.voltageA;
  fb.outputVoltageB = point.voltageB;
  fb.activePointIndex = static_cast<uint16_t>(
      std::min<size_t>(pointIndex, UINT16_MAX));
  fb.trajectoryPointIndex = fb.activePointIndex;
  fb.trajectoryPointCount = static_cast<uint16_t>(
      std::min<size_t>(_trajectoryCount, UINT16_MAX));
  fb.outputCount++;

  _trajectoryIndex++;
  if (_trajectoryIndex >= _trajectoryCount) {
    _trajectoryIndex = _trajectoryLoop ? 0u : (_trajectoryCount - 1u);
  }

  return true;
}

bool GalvoScanner::emitNextLinePoint() {
  auto &cmd = g_galvoScannerData.cmd;
  auto &fb = g_galvoScannerData.fb;

  if (!DAC8563::instance().canQueueOutputPair()) {
    fb.dacBackpressure = true;
    fb.backpressureCount++;
    return false;
  }

  const float denominator =
      static_cast<float>(std::max<uint16_t>(_pointsPerLine - 1u, 1u));
  const float t = static_cast<float>(_pointIndex) / denominator;
  const float startA = clampVoltage(cmd.startVoltageA);
  const float startB = clampVoltage(cmd.startVoltageB);
  const float endA = clampVoltage(cmd.endVoltageA);
  const float endB = clampVoltage(cmd.endVoltageB);
  const float outputA = startA + ((endA - startA) * t);
  const float outputB = startB + ((endB - startB) * t);

  if (!DAC8563::instance().outputVoltagePair(outputA, outputB)) {
    fb.droppedOutputCount++;
    return false;
  }

  fb.dacBackpressure = false;
  fb.trajectoryMode = false;
  fb.laserOn = true;
  fb.outputVoltageA = outputA;
  fb.outputVoltageB = outputB;
  fb.activePointIndex = _pointIndex;
  fb.outputCount++;

  if (cmd.bidirectional) {
    if (_direction > 0) {
      if ((_pointIndex + 1u) >= _pointsPerLine) {
        _direction = -1;
        _pointIndex = (_pointsPerLine > 1u) ? static_cast<uint16_t>(_pointsPerLine - 2u)
                                            : 0u;
      } else {
        _pointIndex++;
      }
    } else {
      if (_pointIndex == 0u) {
        _direction = 1;
        _pointIndex = (_pointsPerLine > 1u) ? 1u : 0u;
      } else {
        _pointIndex--;
      }
    }
  } else {
    _pointIndex++;
    if (_pointIndex >= _pointsPerLine) {
      _pointIndex = 0u;
    }
  }

  return true;
}

float GalvoScanner::clampVoltage(float _voltage) const {
  const float limit = std::max(g_galvoScannerData.cmd.voltageLimit, 0.0f);
  return clampf(_voltage, -limit, limit);
}

float GalvoScanner::effectiveSampleRateHz() const {
  if (_scanTimer == nullptr) {
    return _sampleRateHz;
  }

  const uint32_t timerClockHz = getApb1TimerClockHz();
  const uint32_t prescaler = _scanTimer->Init.Prescaler + 1u;
  const uint32_t period = _scanTimer->Init.Period + 1u;
  if (timerClockHz == 0u || prescaler == 0u || period == 0u) {
    return 0.0f;
  }

  return static_cast<float>(timerClockHz) /
         static_cast<float>(prescaler * period);
}
