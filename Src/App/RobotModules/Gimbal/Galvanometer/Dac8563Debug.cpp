#include "Dac8563.hpp"

#include "GalvoScanner.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>

#if DAC8563_ENABLE_DEBUG
namespace {
constexpr float PI_F = 3.14159265358979323846f;
constexpr float TWO_PI_F = 2.0f * PI_F;
constexpr float MIN_DEBUG_SAMPLES_PER_CYCLE =
    DAC8563Data_s::Command_s::DebugCommand_s::MIN_SAMPLES_PER_CYCLE;
constexpr float MS_TO_S = 0.001f;
constexpr float NON_DEBUG_UPDATE_INTERVAL_MS = 1.0f;
constexpr float MIN_RATIO = -1.0f;
constexpr float MAX_RATIO = 1.0f;
constexpr size_t TEXT_TRAJECTORY_CAPACITY = 128u;

using DebugCommand_s = DAC8563Data_s::Command_s::DebugCommand_s;

struct TextRuntime {
  GalvoScanner::LaserPoint points[TEXT_TRAJECTORY_CAPACITY] = {};
  char cachedText[DebugCommand_s::TEXT_MAX_LENGTH] = {};
  float cachedOriginVoltageA = 0.0f;
  float cachedOriginVoltageB = 0.0f;
  float cachedTextScale = 0.0f;
  float cachedGlyphWidthVoltage = 0.0f;
  float cachedGlyphHeightVoltage = 0.0f;
  float cachedGlyphSpacingVoltage = 0.0f;
  float cachedLineSpacingVoltage = 0.0f;
  float cachedVoltageLimit = 0.0f;
  float cachedVref = 0.0f;
  size_t pointCount = 0u;
  size_t pointIndex = 0u;
  uint8_t cachedPointsPerStroke = 0u;
  bool valid = false;
  bool overflow = false;
};

TextRuntime textRuntime;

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

void copyDebugText(char *_dst, size_t _dstSize, const char *_src) {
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

float boundedTextVoltageLimit(float _requestedLimit, float _vref) {
  const float positiveLimit = std::max(_requestedLimit, 0.0f);
  if (_vref <= 0.0f) {
    return positiveLimit;
  }

  return std::min(positiveLimit, _vref);
}

float boundedTextScale(float _requestedScale) {
  if (!std::isfinite(_requestedScale)) {
    return DebugCommand_s::DEFAULT_TEXT_SCALE;
  }

  return clampf(_requestedScale, DebugCommand_s::MIN_TEXT_SCALE,
                DebugCommand_s::MAX_TEXT_SCALE);
}

bool textRuntimeNeedsRebuild(const DebugCommand_s &_debug, float _vref,
                             float _voltageLimit) {
  const float textScale = boundedTextScale(_debug.textScale);

  return
      !textRuntime.valid ||
      (std::strncmp(textRuntime.cachedText, _debug.text,
                    DebugCommand_s::TEXT_MAX_LENGTH) != 0) ||
      (textRuntime.cachedOriginVoltageA != _debug.textOriginVoltageA) ||
      (textRuntime.cachedOriginVoltageB != _debug.textOriginVoltageB) ||
      (textRuntime.cachedTextScale != textScale) ||
      (textRuntime.cachedGlyphWidthVoltage != _debug.textGlyphWidthVoltage) ||
      (textRuntime.cachedGlyphHeightVoltage != _debug.textGlyphHeightVoltage) ||
      (textRuntime.cachedGlyphSpacingVoltage != _debug.textGlyphSpacingVoltage) ||
      (textRuntime.cachedLineSpacingVoltage != _debug.textLineSpacingVoltage) ||
      (textRuntime.cachedVoltageLimit != _voltageLimit) ||
      (textRuntime.cachedVref != _vref) ||
      (textRuntime.cachedPointsPerStroke != _debug.textPointsPerStroke);
}

void rebuildTextRuntime(DebugCommand_s &_debug, float _vref) {
  _debug.text[DebugCommand_s::TEXT_MAX_LENGTH - 1u] = '\0';

  const float voltageLimit =
      boundedTextVoltageLimit(_debug.textVoltageLimit, _vref);
  const float textScale = boundedTextScale(_debug.textScale);

  GalvoScanner::TextTrajectoryConfig config{};
  config.originVoltageA = _debug.textOriginVoltageA;
  config.originVoltageB = _debug.textOriginVoltageB;
  config.glyphWidthVoltage = _debug.textGlyphWidthVoltage * textScale;
  config.glyphHeightVoltage = _debug.textGlyphHeightVoltage * textScale;
  config.glyphSpacingVoltage = _debug.textGlyphSpacingVoltage * textScale;
  config.lineSpacingVoltage = _debug.textLineSpacingVoltage * textScale;
  config.voltageLimit = voltageLimit;
  config.pointsPerStroke = std::max<uint8_t>(_debug.textPointsPerStroke, 2u);

  const size_t requiredPoints =
      GalvoScanner::buildTextTrajectory(_debug.text, textRuntime.points,
                                        TEXT_TRAJECTORY_CAPACITY, config);

  textRuntime.pointCount = std::min(requiredPoints, TEXT_TRAJECTORY_CAPACITY);
  textRuntime.pointIndex = 0u;
  textRuntime.overflow = requiredPoints > TEXT_TRAJECTORY_CAPACITY;
  textRuntime.cachedOriginVoltageA = _debug.textOriginVoltageA;
  textRuntime.cachedOriginVoltageB = _debug.textOriginVoltageB;
  textRuntime.cachedTextScale = textScale;
  textRuntime.cachedGlyphWidthVoltage = _debug.textGlyphWidthVoltage;
  textRuntime.cachedGlyphHeightVoltage = _debug.textGlyphHeightVoltage;
  textRuntime.cachedGlyphSpacingVoltage = _debug.textGlyphSpacingVoltage;
  textRuntime.cachedLineSpacingVoltage = _debug.textLineSpacingVoltage;
  textRuntime.cachedVoltageLimit = voltageLimit;
  textRuntime.cachedVref = _vref;
  textRuntime.cachedPointsPerStroke = _debug.textPointsPerStroke;
  copyDebugText(textRuntime.cachedText, sizeof(textRuntime.cachedText), _debug.text);
  textRuntime.valid = true;
}

bool evaluateTextTarget(float _vref, float &_targetA, float &_targetB) {
  auto &debug = g_dac8563Data.cmd.debug;
  const float voltageLimit =
      boundedTextVoltageLimit(debug.textVoltageLimit, _vref);

  if (textRuntimeNeedsRebuild(debug, _vref, voltageLimit)) {
    rebuildTextRuntime(debug, _vref);
  }

  if (textRuntime.pointCount == 0u) {
    _targetA = 0.0f;
    _targetB = 0.0f;
    return true;
  }

  const auto &point = textRuntime.points[textRuntime.pointIndex];
  _targetA = point.voltageA;
  _targetB = point.voltageB;

  textRuntime.pointIndex++;
  if (textRuntime.pointIndex >= textRuntime.pointCount) {
    textRuntime.pointIndex = 0u;
  }

  return true;
}
}  // namespace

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
  setDebugPeriodicMode(DEBUG_MODE_SINE, _amplitudeRatio, _offsetRatioA,
                       _offsetRatioB, _phaseRadA, _phaseRadB);
}

void DAC8563::setDebugTriangle(float _amplitudeRatio,
                               float _offsetRatioA, float _offsetRatioB,
                               float _phaseRadA, float _phaseRadB) {
  setDebugPeriodicMode(DEBUG_MODE_TRIANGLE, _amplitudeRatio, _offsetRatioA,
                       _offsetRatioB, _phaseRadA, _phaseRadB);
}

void DAC8563::setDebugSquare(float _amplitudeRatio,
                             float _offsetRatioA, float _offsetRatioB,
                             float _phaseRadA, float _phaseRadB) {
  setDebugPeriodicMode(DEBUG_MODE_SQUARE, _amplitudeRatio, _offsetRatioA,
                       _offsetRatioB, _phaseRadA, _phaseRadB);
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

void DAC8563::setDebugPeriodicMode(DEBUG_MODE _mode, float _amplitudeRatio,
                                   float _offsetRatioA, float _offsetRatioB,
                                   float _phaseRadA, float _phaseRadB) {
  auto &debug = g_dac8563Data.cmd.debug;
  debug.amplitudeRatio = clampf(_amplitudeRatio, 0.0f, 1.0f);
  debug.offsetRatioA = clampf(_offsetRatioA, MIN_RATIO, MAX_RATIO);
  debug.offsetRatioB = clampf(_offsetRatioB, MIN_RATIO, MAX_RATIO);
  debug.phaseRadA = _phaseRadA;
  debug.phaseRadB = _phaseRadB;
  setDebugMode(_mode);
}

void DAC8563::setDebugText(const char *_text) {
  auto &debug = g_dac8563Data.cmd.debug;
  copyDebugText(debug.text, sizeof(debug.text), _text);
  textRuntime.valid = false;
  setDebugMode(DEBUG_MODE_TEXT);
}

void DAC8563::invalidateOutputTiming() {
  _lastOutputUpdateTimeSec = getNowTimeSec();
}

bool DAC8563::prepareDebugTargets(float _nowTimeSec, float &_targetA,
                                  float &_targetB, bool &_debugActive) {
  auto &debug = g_dac8563Data.cmd.debug;

  debug.enable = (debug.mode != DEBUG_MODE_DISABLED);
  const auto debugMode = static_cast<DEBUG_MODE>(debug.mode);
  const bool debugWaveMode =
      (debugMode != DEBUG_MODE_DISABLED) && (debugMode != DEBUG_MODE_FIXED) &&
      (debugMode != DEBUG_MODE_TEXT);

  const float updateIntervalSec =
      (debugMode == DEBUG_MODE_DISABLED)
          ? (NON_DEBUG_UPDATE_INTERVAL_MS * MS_TO_S)
          : 0.0f;
  if (updateIntervalSec > 0.0f &&
      (_nowTimeSec - _lastOutputUpdateTimeSec) < updateIntervalSec) {
    return false;
  }

  _lastOutputUpdateTimeSec = _nowTimeSec;

  _debugActive = false;

  if (debugMode != DEBUG_MODE_DISABLED) {
    const float samplesPerCycle =
        std::max(debug.samplesPerCycle, MIN_DEBUG_SAMPLES_PER_CYCLE);

    if (debugWaveMode) {
      const float phaseStep01 = 1.0f / samplesPerCycle;

      _debugPhase01 = wrapUnitPhase(_debugPhase01 + phaseStep01);
    }
    _debugActive = evaluateDebugTargets(_debugPhase01, _targetA, _targetB);
  }

  return true;
}

bool DAC8563::evaluateDebugTargets(float _phase01, float &_targetA,
                                   float &_targetB) const {
  const auto &debug = g_dac8563Data.cmd.debug;

  const auto mode = static_cast<DEBUG_MODE>(debug.mode);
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
      ratioA = composePeriodicRatio(waveformSine(phase01, debug.phaseRadA),
                                    debug.offsetRatioA);
      ratioB = composePeriodicRatio(waveformSine(phase01, debug.phaseRadB),
                                    debug.offsetRatioB);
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
      ratioA = composePeriodicRatio(waveformTriangle(phase01, debug.phaseRadA),
                                    debug.offsetRatioA);
      ratioB = composePeriodicRatio(waveformTriangle(phase01, debug.phaseRadB),
                                    debug.offsetRatioB);
      break;

    case DEBUG_MODE_SQUARE:
      ratioA = composePeriodicRatio(waveformSquare(phase01, debug.phaseRadA),
                                    debug.offsetRatioA);
      ratioB = composePeriodicRatio(waveformSquare(phase01, debug.phaseRadB),
                                    debug.offsetRatioB);
      break;

    case DEBUG_MODE_TEXT:
      return evaluateTextTarget(_vref, _targetA, _targetB);

    default:
      return false;
  }

  _targetA = ratioToVoltage(ratioA, _vref);
  _targetB = ratioToVoltage(ratioB, _vref);
  return true;
}
#endif
