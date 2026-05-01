#pragma once

#include "Dac8563.hpp"
#include "Singleton.hpp"

#include <cstddef>
#include <cstdint>

class GalvoScanner : public Singleton<GalvoScanner> {
public:
  static constexpr float DEFAULT_SAMPLE_RATE_HZ = 2000.0f;
  static constexpr float MIN_SAMPLE_RATE_HZ = 100.0f;
  static constexpr float MAX_SAMPLE_RATE_HZ = 10000.0f;
  static constexpr uint16_t DEFAULT_POINTS_PER_LINE = 64u;
  static constexpr uint16_t MIN_POINTS_PER_LINE = 2u;
  static constexpr uint16_t MAX_POINTS_PER_LINE = 512u;

  struct LaserPoint {
    float voltageA = 0.0f;
    float voltageB = 0.0f;
    bool laserOn = false;
  };

  struct TextTrajectoryConfig {
    float originVoltageA = -4.0f;
    float originVoltageB = -1.0f;
    float glyphWidthVoltage = 0.6f;
    float glyphHeightVoltage = 1.0f;
    float glyphSpacingVoltage = 0.2f;
    float lineSpacingVoltage = 1.4f;
    float voltageLimit = 10.0f;
    uint8_t pointsPerStroke = 8u;
  };

  void init(TIM_HandleTypeDef *_scanTimer = nullptr);
  void task();

  void enable(bool _enable);
  void setLine(float _startVoltageA, float _startVoltageB,
               float _endVoltageA, float _endVoltageB);
  void setSampleRateHz(float _sampleRateHz);
  void setPointsPerLine(uint16_t _pointsPerLine);
  void useTimer(bool _enable);
  void setTrajectory(const LaserPoint *_points, size_t _pointCount,
                     bool _loop = true);
  void clearTrajectory();

  static size_t buildTextTrajectory(const char *_text, LaserPoint *_out,
                                    size_t _capacity);
  static size_t buildTextTrajectory(const char *_text, LaserPoint *_out,
                                    size_t _capacity,
                                    const TextTrajectoryConfig &_config);

  void onTimerElapsedFromIsr(TIM_HandleTypeDef *_htim);

private:
  static constexpr float TIMER_COUNTER_HZ = 1000000.0f;

  GalvoScanner() = default;
  friend class Singleton<GalvoScanner>;

  TIM_HandleTypeDef *_scanTimer = nullptr;
  bool _initialized = false;
  bool _timerReady = false;
  bool _timerRunning = false;
  bool _enabled = false;
  bool _useTimer = true;
  bool _lineChanged = true;
  float _sampleRateHz = DEFAULT_SAMPLE_RATE_HZ;
  uint16_t _pointsPerLine = DEFAULT_POINTS_PER_LINE;
  uint16_t _pointIndex = 0u;
  int8_t _direction = 1;
  const LaserPoint *_trajectory = nullptr;
  size_t _trajectoryCount = 0u;
  size_t _trajectoryIndex = 0u;
  bool _trajectoryLoop = true;
#if DAC8563_ENABLE_DEBUG
  bool _debugTextOwnsScanner = false;
#endif

  void applyCommand();
#if DAC8563_ENABLE_DEBUG
  void syncDebugTextMode();
#endif
  bool configureTimer(float _sampleRateHz);
  bool startTimer();
  void stopTimer();
  void resetLinePhase();
  bool emitNextPoint();
  bool emitNextTrajectoryPoint();
  bool emitNextLinePoint();
  float clampVoltage(float _voltage) const;
  float effectiveSampleRateHz() const;
};

struct GalvoScannerData_s {
  struct Command_s {
    bool enable = false;
    bool useTimer = true;
    bool bidirectional = true;
    float sampleRateHz = GalvoScanner::DEFAULT_SAMPLE_RATE_HZ;
    uint16_t pointsPerLine = GalvoScanner::DEFAULT_POINTS_PER_LINE;
    float startVoltageA = -1.0f;
    float startVoltageB = 0.0f;
    float endVoltageA = 1.0f;
    float endVoltageB = 0.0f;
    float voltageLimit = 10.0f;
  } cmd;

  struct Feedback_s {
    bool initialized = false;
    bool enabled = false;
    bool timerReady = false;
    bool timerRunning = false;
    bool timerDriven = false;
    bool trajectoryMode = false;
    bool laserOn = false;
    bool dacBackpressure = false;
    float configuredSampleRateHz = 0.0f;
    float effectiveRefreshRateHz = 0.0f;
    float outputVoltageA = 0.0f;
    float outputVoltageB = 0.0f;
    uint16_t activePointIndex = 0u;
    uint16_t pointsPerLine = 0u;
    uint16_t trajectoryPointIndex = 0u;
    uint16_t trajectoryPointCount = 0u;
    uint32_t outputCount = 0u;
    uint32_t droppedOutputCount = 0u;
    uint32_t backpressureCount = 0u;
    uint32_t timerTickCount = 0u;
  } fb;
};

extern GalvoScannerData_s g_galvoScannerData;
