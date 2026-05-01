#pragma once

struct Dac8563VoltageCalibration {
  bool enable = false;
  float gain = 1.0f;
  float offsetVoltage = 0.0f;
};

constexpr float DAC8563_MIN_CALIBRATION_GAIN = 1.0e-6f;
constexpr float DAC8563_MAX_FINITE_FLOAT = 3.402823466e38f;

constexpr float dac8563Abs(float _value) {
  return (_value < 0.0f) ? -_value : _value;
}

constexpr bool dac8563IsFinite(float _value) {
  return (_value == _value) &&
         (_value <= DAC8563_MAX_FINITE_FLOAT) &&
         (_value >= -DAC8563_MAX_FINITE_FLOAT);
}

constexpr float dac8563TargetToCommandVoltage(
    float _targetVoltage, const Dac8563VoltageCalibration &_calibration) {
  if (!_calibration.enable ||
      !dac8563IsFinite(_targetVoltage) ||
      !dac8563IsFinite(_calibration.gain) ||
      !dac8563IsFinite(_calibration.offsetVoltage) ||
      dac8563Abs(_calibration.gain) < DAC8563_MIN_CALIBRATION_GAIN) {
    return _targetVoltage;
  }

  return (_targetVoltage - _calibration.offsetVoltage) / _calibration.gain;
}
