#include "Dac8563.hpp"

#include <algorithm>
#include <cmath>
#include "Bsp_spi.hpp"

DAC8563Data_s g_dac8563Data;

DAC8563::DAC8563() {
  g_dac8563Data.fb.txReady = false;
  g_dac8563Data.fb.initialized = false;
  g_dac8563Data.fb.lastTick = HAL_GetTick();
}

void DAC8563::init(SPI_HandleTypeDef *_hspi,
                   GPIO_TypeDef *_syncPort,
                   uint16_t _syncPin,
                   float _vref) {
  this->_hspi = _hspi;
  this->_syncPort = _syncPort;
  this->_syncPin = _syncPin;
  this->_vref = _vref;
  this->_hasShadowState = false;

  if (_hspi == nullptr || _syncPort == nullptr) {
    g_dac8563Data.fb.txReady = false;
    g_dac8563Data.fb.initialized = false;
    return;
  }

  deselect();
  reset();
  // HAL_Delay(1);
  g_dac8563Data.fb.txReady = true;
  g_dac8563Data.fb.initialized = true;
  g_dac8563Data.fb.lastTick = HAL_GetTick();
}

void DAC8563::task() {
  if (_hspi == nullptr || _syncPort == nullptr || !g_dac8563Data.fb.initialized) {
    return;
  }

  const bool refEnable = g_dac8563Data.cmd.internalRefEnable;
  const float targetA = g_dac8563Data.cmd.targetVoltageA;
  const float targetB = g_dac8563Data.cmd.targetVoltageB;

  if (!_hasShadowState || refEnable != _shadowRefEnable) {
    setInternalRef(refEnable);
    _shadowRefEnable = refEnable;
  }

  if (!_hasShadowState || std::fabs(targetA - _shadowTargetA) > 1e-4f) {
    setVoltage(CHANNEL_A, targetA);
    _shadowTargetA = targetA;
  }

  if (!_hasShadowState || std::fabs(targetB - _shadowTargetB) > 1e-4f) {
    setVoltage(CHANNEL_B, targetB);
    _shadowTargetB = targetB;
  }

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

void DAC8563::writeRaw(CHANNEL _chan, uint16_t _value) {
  transmit24Bit(WRITE_INPUT_UPDATE_N, static_cast<uint8_t>(_chan), _value);

  const float outputVoltage =
      (_vref > 0.0f) ? (static_cast<float>(_value) / DAC_MAX_CODE) * _vref : 0.0f;

  if (_chan == CHANNEL_A) {
    g_dac8563Data.cmd.targetRawA = _value;
    g_dac8563Data.fb.outputRawA = _value;
    g_dac8563Data.fb.outputVoltageA = outputVoltage;
  } else if (_chan == CHANNEL_B) {
    g_dac8563Data.cmd.targetRawB = _value;
    g_dac8563Data.fb.outputRawB = _value;
    g_dac8563Data.fb.outputVoltageB = outputVoltage;
  }
}

void DAC8563::setVoltage(CHANNEL _chan, float _voltage) { 
  if (_vref <= 0.0f) {
    writeRaw(_chan, 0u);
    return;
  }

  _voltage = std::max(0.0f, std::min(_voltage, _vref));

  if (_chan == CHANNEL_A) {
    g_dac8563Data.cmd.targetVoltageA = _voltage;
  } else if (_chan == CHANNEL_B) {
    g_dac8563Data.cmd.targetVoltageB = _voltage;
  }

  const float normalized = (_voltage / _vref) * DAC_MAX_CODE;
  const auto code = static_cast<uint16_t>(std::lroundf(normalized));

  writeRaw(_chan, code);
}

void DAC8563::transmit24Bit(COMMAND _cmd, uint8_t _addr, uint16_t _data) {
  if (_hspi == nullptr || _syncPort == nullptr) {
    g_dac8563Data.fb.txReady = false;
    return;
  }

  uint8_t buf[3] = {
      static_cast<uint8_t>(((_cmd & CMD_MASK) << 3u) | (_addr & ADDR_MASK)),
      static_cast<uint8_t>((_data >> 8u) & 0xFFu),
      static_cast<uint8_t>(_data & 0xFFu),
  };

  select();
  Spi::instance().transmit(*_hspi, buf, static_cast<uint16_t>(sizeof(buf)), SPI_TIMEOUT);
  deselect();

  g_dac8563Data.fb.txReady = true;
  g_dac8563Data.fb.lastCmd = static_cast<uint8_t>(_cmd);
  g_dac8563Data.fb.lastAddr = _addr;
  g_dac8563Data.fb.lastData = _data;
  g_dac8563Data.fb.txCount++;
  g_dac8563Data.fb.lastTick = HAL_GetTick();
}

void DAC8563::select() {
  HAL_GPIO_WritePin(_syncPort, _syncPin, GPIO_PIN_RESET);
}

void DAC8563::deselect() {
  HAL_GPIO_WritePin(_syncPort, _syncPin, GPIO_PIN_SET);
}
