#include "Dac8563.hpp"

#include "Bsp_dma.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

#if defined(USE_DWT) && USE_DWT
#include "Dwt.hpp"
#endif

namespace {
constexpr uint32_t GPIO_RESET_SHIFT = 16u;
constexpr float NON_DEBUG_UPDATE_INTERVAL_MS = 1.0f;
constexpr float MS_TO_S = 0.001f;
constexpr float VOLTAGE_CHANGE_EPSILON = 0.0001f;
constexpr uint32_t POWER_ON_SETTLE_MS = 10u;
constexpr uint32_t SYNC_GUARD_NOP = 2000u;

inline uint32_t enterCriticalSection() {
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  __DSB();
  return primask;
}

inline void leaveCriticalSection(uint32_t _primask) {
  __DSB();
  if ((_primask & 0x01u) == 0u) {
    __enable_irq();
  }
}

inline void setPinHigh(GPIO_TypeDef *_port, uint16_t _pin) {
  _port->BSRR = _pin;
}

inline void setPinLow(GPIO_TypeDef *_port, uint16_t _pin) {
  _port->BSRR = static_cast<uint32_t>(_pin) << GPIO_RESET_SHIFT;
}

inline void syncGuardDelay() {
  for (uint32_t i = 0u; i < SYNC_GUARD_NOP; ++i) {
    __NOP();
  }
}

inline float clampf(float _value, float _low, float _high) {
  return std::max(_low, std::min(_value, _high));
}

inline bool voltageChanged(float _lhs, float _rhs) {
  return std::fabs(_lhs - _rhs) > VOLTAGE_CHANGE_EPSILON;
}

inline bool isRangeInside(uintptr_t _start, uintptr_t _end,
                          uintptr_t _rangeStart, uintptr_t _rangeEnd) {
  return (_end >= _start) && (_start >= _rangeStart) && (_end <= _rangeEnd);
}

inline bool isDmaAccessibleBuffer(const void *_ptr, size_t _size) {
  if (_ptr == nullptr || _size == 0u) {
    return false;
  }

  const uintptr_t start = reinterpret_cast<uintptr_t>(_ptr);
  const uintptr_t end = start + _size;

#ifdef SOC_DMA_SRAM
  if (isRangeInside(start, end, static_cast<uintptr_t>(SOC_DMA_SRAM),
                    static_cast<uintptr_t>(SOC_DMA_SRAM_END))) {
    return true;
  }
#endif

#ifdef SOC_DMA_SRAM_D2
  if (isRangeInside(start, end, static_cast<uintptr_t>(SOC_DMA_SRAM_D2),
                    static_cast<uintptr_t>(SOC_DMA_SRAM_D2_END))) {
    return true;
  }
#endif

  return false;
}

inline void cleanDCacheForDma(const void *_ptr, size_t _size) {
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
  if ((SCB->CCR & SCB_CCR_DC_Msk) != 0u) {
    SCB_CleanDCache_by_Addr(
        reinterpret_cast<uint32_t *>(const_cast<void *>(_ptr)),
        static_cast<int32_t>(_size));
  }
#else
  (void)_ptr;
  (void)_size;
#endif
}

inline bool isHardwareSpi3ConfigValid(const SPI_HandleTypeDef *_hspi) {
  if (_hspi == nullptr) {
    return false;
  }

  return
      (_hspi->Instance == SPI3) &&
      (_hspi->Init.DataSize == SPI_DATASIZE_8BIT) &&
      ((_hspi->Init.Direction == SPI_DIRECTION_2LINES_TXONLY) ||
       (_hspi->Init.Direction == SPI_DIRECTION_2LINES)) &&
      (_hspi->Init.CLKPolarity == SPI_POLARITY_HIGH) &&
      (_hspi->Init.CLKPhase == SPI_PHASE_1EDGE) &&
      (_hspi->Init.FirstBit == SPI_FIRSTBIT_MSB) &&
      (_hspi->Init.NSS == SPI_NSS_SOFT) &&
      (_hspi->Init.NSSPMode == SPI_NSS_PULSE_DISABLE);
}

inline bool isHardwareSpi3DmaReady(const SPI_HandleTypeDef *_hspi) {
  if (_hspi == nullptr || _hspi->hdmatx == nullptr) {
    return false;
  }

  const DMA_HandleTypeDef *hdma = _hspi->hdmatx;
  bool requestOk = true;
#if defined(DMA_REQUEST_SPI3_TX)
  requestOk = (hdma->Init.Request == DMA_REQUEST_SPI3_TX);
#endif

  return
      (_hspi->Instance == SPI3) &&
      (hdma->Instance == DMA1_Stream5) &&
      requestOk &&
      (hdma->Init.Direction == DMA_MEMORY_TO_PERIPH) &&
      (hdma->Init.PeriphInc == DMA_PINC_DISABLE) &&
      (hdma->Init.MemInc == DMA_MINC_ENABLE) &&
      (hdma->Init.PeriphDataAlignment == DMA_PDATAALIGN_BYTE) &&
      (hdma->Init.MemDataAlignment == DMA_MDATAALIGN_BYTE) &&
      (hdma->Init.Mode == DMA_NORMAL);
}

void dac8563SpiTxCompleteCallback(SPI_HandleTypeDef *_hspi) {
  if (_hspi != nullptr && _hspi->Instance == SPI3) {
    DAC8563::instance().onTxCompleteFromIsr();
  }
}

void dac8563SpiErrorCallback(SPI_HandleTypeDef *_hspi) {
  if (_hspi != nullptr && _hspi->Instance == SPI3) {
    DAC8563::instance().onTxErrorFromIsr();
  }
}

bool registerDac8563SpiCallbacks(SPI_HandleTypeDef *_hspi) {
#if (USE_HAL_SPI_REGISTER_CALLBACKS == 1UL)
  return
      (HAL_SPI_RegisterCallback(_hspi, HAL_SPI_TX_COMPLETE_CB_ID,
                                dac8563SpiTxCompleteCallback) == HAL_OK) &&
      (HAL_SPI_RegisterCallback(_hspi, HAL_SPI_ERROR_CB_ID,
                                dac8563SpiErrorCallback) == HAL_OK);
#else
  (void)_hspi;
  return true;
#endif
}
}  // namespace

#if (USE_HAL_SPI_REGISTER_CALLBACKS != 1UL)
extern "C" void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *_hspi) {
  dac8563SpiTxCompleteCallback(_hspi);
}

extern "C" void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *_hspi) {
  dac8563SpiErrorCallback(_hspi);
}
#endif

DAC8563Data_s g_dac8563Data;

DAC8563::DAC8563() : _lastOutputUpdateTimeSec(getNowTimeSec()) {}

void DAC8563::init(SPI_HandleTypeDef *_hspi,
                   GPIO_TypeDef *_syncPort,
                   uint16_t _syncPin,
                   float _vref) {
  this->_hspi = _hspi;
  this->_syncPort = _syncPort;
  this->_syncPin = _syncPin;
  this->_vref = _vref;
  this->_initialized = false;
  this->_hasShadowState = false;
#if DAC8563_ENABLE_DEBUG
  this->_debugPhase01 = 0.0f;
#endif
  resetTxQueue();

  const bool syncValid = (_syncPort != nullptr) && (_syncPin != 0u);
  const bool hardwareConfigValid = isHardwareSpi3ConfigValid(_hspi);
  const bool dmaConfigReady = hardwareConfigValid && isHardwareSpi3DmaReady(_hspi);

  if (_txDmaBuf == nullptr) {
#ifdef SOC_DMA_SRAM_D2
    _txDmaBuf = static_cast<uint8_t *>(
        Dma::instance().ram_alloc(TX_FRAME_BYTES, DmaRam_e::SRAM_D2));
#endif
    if (_txDmaBuf == nullptr) {
      _txDmaBuf = static_cast<uint8_t *>(Dma::instance().ram_alloc(TX_FRAME_BYTES));
    }
  }

  const bool dmaBufferReady = isDmaAccessibleBuffer(_txDmaBuf, TX_FRAME_BYTES);
  bool callbacksReady = false;
  if (hardwareConfigValid && dmaConfigReady && dmaBufferReady) {
    callbacksReady = registerDac8563SpiCallbacks(_hspi);
  }

  if (!syncValid || !hardwareConfigValid || !dmaConfigReady || !dmaBufferReady ||
      !callbacksReady) {
    return;
  }

  deselect();
  HAL_Delay(POWER_ON_SETTLE_MS);

  _initialized = true;

  reset();
  _lastOutputUpdateTimeSec = getNowTimeSec();
}

void DAC8563::task() {
  service();

  if (!_initialized) {
    return;
  }

  const bool refEnable = g_dac8563Data.cmd.internalRefEnable;

  if (!_hasShadowState || refEnable != _shadowRefEnable) {
    if (queueInternalRef(refEnable)) {
      _shadowRefEnable = refEnable;
      _hasShadowState = true;
    }
    return;
  }

  const float nowTimeSec = getNowTimeSec();
  float targetA = g_dac8563Data.cmd.targetVoltageA;
  float targetB = g_dac8563Data.cmd.targetVoltageB;
  bool updateCommand = true;

#if DAC8563_ENABLE_DEBUG
  bool debugActive = false;
  if (!prepareDebugTargets(nowTimeSec, targetA, targetB, debugActive)) {
    return;
  }
  updateCommand = !debugActive;
#else
  if ((nowTimeSec - _lastOutputUpdateTimeSec) <
      (NON_DEBUG_UPDATE_INTERVAL_MS * MS_TO_S)) {
    return;
  }
  _lastOutputUpdateTimeSec = nowTimeSec;
#endif

  bool channelAOk = true;
  bool channelBOk = true;

  if (!_hasShadowState || voltageChanged(targetA, _shadowTargetA)) {
    channelAOk = setVoltageInternal(CHANNEL_A, targetA, updateCommand);
  }

  if (!_hasShadowState || voltageChanged(targetB, _shadowTargetB)) {
    channelBOk = setVoltageInternal(CHANNEL_B, targetB, updateCommand);
  }

  if (channelAOk) {
    _shadowTargetA = targetA;
  }

  if (channelBOk) {
    _shadowTargetB = targetB;
  }

  _hasShadowState = channelAOk && channelBOk;
  service();
}

void DAC8563::service() {
  pumpTxQueue();
}

void DAC8563::reset() {
  transmit24Bit(SOFTWARE_RESET, 0x00u, 0x0001u);
}

void DAC8563::setInternalRef(bool _enable) {
  g_dac8563Data.cmd.internalRefEnable = _enable;
  queueInternalRef(_enable);
}

bool DAC8563::queueInternalRef(bool _enable) {
  const bool queued =
      transmit24Bit(ENABLE_DISABLE_REF, 0x00u, _enable ? 0x0001u : 0x0000u);
  if (queued) {
    _shadowRefEnable = _enable;
  }
  return queued;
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

void DAC8563::writeRaw(CHANNEL _chan, uint16_t _value) {
  writeRawInternal(_chan, _value, true);
}

bool DAC8563::writeRawPair(uint16_t _valueA, uint16_t _valueB) {
  return writeRawPairInternal(_valueA, _valueB, true);
}

bool DAC8563::writeRawInternal(CHANNEL _chan, uint16_t _value,
                               bool _updateCommand) {
  (void)_updateCommand;

  if (!transmit24Bit(WRITE_INPUT_UPDATE_N, static_cast<uint8_t>(_chan), _value)) {
    return false;
  }

  const float outputVoltage =
      (_vref > 0.0f)
          ? ((static_cast<float>(_value) / DAC_MAX_CODE) * 2.0f - 1.0f) * _vref
          : 0.0f;

  if (_chan == CHANNEL_A) {
    _shadowTargetA = outputVoltage;
  } else if (_chan == CHANNEL_B) {
    _shadowTargetB = outputVoltage;
  }

  return true;
}

bool DAC8563::writeRawPairInternal(uint16_t _valueA, uint16_t _valueB,
                                   bool _updateCommand) {
  const TxFrame frames[] = {
      makeFrame(WRITE_INPUT_REG, static_cast<uint8_t>(CHANNEL_A), _valueA),
      makeFrame(WRITE_INPUT_UPDATE_ALL, static_cast<uint8_t>(CHANNEL_B), _valueB),
  };

  if (!enqueueFrames(frames, 2u)) {
    return false;
  }

  const float outputVoltageA =
      (_vref > 0.0f)
          ? ((static_cast<float>(_valueA) / DAC_MAX_CODE) * 2.0f - 1.0f) * _vref
          : 0.0f;
  const float outputVoltageB =
      (_vref > 0.0f)
          ? ((static_cast<float>(_valueB) / DAC_MAX_CODE) * 2.0f - 1.0f) * _vref
          : 0.0f;

  (void)_updateCommand;

  _shadowTargetA = outputVoltageA;
  _shadowTargetB = outputVoltageB;
  _hasShadowState = true;

  return true;
}

void DAC8563::setVoltage(CHANNEL _chan, float _voltage) {
  setVoltageInternal(_chan, _voltage, true);
}

bool DAC8563::setVoltagePair(float _voltageA, float _voltageB) {
  return setVoltagePairInternal(_voltageA, _voltageB, true);
}

bool DAC8563::outputVoltagePair(float _voltageA, float _voltageB) {
  return setVoltagePairInternal(_voltageA, _voltageB, false);
}

void DAC8563::setVoltageCalibration(CHANNEL _chan, float _gain,
                                    float _offsetVoltage) {
  Dac8563VoltageCalibration calibration{};
  calibration.enable = true;
  calibration.gain = _gain;
  calibration.offsetVoltage = _offsetVoltage;

  if (_chan == CHANNEL_A || _chan == CHANNEL_ALL) {
    g_dac8563Data.cmd.calibrationA = calibration;
  }

  if (_chan == CHANNEL_B || _chan == CHANNEL_ALL) {
    g_dac8563Data.cmd.calibrationB = calibration;
  }
}

void DAC8563::clearVoltageCalibration(CHANNEL _chan) {
  if (_chan == CHANNEL_A || _chan == CHANNEL_ALL) {
    g_dac8563Data.cmd.calibrationA = Dac8563VoltageCalibration{};
  }

  if (_chan == CHANNEL_B || _chan == CHANNEL_ALL) {
    g_dac8563Data.cmd.calibrationB = Dac8563VoltageCalibration{};
  }
}

bool DAC8563::setVoltageInternal(CHANNEL _chan, float _voltage,
                                 bool _updateCommand) {
  float targetVoltage = _voltage;
  if (_vref <= 0.0f) {
    targetVoltage = 0.0f;
  } else {
    targetVoltage = clampf(targetVoltage, -_vref, _vref);
  }

  float commandVoltage = calibratedCommandVoltage(_chan, targetVoltage);
  const uint16_t code = voltageToRaw(commandVoltage);

  if (_updateCommand) {
    if (_chan == CHANNEL_A) {
      g_dac8563Data.cmd.targetVoltageA = targetVoltage;
    } else if (_chan == CHANNEL_B) {
      g_dac8563Data.cmd.targetVoltageB = targetVoltage;
    }
  }

  const bool queued = writeRawInternal(_chan, code, _updateCommand);
  if (queued) {
    if (_chan == CHANNEL_A) {
      _shadowTargetA = targetVoltage;
    } else if (_chan == CHANNEL_B) {
      _shadowTargetB = targetVoltage;
    }
  }

  return queued;
}

bool DAC8563::setVoltagePairInternal(float _voltageA, float _voltageB,
                                     bool _updateCommand) {
  float targetVoltageA = _voltageA;
  float targetVoltageB = _voltageB;
  if (_vref <= 0.0f) {
    targetVoltageA = 0.0f;
    targetVoltageB = 0.0f;
  } else {
    targetVoltageA = clampf(targetVoltageA, -_vref, _vref);
    targetVoltageB = clampf(targetVoltageB, -_vref, _vref);
  }

  float commandVoltageA =
      calibratedCommandVoltage(CHANNEL_A, targetVoltageA);
  float commandVoltageB =
      calibratedCommandVoltage(CHANNEL_B, targetVoltageB);
  const uint16_t codeA = voltageToRaw(commandVoltageA);
  const uint16_t codeB = voltageToRaw(commandVoltageB);

  if (_updateCommand) {
    g_dac8563Data.cmd.targetVoltageA = targetVoltageA;
    g_dac8563Data.cmd.targetVoltageB = targetVoltageB;
  }

  const bool queued = writeRawPairInternal(codeA, codeB, _updateCommand);
  if (queued) {
    _shadowTargetA = targetVoltageA;
    _shadowTargetB = targetVoltageB;
  }

  return queued;
}

uint16_t DAC8563::voltageToRaw(float &_voltage) const {
  if (_vref <= 0.0f) {
    _voltage = 0.0f;
    return static_cast<uint16_t>(DAC_MAX_CODE * 0.5f);
  }

  _voltage = clampf(_voltage, -_vref, _vref);
  const float normalized = ((_voltage + _vref) / (2.0f * _vref)) * DAC_MAX_CODE;
  return static_cast<uint16_t>(std::lroundf(normalized));
}

float DAC8563::calibratedCommandVoltage(CHANNEL _chan,
                                        float _targetVoltage) const {
  if (_chan == CHANNEL_A) {
    return dac8563TargetToCommandVoltage(_targetVoltage,
                                         g_dac8563Data.cmd.calibrationA);
  }

  if (_chan == CHANNEL_B) {
    return dac8563TargetToCommandVoltage(_targetVoltage,
                                         g_dac8563Data.cmd.calibrationB);
  }

  return _targetVoltage;
}

bool DAC8563::canQueueOutputPair() const {
  return canQueueFrameCount(2u);
}

bool DAC8563::transmit24Bit(COMMAND _cmd, uint8_t _addr, uint16_t _data) {
  if (!_initialized) {
    return false;
  }

  return enqueueFrame(makeFrame(_cmd, _addr, _data));
}

DAC8563::TxFrame DAC8563::makeFrame(COMMAND _cmd, uint8_t _addr,
                                    uint16_t _data) const {
  const uint8_t cmd = static_cast<uint8_t>(_cmd) & CMD_MASK;
  const uint8_t addr = _addr & ADDR_MASK;
  const uint32_t frameWord =
      (static_cast<uint32_t>(cmd) << 19u) |
      (static_cast<uint32_t>(addr) << 16u) |
      static_cast<uint32_t>(_data);

  TxFrame frame{};
  frame.bytes[0] = static_cast<uint8_t>((frameWord >> 16u) & 0xFFu);
  frame.bytes[1] = static_cast<uint8_t>((frameWord >> 8u) & 0xFFu);
  frame.bytes[2] = static_cast<uint8_t>(frameWord & 0xFFu);

  return frame;
}

bool DAC8563::enqueueFrame(const TxFrame &_frame) {
  return enqueueFrames(&_frame, 1u);
}

bool DAC8563::enqueueFrames(const TxFrame *_frames, uint8_t _frameCount) {
  bool queued = false;
  const uint32_t primask = enterCriticalSection();

  const bool hasCapacity =
      (_frameCount > 0u) && (_frameCount <= TX_QUEUE_DEPTH) &&
      (_txQueuedCount <= static_cast<uint8_t>(TX_QUEUE_DEPTH - _frameCount));

  if (_initialized && _txDmaBuf != nullptr && _frames != nullptr && hasCapacity) {
    for (uint8_t i = 0u; i < _frameCount; ++i) {
      _txQueue[_txHead] = _frames[i];
      _txHead = nextQueueIndex(_txHead);
    }
    _txQueuedCount = static_cast<uint8_t>(_txQueuedCount + _frameCount);
    queued = true;
  }

  leaveCriticalSection(primask);

  if (queued) {
    pumpTxQueue();
  }

  return queued;
}

bool DAC8563::canQueueFrameCount(uint8_t _frameCount) const {
  const uint32_t primask = enterCriticalSection();
  const bool canQueue =
      _initialized && (_txDmaBuf != nullptr) &&
      (_frameCount > 0u) && (_frameCount <= TX_QUEUE_DEPTH) &&
      (_txQueuedCount <= static_cast<uint8_t>(TX_QUEUE_DEPTH - _frameCount));
  leaveCriticalSection(primask);
  return canQueue;
}

bool DAC8563::startNextDmaTransfer() {
  const uint32_t primask = enterCriticalSection();

  if (!_initialized || _txBusy || _txQueuedCount == 0u ||
      _txDmaBuf == nullptr || _hspi == nullptr) {
    leaveCriticalSection(primask);
    return false;
  }

  const uint8_t oldTail = _txTail;
  _activeTx = _txQueue[_txTail];
  _txTail = nextQueueIndex(_txTail);
  _txQueuedCount = static_cast<uint8_t>(_txQueuedCount - 1u);
  _txBusy = true;

  _txDmaBuf[0] = _activeTx.bytes[0];
  _txDmaBuf[1] = _activeTx.bytes[1];
  _txDmaBuf[2] = _activeTx.bytes[2];
  cleanDCacheForDma(_txDmaBuf, TX_FRAME_BYTES);

  syncGuardDelay();
  select();
  const HAL_StatusTypeDef status =
      HAL_SPI_Transmit_DMA(_hspi, _txDmaBuf, TX_FRAME_BYTES);

  if (status == HAL_OK) {
    leaveCriticalSection(primask);
    return true;
  }

  deselect();
  _txTail = oldTail;
  _txQueuedCount = static_cast<uint8_t>(_txQueuedCount + 1u);
  _txBusy = false;

  leaveCriticalSection(primask);
  return false;
}

void DAC8563::pumpTxQueue() {
  startNextDmaTransfer();
}

void DAC8563::resetTxQueue() {
  const uint32_t primask = enterCriticalSection();
  _txHead = 0u;
  _txTail = 0u;
  _txQueuedCount = 0u;
  _txBusy = false;
  _activeTx = TxFrame{};
  leaveCriticalSection(primask);
}

uint8_t DAC8563::nextQueueIndex(uint8_t _index) const {
  _index++;
  return (_index >= TX_QUEUE_DEPTH) ? 0u : _index;
}

void DAC8563::onTxCompleteFromIsr() {
  deselect();

  const uint32_t primask = enterCriticalSection();
  _txBusy = false;
  leaveCriticalSection(primask);

  pumpTxQueue();
}

void DAC8563::onTxErrorFromIsr() {
  deselect();

  const uint32_t primask = enterCriticalSection();
  _txBusy = false;
  leaveCriticalSection(primask);

  pumpTxQueue();
}

void DAC8563::select() {
  if (_syncPort != nullptr && _syncPin != 0u) {
    setPinLow(_syncPort, _syncPin);
  }
}

void DAC8563::deselect() {
  if (_syncPort != nullptr && _syncPin != 0u) {
    setPinHigh(_syncPort, _syncPin);
  }
}
