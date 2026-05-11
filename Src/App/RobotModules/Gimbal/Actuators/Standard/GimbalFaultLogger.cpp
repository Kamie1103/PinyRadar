#include "GimbalFaultLogger.hpp"

#include <algorithm>

#include "FreeRTOS.h"
#include "sdkconfig.h"
#include "task.h"

#if TARGET_STM32H723
#include "Soc.hpp"
#include HAL_INCLUDE
#endif

namespace GIMBAL {
namespace {

constexpr uint32_t FAULT_LOG_MAGIC = 0x47464C47U; // GFLG
constexpr uint32_t FAULT_LOG_VERSION = 1U;
constexpr uint32_t INVALID_TRIGGER_SAMPLE_INDEX = 0xFFFFFFFFU;

#if TARGET_STM32H723
constexpr uint32_t FAULT_LOG_FLASH_BASE = GIMBAL_FAULT_LOG_FLASH_BASE;
constexpr uint32_t FAULT_LOG_FLASH_SECTOR = FLASH_SECTOR_7;
constexpr uint32_t FAULT_LOG_FLASH_BANK = FLASH_BANK_1;
constexpr uint32_t FAULT_LOG_SLOT_SIZE = GIMBAL_FAULT_LOG_SLOT_SIZE;
constexpr uint32_t FAULT_LOG_SLOT_COUNT = GIMBAL_FAULT_LOG_SLOT_COUNT;
static_assert(sizeof(GimbalFaultRecord_s) <= FAULT_LOG_SLOT_SIZE);
static_assert((FAULT_LOG_SLOT_SIZE % 32U) == 0U);
#endif

uint32_t checksumRecord(const GimbalFaultRecord_s &_record)
{
    const auto *bytes = reinterpret_cast<const uint8_t *>(&_record);
    uint32_t hash = 2166136261UL;
    for (size_t i = 0; i < sizeof(GimbalFaultRecord_s); ++i) {
        hash ^= bytes[i];
        hash *= 16777619UL;
    }
    return hash;
}

bool isRetriggerAllowed(uint32_t _now, uint32_t _lastPersistTick)
{
    return _lastPersistTick == 0U ||
           (_now - _lastPersistTick) >= GIMBAL_FAULT_RETRIGGER_COOLDOWN_MS;
}

#if TARGET_STM32H723
const GimbalFaultRecordHeader_s &slotHeader(uint32_t _slot)
{
    const uint32_t address = FAULT_LOG_FLASH_BASE + (_slot * FAULT_LOG_SLOT_SIZE);
    return *reinterpret_cast<const GimbalFaultRecordHeader_s *>(address);
}

bool slotIsEmpty(uint32_t _slot)
{
    const auto *bytes = reinterpret_cast<const uint8_t *>(&slotHeader(_slot));
    for (size_t i = 0; i < sizeof(GimbalFaultRecordHeader_s); ++i) {
        if (bytes[i] != 0xFFU) {
            return false;
        }
    }
    return true;
}

bool slotIsValid(uint32_t _slot)
{
    const auto &header = slotHeader(_slot);
    return header.magic == FAULT_LOG_MAGIC &&
           header.version == FAULT_LOG_VERSION &&
           header.recordSize == sizeof(GimbalFaultRecord_s) &&
           header.sampleCount <= GIMBAL_FAULT_MAX_SAMPLES;
}

bool eraseLogSector()
{
    FLASH_EraseInitTypeDef erase{};
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Banks = FAULT_LOG_FLASH_BANK;
    erase.Sector = FAULT_LOG_FLASH_SECTOR;
    erase.NbSectors = 1U;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    uint32_t sectorError = 0U;
    return HAL_FLASHEx_Erase(&erase, &sectorError) == HAL_OK;
}

bool selectFlashSlot(uint32_t &_address, uint32_t &_sequence)
{
    uint32_t maxSequence = 0U;
    uint32_t emptySlot = FAULT_LOG_SLOT_COUNT;

    for (uint32_t slot = 0U; slot < FAULT_LOG_SLOT_COUNT; ++slot) {
        if (slotIsEmpty(slot)) {
            if (emptySlot == FAULT_LOG_SLOT_COUNT) {
                emptySlot = slot;
            }
            continue;
        }

        if (slotIsValid(slot)) {
            maxSequence = std::max(maxSequence, slotHeader(slot).sequence);
        }
    }

    if (emptySlot == FAULT_LOG_SLOT_COUNT) {
        if (!eraseLogSector()) {
            return false;
        }
        emptySlot = 0U;
    }

    _address = FAULT_LOG_FLASH_BASE + (emptySlot * FAULT_LOG_SLOT_SIZE);
    _sequence = maxSequence + 1U;
    return true;
}

bool programRecord(uint32_t _address, const GimbalFaultRecord_s &_record)
{
    const auto *bytes = reinterpret_cast<const uint8_t *>(&_record);
    for (uint32_t offset = 0U; offset < sizeof(GimbalFaultRecord_s); offset += 32U) {
        const auto dataAddress = reinterpret_cast<uint32_t>(&bytes[offset]);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, _address + offset,
                              dataAddress) != HAL_OK) {
            return false;
        }
    }
    return true;
}
#endif

} // namespace

namespace DebugData {
GimbalFaultLogDebug_s faultLog __attribute__((
        section(".ram_DMA.gimbal_fault_log_debug"), aligned(32))) {};
}

GimbalFaultLogger::GimbalFaultLogger()
{
    startPersistTask();
    refreshDebugView();
}

GimbalFaultLogger &GimbalFaultLogger::instance()
{
    static GimbalFaultLogger logger __attribute__((
            section(".ram_DMA.gimbal_fault_logger"), aligned(32)));
    return logger;
}

void GimbalFaultLogger::markEvent(uint32_t _reasonFlags)
{
    pendingEventFlags_ |= _reasonFlags;
}

void GimbalFaultLogger::observe(const GimbalFaultRuntime_s &_runtime,
                                uint32_t _reasonFlags)
{
    const uint32_t eventFlags = pendingEventFlags_ | _reasonFlags;
    pendingEventFlags_ = 0U;

    const bool forceSample = eventFlags != GIMBAL_FAULT_REASON_NONE ||
                             captureState_ != CaptureState_e::IDLE;
    if (!forceSample && lastSampleTick_ != 0U &&
        (_runtime.tick - lastSampleTick_) < GIMBAL_FAULT_SAMPLE_INTERVAL_MS) {
        return;
    }
    lastSampleTick_ = _runtime.tick;

    const uint32_t detectedFlags = detectRuntimeReasons(_runtime, eventFlags);
    const uint16_t sampleIndex = pushSample(makeSample(_runtime, detectedFlags));
    status_.bufferedSamples = count_;

    const uint32_t lastQueuedOrPersisted =
            std::max(status_.lastPersistTick, lastCaptureQueueTick_);
    if (detectedFlags != GIMBAL_FAULT_REASON_NONE &&
        captureState_ == CaptureState_e::IDLE &&
        isRetriggerAllowed(_runtime.tick, lastQueuedOrPersisted)) {
        startPostTrigger(detectedFlags, _runtime.tick, sampleIndex);
    }

    updatePostTrigger();
    serviceDebugView();
}

uint32_t GimbalFaultLogger::detectRuntimeReasons(const GimbalFaultRuntime_s &_runtime,
                                                 uint32_t _eventFlags)
{
    uint32_t reasonFlags = _eventFlags;

    if (_runtime.yawErrorState != 0U &&
        _runtime.yawErrorState != lastYawErrorState_) {
        reasonFlags |= GIMBAL_FAULT_REASON_YAW_ERROR;
        if ((_runtime.yawErrorState & GIMBAL_FAULT_ENCODER_ERROR_MASK) != 0U) {
            reasonFlags |= GIMBAL_FAULT_REASON_YAW_ENCODER_ERROR;
        }
    }
    if (_runtime.pitchErrorState != 0U &&
        _runtime.pitchErrorState != lastPitchErrorState_) {
        reasonFlags |= GIMBAL_FAULT_REASON_PITCH_ERROR;
        if ((_runtime.pitchErrorState & GIMBAL_FAULT_ENCODER_ERROR_MASK) != 0U) {
            reasonFlags |= GIMBAL_FAULT_REASON_PITCH_ENCODER_ERROR;
        }
    }

    if (_runtime.visionRxDropCount != lastVisionRxDropCount_) {
        reasonFlags |= GIMBAL_FAULT_REASON_VISION_RX_DROP;
    }
    if (_runtime.yawTxFailCount != lastYawTxFailCount_) {
        reasonFlags |= GIMBAL_FAULT_REASON_YAW_CAN_TX_FAIL;
    }
    if (_runtime.pitchTxFailCount != lastPitchTxFailCount_) {
        reasonFlags |= GIMBAL_FAULT_REASON_PITCH_CAN_TX_FAIL;
    }
    if (_runtime.canTxFailCount != lastCanTxFailCount_) {
        reasonFlags |= GIMBAL_FAULT_REASON_CAN_TX_FAIL;
    }
    if (_runtime.canBusOffCount != lastCanBusOffCount_) {
        reasonFlags |= GIMBAL_FAULT_REASON_CAN_BUS_OFF;
    }
    if (_runtime.canErrorStatusCount != lastCanErrorStatusCount_) {
        reasonFlags |= GIMBAL_FAULT_REASON_CAN_ERROR_STATUS;
    }

    lastYawErrorState_ = _runtime.yawErrorState;
    lastPitchErrorState_ = _runtime.pitchErrorState;
    lastVisionRxDropCount_ = _runtime.visionRxDropCount;
    lastYawTxFailCount_ = _runtime.yawTxFailCount;
    lastPitchTxFailCount_ = _runtime.pitchTxFailCount;
    lastCanTxFailCount_ = _runtime.canTxFailCount;
    lastCanBusOffCount_ = _runtime.canBusOffCount;
    lastCanErrorStatusCount_ = _runtime.canErrorStatusCount;

    return reasonFlags;
}

GimbalFaultSample_s GimbalFaultLogger::makeSample(
        const GimbalFaultRuntime_s &_runtime, uint32_t _reasonFlags) const
{
    GimbalFaultSample_s sample{};
    sample.tick = _runtime.tick;
    sample.reasonFlags = _reasonFlags;
    sample.pcTimestamp = _runtime.pcTimestamp;
    sample.pcYawDeg = _runtime.pcYawDeg;
    sample.pcPitchDeg = _runtime.pcPitchDeg;
    sample.targetYawRad = _runtime.targetYawRad;
    sample.targetPitchRad = _runtime.targetPitchRad;
    sample.measuredYawRad = _runtime.measuredYawRad;
    sample.measuredPitchRad = _runtime.measuredPitchRad;
    sample.yawVelocityRadps = _runtime.yawVelocityRadps;
    sample.pitchVelocityRadps = _runtime.pitchVelocityRadps;
    sample.yawCurrentA = _runtime.yawCurrentA;
    sample.pitchCurrentA = _runtime.pitchCurrentA;
    sample.yawTemperatureC = _runtime.yawTemperatureC;
    sample.pitchTemperatureC = _runtime.pitchTemperatureC;
    sample.yawTxFailCount = _runtime.yawTxFailCount;
    sample.pitchTxFailCount = _runtime.pitchTxFailCount;
    sample.visionRxDropCount = _runtime.visionRxDropCount;
    sample.canTxFailCount = _runtime.canTxFailCount;
    sample.canBusOffCount = _runtime.canBusOffCount;
    sample.canErrorStatusCount = _runtime.canErrorStatusCount;
    sample.lastCanErrorStatus = _runtime.lastCanErrorStatus;
    sample.yawErrorState = _runtime.yawErrorState;
    sample.pitchErrorState = _runtime.pitchErrorState;
    sample.controlState = _runtime.controlState;
    sample.pcEnable = _runtime.pcEnable;
    sample.pcSetzero = _runtime.pcSetzero;
    sample.pcMotorReset = _runtime.pcMotorReset;
    return sample;
}

uint16_t GimbalFaultLogger::pushSample(const GimbalFaultSample_s &_sample)
{
    const uint16_t writtenIndex = writeIndex_;
    ring_[writeIndex_] = _sample;
    writeIndex_ = static_cast<uint16_t>((writeIndex_ + 1U) %
                                        GIMBAL_FAULT_MAX_SAMPLES);
    if (count_ < GIMBAL_FAULT_MAX_SAMPLES) {
        ++count_;
    }
    return writtenIndex;
}

void GimbalFaultLogger::startPostTrigger(uint32_t _reasonFlags, uint32_t _tick,
                                         uint16_t _triggerRingIndex)
{
    captureState_ = CaptureState_e::POST_TRIGGER;
    postSamplesRemaining_ = GIMBAL_FAULT_POST_TRIGGER_SAMPLES;
    triggerRingIndex_ = _triggerRingIndex;
    status_.captureActive = true;
    status_.activeReasonFlags = _reasonFlags;
    status_.lastReasonFlags = _reasonFlags;
    status_.lastTriggerTick = _tick;
}

void GimbalFaultLogger::updatePostTrigger()
{
    if (captureState_ != CaptureState_e::POST_TRIGGER) {
        return;
    }

    if (postSamplesRemaining_ > 0U) {
        --postSamplesRemaining_;
        return;
    }

    const bool queued = queueCurrentRecord();
    lastCaptureQueueTick_ = status_.lastTriggerTick;
    if (queued) {
        ++status_.queueOkCount;
        status_.lastQueuedTick = status_.lastTriggerTick;
    } else {
        ++status_.queueDropCount;
    }

    captureState_ = CaptureState_e::IDLE;
    postSamplesRemaining_ = 0U;
    status_.captureActive = false;
    status_.activeReasonFlags = GIMBAL_FAULT_REASON_NONE;
}

bool GimbalFaultLogger::queueCurrentRecord()
{
    auto *recordBytes = reinterpret_cast<uint8_t *>(&recordBuffer_);
    std::fill(recordBytes, recordBytes + sizeof(recordBuffer_), 0xFFU);

    auto &header = recordBuffer_.header;
    header.magic = FAULT_LOG_MAGIC;
    header.version = FAULT_LOG_VERSION;
    header.recordSize = sizeof(GimbalFaultRecord_s);
    header.reasonFlags = status_.activeReasonFlags;
    header.triggerTick = status_.lastTriggerTick;
    header.persistedTick = lastSampleTick_;
    header.sampleCount = count_;
    header.triggerSampleIndex = INVALID_TRIGGER_SAMPLE_INDEX;
    header.checksum = 0U;

    const uint16_t startIndex = count_ == GIMBAL_FAULT_MAX_SAMPLES ?
                                       writeIndex_ :
                                       0U;
    for (uint16_t i = 0U; i < count_; ++i) {
        const uint16_t ringIndex = static_cast<uint16_t>(
                (startIndex + i) % GIMBAL_FAULT_MAX_SAMPLES);
        recordBuffer_.samples[i] = ring_[ringIndex];
        if (ringIndex == triggerRingIndex_) {
            header.triggerSampleIndex = i;
        }
    }

    header.checksum = checksumRecord(recordBuffer_);
    return queueRecordForPersist(recordBuffer_);
}

bool GimbalFaultLogger::queueRecordForPersist(const GimbalFaultRecord_s &_record)
{
#if TARGET_STM32H723
    if (!status_.persistTaskStarted) {
        startPersistTask();
    }

    if (pendingRecordValid_ || status_.persistBusy ||
        persistTaskHandle_ == nullptr) {
        return false;
    }

    pendingRecord_ = _record;
    pendingRecordValid_ = true;
    status_.persistPending = true;
    xTaskNotifyGive(persistTaskHandle_);
    return true;
#else
    (void)_record;
    status_.lastFlashStatus = 0xFFFFFFFFU;
    return false;
#endif
}

void GimbalFaultLogger::startPersistTask()
{
#if TARGET_STM32H723
    if (persistTaskHandle_ != nullptr) {
        status_.persistTaskStarted = true;
        return;
    }

    persistTaskHandle_ = xTaskCreateStatic(
            persistTaskEntry, "GimbalFaultLogTask",
            PERSIST_TASK_STACK_WORDS, this,
            static_cast<UBaseType_t>(tskIDLE_PRIORITY + 1U),
            persistTaskStack_, &persistTaskTcb_);
    status_.persistTaskStarted = persistTaskHandle_ != nullptr;
#else
    status_.persistTaskStarted = false;
#endif
}

void GimbalFaultLogger::persistTaskEntry(void *_param)
{
    static_cast<GimbalFaultLogger *>(_param)->persistTask();
}

void GimbalFaultLogger::persistTask()
{
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (!pendingRecordValid_) {
            continue;
        }

        waitForStartupGuard();
        persistPendingRecord();
    }
}

void GimbalFaultLogger::waitForStartupGuard()
{
    const TickType_t guardTicks =
            pdMS_TO_TICKS(GIMBAL_FAULT_FLASH_STARTUP_GUARD_MS);
    const TickType_t now = xTaskGetTickCount();
    if (now < guardTicks) {
        ++status_.startupGuardDelayCount;
        vTaskDelay(guardTicks - now);
    }
}

void GimbalFaultLogger::persistPendingRecord()
{
    status_.persistPending = pendingRecordValid_;
    if (!pendingRecordValid_) {
        return;
    }

    status_.persistBusy = true;
    const uint32_t triggerTick = pendingRecord_.header.triggerTick;
    const bool persisted = writeRecordToFlash(pendingRecord_);
    if (persisted) {
        ++status_.persistOkCount;
        status_.lastPersistTick = triggerTick;
    } else {
        ++status_.persistFailCount;
    }

    pendingRecordValid_ = false;
    status_.persistPending = false;
    status_.persistBusy = false;
    refreshDebugView();
}

void GimbalFaultLogger::serviceDebugView()
{
    DebugData::faultLog.status = status_;
    if (DebugData::faultLog.reloadRequest == 0U) {
        return;
    }

    DebugData::faultLog.reloadRequest = 0U;
    refreshDebugView();
}

void GimbalFaultLogger::refreshDebugView()
{
    auto &debug = DebugData::faultLog;
    debug.status = status_;
    ++debug.refreshCount;

    if (status_.persistBusy) {
        ++debug.refreshSkippedBusyCount;
        return;
    }

    debug.validMask = 0U;
    debug.emptyMask = 0U;
    debug.latestSlot = 0xFFFFFFFFU;
    debug.latestSequence = 0U;
    debug.latestHeader = {};
    debug.latestRecordPtr = nullptr;
    debug.latestValid = false;
    debug.windowStartIndex = 0U;
    debug.windowCount = 0U;
    std::fill(debug.triggerWindow.begin(), debug.triggerWindow.end(),
              GimbalFaultSample_s{});

#if TARGET_STM32H723
    for (uint32_t slot = 0U; slot < FAULT_LOG_SLOT_COUNT; ++slot) {
        auto &slotDebug = debug.slots[slot];
        const uint32_t address = FAULT_LOG_FLASH_BASE + (slot * FAULT_LOG_SLOT_SIZE);
        slotDebug = {};
        slotDebug.address = address;
        slotDebug.empty = slotIsEmpty(slot);
        if (slotDebug.empty) {
            debug.emptyMask |= (1UL << slot);
            continue;
        }

        const auto &header = slotHeader(slot);
        slotDebug.valid = slotIsValid(slot);
        slotDebug.sequence = header.sequence;
        slotDebug.reasonFlags = header.reasonFlags;
        slotDebug.triggerTick = header.triggerTick;
        slotDebug.persistedTick = header.persistedTick;
        slotDebug.sampleCount = header.sampleCount;
        slotDebug.triggerSampleIndex = header.triggerSampleIndex;
        if (!slotDebug.valid) {
            continue;
        }

        debug.validMask |= (1UL << slot);
        if (!debug.latestValid || header.sequence > debug.latestSequence) {
            debug.latestValid = true;
            debug.latestSlot = slot;
            debug.latestSequence = header.sequence;
            debug.latestHeader = header;
            debug.latestRecordPtr =
                    reinterpret_cast<const GimbalFaultRecord_s *>(address);
        }
    }

    if (!debug.latestValid || debug.latestRecordPtr == nullptr) {
        return;
    }

    const uint32_t sampleCount = std::min<uint32_t>(
            debug.latestHeader.sampleCount, GIMBAL_FAULT_MAX_SAMPLES);
    if (sampleCount == 0U) {
        return;
    }

    uint32_t triggerIndex = debug.latestHeader.triggerSampleIndex;
    if (triggerIndex >= sampleCount) {
        triggerIndex = 0U;
    }

    uint32_t startIndex = triggerIndex > (GIMBAL_FAULT_DEBUG_WINDOW_SAMPLES / 2U) ?
                                  triggerIndex - (GIMBAL_FAULT_DEBUG_WINDOW_SAMPLES / 2U) :
                                  0U;
    if (startIndex + GIMBAL_FAULT_DEBUG_WINDOW_SAMPLES > sampleCount) {
        startIndex = sampleCount > GIMBAL_FAULT_DEBUG_WINDOW_SAMPLES ?
                             sampleCount - GIMBAL_FAULT_DEBUG_WINDOW_SAMPLES :
                             0U;
    }

    const uint32_t windowCount = std::min<uint32_t>(
            GIMBAL_FAULT_DEBUG_WINDOW_SAMPLES, sampleCount - startIndex);
    debug.windowStartIndex = startIndex;
    debug.windowCount = windowCount;
    for (uint32_t i = 0U; i < windowCount; ++i) {
        debug.triggerWindow[i] = debug.latestRecordPtr->samples[startIndex + i];
    }
#endif
}

bool GimbalFaultLogger::writeRecordToFlash(GimbalFaultRecord_s &_record)
{
#if TARGET_STM32H723
    uint32_t address = 0U;
    uint32_t sequence = 0U;

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS_BANK1 | FLASH_FLAG_EOP_BANK1);

    bool ok = selectFlashSlot(address, sequence);
    if (ok) {
        _record.header.sequence = sequence;
        _record.header.checksum = 0U;
        _record.header.checksum = checksumRecord(_record);
        ok = programRecord(address, _record);
    }

    status_.lastFlashStatus = HAL_FLASH_GetError();
    HAL_FLASH_Lock();

    if (ok) {
        status_.persistSequence = sequence;
    }
    return ok;
#else
    (void)_record;
    status_.lastFlashStatus = 0xFFFFFFFFU;
    return false;
#endif
}

} // namespace GIMBAL
