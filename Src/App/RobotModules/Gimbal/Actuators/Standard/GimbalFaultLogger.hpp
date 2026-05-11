#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "FreeRTOS.h"
#include "task.h"

namespace GIMBAL {

inline constexpr uint32_t GIMBAL_FAULT_REASON_NONE = 0U;
inline constexpr uint32_t GIMBAL_FAULT_REASON_YAW_ERROR = 1U << 0U;
inline constexpr uint32_t GIMBAL_FAULT_REASON_PITCH_ERROR = 1U << 1U;
inline constexpr uint32_t GIMBAL_FAULT_REASON_YAW_ENCODER_ERROR = 1U << 2U;
inline constexpr uint32_t GIMBAL_FAULT_REASON_PITCH_ENCODER_ERROR = 1U << 3U;
inline constexpr uint32_t GIMBAL_FAULT_REASON_VISION_NON_FINITE = 1U << 4U;
inline constexpr uint32_t GIMBAL_FAULT_REASON_VISION_TARGET_CLAMPED = 1U << 5U;
inline constexpr uint32_t GIMBAL_FAULT_REASON_VISION_SETZERO = 1U << 6U;
inline constexpr uint32_t GIMBAL_FAULT_REASON_VISION_MOTOR_RESET = 1U << 7U;
inline constexpr uint32_t GIMBAL_FAULT_REASON_VISION_RX_DROP = 1U << 8U;
inline constexpr uint32_t GIMBAL_FAULT_REASON_YAW_CAN_TX_FAIL = 1U << 9U;
inline constexpr uint32_t GIMBAL_FAULT_REASON_PITCH_CAN_TX_FAIL = 1U << 10U;
inline constexpr uint32_t GIMBAL_FAULT_REASON_CAN_TX_FAIL = 1U << 11U;
inline constexpr uint32_t GIMBAL_FAULT_REASON_CAN_BUS_OFF = 1U << 12U;
inline constexpr uint32_t GIMBAL_FAULT_REASON_CAN_ERROR_STATUS = 1U << 13U;
inline constexpr uint32_t GIMBAL_FAULT_REASON_VISION_TIMESTAMP_ANOMALY = 1U << 14U;
inline constexpr uint32_t GIMBAL_FAULT_REASON_VISION_TARGET_SLEW_LIMITED = 1U << 15U;
inline constexpr uint32_t GIMBAL_FAULT_REASON_VISION_COMMAND_COOLDOWN = 1U << 16U;
inline constexpr uint32_t GIMBAL_FAULT_REASON_MOTOR_ERROR_STOP = 1U << 17U;
inline constexpr uint32_t GIMBAL_FAULT_REASON_VISION_SETZERO_DEBOUNCE = 1U << 18U;
inline constexpr uint32_t GIMBAL_FAULT_REASON_VISION_MOTOR_RESET_DEBOUNCE = 1U << 19U;

inline constexpr uint32_t GIMBAL_FAULT_ENCODER_ERROR_MASK = 0x6000U;
inline constexpr uint16_t GIMBAL_FAULT_MAX_SAMPLES = 256U;
inline constexpr uint32_t GIMBAL_FAULT_SAMPLE_INTERVAL_MS = 10U;
inline constexpr uint16_t GIMBAL_FAULT_POST_TRIGGER_SAMPLES = 150U;
inline constexpr uint32_t GIMBAL_FAULT_RETRIGGER_COOLDOWN_MS = 60000U;
inline constexpr uint32_t GIMBAL_FAULT_FLASH_STARTUP_GUARD_MS = 3000U;
inline constexpr uint32_t GIMBAL_FAULT_LOG_FLASH_BASE = 0x080E0000U;
inline constexpr uint32_t GIMBAL_FAULT_LOG_SLOT_SIZE = 32768U;
inline constexpr uint32_t GIMBAL_FAULT_LOG_SLOT_COUNT = 4U;
inline constexpr uint16_t GIMBAL_FAULT_DEBUG_WINDOW_SAMPLES = 32U;

struct GimbalFaultRuntime_s {
    uint32_t tick = 0U;
    uint32_t pcTimestamp = 0U;
    uint32_t visionRxDropCount = 0U;
    uint32_t yawTxFailCount = 0U;
    uint32_t pitchTxFailCount = 0U;
    uint32_t canTxFailCount = 0U;
    uint32_t canBusOffCount = 0U;
    uint32_t canErrorStatusCount = 0U;
    uint32_t lastCanErrorStatus = 0U;

    float pcYawDeg = 0.0f;
    float pcPitchDeg = 0.0f;
    float targetYawRad = 0.0f;
    float targetPitchRad = 0.0f;
    float measuredYawRad = 0.0f;
    float measuredPitchRad = 0.0f;
    float yawVelocityRadps = 0.0f;
    float pitchVelocityRadps = 0.0f;
    float yawCurrentA = 0.0f;
    float pitchCurrentA = 0.0f;
    float yawTemperatureC = 0.0f;
    float pitchTemperatureC = 0.0f;

    uint16_t yawErrorState = 0U;
    uint16_t pitchErrorState = 0U;
    uint8_t controlState = 0U;
    uint8_t pcEnable = 0U;
    uint8_t pcSetzero = 0U;
    uint8_t pcMotorReset = 0U;
};

struct GimbalFaultSample_s {
    uint32_t tick = 0U;
    uint32_t reasonFlags = 0U;
    uint32_t pcTimestamp = 0U;

    float pcYawDeg = 0.0f;
    float pcPitchDeg = 0.0f;
    float targetYawRad = 0.0f;
    float targetPitchRad = 0.0f;
    float measuredYawRad = 0.0f;
    float measuredPitchRad = 0.0f;
    float yawVelocityRadps = 0.0f;
    float pitchVelocityRadps = 0.0f;
    float yawCurrentA = 0.0f;
    float pitchCurrentA = 0.0f;
    float yawTemperatureC = 0.0f;
    float pitchTemperatureC = 0.0f;

    uint32_t yawTxFailCount = 0U;
    uint32_t pitchTxFailCount = 0U;
    uint32_t visionRxDropCount = 0U;
    uint32_t canTxFailCount = 0U;
    uint32_t canBusOffCount = 0U;
    uint32_t canErrorStatusCount = 0U;
    uint32_t lastCanErrorStatus = 0U;

    uint16_t yawErrorState = 0U;
    uint16_t pitchErrorState = 0U;
    uint8_t controlState = 0U;
    uint8_t pcEnable = 0U;
    uint8_t pcSetzero = 0U;
    uint8_t pcMotorReset = 0U;
};

static_assert(sizeof(GimbalFaultSample_s) == 96U);

struct GimbalFaultRecordHeader_s {
    uint32_t magic = 0U;
    uint32_t version = 0U;
    uint32_t recordSize = 0U;
    uint32_t sequence = 0U;
    uint32_t reasonFlags = 0U;
    uint32_t triggerTick = 0U;
    uint32_t persistedTick = 0U;
    uint32_t sampleCount = 0U;
    uint32_t triggerSampleIndex = 0U;
    uint32_t checksum = 0U;
    uint32_t reserved[6] = {};
};

static_assert(sizeof(GimbalFaultRecordHeader_s) == 64U);

struct alignas(32) GimbalFaultRecord_s {
    GimbalFaultRecordHeader_s header{};
    std::array<GimbalFaultSample_s, GIMBAL_FAULT_MAX_SAMPLES> samples{};
};

static_assert((sizeof(GimbalFaultRecord_s) % 32U) == 0U);
static_assert(sizeof(GimbalFaultRecord_s) <= 32768U);

struct GimbalFaultLoggerStatus_s {
    uint32_t lastReasonFlags = 0U;
    uint32_t activeReasonFlags = 0U;
    uint32_t lastTriggerTick = 0U;
    uint32_t lastQueuedTick = 0U;
    uint32_t lastPersistTick = 0U;
    uint32_t persistSequence = 0U;
    uint32_t queueOkCount = 0U;
    uint32_t queueDropCount = 0U;
    uint32_t persistOkCount = 0U;
    uint32_t persistFailCount = 0U;
    uint32_t startupGuardDelayCount = 0U;
    uint32_t lastFlashStatus = 0U;
    uint16_t bufferedSamples = 0U;
    bool captureActive = false;
    bool persistPending = false;
    bool persistBusy = false;
    bool persistTaskStarted = false;
};

struct GimbalFaultLogSlotDebug_s {
    uint32_t address = 0U;
    uint32_t sequence = 0U;
    uint32_t reasonFlags = 0U;
    uint32_t triggerTick = 0U;
    uint32_t persistedTick = 0U;
    uint32_t sampleCount = 0U;
    uint32_t triggerSampleIndex = 0U;
    bool empty = false;
    bool valid = false;
};

struct GimbalFaultLogDebug_s {
    GimbalFaultLoggerStatus_s status{};
    std::array<GimbalFaultLogSlotDebug_s, GIMBAL_FAULT_LOG_SLOT_COUNT> slots{};
    GimbalFaultRecordHeader_s latestHeader{};
    const GimbalFaultRecord_s *latestRecordPtr = nullptr;
    std::array<GimbalFaultSample_s, GIMBAL_FAULT_DEBUG_WINDOW_SAMPLES> triggerWindow{};
    uint32_t validMask = 0U;
    uint32_t emptyMask = 0U;
    uint32_t latestSlot = 0xFFFFFFFFU;
    uint32_t latestSequence = 0U;
    uint32_t windowStartIndex = 0U;
    uint32_t windowCount = 0U;
    uint32_t refreshCount = 0U;
    uint32_t refreshSkippedBusyCount = 0U;
    volatile uint32_t reloadRequest = 0U;
    bool latestValid = false;
};

namespace DebugData {
extern GimbalFaultLogDebug_s faultLog;
}

class GimbalFaultLogger {
public:
    static GimbalFaultLogger &instance();

    void markEvent(uint32_t _reasonFlags);
    void observe(const GimbalFaultRuntime_s &_runtime,
                 uint32_t _reasonFlags = GIMBAL_FAULT_REASON_NONE);

    const GimbalFaultLoggerStatus_s &status() const { return status_; }

private:
    static constexpr uint32_t PERSIST_TASK_STACK_WORDS = 512U;

    enum class CaptureState_e : uint8_t {
        IDLE = 0,
        POST_TRIGGER = 1,
    };

    GimbalFaultLogger();

    uint32_t detectRuntimeReasons(const GimbalFaultRuntime_s &_runtime,
                                  uint32_t _eventFlags);
    GimbalFaultSample_s makeSample(const GimbalFaultRuntime_s &_runtime,
                                   uint32_t _reasonFlags) const;
    uint16_t pushSample(const GimbalFaultSample_s &_sample);
    void startPostTrigger(uint32_t _reasonFlags, uint32_t _tick,
                          uint16_t _triggerRingIndex);
    void updatePostTrigger();
    bool queueCurrentRecord();
    bool queueRecordForPersist(const GimbalFaultRecord_s &_record);
    void startPersistTask();
    static void persistTaskEntry(void *_param);
    void persistTask();
    void waitForStartupGuard();
    void persistPendingRecord();
    void serviceDebugView();
    void refreshDebugView();
    bool writeRecordToFlash(GimbalFaultRecord_s &_record);

    std::array<GimbalFaultSample_s, GIMBAL_FAULT_MAX_SAMPLES> ring_{};
    GimbalFaultRecord_s recordBuffer_{};
    GimbalFaultRecord_s pendingRecord_{};
    GimbalFaultLoggerStatus_s status_{};
    StackType_t persistTaskStack_[PERSIST_TASK_STACK_WORDS]{};
    StaticTask_t persistTaskTcb_{};
    TaskHandle_t persistTaskHandle_ = nullptr;

    uint16_t writeIndex_ = 0U;
    uint16_t count_ = 0U;
    uint16_t triggerRingIndex_ = 0U;
    uint16_t postSamplesRemaining_ = 0U;
    uint32_t lastSampleTick_ = 0U;
    uint32_t pendingEventFlags_ = 0U;
    uint32_t lastCaptureQueueTick_ = 0U;
    uint32_t lastYawTxFailCount_ = 0U;
    uint32_t lastPitchTxFailCount_ = 0U;
    uint32_t lastVisionRxDropCount_ = 0U;
    uint32_t lastCanTxFailCount_ = 0U;
    uint32_t lastCanBusOffCount_ = 0U;
    uint32_t lastCanErrorStatusCount_ = 0U;
    uint16_t lastYawErrorState_ = 0U;
    uint16_t lastPitchErrorState_ = 0U;
    bool pendingRecordValid_ = false;
    CaptureState_e captureState_ = CaptureState_e::IDLE;
};

} // namespace GIMBAL
