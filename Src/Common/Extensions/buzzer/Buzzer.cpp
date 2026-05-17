#include "Buzzer.hpp"
#include <memory>
#include <new>

namespace BUZZER {

Buzzer::Buzzer(TIM_HandleTypeDef *_htim, uint32_t _channel, uint32_t _timerFreq)
        : Task("BuzzerTask", TaskPriority_e::MID5)
        , pwm_(_htim, _channel)
        , timerFreq_(_timerFreq)
        , queue_(xQueueCreate(10, sizeof(Note_s)))
{
    setPSC(PSC);
    disable();
};

Buzzer ::~Buzzer()
{
    disable();
    if (queue_ != nullptr) {
        vQueueDelete(queue_);
    }
}

void Buzzer::enable() { pwm_.start(); }
void Buzzer::disable() { pwm_.stop(); }

void Buzzer::setPSC(uint32_t _psc)
{
    prescaler_ = _psc;
    pwm_.setPrescaler(prescaler_ - 1);
}

void Buzzer::play()
{
    if (note_.tone == Tone_e::REST) {
        pwm_.setDutyCycle(0);
        vTaskDelay(note_.duration / portTICK_PERIOD_MS);
        return;
    }

    disable();

    uint16_t freq = static_cast<uint16_t>(note_.tone);
    uint32_t delay = note_.duration / portTICK_PERIOD_MS;
    uint32_t period = (timerFreq_ / (freq * prescaler_)) - 1;
    pwm_.setAutoLoader(period);
    pwm_.setDutyCycle(period / 2);

    enable();

    vTaskDelay(delay);
    pwm_.setDutyCycle(0);
}

void Buzzer::task()
{
    while (true) {
        if (queue_ == nullptr) {
            vTaskDelay(pdMS_TO_TICKS(1000U));
            continue;
        }
        if (xQueueReceive(queue_, &note_, portMAX_DELAY) == pdPASS) {
            play();
        }
    }
}

void Buzzer::playNote(const Note_s &_note)
{
    if (queue_ == nullptr) {
        return;
    }
    xQueueSend(queue_, &_note, 0);
}

void Buzzer::playNote(Tone_e _tone, uint16_t _dura)
{
    Note_s note{ _tone, _dura };
    playNote(note);
}

void Buzzer::playSequenceTask(void *_params)
{
    std::unique_ptr<PlaySequenceParams_s> p(static_cast<PlaySequenceParams_s *>(_params));
    if (p == nullptr || p->buzzer == nullptr ||
        p->buzzer->getQueue() == nullptr || p->sequence == nullptr) {
        vTaskDelete(nullptr);
        return;
    }
    for (size_t i = 0; i < p->noteNum; ++i) {
        xQueueSend(p->buzzer->getQueue(), &(p->sequence[i]), portMAX_DELAY);
        vTaskDelay(1);
    }
    vTaskDelete(nullptr);
}

void Buzzer::playSequence(const Note_s *_sequence, size_t _noteNum)
{
    if (queue_ == nullptr || _sequence == nullptr || _noteNum == 0U) {
        return;
    }

    if (shouldQueueSequenceInline(xTaskGetSchedulerState())) {
        for (size_t i = 0; i < _noteNum; ++i) {
            if (xQueueSend(queue_, &_sequence[i], 0) != pdPASS) {
                break;
            }
        }
        return;
    }

    auto p = std::unique_ptr<PlaySequenceParams_s>(
            new (std::nothrow) PlaySequenceParams_s{});
    if (p == nullptr) {
        return;
    }
    p->buzzer = this;
    p->sequence = _sequence;
    p->noteNum = _noteNum;
    if (xTaskCreate(Buzzer::playSequenceTask, "PlaySequenceTask", 256,
                    p.get(), static_cast<uint8_t>(TaskPriority_e::MID5),
                    nullptr) == pdPASS) {
        p.release();
    }
}

} // namespace BUZZER
