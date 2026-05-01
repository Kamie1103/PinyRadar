#pragma once

#include "Standard.hpp"
#include "FSMState.hpp"

namespace GIMBAL {

class StopState : public FSMState<FSMState_e> {
public:
    StopState(Standard *_gimbal) : FSMState<FSMState_e>(FSMState_e::STOP), gimbal_(_gimbal) {}

    void enter() final {}

    void run() final { gimbal_->stop(); }

    void exit() final {}

    FSMState_e checkChange() final
    {
        if (gimbal_->controlState() == FSMState_e::RUN)
            return FSMState_e::RUN;
        if (gimbal_->controlState() == FSMState_e::AUTO)
            return FSMState_e::AUTO;
        if (gimbal_->controlState() == FSMState_e::INSPECT)
            return FSMState_e::INSPECT;
        return FSMState_e::STOP;
    }

private:
    Standard *gimbal_;
};

class RunState : public FSMState<FSMState_e> {
public:
    RunState(Standard *_gimbal) : FSMState<FSMState_e>(FSMState_e::RUN), gimbal_(_gimbal) {}

    void enter() final { gimbal_->enter(); }

    void run() final { gimbal_->runPositionControl(); }

    void exit() final { gimbal_->stop(); }

    FSMState_e checkChange() final
    {
        if (gimbal_->controlState() == FSMState_e::STOP)
            return FSMState_e::STOP;
        if (gimbal_->controlState() == FSMState_e::AUTO)
            return FSMState_e::AUTO;
        if (gimbal_->controlState() == FSMState_e::INSPECT)
            return FSMState_e::INSPECT;
        return FSMState_e::RUN;
    }

private:
    Standard *gimbal_;
};

class AutoState : public FSMState<FSMState_e> {
public:
    AutoState(Standard *_gimbal) : FSMState<FSMState_e>(FSMState_e::AUTO), gimbal_(_gimbal) {}

    void enter() final { gimbal_->enter(); }

    void run() final { gimbal_->runPositionControl(); }

    void exit() final { gimbal_->stop(); }

    FSMState_e checkChange() final
    {
        if (gimbal_->controlState() == FSMState_e::STOP)
            return FSMState_e::STOP;
        if (gimbal_->controlState() == FSMState_e::RUN)
            return FSMState_e::RUN;
        if (gimbal_->controlState() == FSMState_e::INSPECT)
            return FSMState_e::INSPECT;
        return FSMState_e::AUTO;
    }

private:
    Standard *gimbal_;
};

class InspectState : public FSMState<FSMState_e> {
public:
    InspectState(Standard *_gimbal) : FSMState<FSMState_e>(FSMState_e::INSPECT), gimbal_(_gimbal) {}

    void enter() final { gimbal_->enter(); }

    void run() final { gimbal_->runInspectControl(); }

    void exit() final { gimbal_->stop(); }

    FSMState_e checkChange() final
    {
        if (gimbal_->controlState() == FSMState_e::STOP)
            return FSMState_e::STOP;
        if (gimbal_->controlState() == FSMState_e::RUN)
            return FSMState_e::RUN;
        if (gimbal_->controlState() == FSMState_e::AUTO)
            return FSMState_e::AUTO;
        return FSMState_e::INSPECT;
    }

private:
    Standard *gimbal_;
};

} // namespace GIMBAL
