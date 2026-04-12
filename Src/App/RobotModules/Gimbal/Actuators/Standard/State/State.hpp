/*
 * @Author: Kamie1103 2758999734@qq.com
 * @Date: 2026-04-10 15:26:53
 * @LastEditors: Kamie1103 2758999734@qq.com
 * @LastEditTime: 2026-04-10 19:59:55
 * @FilePath: \PinyRadar\Src\App\RobotModules\Gimbal\Actuators\Standard\State\State.hpp
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#pragma once

#include "Standard.hpp"
#include "FSMState.hpp"
#include "StmLog.hpp"

namespace GIMBAL {

class StopState : public FSMState<FSMState_e> {
public:
    StopState(Standard *_gimbal) : FSMState<FSMState_e>(FSMState_e::STOP), gimbal_(_gimbal) {}

    void enter() final
    {
        LOG::info("GimbalStop", "enter");
    }

    void run() final { gimbal_->stop(); }

    void exit() final { LOG::info("GimbalStop", "exit"); }

    FSMState_e checkChange() final
    {
        return gimbal_->msg.state == FSMState_e::RUN ?
                       FSMState_e::RUN :
                       FSMState_e::STOP;
    }

private:
    Standard *gimbal_;
};

class RunState : public FSMState<FSMState_e> {
public:
    RunState(Standard *_gimbal) : FSMState<FSMState_e>(FSMState_e::RUN), gimbal_(_gimbal) {}

    void enter() final
    {
        gimbal_->enter();
        LOG::info("GimbalRun", "enter");
    }

    void run() final { gimbal_->runControl(); }

    void exit() final
    {
        gimbal_->stop();
        LOG::info("GimbalRun", "exit");
    }

    FSMState_e checkChange() final
    {
        if (gimbal_->msg.state == FSMState_e::STOP)
            return FSMState_e::STOP;
        return FSMState_e::RUN;
    }

private:
    Standard *gimbal_;
};

} // namespace GIMBAL
