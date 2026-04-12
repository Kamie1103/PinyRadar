#include "./RMD-X4-36.hpp"
#include "StmLog.hpp"

using namespace PINYMOTOR;
using namespace MTMOTOR;

static constexpr char TAG[] = "RMDX436";

RMDX436::RMDX436(const char _name[16], InitConfig_s _config) : MTMotor(_name, _config)
{
    LOG::CHECK([this]() { return checkBaseConfig(); });

    initModel(-32767, 32767, Status_s(SPEED_MAX, CURR_MAX, TORQ_MAX, NP, INTER_RR, KN));

    LOG::info(TAG, " %s: created, rxBaseId:0x%hx, txBaseId:0x%hx", regInfo_.name, regInfo_.model.rxBaseId,
              regInfo_.model.txBaseId);
}

MotorTypeDef_e RMDX436::checkBaseConfig()
{
    MotorTypeDef_e rslt = 0;

    if (regInfo_.comType != ComType_e::CAN) {
        rslt |= 1;
        LOG::error(TAG, " %s: only support CAN comtype", regInfo_.name);
    }

    if (regInfo_.workMode != WorkMode_e::PDESVDES) {
        rslt |= 1;
        LOG::error(TAG, " %s: only support PDESVDES WorkMode", regInfo_.name);
    }

    if (regInfo_.offsetId > 32) {
        rslt |= 1;
        LOG::error(TAG, " %s: Max Offset ID is only 32!", regInfo_.name);
    }

    if (AUX_.txFreq > 1000) {
        rslt |= 1;
        LOG::error(TAG, " %s: Max TxFreq is only 1000!", regInfo_.name);
    }

    return rslt;
}
