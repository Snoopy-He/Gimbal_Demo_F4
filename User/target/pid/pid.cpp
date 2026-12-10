#include "pid.hpp"

namespace pid{
/*
* @name   PID_Init
* @brief  初始化 PID 参数并清零运行状态
* @param  WhichPID PID 结构体指针
* @retval None
*/
void PID_C::SetConfig(PID_t *WhichPID, float Kp, float Ki, float Kd)
{
    WhichPID->Kp1 = Kp;
    WhichPID->Ki1 = Ki;
    WhichPID->Kd1 = Kd;

    WhichPID->PID_Precision  = PID_DEFAULT_PRECISION;
    WhichPID->PID_ErrAllMax  = PID_DEFAULT_ERRALL_MAX;
    WhichPID->PID_OutMax     = PID_DEFAULT_OUTPUT_MAX;
    WhichPID->PID_SampleTime = PID_DEFAULT_SAMPLE_TIME;

    Reset(WhichPID);
}


/*
* @name   PID_SetSampleTime
* @brief  设置采样周期，积分和微分的 dt 都取这个值
* @param  WhichPID PID 结构体指针, dt_ms 采样周期 ms
* @retval None
*/
void PID_C::SetSampleTime(PID_t *WhichPID, float dt_ms)
{
    WhichPID->PID_SampleTime = (dt_ms > 0.0f) ? dt_ms : PID_DEFAULT_SAMPLE_TIME;
}

/*
* @name   PID_Reset
* @brief  清零误差、积分与输出，用于切模式或遥控器掉线后重新接管
* @param  WhichPID PID 结构体指针
* @retval None
*/
void PID_C::Reset(PID_t *WhichPID)
{
    WhichPID->PID_Err_now      = 0.0f;
    WhichPID->PID_Err_last     = 0.0f;
    WhichPID->PID_Err_lastlast = 0.0f;
    WhichPID->PID_Err_all      = 0.0f;

    WhichPID->PID_Out       = 0.0f;
    WhichPID->PID_lastout   = 0.0f;
    WhichPID->PID_Target    = 0.0f;
    WhichPID->PID_lastTarget = 0.0f;
    WhichPID->PID_Input     = 0.0f;
    WhichPID->PID_LastInput = 0.0f;
}

void PID_C::ResetAll() {
    Reset(&PosConfig);
    Reset(&SpdConfig);
}

/*
* @name   PID_Update
* @brief  更新 PID 的数据，即更新 PID 的输入值
* @param  WhichPID PID 结构体指针, NowInput 当前 PID 输入值, Target 目标值
* @retval None
*/
void PID_C::Update(PID_t *WhichPID, float NowInput, float Target)
{
    const float dt_s = WhichPID->PID_SampleTime * 0.001f;
    WhichPID->PID_Input  = NowInput;
    WhichPID->PID_Target = Target;

    WhichPID->PID_Err_lastlast = WhichPID->PID_Err_last;
    WhichPID->PID_Err_last     = WhichPID->PID_Err_now;
    WhichPID->PID_Err_now      = WhichPID->PID_Target - WhichPID->PID_Input;

    if (WhichPID->PID_Err_now < WhichPID->PID_Precision &&
        WhichPID->PID_Err_now > -WhichPID->PID_Precision)
    {
        WhichPID->PID_Err_now = 0.0f;
    }  // 数值在 PID 最小精度之内

    WhichPID->PID_Err_all += WhichPID->PID_Err_now * dt_s;
    if (WhichPID->PID_Err_all > WhichPID->PID_ErrAllMax)  // 积分限幅
    {
        WhichPID->PID_Err_all = WhichPID->PID_ErrAllMax;
    }
    else if (WhichPID->PID_Err_all < -WhichPID->PID_ErrAllMax)
    {
        WhichPID->PID_Err_all = -WhichPID->PID_ErrAllMax;
    }
}

/*
* @name   PID_PositionPID
* @brief  位置式 PID
* @param  WhichPID PID 结构体指针
* @retval None
*/
float PID_C::PositionPID(PID_t *WhichPID)
{
    const float dt_s = WhichPID->PID_SampleTime * 0.001f;

    WhichPID->PID_Out =
        WhichPID->Kp1 * WhichPID->PID_Err_now +
        WhichPID->Kd1 * (WhichPID->PID_Err_now - WhichPID->PID_Err_last) / dt_s;
    WhichPID->PID_Out += (WhichPID->PID_Err_all * WhichPID->Ki1);

    if (WhichPID->PID_Out >= WhichPID->PID_OutMax)  // PID 输出限幅
        WhichPID->PID_Out = WhichPID->PID_OutMax;
    if (WhichPID->PID_Out <= -WhichPID->PID_OutMax)
        WhichPID->PID_Out = -WhichPID->PID_OutMax;

    WhichPID->PID_lastout = WhichPID->PID_Out;
    return WhichPID->PID_Out;
}

/*
 * 单环 PID
 */
float PID_C::SingleLoop(PID_t *Which_PID, float NowInput, float Target)
{
    Update(Which_PID, NowInput, Target);
    PositionPID(Which_PID);

    return Which_PID->PID_Out;
}

/*
* @name   Double_Pos_Spd_PID
* @brief  串级 PID：位置环输出作为速度环目标
* @param  SpdParam 速度环, PosParam 位置环
* @retval 速度环输出
*/
float PID_C::Double_Pos_Spd(PID_t *SpdParam, PID_t *PosParam, float Pos_Input,
                               float Pos_Target, float Spd_Input)
{
    Update(PosParam, Pos_Input, Pos_Target);
    PositionPID(PosParam);

    Update(SpdParam, Spd_Input, PosParam->PID_Out);  // 位置环输出即速度环目标
    PositionPID(SpdParam);

    return SpdParam->PID_Out;
}

}
