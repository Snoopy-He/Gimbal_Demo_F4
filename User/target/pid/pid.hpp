#pragma once

namespace pid
{

#define PID_DEFAULT_PRECISION      0.0f      // 控制精度，误差小于此值视为 0
#define PID_DEFAULT_ERRALL_MAX     5.0f      // 积分限幅（err*dt 累加，单位 rad·s）
#define PID_DEFAULT_OUTPUT_MAX     2.0f      // 输出限幅，GM6020 满量程约 2.22 N·m
#define PID_DEFAULT_SAMPLE_TIME    1.0f      // 默认采样周期 1 ms（1 kHz）

typedef enum
{
    Normal = 0,
    Ramp = 1,
} RampPID_t;

typedef struct
{
    float Kp1;
    float Ki1;
    float Kd1;

    float PID_Err_now;
    float PID_Err_last;
    float PID_Err_lastlast;
    float PID_Err_all;      // 积分累加值（已乘 dt）

    float PID_Out;
    float PID_lastout;
    float PID_Target;       // PID 的目标值
    float PID_lastTarget;
    float PID_Input;        // PID 输入
    float PID_LastInput;

    float PID_Precision;    // PID 最小精度
    float PID_ErrAllMax;    // PID 积分限幅
    float PID_OutMax;       // PID 输出限幅
    float PID_SampleTime;   // 采样周期 ms

    RampPID_t Ramp_State;
} PID_t;

class PID_C
{
private:
    void Update(PID_t *WhichPID, float NowInput, float Target);
    float PositionPID(PID_t *WhichPID);

public:
    void SetConfig(PID_t *WhichPID, float Kp, float Ki, float Kd);
    void SetSampleTime(PID_t *WhichPID, float dt_ms);
    void Reset(PID_t *WhichPID);
    void ResetAll();

    float SingleLoop(PID_t *Which_PID, float NowInput, float Target);
    float Double_Pos_Spd(PID_t *SpdParam, PID_t *PosParam, float Pos_Input,
                          float Pos_Target, float Spd_Input);

    PID_t SpdConfig;
    PID_t PosConfig;
};

}
