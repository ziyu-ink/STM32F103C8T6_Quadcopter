#include "control.h"
#include "pid.h"
#include "remote.h"
#include "my_math.h"
#include <math.h>

/* 姿态状态机：IDLE 等解锁 → RESET 复位 PID → RUN 正式控制 → EXIT 退出回锁 */
typedef enum
{
    ATT_IDLE = 0,  // 等待解锁
    ATT_RESET,     // 解锁后复位 8 个 PID（本拍不输出）
    ATT_RUN,       // 正式控制：稳态跑串级 PID
    ATT_EXIT       // 退出并回锁
} Att_State_t;

static uint8_t s_att_status = ATT_IDLE; // s_att_status：姿态状态机状态

/* 姿态回正分段增益：角度误差 6° 以下用基础增益（当前 6.0/2.3）；6°→18° 线性把
   横滚/俯仰角度外环再 +0→1.0、角速度内环再 +0→0.3；18° 以上等效 7.0/2.6。
   只在横滚/俯仰轴生效，偏航/高度/光流不动，近水平也不加。 */
#define ATT_BOOST_START_DEG 6.0f
#define ATT_BOOST_FULL_DEG 18.0f
#define ATT_ANGLE_BOOST_KP 1.0f
#define ATT_RATE_BOOST_KP 0.3f

/* Attitude_BoostRatio：按角度误差大小返回 0~1 的增益调度比例 */
static float Attitude_BoostRatio(float angle_error)
{
    float abs_err = ABSFLOAT(angle_error); // abs_err：角度误差绝对值（°）

    if (abs_err <= ATT_BOOST_START_DEG)
    {
        return 0.0f;
    }
    if (abs_err >= ATT_BOOST_FULL_DEG)
    {
        return 1.0f;
    }
    return (abs_err - ATT_BOOST_START_DEG) / (ATT_BOOST_FULL_DEG - ATT_BOOST_START_DEG);
}

/* Attitude_AxisUpdate：横滚/俯仰单轴串级（带分段增益）；只在未翻滚时调用 */
static void Attitude_AxisUpdate(PID_Object_t *pAngle, PID_Object_t *pRate, float dt)
{
    float err = 0.0f;   // err：角度外环误差（°）
    float boost = 0.0f; // boost：分段增益调度比例 0~1

    PID_Update(pAngle, dt);
    err = pAngle->desired - pAngle->measured;
    boost = Attitude_BoostRatio(err);

    /* 大误差时角度外环多给一点期望角速度；基础 kp 仍来自参数表/EEPROM */
    pRate->desired = pAngle->out + err * (ATT_ANGLE_BOOST_KP * boost);
    PID_Update(pRate, dt);

    /* 大误差时角速度内环多给一点比例输出，回到近水平时自动退回基础增益 */
    pRate->out += (pRate->desired - pRate->measured) * (ATT_RATE_BOOST_KP * boost);
}

// s_pid_obj：解锁时需复位的 8 个 PID 表
static PID_Object_t *s_pid_obj[] =
{
    &Control.pid_rate_x,
    &Control.pid_rate_y,
    &Control.pid_rate_z,
    &Control.pid_roll,
    &Control.pid_pitch,
    &Control.pid_yaw,
    &Control.pid_height_rate,
    &Control.pid_height_high,
};

/* Control_Attitude_Update：2ms 姿态串级 PID 状态机，入参 pMpu/pAngle/dt，无返回 */
void Control_Attitude_Update(MPU6050_Data_t *pMpu, IMU_Angle_t *pAngle, float dt)
{
    switch (s_att_status)
    {
        case ATT_IDLE:
            /* 等待遥控解锁 */
            if (Remote_Is_Unlocked())
            {
                s_att_status = ATT_RESET;
            }
            break;

        case ATT_RESET:
            /* 复位 8 个 PID + 航向基准清零 */
            PID_Reset(s_pid_obj, 8);

            pAngle->yaw = 0.0f;
            Control.pid_yaw.desired = 0.0f;
            Control.pid_yaw.measured = 0.0f;

            s_att_status = ATT_RUN;
            break;

        case ATT_RUN:
            /* 更新反馈：陀螺进角速度环，姿态角进角度环 */
            Control.pid_rate_x.measured = (float)pMpu->gx * Gyro_G;
            Control.pid_rate_y.measured = (float)pMpu->gy * Gyro_G;
            Control.pid_rate_z.measured = (float)pMpu->gz * Gyro_G;

            Control.pid_pitch.measured = pAngle->pitch;
            Control.pid_roll.measured = pAngle->roll;
            Control.pid_yaw.measured = pAngle->yaw;

            /* 横滚串级：翻滚时跳过角度外环；正常时外环/内环按角度误差分段加增益 */
            if (!Control.flip_roll_active)
            {
                Attitude_AxisUpdate(&Control.pid_roll, &Control.pid_rate_x, dt);
            }
            else
            {
                PID_Update(&Control.pid_rate_x, dt);
            }

            /* 俯仰串级：翻滚时跳过角度外环；正常时外环/内环按角度误差分段加增益 */
            if (!Control.flip_pitch_active)
            {
                Attitude_AxisUpdate(&Control.pid_pitch, &Control.pid_rate_y, dt);
            }
            else
            {
                PID_Update(&Control.pid_rate_y, dt);
            }

            /* 偏航串级：外环输出作内环期望 */
            PID_Cascade(&Control.pid_rate_z, &Control.pid_yaw, dt);
            break;

        case ATT_EXIT:
            PID_Reset(s_pid_obj, 8);
            s_att_status = ATT_IDLE;
            break;

        default:
            s_att_status = ATT_EXIT;
            break;
    }
    if (!Remote_Is_Unlocked())
    {
        s_att_status = ATT_EXIT;
    }
}

/* Control_Attitude_Yaw_Trim：10ms 偏航微调，无入参无返回 */
void Control_Attitude_Yaw_Trim(void)
{
    Control.pid_yaw.desired += Remote_Get_Yaw_Trim();
}

/* Control_Attitude_Carefree：无头模式旋转摇杆期望角，入参 yaw_deg，无返回 */
void Control_Attitude_Carefree(float yaw_deg)
{
    float yaw_rad = ABSFLOAT(yaw_deg) * CONTROL_DEG_TO_RAD; // yaw_rad：航向角(rad)
    float cos_y = cosf(yaw_rad); // cos_y：航向余弦
    float sin_y = sinf(yaw_rad); // sin_y：航向正弦
    float roll = Control.pid_roll.desired; // roll：旋转前横滚期望角
    float pitch = Control.pid_pitch.desired; // pitch：旋转前俯仰期望角

    Control.pid_roll.desired = roll * cos_y + pitch * sin_y;
    Control.pid_pitch.desired = pitch * cos_y - roll * sin_y;
}
