//=============================================================================================
// MahonyAHRS.c
// 六轴 IMU 姿态解算 (仅 MahonyAHRSupdateIMU + 欧拉角解算)
// 不含磁力计/九轴融合部分
//=============================================================================================
#include "MahonyAHRS.h"
#include <math.h>

//-------------------------------------------------------------------------------------------
// Definitions
//-------------------------------------------------------------------------------------------
float twoKp;
float twoKi;
float q0, q1, q2, q3;
float integralFBx, integralFBy, integralFBz;
float invSampleFreq;
float roll_mahony, pitch_mahony, yaw_mahony;
char anglesComputed;

//-------------------------------------------------------------------------------------------
// 快速平方根倒数算法
//-------------------------------------------------------------------------------------------
static float invSqrt(float x)
{
    float halfx = 0.5f * x;
    float y = x;
    long i = *(long *)&y;
    i = 0x5f3759df - (i >> 1);
    y = *(float *)&i;
    y = y * (1.5f - (halfx * y * y));
    return y;
}

//-------------------------------------------------------------------------------------------
// 初始化
//-------------------------------------------------------------------------------------------
void Mahony_Init(float sampleFrequency)
{
    twoKp = 2.0f * 0.5f;
    twoKi = 2.0f * 0.0f;
    q0 = 1.0f;
    q1 = 0.0f;
    q2 = 0.0f;
    q3 = 0.0f;
    integralFBx = 0.0f;
    integralFBy = 0.0f;
    integralFBz = 0.0f;
    anglesComputed = 0;
    invSampleFreq = 1.0f / sampleFrequency;
}

void Mahony_SetKp(float kp)
{
    twoKp = kp;
}

//---------------------------------------------------------------------------------------------------
// 六轴 IMU 姿态更新 (加速度计 + 陀螺仪)
//---------------------------------------------------------------------------------------------------
void MahonyAHRSupdateIMU(float gx, float gy, float gz, float ax, float ay, float az)
{
    float recipNorm;
    float halfvx, halfvy, halfvz;
    float halfex, halfey, halfez;
    float qa, qb, qc;

    if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f)))
    {
        recipNorm = invSqrt(ax * ax + ay * ay + az * az);
        ax *= recipNorm;
        ay *= recipNorm;
        az *= recipNorm;

        halfvx = q1 * q3 - q0 * q2;
        halfvy = q0 * q1 + q2 * q3;
        halfvz = q0 * q0 - 0.5f + q3 * q3;

        halfex = (ay * halfvz - az * halfvy);
        halfey = (az * halfvx - ax * halfvz);
        halfez = (ax * halfvy - ay * halfvx);

        if (twoKi > 0.0f)
        {
            integralFBx += twoKi * halfex * invSampleFreq;
            integralFBy += twoKi * halfey * invSampleFreq;
            integralFBz += twoKi * halfez * invSampleFreq;
            gx += integralFBx;
            gy += integralFBy;
            gz += integralFBz;
        }
        else
        {
            integralFBx = 0.0f;
            integralFBy = 0.0f;
            integralFBz = 0.0f;
        }

        gx += twoKp * halfex;
        gy += twoKp * halfey;
        gz += twoKp * halfez;
    }

    gx *= (0.5f * invSampleFreq);
    gy *= (0.5f * invSampleFreq);
    gz *= (0.5f * invSampleFreq);
    qa = q0;
    qb = q1;
    qc = q2;
    q0 += (-qb * gx - qc * gy - q3 * gz);
    q1 += (qa * gx + qc * gz - q3 * gy);
    q2 += (qa * gy - qb * gz + q3 * gx);
    q3 += (qa * gz + qb * gy - qc * gx);

    recipNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= recipNorm;
    q1 *= recipNorm;
    q2 *= recipNorm;
    q3 *= recipNorm;
}

//---------------------------------------------------------------------------------------------------
// 欧拉角解算
//---------------------------------------------------------------------------------------------------
void Mahony_computeAngles(void)
{
#if (EULER_ORDER == EULER_ORDER_ZYX)
    roll_mahony = -atan2f(2.0f * (q2 * q3 + q0 * q1),
                          q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3) *
                  57.29578f;
    pitch_mahony = asinf(-2.0f * (q1 * q3 - q0 * q2)) * 57.29578f;
    yaw_mahony = atan2f(2.0f * (q1 * q2 + q0 * q3),
                        q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3) *
                 57.29578f;
#elif (EULER_ORDER == EULER_ORDER_ZXY)
    roll_mahony = asinf(-2.0f * (q2 * q3 + q0 * q1)) * 57.29578f;
    pitch_mahony = -atan2f(2.0f * (q1 * q3 - q0 * q2),
                           q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3) *
                   57.29578f;
    yaw_mahony = -atan2f(2.0f * (q1 * q2 - q0 * q3),
                         q0 * q0 - q1 * q1 + q2 * q2 - q3 * q3) *
                 57.29578f;
#endif
}
