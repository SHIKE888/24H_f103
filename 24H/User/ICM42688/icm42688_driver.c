/****************************************************************************************
 * @file       icm42688_driver.c
 * @brief      ICM42688 6轴驱动 (适配24H项目CubeMX配置)
 * @author     移植优化版
 * @MCUcore    STM32F103C8T6
 * @date       2025-02-13
 ****************************************************************************************/

#include "icm42688_driver.h"
#include "spi.h"

// 引用 SPI1 句柄
extern SPI_HandleTypeDef hspi1;

// =================================================================================
// SPI 模式修正 (ICM42688 要求 SPI Mode 3: CPOL=1, CPHA=1)
// =================================================================================
static void ICM_SPI_SetMode3(void)
{
    __HAL_SPI_DISABLE(&hspi1);
    /* 只改 CR1 寄存器中的 CPOL/CPHA 位, 不影响其他配置 */
    MODIFY_REG(SPI1->CR1, SPI_CR1_CPOL | SPI_CR1_CPHA, SPI_CR1_CPOL | SPI_CR1_CPHA);
    __HAL_SPI_ENABLE(&hspi1);
}

// =================================================================================
// 全局变量定义
// =================================================================================
float icm42688_acc_x, icm42688_acc_y, icm42688_acc_z;    // 单位: g
float icm42688_gyro_x, icm42688_gyro_y, icm42688_gyro_z; // 单位: dps (/s)
float gyro_offset_x = 0, gyro_offset_y = 0, gyro_offset_z = 0;
uint8_t icm42688_id = 0;

// 灵敏度系数 (16G, 2000dps)
static const float ACC_SENSITIVITY = 16.0f / 32768.0f;
static const float GYRO_SENSITIVITY = 2000.0f / 32768.0f;

float acc_offset_x = 0.00f;
float acc_offset_y = 0.00f;
float acc_offset_z = 0.00f;

// =================================================================================
// 静态底层函数声明
// =================================================================================
static uint8_t ICM_SPI_ReadWriteByte(uint8_t tx_data);
static void ICM_WriteReg(uint8_t reg, uint8_t value);
static void ICM_ReadRegs(uint8_t reg, uint8_t *buf, uint16_t len);

// =================================================================================
// 底层 SPI 实现
// =================================================================================

/**
 * @brief SPI 单字节读写 (标准全双工)
 */
static uint8_t ICM_SPI_ReadWriteByte(uint8_t tx_data)
{
    uint8_t rx_data = 0;
    HAL_SPI_TransmitReceive(&hspi1, &tx_data, &rx_data, 1, 10);
    return rx_data;
}

/**
 * @brief 写寄存器
 */
static void ICM_WriteReg(uint8_t reg, uint8_t value)
{
    ICM42688_CS_LOW();
    ICM_SPI_ReadWriteByte(reg & 0x7F);
    ICM_SPI_ReadWriteByte(value);
    ICM42688_CS_HIGH();
}

/**
 * @brief 连续读寄存器
 */
static void ICM_ReadRegs(uint8_t reg, uint8_t *buf, uint16_t len)
{
    ICM42688_CS_LOW();
    ICM_SPI_ReadWriteByte(reg | 0x80);
    for (uint16_t i = 0; i < len; i++)
    {
        buf[i] = ICM_SPI_ReadWriteByte(0xFF);
    }
    ICM42688_CS_HIGH();
}

// =================================================================================
// 用户 API 函数
// =================================================================================

/**
 * @brief ICM42688 初始化
 */
uint8_t Init_ICM42688(void)
{
    // 0. SPI 切到 Mode 3 (CPOL=1, CPHA=1) — ICM42688 要求
    ICM_SPI_SetMode3();

    // 1. CS 初始高电平 (PA0 已在 CubeMX 中配为 GPIO_Output)
    ICM42688_CS_HIGH();
    HAL_Delay(50);

    // 2. 软复位
    ICM_WriteReg(ICM42688_REG_BANK_SEL, 0x00);
    ICM_WriteReg(ICM42688_DEVICE_CONFIG, 0x01);
    HAL_Delay(50);

    // 3. 检查 ID
    uint8_t retry = 10;
    while (retry--)
    {
        ICM_ReadRegs(ICM42688_WHO_AM_I, &icm42688_id, 1);
        if (icm42688_id == 0x47)
            break;
        HAL_Delay(10);
    }

    // 4. Gyro: 2000dps, Accel: 16G, 1kHz ODR
    ICM_WriteReg(ICM42688_REG_BANK_SEL, 0x00);
    ICM_WriteReg(ICM42688_GYRO_CONFIG0, 0x06);
    ICM_WriteReg(ICM42688_ACCEL_CONFIG0, 0x06);
    ICM_WriteReg(ICM42688_PWR_MGMT0, 0x0F);
    HAL_Delay(30);

    // 5. 滤波器参数
    ICM_WriteReg(ICM42688_GYRO_CONFIG1, 0x56);
    ICM_WriteReg(ICM42688_GYRO_ACCEL_CONFIG0, 0x11);
    ICM_WriteReg(ICM42688_ACCEL_CONFIG1, 0x0D);

    // 6. 中断源
    ICM_WriteReg(ICM42688_INT_CONFIG0, 0x00);
    ICM_WriteReg(ICM42688_INT_SOURCE0, 0x08);

    // 7. AAF @ 536Hz
    ICM_WriteReg(ICM42688_REG_BANK_SEL, 0x01);
    ICM_WriteReg(0x0B, 0xA0);
    ICM_WriteReg(0x0C, 0x0C);
    ICM_WriteReg(0x0D, 0x90);
    ICM_WriteReg(0x0E, 0x80);
    ICM_WriteReg(ICM42688_REG_BANK_SEL, 0x02);
    ICM_WriteReg(0x03, 0x18);
    ICM_WriteReg(0x04, 0x90);
    ICM_WriteReg(0x05, 0x80);

    // 8. 低通 @ 50Hz
    ICM_WriteReg(ICM42688_REG_BANK_SEL, 0x00);
    ICM_WriteReg(ICM42688_GYRO_CONFIG1, 0x1A);
    ICM_WriteReg(ICM42688_ACCEL_CONFIG1, 0x15);
    ICM_WriteReg(ICM42688_GYRO_ACCEL_CONFIG0, 0x66);

    // 9. 确认电源
    ICM_WriteReg(ICM42688_PWR_MGMT0, 0x0F);

    HAL_Delay(50);
    return icm42688_id;
}

/**
 * @brief IMU 零偏校准 (静止时调用)
 */
void IMU_Calibrate(void)
{
    float sum_x = 0, sum_y = 0, sum_z = 0;
    int samples = 500;
    for (int i = 0; i < samples; i++)
    {
        Get_Gyro_ICM42688();
        sum_x += icm42688_gyro_x;
        sum_y += icm42688_gyro_y;
        sum_z += icm42688_gyro_z;
        HAL_Delay(2);
    }
    gyro_offset_x = sum_x / samples;
    gyro_offset_y = sum_y / samples;
    gyro_offset_z = sum_z / samples;
}

/**
 * @brief 读取加速度数据 (阻塞, 初始化/校准用)
 */
void Get_Acc_ICM42688(void)
{
    uint8_t buf[6];
    ICM_ReadRegs(ICM42688_ACCEL_DATA_X1, buf, 6);
    icm42688_acc_x = (int16_t)((buf[0] << 8) | buf[1]) * ACC_SENSITIVITY - acc_offset_x;
    icm42688_acc_y = (int16_t)((buf[2] << 8) | buf[3]) * ACC_SENSITIVITY - acc_offset_y;
    icm42688_acc_z = (int16_t)((buf[4] << 8) | buf[5]) * ACC_SENSITIVITY - acc_offset_z;
}

/**
 * @brief 读取角速度数据 (阻塞, 初始化/校准用)
 */
void Get_Gyro_ICM42688(void)
{
    uint8_t buf[6];
    ICM_ReadRegs(ICM42688_GYRO_DATA_X1, buf, 6);
    icm42688_gyro_x = (int16_t)((buf[0] << 8) | buf[1]) * GYRO_SENSITIVITY - gyro_offset_x;
    icm42688_gyro_y = (int16_t)((buf[2] << 8) | buf[3]) * GYRO_SENSITIVITY - gyro_offset_y;
    icm42688_gyro_z = (int16_t)((buf[4] << 8) | buf[5]) * GYRO_SENSITIVITY - gyro_offset_z;
}

// =================================================================================
// 阻塞 SPI 读取 (一次读完加速度+陀螺仪, 含零偏补偿)
// =================================================================================

/**
 * @brief 单次读取加速度 + 陀螺仪 (共用CS, 含零偏)
 */
void ICM_ReadAll(void)
{
    uint8_t buf[12];
    ICM_ReadRegs(ICM42688_ACCEL_DATA_X1, buf, 12);

    icm42688_acc_x = (int16_t)((buf[0] << 8) | buf[1]) * ACC_SENSITIVITY - acc_offset_x;
    icm42688_acc_y = (int16_t)((buf[2] << 8) | buf[3]) * ACC_SENSITIVITY - acc_offset_y;
    icm42688_acc_z = (int16_t)((buf[4] << 8) | buf[5]) * ACC_SENSITIVITY - acc_offset_z;
    icm42688_gyro_x = (int16_t)((buf[6] << 8) | buf[7]) * GYRO_SENSITIVITY - gyro_offset_x;
    icm42688_gyro_y = (int16_t)((buf[8] << 8) | buf[9]) * GYRO_SENSITIVITY - gyro_offset_y;
    icm42688_gyro_z = (int16_t)((buf[10] << 8) | buf[11]) * GYRO_SENSITIVITY - gyro_offset_z;
}
