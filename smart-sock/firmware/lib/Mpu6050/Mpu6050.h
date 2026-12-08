/**
 * @file    Mpu6050.h
 * @brief   MPU6050 六轴传感器驱动 — 头文件
 *
 *          基于硬件 I2C 通信（SDA=GPIO16, SCL=GPIO17）
 *          提供：原始数据读取、陀螺仪校准、互补滤波姿态解算
 *
 *          输出数据：
 *            - 加速度：三轴 (g)，量程 ±2g
 *            - 角速度：三轴 (°/s)，量程 ±250°/s
 *            - 姿态角：Roll/Pitch/Yaw (°)
 */

#ifndef MPU6050_H       // 防止重复包含的预处理守卫
#define MPU6050_H

#include <Arduino.h>    // Arduino 核心头文件
#include <Wire.h>       // ESP32 硬件 I2C 库

// ============================================================
//                  I2C 硬件引脚定义
// ============================================================
#define MPU_I2C_SDA    16         // I2C 数据线引脚（连接 MPU6050 SDA）
#define MPU_I2C_SCL    17         // I2C 时钟线引脚（连接 MPU6050 SCL）
#define MPU_I2C_ADDR   0x68       // MPU6050 从机 I2C 地址（AD0 引脚接 GND 时）
#define MPU_I2C_SPEED  400000     // I2C 通信速率 400kHz（标准高速模式）

// ============================================================
//                  外部接口函数声明
// ============================================================

// 初始化 MPU6050：配置 I2C、复位传感器、设置量程与采样率
void MPU6050_Init(void);

// 校准陀螺仪零偏：传感器必须保持完全静止约 3 秒
// 采集 500 个样本，剔除异常值后计算各轴零偏
void MPU6050_Calibrate(void);

// 更新传感器数据并执行姿态解算（主循环中每次调用一次）
// 内部流程：读取原始数据 → 转换物理量 → 互补滤波 → 更新角度
void MPU6050_Update(void);

// 获取解算后的姿态角度
// roll:  [输出] 翻滚角 (°)，绕 X 轴旋转
// pitch: [输出] 俯仰角 (°)，绕 Y 轴旋转
// yaw:   [输出] 偏航角 (°)，绕 Z 轴旋转（有漂移，仅参考）
void MPU6050_GetAngle(float* roll, float* pitch, float* yaw);

// 获取三轴角速度（已校准，减去零偏）
void MPU6050_GetGyro(float* gyro_x, float* gyro_y, float* gyro_z);

// 获取三轴加速度
void MPU6050_GetAccel(float* accel_x, float* accel_y, float* accel_z);

// 检查 MPU6050 是否正常工作
// 返回 true=正常, false=未检测到或通讯失败
bool MPU6050_IsOK(void);

#endif  // MPU6050_H 结束
