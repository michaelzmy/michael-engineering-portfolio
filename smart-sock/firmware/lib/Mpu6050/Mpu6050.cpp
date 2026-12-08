/**
 * @file    Mpu6050.cpp
 * @brief   MPU6050 六轴传感器驱动 — 实现
 *
 *          功能：
 *          - 硬件 I2C 读写 MPU6050 寄存器
 *          - 传感器初始化（复位、配置量程/采样率）
 *          - 陀螺仪零偏校准（静止时采集均值）
 *          - 互补滤波姿态解算（融合陀螺仪积分 + 加速度计倾角）
 */

#include "Mpu6050.h"    // 本模块头文件
#include <math.h>        // 数学库（atan2f, sqrtf, fabsf）
#include <Wire.h>        // ESP32 硬件 I2C 库
#include <driver/gpio.h> // gpio_set_pull_mode：设置上拉而不破坏 I2C 功能

// ============================================================
//             MPU6050 寄存器地址表（参考数据手册）
// ============================================================
#define REG_PWR_MGMT     0x6B   // 电源管理寄存器：复位/休眠/时钟源
#define REG_WHO_AM_I     0x75   // 器件 ID 寄存器：固定返回 0x68
#define REG_ACCEL_XOUT   0x3B   // 加速度 X 轴高字节（起始地址，共 6 字节，每轴 2 字节）
#define REG_GYRO_XOUT_H  0x43   // 陀螺仪 X 轴高字节（起始地址，共 6 字节）
#define REG_CONFIG       0x1A   // 数字低通滤波器(DLPF)配置
#define REG_GYRO_CONFIG  0x1B   // 陀螺仪量程配置
#define REG_ACCEL_CONFIG 0x1C   // 加速度计量程配置
#define REG_SMPLRT_DIV   0x19   // 采样率分频器

// ============================================================
//                  物理量转换系数
// ============================================================
// 原始 16 位有符号值（-32768 ~ 32767）除以比例因子 = 物理量
#define ACCEL_SCALE    16384.0f  // ±2g 量程: 32768 / 2g = 16384 LSB/g
#define GYRO_SCALE     131.0f    // ±250°/s 量程: 32768 / 250 = 131 LSB/(°/s)

// ============================================================
//                 互补滤波参数
// ============================================================
#define STILL_THRESH   2.0f      // 静止判断阈值 (°/s)：三轴角速度均低于此值视为静止
#define STILL_COUNT    20        // 连续静止采样次数：连续 20 帧低于阈值才确认静止
#define COMPLEMENTARY_FILTER 0.98f  // 互补滤波系数：陀螺仪权重 98%，加速度计 2%
#define YAW_DEADZONE   0.15f     // Yaw 死区 (°/s)：低于此值的角速度不积分，防止静止漂移
#define YAW_DECAY      0.9995f   // Yaw 静止衰减系数：静止时逐渐趋近 0

// ============================================================
//                模块内部静态变量
// ============================================================
static bool mpu_ok = false;          // 传感器是否初始化成功

static uint8_t mpu_i2c_addr = MPU_I2C_ADDR;  // 实际探测到的 I2C 地址（自动识别 0x68/0x69）

static int16_t accel[3], gyro[3];    // 从寄存器读取的原始值（16位有符号整数）

static float gyro_offset[3] = {0, 0, 0};  // 陀螺仪三轴零偏（校准后减去此值）

static float gyro_dps[3] = {0, 0, 0};   // 角速度 (°/s)，已校准（减去零偏）
static float accel_g[3] = {0, 0, 0};    // 加速度 (g)
static float angle[3] = {0, 0, 0};      // 姿态角：angle[0]=Roll, angle[1]=Pitch, angle[2]=Yaw

static uint8_t still_count = 0;          // 连续静止帧计数
static uint8_t init_count = 0;           // 启动预热计数：跳过前几帧不稳定数据
static unsigned long last_update_time = 0;  // 上次更新时间（微秒），用于计算 dt

// ============================================================
//             I2C 底层操作函数（硬件 I2C 方式）
// ============================================================

// 向 MPU6050 指定寄存器写入一个字节
static void mpu_i2c_write(uint8_t reg, uint8_t data) {
    Wire.beginTransmission(mpu_i2c_addr);  // 发起 I2C 通信，指定器件地址
    Wire.write(reg);                        // 先发送寄存器地址
    Wire.write(data);                       // 再发送要写入的数据
    Wire.endTransmission();                 // 结束通信，发送停止信号
}

// 从 MPU6050 指定寄存器读取一个字节
static uint8_t mpu_i2c_read(uint8_t reg) {
    Wire.beginTransmission(mpu_i2c_addr);
    Wire.write(reg);
    Wire.endTransmission(false);            // false = 不发停止信号，保持总线（repeated start）
    Wire.requestFrom((uint16_t)mpu_i2c_addr, (uint8_t)1);  // 请求 1 个字节
    return Wire.read();                     // 读取并返回
}

// 从 MPU6050 连续读取多个字节（用于批量读取加速度 + 陀螺仪共 14 字节）
static void mpu_i2c_read_bytes(uint8_t reg, uint8_t* buf, uint8_t len) {
    Wire.beginTransmission(mpu_i2c_addr);
    Wire.write(reg);
    Wire.endTransmission(false);             // repeated start
    Wire.requestFrom((uint16_t)mpu_i2c_addr, (uint8_t)len);  // 请求 len 个字节
    for (uint8_t i = 0; i < len; i++) {
        buf[i] = Wire.read();                // 逐个读取
    }
}

// ============================================================
//             姿态解算辅助函数
// ============================================================

// 由加速度计 Y、Z 轴计算 Roll 角（绕 X 轴旋转）
// 原理：重力在 YZ 平面分量，求反正切 = atan(Ay / Az)
static inline float accel_roll(float ay, float az) {
    return atan2f(ay, az) * 57.29578f;  // 弧度转角度：乘以 180/π
}

// 由加速度计 X、Y、Z 轴计算 Pitch 角（绕 Y 轴旋转）
// 原理：重力在 X 轴分量与 YZ 合向量的反正切
static inline float accel_pitch(float ax, float ay, float az) {
    return atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f;
}

// ============================================================
//                 公共接口实现
// ============================================================

// 检查传感器是否正常
bool MPU6050_IsOK(void) {
    return mpu_ok;
}

// 初始化 MPU6050：启动 I2C → 复位芯片 → 验证 ID → 配置参数
void MPU6050_Init(void) {
    Serial.println(F("[MPU6050] Init I2C..."));

    Wire.begin(MPU_I2C_SDA, MPU_I2C_SCL, MPU_I2C_SPEED);  // 启动硬件 I2C

    // 启用 SDA/SCL 内部上拉（用 gpio_set_pull_mode，避免 pinMode 破坏 I2C 外设模式）
    gpio_set_pull_mode(GPIO_NUM_16, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(GPIO_NUM_17, GPIO_PULLUP_ONLY);

    // ---- 自动探测 I2C 地址（0x68 或 0x69，由模块 AD0 引脚决定） ----
    mpu_ok = false;
    const uint8_t candidates[] = { 0x68, 0x69 };
    for (size_t i = 0; i < sizeof(candidates); i++) {
        mpu_i2c_addr = candidates[i];
        uint8_t whoami = mpu_i2c_read(REG_WHO_AM_I);   // 读取器件 ID
        Serial.printf("[MPU6050] 尝试地址 0x%02X → WHO_AM_I: 0x%02X\r\n",
                      mpu_i2c_addr, whoami);
        if (whoami == 0x68) {
            mpu_ok = true;
            Serial.printf("[MPU6050] 找到传感器，使用地址 0x%02X\r\n", mpu_i2c_addr);
            break;
        }
    }

    if (!mpu_ok) {
        Serial.println(F("[MPU6050] ERROR! 两个地址都没找到传感器，请检查接线/供电/AD0引脚"));
        return;
    }

    // 第 1 步：传感器复位（写 0x80 到电源管理寄存器）
    mpu_i2c_write(REG_PWR_MGMT, 0x80);
    delay(100);
    // 第 2 步：退出复位，选择 X 轴陀螺仪为时钟源
    mpu_i2c_write(REG_PWR_MGMT, 0x00);
    delay(100);

    // 第 4 步：配置传感器工作参数
    mpu_i2c_write(REG_SMPLRT_DIV, 0x04);     // 采样率 = 1kHz / (1+4) = 200Hz
    mpu_i2c_write(REG_CONFIG, 0x03);          // DLPF = 3，低通滤波截止频率 44Hz
    mpu_i2c_write(REG_GYRO_CONFIG, 0x00);     // 陀螺仪量程 ±250°/s
    mpu_i2c_write(REG_ACCEL_CONFIG, 0x00);    // 加速度计量程 ±2g

    last_update_time = micros();               // 记录初始时间
    Serial.println(F("[MPU6050] Ready"));
}

// 校准陀螺仪零偏：传感器必须保持完全静止
// 采集 500 个样本，剔除超过 ±10°/s 的异常值，计算均值作为零偏
void MPU6050_Calibrate(void) {
    if (!mpu_ok) return;

    Serial.println(F("[MPU6050] Calibrating... Keep still!"));

    // 阶段 1：丢弃前 100 个样本（传感器刚上电数据不稳定）
    for (int i = 0; i < 100; i++) {
        uint8_t buf[14];
        mpu_i2c_read_bytes(REG_ACCEL_XOUT, buf, 14);
        delay(5);
    }

    // 阶段 2：采集 500 个有效样本
    float sum[3] = {0, 0, 0};
    int valid = 0;

    for (int i = 0; i < 500; i++) {
        uint8_t buf[14];
        mpu_i2c_read_bytes(REG_ACCEL_XOUT, buf, 14);

        gyro[0] = (buf[8] << 8) | buf[9];   // GX：陀螺仪 X 轴原始值
        gyro[1] = (buf[10] << 8) | buf[11];  // GY
        gyro[2] = (buf[12] << 8) | buf[13];  // GZ

        // 将原始值转换为角速度
        float g[3] = {
            gyro[0] / GYRO_SCALE,
            gyro[1] / GYRO_SCALE,
            gyro[2] / GYRO_SCALE
        };

        // 异常值剔除：三轴角速度任一超过 ±10°/s 则跳过此样本
        if (fabsf(g[0]) < 10.0f && fabsf(g[1]) < 10.0f && fabsf(g[2]) < 10.0f) {
            sum[0] += g[0];
            sum[1] += g[1];
            sum[2] += g[2];
            valid++;
        }
        delay(2);
    }

    // 阶段 3：计算均值作为零偏
    if (valid > 50) {   // 有效样本 > 50 才算合格
        for (int j = 0; j < 3; j++) {
            gyro_offset[j] = sum[j] / valid;   // 均值即零偏
            Serial.print(F("[MPU6050] Gyro["));
            Serial.print(j);
            Serial.print(F("] Offset="));
            Serial.print(gyro_offset[j], 4);   // 打印 4 位小数
            Serial.println(F(" deg/s"));
        }
        Serial.print(F("[MPU6050] Done: "));
        Serial.print(valid);
        Serial.println(F(" samples"));
    } else {
        Serial.println(F("[MPU6050] Calib failed!"));
    }
}

// ---- 数据获取接口 ----

// 获取三轴角速度（已减去零偏）
void MPU6050_GetGyro(float* gyro_x, float* gyro_y, float* gyro_z) {
    if (gyro_x) *gyro_x = gyro_dps[0];  // X 轴（左右倾）
    if (gyro_y) *gyro_y = gyro_dps[1];  // Y 轴（膝关节轴 = 前后摆）
    if (gyro_z) *gyro_z = gyro_dps[2];  // Z 轴（竖轴 = 左右转）
}

// 获取三轴加速度
void MPU6050_GetAccel(float* accel_x, float* accel_y, float* accel_z) {
    if (accel_x) *accel_x = accel_g[0];
    if (accel_y) *accel_y = accel_g[1];
    if (accel_z) *accel_z = accel_g[2];
}

// 获取姿态角
void MPU6050_GetAngle(float* roll, float* pitch, float* yaw) {
    if (roll)  *roll  = angle[0];
    if (pitch) *pitch = angle[1];
    if (yaw)   *yaw   = angle[2];
}

// ============================================================
//             姿态解算核心（互补滤波）
// ============================================================

// 主循环中每次调用：读取传感器 → 物理量转换 → 互补滤波 → 更新角度
void MPU6050_Update(void) {
    if (!mpu_ok) return;  // 传感器未就绪，直接返回

    // ---- 步骤 1：批量读取原始数据（加速度 6 字节 + 温度 2 字节 + 陀螺仪 6 字节）----
    uint8_t buf[14];
    mpu_i2c_read_bytes(REG_ACCEL_XOUT, buf, 14);

    // 解析加速度（大端序：高字节在前）
    accel[0] = (buf[0] << 8) | buf[1];    // AX
    accel[1] = (buf[2] << 8) | buf[3];    // AY
    accel[2] = (buf[4] << 8) | buf[5];    // AZ

    // 跳过温度数据 buf[6..7]

    // 解析陀螺仪
    gyro[0]  = (buf[8] << 8) | buf[9];    // GX
    gyro[1]  = (buf[10] << 8) | buf[11];  // GY
    gyro[2]  = (buf[12] << 8) | buf[13];  // GZ

    // ---- 步骤 2：启动预热，跳过前 10 帧不稳定数据 ----
    if (init_count < 10) {
        init_count++;
        return;
    }

    // ---- 步骤 3：计算时间步长 dt（微秒 → 秒）----
    unsigned long now = micros();
    float dt = (now - last_update_time) / 1000000.0f;  // 微秒转秒
    dt = constrain(dt, 0.001f, 0.02f);  // 限制在 1ms~20ms，防止异常跳变
    last_update_time = now;

    // ---- 步骤 4：原始值 → 物理量 ----
    float ax = accel[0] / ACCEL_SCALE;                    // X 轴加速度 (g)
    float ay = accel[1] / ACCEL_SCALE;                    // Y 轴加速度 (g)
    float az = accel[2] / ACCEL_SCALE;                    // Z 轴加速度 (g)
    float gx = gyro[0] / GYRO_SCALE - gyro_offset[0];    // X 轴角速度 (°/s)，减零偏
    float gy = gyro[1] / GYRO_SCALE - gyro_offset[1];    // Y 轴角速度
    float gz = gyro[2] / GYRO_SCALE - gyro_offset[2];    // Z 轴角速度

    // 保存到全局变量（供 GetGyro/GetAccel 读取）
    accel_g[0] = ax;
    accel_g[1] = ay;
    accel_g[2] = az;
    gyro_dps[0] = gy;  // 注意：索引 0 存的是 gy（与 GetGyro 对应）
    gyro_dps[1] = gx;
    gyro_dps[2] = gz;

    // ---- 步骤 5：静止检测 ----
    // 三轴角速度均 < 阈值 → 视为静止，计数累加
    if (fabs(gx) < STILL_THRESH && fabs(gy) < STILL_THRESH && fabs(gz) < STILL_THRESH) {
        if (still_count < STILL_COUNT) still_count++;
    } else {
        still_count = 0;  // 有运动时清零
    }

    // ---- 步骤 6：由加速度计计算倾角（绝对参考）----
    float accel_r = accel_pitch(ax, ay, az);   // 重力方向算出 Roll
    float accel_p = accel_roll(ay, az);         // 重力方向算出 Pitch

    // ---- 步骤 7：互补滤波融合 Roll & Pitch ----
    float alpha = COMPLEMENTARY_FILTER;  // 0.98：陀螺仪权重

    if (still_count >= STILL_COUNT) {
        // 静止时：主要信任加速度计，缓慢拉回水平面（去漂移）
        angle[0] = angle[0] * 0.95f + accel_r * 0.05f;  // Roll：95% 历史 + 5% 加速度计
        angle[1] = angle[1] * 0.95f + accel_p * 0.05f;  // Pitch：同上
    } else {
        // 运动时：陀螺仪积分为主，加速度计小幅度修正
        angle[0] = angle[0] + gy * dt;                  // Roll 陀螺仪积分
        angle[1] = angle[1] + gx * dt;                  // Pitch 陀螺仪积分
        angle[0] = angle[0] * alpha + accel_r * (1.0f - alpha);  // 互补融合
        angle[1] = angle[1] * alpha + accel_p * (1.0f - alpha);
    }

    // ---- 步骤 8：Yaw 角处理（无绝对参考，会漂移）----
    if (fabs(gz) < YAW_DEADZONE) {
        // 竖轴角速度在死区内 → 缓慢衰减到 0（抑制漂移）
        angle[2] *= YAW_DECAY;
    } else {
        // 竖轴旋转 → 积分累加
        angle[2] += gz * dt;
    }

    // ---- 步骤 9：角度限幅 ----
    angle[0] = constrain(angle[0], -90, 90);     // Roll 限制 ±90°
    angle[1] = constrain(angle[1], -90, 90);     // Pitch 限制 ±90°
    if (angle[2] > 180)  angle[2] -= 360;        // Yaw 归一到 ±180°
    if (angle[2] < -180) angle[2] += 360;
}
