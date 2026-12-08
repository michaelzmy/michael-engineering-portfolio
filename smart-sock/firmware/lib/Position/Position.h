/**
 * @file    Position.h
 * @brief   姿态解算模块 — 头文件
 *
 *          本模块封装了两类独立的姿态检测：
 *            1. MPU6050（IMU）：小腿摆腿动作检测（前后摆/左右转）
 *            2. 足底压力传感器  ：单脚姿态识别（平踩/踮脚/脚跟/前掌/离地/内偏/外偏）
 *
 *          两类检测互不依赖，可单独调用。
 */

#ifndef POSITION_H       // 防止重复包含的预处理守卫
#define POSITION_H

#include <Arduino.h>     // Arduino 核心头文件

// ============================================================
//        一、MPU6050 摆腿动作相关定义
// ============================================================

// 摆腿动作状态枚举（由 MPU6050 陀螺仪数据判断得出）
typedef enum {
    SWING_STILL,           // 静止：无明显动作，角速度低于阈值
    SWING_FORWARD,         // 前摆：小腿向前踢出（膝轴正方向角速度）
    SWING_BACKWARD,        // 后摆：小腿向后蹬（膝轴负方向角速度）
    SWING_LEFT_TURN,       // 左转：小腿外旋（竖轴正方向角速度）
    SWING_RIGHT_TURN       // 右转：小腿内旋（竖轴负方向角速度）
} SwingState;

#define SWING_THRESHOLD 60.0f   // 摆腿角速度阈值 (°/s)：超过此值视为有摆腿动作
#define TURN_THRESHOLD  50.0f   // 旋转角速度阈值 (°/s)：超过此值视为有转向动作

#define KNEE_AXIS  1             // 膝轴在 gyro[] 数组中的索引（Y 轴）
#define TURN_AXIS  2             // 竖轴在 gyro[] 数组中的索引（Z 轴）

// ============================================================
//        二、足底压力姿态相关定义
// ============================================================

// 单脚姿态枚举（由 Foot 模块的 18 点压力数据分析得出）
typedef enum {
    FOOT_OFF,          // 离地：所有点几乎无压力
    FOOT_FLAT,         // 平踩：前中后三区都有压力且分布均匀
    FOOT_FOREFOOT,     // 前掌：前掌/脚趾压力主导
    FOOT_HEEL,         // 脚跟：脚跟压力主导
    FOOT_TOE,          // 踮脚：脚趾/前掌压力主导，脚跟几乎不受力
    FOOT_MEDIAL,       // 内偏：足弓内侧（拇趾侧）压力偏大
    FOOT_LATERAL       // 外偏：足弓外侧（小趾侧）压力偏大
} FootPostureState;

// 步态相位枚举（用于行走/跑步的步态周期分析）
typedef enum {
    GAIT_SWING,         // 摆动相：脚离地，向前摆动中
    GAIT_HEEL_STRIKE,   // 脚跟着地：仅脚跟区域受力
    GAIT_STANCE,        // 站立中期：脚跟+前掌都受力，全脚着地
    GAIT_PUSH_OFF,      // 蹬离期：仅前掌受力，脚跟抬起准备离地
    GAIT_DRAG,          // 拖步：长时间站立但身体无位移（异常步态）
    GAIT_FREEZE,        // 冻步：腿不动、超过 1 秒
    GAIT_FREEZE_RISK    // 冻步预判：运动量趋近 0，预计即将冻步
} GaitPhase;

// 步态相位阈值
#define HEEL_THRESHOLD    30    // 脚跟区压力阈值 (g)
#define FOREFOOT_THRESHOLD 30   // 前掌区压力阈值 (g)
#define DRAG_TIMEOUT_MS   1500  // 拖步超时时间 (ms)
#define FREEZE_TIMEOUT_MS 1000  // 冻步超时时间 (ms)：腿不动且脚着地超过此值
#define FREEZE_RISK_MS    400   // 冻步预判时间 (ms)：运动量低于阈值持续此值则预警

// 18 个压力点的身体区域索引映射（数组下标 0~17 对应协议点位编号 1~18）
// 区域划分（左右脚编号相同，物理位置镜像）：
//   脚趾(Toes)    : 点位 2,8,14,18   → 数组 [1,7,13,17]
//   前掌(Forefoot) : 点位 1,7,13,17   → 数组 [0,6,12,16]
//   中部(Midfoot)  : 点位 6,12,16     → 数组 [5,11,15]
//   中后跟(MidHeel) : 点位 5,11,15    → 数组 [4,10,14]
//   脚跟(Heel)      : 点位 3,4,9,10   → 数组 [2,3,8,9]

// 压力阈值
#define FOOT_OFF_THRESHOLD      20     // 离地阈值 (g)：总压力低于此值视为脚离地
#define FOOT_RATIO_THRESHOLD    0.55f  // 主区比例阈值：占比超过此值认为该区域主导

// ============================================================
//                外部接口函数声明
// ============================================================

// ---- MPU6050 摆腿部分 ----
void Position_Init(void);                              // 初始化 MPU6050 并校准
void Position_Update(void);                            // 更新姿态数据
bool Position_IsOK(void);                              // 检查 MPU6050 是否正常
float Position_GetRoll(void);                          // 获取 Roll 角度
float Position_GetPitch(void);                         // 获取 Pitch 角度
float Position_GetYaw(void);                           // 获取 Yaw 角度
float Position_GetKneeGyro(void);                      // 获取膝轴（前后摆）角速度
float Position_GetTurnGyro(void);                      // 获取竖轴（左右转）角速度
SwingState Position_GetSwingState(void);               // 获取摆腿状态枚举
const char* Position_GetSwingStateStr(void);            // 获取摆腿状态中文描述

// ---- 足底压力部分 ----
void Position_FeedFootPoints(const uint16_t* points, bool isLeftFoot);  // 喂入 18 个压力点
void Position_FootUpdate(void);                                         // 执行压力姿态判断
FootPostureState Position_GetFootPosture(void);                         // 获取压力姿态枚举
const char* Position_GetFootPostureStr(void);                           // 获取压力姿态中文描述
uint32_t Position_GetFootTotal(void);                                   // 获取总压力 (g)
float Position_GetFootFrontRatio(void);                                  // 获取前掌+脚趾占比
float Position_GetFootHeelRatio(void);                                   // 获取脚跟占比

// ---- 步态相位部分 ----
void Position_GaitUpdate(void);                        // 步态相位分析
GaitPhase Position_GetGaitPhase(void);                 // 获取步态相位枚举
const char* Position_GetGaitPhaseStr(void);             // 获取步态相位中文描述
uint32_t Position_GetGaitPhaseDuration(void);           // 获取当前相位持续时间 (ms)

float Position_GetContinuousPhase(void);
float Position_GetPhaseConfidence(void);
uint32_t Position_GetStepPeriodMs(void);

#endif  // POSITION_H 结束
