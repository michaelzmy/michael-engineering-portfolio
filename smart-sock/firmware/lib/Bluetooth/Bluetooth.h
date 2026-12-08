/**
 * @file    Bluetooth.h
 * @brief   蓝牙数据传输模块 — 头文件
 *
 *          基于 Blinker 库的 BLE 蓝牙通信。
 *          将摆腿检测结果和足底压力数据实时发送到手机 Blinker App。
 */

#ifndef BLINK_H       // 防止重复包含的预处理守卫
#define BLINK_H

#include <Arduino.h>  // 引入 Arduino 核心库

// ============ 外部接口函数声明 ============

// 初始化蓝牙模块：启动 Blinker BLE 广播，等待手机连接
void BT_Init(void);

// 蓝牙事件处理：必须在主循环中高频调用，处理心跳、数据推送等
void BT_Run(void);

// 更新并推送摆腿数据（陀螺仪相关）到手机
// state:    摆腿状态 ("前摆"/"后摆"/"左转"/"右转"/"静止")
// kneeGyro: 膝轴角速度 (°/s)
// turnGyro: 竖轴角速度 (°/s)
// roll:     Roll 角度 (°)
// pitch:    Pitch 角度 (°)
void BT_SendSwingData(const char* state, float kneeGyro, float turnGyro, float roll, float pitch);

// 更新并推送足底压力分析数据到手机
// posture:  脚姿态 ("平踩"/"踮脚"/"脚跟"/"前掌"/"离地"/"内偏"/"外偏")
// gait:     步态相位 ("脚跟着地"/"全脚着地"/"前掌蹬地"/"拖步"/"脚离地")
// total:    总压力 (g)
// front:    前掌+脚趾占比 (0.0~1.0)
// heel:     脚跟占比 (0.0~1.0)
void BT_SendFootData(const char* posture, const char* gait, uint32_t total, float front, float heel);

// 更新并推送马达触觉反馈数据到手机
// motorSpeed: 8 个马达的当前转速数组 (0~255)
// activeDesc: 当前激活的反馈描述，如 "蹬离期+前掌"、"拖步提醒"
void BT_SendMotorData(const uint8_t* motorSpeed, const char* activeDesc);

// 更新并推送双腿协同分析数据到手机
// cop:        重心偏移描述 ("重心居中"/"重心偏左"/"重心偏右")
// symmetry:   步态对称性描述 ("步态对称"/"左腿偏慢"/"右腿偏慢"/"双侧拖步")
// fogJoint:   冻步联合描述 ("无冻步"/"左腿冻步"/"右腿冻步"/"双腿冻步"...)
// peerTotal:  对端（另一只袜子）总压力 (g)
void BT_SendDualData(const char* cop, const char* symmetry, const char* fogJoint, uint32_t peerTotal);

// 检查手机是否已通过蓝牙连接
// 返回 true=已连接, false=未连接
bool BT_IsConnected(void);

#endif  // BLINK_H 结束
