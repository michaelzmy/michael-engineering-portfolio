/**
 * @file    Foot.h
 * @brief   足底压力传感器模块 — 头文件
 *
 *          通过 BLE 连接鞋垫中的 MX-01 蓝牙模块，自动接收压力数据。
 *          数据帧格式：39 字节，帧头 0xAA + 左右脚标识 + 18 点压力(每点2字节) + 校验和
 *
 *          用法：
 *            Foot_Begin();                // 初始化 BLE 连接
 *            Foot_Update();               // 主循环中调用
 *            if (Foot_IsDataReady()) {     // 有新数据？
 *                Foot_PrintFrame();        // 串口打印
 *                Foot_ClearDataReady();    // 清标志
 *            }
 */

#ifndef FOOT_H       // 防止重复包含的预处理守卫
#define FOOT_H

#include <Arduino.h>  // Arduino 核心头文件

#define FOOT_POINT_COUNT 18  // 18 个压力传感器点

// 左右脚枚举：对应数据帧中第 2 字节的值
typedef enum {
    FOOT_LEFT  = 0x01,   // 左脚
    FOOT_RIGHT = 0x02    // 右脚
} FootSide;

// ============ 外部接口函数声明 ============

// 初始化：BLE 连接压力传感器并启动数据接收（在 setup 中调用一次）
void Foot_Begin(void);

// 主循环中高频调用：处理 BLE 断线重连和数据解析
void Foot_Update(void);

// 检查是否有新的完整数据帧解析完成
bool Foot_IsDataReady(void);

// 清除数据就绪标志，准备接收下一帧
void Foot_ClearDataReady(void);

// 获取当前帧的左右脚标识
FootSide Foot_GetSide(void);

// 获取 18 个压力点的值指针（只读，单位 g）
const uint16_t* Foot_GetPoints(void);

// 获取指定编号的压力值（index 范围 1~18，对应协议中的点位编号）
uint16_t Foot_GetPoint(uint8_t index);

// 通过串口打印当前帧的 18 个压力值
void Foot_PrintFrame(void);

#endif  // FOOT_H 结束
