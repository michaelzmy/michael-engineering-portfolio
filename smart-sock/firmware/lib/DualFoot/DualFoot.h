/**
 * @file    DualFoot.h
 * @brief   双腿协同模块 — 头文件
 *
 *          基于 ESP-NOW 实现双袜通信 + 双腿步态协同分析。
 *
 *          架构：
 *            左袜ESP32 ──ESP-NOW──→ 右袜ESP32（主机）
 *              每帧数据：压力姿态/步态/总压/运动量/陀螺仪
 *
 *          协同分析（ABCD）：
 *            A. 步态对称性：对比左右腿支撑时间/步频
 *            B. 抬脚检测+障碍提示：摆动相对侧支撑不稳预警
 *            C. 双足重心：左右压力差 → 重心偏移方向
 *            D. 冻步联合判定：双腿都不动才判冻步
 *
 *          主机（Master）收集从机数据并分析；从机（Slave）只上报。
 */

#ifndef DUALFOOT_H
#define DUALFOOT_H

#include <Arduino.h>

// ============================================================
//         ESP-NOW 配置
// ============================================================

// 对端 ESP32 的 MAC 地址（公开版本已替换为占位值，烧录前改成另一只袜子的实际 MAC）
#ifndef PEER_MAC_0
#define PEER_MAC_0 0x00
#endif
#ifndef PEER_MAC_1
#define PEER_MAC_1 0x00
#endif
#ifndef PEER_MAC_2
#define PEER_MAC_2 0x00
#endif
#ifndef PEER_MAC_3
#define PEER_MAC_3 0x00
#endif
#ifndef PEER_MAC_4
#define PEER_MAC_4 0x00
#endif
#ifndef PEER_MAC_5
#define PEER_MAC_5 0x00
#endif

// 本机角色：1=主机(Master，接收+分析)，0=从机(Slave，只发送)
#ifndef DUAL_MASTER
#define DUAL_MASTER 1
#endif

#define ESP_NOW_CHANNEL 0   // 0=跟随当前 WiFi 信道，确保局域网 WiFi 与 ESP-NOW 共存

// ============================================================
//         双袜同步数据结构
// ============================================================

// 单脚上传的数据帧（ESP-NOW 载荷，固定小端序）
typedef struct {
    uint8_t  footId;        // 0=左, 1=右
    uint8_t  posture;       // FootPostureState
    uint8_t  gait;          // GaitPhase
    uint16_t total;         // 总压力 (g)
    uint16_t seq;           // 帧序号（防重）
    int16_t  kneeGyro;      // 膝轴角速度 ×10
    int16_t  turnGyro;      // 竖轴角速度 ×10
    uint8_t  motion;        // 运动量 ×10 (0~255)
    uint16_t phase;         // 连续相位 ×1000
    uint16_t periodMs;      // 步周期(ms)
    uint8_t  confidence;    // 相位置信度 ×100
} DualFootPacket;

// ============================================================
//         双腿协同分析结果
// ============================================================

// 重心偏移方向
typedef enum {
    COP_CENTER,    // 重心居中
    COP_LEFT,      // 重心偏左
    COP_RIGHT      // 重心偏右
} CopSide;

// 步态对称性
typedef enum {
    SYMMETRY_BALANCED,   // 对称（正常）
    SYMMETRY_LEFT_SLOW,  // 左腿偏慢/弱
    SYMMETRY_RIGHT_SLOW, // 右腿偏慢/弱
    SYMMETRY_BOTH_DRAG   // 双侧拖步
} SymmetryState;

// 冻步联合状态
typedef enum {
    FOG_NONE,        // 无冻步
    FOG_LEFT,        // 左腿冻步
    FOG_RIGHT,       // 右腿冻步
    FOG_BOTH,        // 双腿冻步
    FOG_RISK_LEFT,   // 左腿预判
    FOG_RISK_RIGHT,  // 右腿预判
    FOG_RISK_BOTH    // 双腿预判
} FogJointState;

// ============================================================
//                接口函数
// ============================================================

// ---- 初始化与主循环 ----
void DualFoot_Init(void);                    // 初始化 ESP-NOW（需在 WiFi 之后）
void DualFoot_Loop(void);                    // 主循环：发送本机 + 处理接收

// ---- 本机数据上报（每帧压力更新后调用） ----
void DualFoot_SendLocal(uint8_t posture, uint8_t gait, uint32_t total,
                        float kneeGyro, float turnGyro, float phase,
                        float confidence, uint32_t periodMs);

// ---- 对端数据获取 ----
bool DualFoot_HasPeer(void);                 // 是否收到对端数据
uint8_t DualFoot_GetPeerPosture(void);       // 对端姿态
uint8_t DualFoot_GetPeerGait(void);          // 对端步态
uint32_t DualFoot_GetPeerTotal(void);        // 对端总压
float DualFoot_GetPeerMotion(void);          // 对端运动量

// ---- 协同分析结果 ----
CopSide DualFoot_GetCop(void);               // 重心偏移
SymmetryState DualFoot_GetSymmetry(void);    // 步态对称性
FogJointState DualFoot_GetFogJoint(void);    // 冻步联合判定
const char* DualFoot_GetCopStr(void);        // 重心中文描述
const char* DualFoot_GetSymmetryStr(void);   // 对称性中文描述
const char* DualFoot_GetFogJointStr(void);   // 冻步联合中文描述
float DualFoot_GetPhaseError(void);       // Signed deviation from half a cycle.
float DualFoot_GetPhaseSeparation(void);  // Shortest gap in cycles, from 0 to 0.5.
float DualFoot_GetStability(void);
bool DualFoot_IsPeerFresh(void);

// 调试：打印本机 MAC（用于填写对端 PEER_MAC）
void DualFoot_PrintMac(void);

// 调试：打印 ESP-NOW 通信状态 + 双腿动态信息（重心/对称性/冻步/对端数据）
void DualFoot_PrintStatus(void);

#endif  // DUALFOOT_H
