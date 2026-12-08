/**
 * @file    DualFoot.cpp
 * @brief   双腿协同模块 — 实现
 *
 *          使用 ESP-NOW（802.11 无连接）在两只袜子间低延迟互传数据。
 *          主机(Master)收集对端数据并做双腿协同分析（ABCD）。
 */

#include "DualFoot.h"
#include "Position.h"   // 需要 GAIT_* 步态枚举
#include "WebDisplay.h" // 获取平均步长
#include <WiFi.h>
#include <esp_now.h>

// ============================================================
//         对端 MAC
// ============================================================
static uint8_t g_peerMac[6] = { PEER_MAC_0, PEER_MAC_1, PEER_MAC_2,
                                PEER_MAC_3, PEER_MAC_4, PEER_MAC_5 };

// ============================================================
//         本机 + 对端数据缓存
// ============================================================
static DualFootPacket g_local;    // 本机待发数据
static DualFootPacket g_peer;     // 对端最近收到的数据
static volatile bool  g_peerUpdated = false;  // 对端是否有新数据（内部待处理标志）
static volatile bool  g_resultReady = false;  // 协同分析结果是否就绪（供 HasPeer 读取）

// 对端最近收到的运动量（用于协同）
static float g_peerMotion = 0;

// 通信统计
static uint32_t g_sentOk   = 0;   // 发送成功次数
static uint32_t g_sentFail = 0;   // 发送失败次数
static uint32_t g_recvCnt  = 0;   // 收到对端数据帧数
static uint32_t g_lastRecvMs = 0; // 最近一次收到对端数据的时刻

// 帧序号
static uint16_t g_seq = 0;

// ============================================================
//         协同分析状态
// ============================================================
static CopSide       g_cop       = COP_CENTER;
static SymmetryState g_symmetry  = SYMMETRY_BALANCED;
static FogJointState g_fogJoint  = FOG_NONE;
static float g_phaseError = 0.0f;
static float g_phaseSeparation = 0.0f;
static float g_stability = 0.0f;

// 步态对称性统计（支撑时间，ms）
static uint32_t g_stanceStartLocal = 0, g_stanceStartPeer = 0;
static uint32_t g_stanceLocal = 0, g_stancePeer = 0;   // 最近一次支撑时长

// ============================================================
//         ESP-NOW 收发回调
// ============================================================

static void onEspNowRecv(const uint8_t* mac, const uint8_t* data, int len) {
    if (len < 11 || len > (int)sizeof(DualFootPacket)) {
        Serial.printf("[DUAL] 丢弃异常帧长度=%d，期望范围=11~%u\r\n", len, (unsigned)sizeof(DualFootPacket));
        return;
    }
    memset(&g_peer, 0, sizeof(DualFootPacket));
    memcpy(&g_peer, data, len);
    g_peerMotion = (g_peer.kneeGyro * g_peer.kneeGyro +
                    g_peer.turnGyro  * g_peer.turnGyro);
    g_peerMotion = sqrtf(g_peerMotion) / 10.0f;   // 换算回 °/s
    g_peerUpdated = true;
    g_recvCnt++;
    g_lastRecvMs = millis();
}

static void onEspNowSend(const uint8_t* mac, esp_now_send_status_t status) {
    if (status == ESP_NOW_SEND_SUCCESS) g_sentOk++;
    else                                g_sentFail++;
}

// ============================================================
//         初始化
// ============================================================

void DualFoot_Init(void) {
    WiFi.mode(WIFI_STA);

    if (esp_now_init() != ESP_OK) {
        Serial.println(F("[DUAL] ESP-NOW 初始化失败"));
        return;
    }
    esp_now_register_recv_cb(onEspNowRecv);
    esp_now_register_send_cb(onEspNowSend);

    // 添加对端
    esp_now_peer_info_t peer;
    memset(&peer, 0, sizeof(peer));
    memcpy(peer.peer_addr, g_peerMac, 6);
    peer.channel = ESP_NOW_CHANNEL == 0 ? WiFi.channel() : ESP_NOW_CHANNEL;
    peer.encrypt = false;
    esp_now_add_peer(&peer);

    Serial.printf("[DUAL] 角色=%s, 对端=%02X:%02X:%02X:%02X:%02X:%02X\r\n",
                  DUAL_MASTER ? "主机" : "从机",
                  g_peerMac[0], g_peerMac[1], g_peerMac[2],
                  g_peerMac[3], g_peerMac[4], g_peerMac[5]);
    Serial.printf("[DUAL] WiFi信道=%u, ESP-NOW对端信道=%u\r\n",
                  WiFi.channel(), peer.channel);
}

// ============================================================
//         本机数据上报
// ============================================================

void DualFoot_SendLocal(uint8_t posture, uint8_t gait, uint32_t total,
                        float kneeGyro, float turnGyro, float phase,
                        float confidence, uint32_t periodMs) {
    g_local.footId   = 0;                     // 由 main 设置，这里默认左
    g_local.posture  = posture;
    g_local.gait     = gait;
    g_local.total    = (uint16_t)total;
    g_local.seq      = ++g_seq;
    g_local.kneeGyro = (int16_t)(kneeGyro * 10);
    g_local.turnGyro = (int16_t)(turnGyro * 10);
    float m = fabsf(kneeGyro) + fabsf(turnGyro);
    g_local.motion   = (uint8_t)((m > 25.5f) ? 255 : m * 10);
    g_local.phase = (uint16_t)(constrain(phase, 0.0f, 0.999f) * 1000.0f);
    g_local.periodMs = (uint16_t)constrain(periodMs, 0UL, 65535UL);
    g_local.confidence = (uint8_t)(constrain(confidence, 0.0f, 1.0f) * 100.0f);
}

// 发送本机数据到对端
static void dualSend(void) {
    esp_err_t r = esp_now_send(g_peerMac, (uint8_t*)&g_local, sizeof(g_local));
    (void)r;
}

// ============================================================
//         主循环
// ============================================================

void DualFoot_Loop(void) {
    // 每 50ms 发一次本机数据（约 20Hz）
    static uint32_t lastSend = 0;
    uint32_t now = millis();
    if (now - lastSend >= 50) {
        lastSend = now;
        dualSend();
    }

    if (!g_peerUpdated) {
        g_resultReady = false;   // 无新对端数据 → 清结果标志
        return;
    }

    // ============ 协同分析（ABCD） ============

    float phaseDifference = ((int32_t)g_local.phase - (int32_t)g_peer.phase) / 1000.0f;
    if (phaseDifference > 0.5f) phaseDifference -= 1.0f;
    else if (phaseDifference < -0.5f) phaseDifference += 1.0f;

    // The older distance estimate uses the shorter gap around the cycle.
    g_phaseSeparation = fabsf(phaseDifference);

    // Rhythm feedback uses signed error relative to half a cycle apart.
    const float phaseError = phaseDifference >= 0.0f
        ? phaseDifference - 0.5f
        : phaseDifference + 0.5f;
    g_phaseError = phaseError;
    float pressureBalance = 1.0f - min(1.0f, fabsf((float)g_local.total - g_peer.total) / 1000.0f);
    float confidence = min(g_local.confidence, g_peer.confidence) / 100.0f;
    float freshness = (millis() - g_lastRecvMs <= 300) ? 1.0f : 0.0f;
    g_stability = constrain(0.45f * pressureBalance +
                            0.35f * (1.0f - min(1.0f, fabsf(phaseError) * 2.0f)) +
                            0.20f * confidence * freshness, 0.0f, 1.0f);

    // ---- A. 重心偏移（C）: 左右总压差 ----
    int16_t diff = (int16_t)g_local.total - (int16_t)g_peer.total;
    const int16_t CENTER_TOL = 300;   // 容差(g)：小于此值视为居中
    if (diff > CENTER_TOL)      g_cop = COP_RIGHT;
    else if (diff < -CENTER_TOL) g_cop = COP_LEFT;
    else                         g_cop = COP_CENTER;

    // ---- D. 冻步联合判定 ----
    bool localStill = (g_local.motion < 100);      // motion<10°/s
    bool peerStill  = (g_peer.motion  < 100);
    bool localFreeze = (g_local.gait == GAIT_FREEZE || g_local.gait == GAIT_FREEZE_RISK);
    bool peerFreeze  = (g_peer.gait  == GAIT_FREEZE || g_peer.gait  == GAIT_FREEZE_RISK);
    // Estimate distance from phase separation and the configured stride length.
    const float currentDistanceCm = g_phaseSeparation * WebDisplay_GetStrideLengthCm();
    
    // 判断是否有有效运动 (避免静止站立时误判为冻步)
    float localMotionDeg = g_local.motion / 10.0f;
    bool isMoving = (localMotionDeg >= 8.0f || g_peerMotion >= 8.0f);
    bool isDistanceTooSmall = isMoving && (currentDistanceCm < 10.0f);

    // 双腿是否都静态 → 真冻步；单侧静态→可能只是站立
    if (localStill && peerStill) {
        if (localFreeze && peerFreeze)      g_fogJoint = FOG_BOTH;
        else if (localFreeze)               g_fogJoint = FOG_LEFT;
        else if (peerFreeze)                g_fogJoint = FOG_RIGHT;
        else if (g_local.gait == GAIT_FREEZE_RISK) g_fogJoint = FOG_RISK_LEFT;
        else if (g_peer.gait  == GAIT_FREEZE_RISK) g_fogJoint = FOG_RISK_RIGHT;
        else g_fogJoint = FOG_NONE;
    } else if (isDistanceTooSmall) {
        // 触发条件：有运动但两腿距离估计小于10cm时，触发冻腿提示
        g_fogJoint = FOG_BOTH;
    } else {
        g_fogJoint = FOG_NONE;
    }

    // ---- A. 步态对称性 ----
    bool localStance = (g_local.gait == GAIT_STANCE || g_local.gait == GAIT_HEEL_STRIKE);
    bool peerStance  = (g_peer.gait  == GAIT_STANCE || g_peer.gait  == GAIT_HEEL_STRIKE);
    // 统计支撑时间
    if (localStance && g_stanceStartLocal == 0) g_stanceStartLocal = millis();
    if (!localStance && g_stanceStartLocal) {
        g_stanceLocal = millis() - g_stanceStartLocal;
        g_stanceStartLocal = 0;
    }
    if (peerStance && g_stanceStartPeer == 0) g_stanceStartPeer = millis();
    if (!peerStance && g_stanceStartPeer) {
        g_stancePeer = millis() - g_stanceStartPeer;
        g_stanceStartPeer = 0;
    }
    // 比较支撑时长
    if (g_stanceLocal > 100 && g_stancePeer > 100) {
        float ratio = (float)g_stanceLocal / g_stancePeer;
        const float SYM_RATIO = 0.8f;   // 低于 0.8 或高于 1.2 判不对称
        if (ratio < SYM_RATIO)      g_symmetry = SYMMETRY_LEFT_SLOW;
        else if (ratio > 1.0f / SYM_RATIO) g_symmetry = SYMMETRY_RIGHT_SLOW;
        else                        g_symmetry = SYMMETRY_BALANCED;
        // 双侧拖步
        if (g_local.gait == GAIT_DRAG && g_peer.gait == GAIT_DRAG) {
            g_symmetry = SYMMETRY_BOTH_DRAG;
        }
    }

    g_peerUpdated = false;
    g_resultReady = true;    // 协同结果就绪，供 HasPeer() 读取后推送
}

// ============================================================
//         数据获取接口
// ============================================================

bool DualFoot_HasPeer(void) { return g_resultReady; }
uint8_t DualFoot_GetPeerPosture(void) { return g_peer.posture; }
uint8_t DualFoot_GetPeerGait(void) { return g_peer.gait; }
uint32_t DualFoot_GetPeerTotal(void) { return g_peer.total; }
float DualFoot_GetPeerMotion(void) { return g_peerMotion; }

CopSide DualFoot_GetCop(void) { return g_cop; }
SymmetryState DualFoot_GetSymmetry(void) { return g_symmetry; }
FogJointState DualFoot_GetFogJoint(void) { return g_fogJoint; }

const char* DualFoot_GetCopStr(void) {
    switch (g_cop) {
        case COP_LEFT:  return "Left Shift";
        case COP_RIGHT: return "Right Shift";
        default:        return "Center";
    }
}
const char* DualFoot_GetSymmetryStr(void) {
    switch (g_symmetry) {
        case SYMMETRY_LEFT_SLOW:  return "Left Slow";
        case SYMMETRY_RIGHT_SLOW: return "Right Slow";
        case SYMMETRY_BOTH_DRAG:  return "Both Drag";
        default:                  return "Balanced";
    }
}
const char* DualFoot_GetFogJointStr(void) {
    switch (g_fogJoint) {
        case FOG_LEFT:      return "Left FOG";
        case FOG_RIGHT:     return "Right FOG";
        case FOG_BOTH:      return "Both FOG";
        case FOG_RISK_LEFT: return "Left Risk";
        case FOG_RISK_RIGHT:return "Right Risk";
        case FOG_RISK_BOTH: return "Both Risk";
        default:            return "None";
    }
}

float DualFoot_GetPhaseError(void) { return g_phaseError; }
float DualFoot_GetPhaseSeparation(void) { return g_phaseSeparation; }
float DualFoot_GetStability(void) { return g_stability; }
bool DualFoot_IsPeerFresh(void) { return g_lastRecvMs != 0 && millis() - g_lastRecvMs <= 300; }

void DualFoot_PrintMac(void) {
    Serial.print("[DUAL] 本机MAC: ");
    Serial.println(WiFi.macAddress());
}

// ============================================================
//         通信状态与双腿动态信息打印（供 main 调用）
// ============================================================

// 把对端姿态枚举转成字符串（与 Position.h 的 FootPostureState 保持一致）
static const char* peerPostureStr(uint8_t p) {
    switch (p) {
        case 0:  return "离地";   // FOOT_OFF
        case 1:  return "平踩";   // FOOT_FLAT
        case 2:  return "前掌";   // FOOT_FOREFOOT
        case 3:  return "脚跟";   // FOOT_HEEL
        case 4:  return "踮脚";   // FOOT_TOE
        case 5:  return "内偏";   // FOOT_MEDIAL
        case 6:  return "外偏";   // FOOT_LATERAL
        default: return "未知";
    }
}

// 把对端步态枚举转成字符串（与 Position.h 的 GaitPhase 保持一致）
static const char* peerGaitStr(uint8_t g) {
    switch (g) {
        case 0:  return "摆动相";   // GAIT_SWING
        case 1:  return "脚跟着地"; // GAIT_HEEL_STRIKE
        case 2:  return "站立中期"; // GAIT_STANCE
        case 3:  return "蹬离期";   // GAIT_PUSH_OFF
        case 4:  return "拖步";     // GAIT_DRAG
        case 5:  return "冻步";     // GAIT_FREEZE
        case 6:  return "冻步预判"; // GAIT_FREEZE_RISK
        default: return "未知";
    }
}

// 判断 ESP-NOW 通信状态并打印
void DualFoot_PrintStatus(void) {
    uint32_t now = millis();
    uint32_t dt  = (g_lastRecvMs == 0) ? 0xFFFFFFFF : (now - g_lastRecvMs);

    const char* link = "未连接";
    if (dt < 1000)        link = "已连接";
    else if (dt < 3000)   link = "弱连接(超时)";
    else if (dt < 10000)  link = "断连中";
    else                  link = "已断开";

    Serial.printf("[DUAL] 通信: %s  发成功=%u 发失败=%u  收帧=%u  距上次收=%ums\r\n",
                  link, g_sentOk, g_sentFail, g_recvCnt,
                  (dt == 0xFFFFFFFF) ? 0 : dt);

    Serial.printf("[DUAL] 双腿动态: 本机 姿态=%s 步态=%s 总压=%ug 运动=%u\r\n",
                  peerPostureStr(g_local.posture),
                  peerGaitStr(g_local.gait),
                  g_local.total, g_local.motion);
    Serial.printf("[DUAL]           对端 姿态=%s 步态=%s 总压=%ug 运动=%u\r\n",
                  peerPostureStr(g_peer.posture),
                  peerGaitStr(g_peer.gait),
                  g_peer.total, g_peer.motion);

    Serial.printf("[DUAL] 分析: 重心=%s  对称性=%s  冻步=%s\r\n",
                  DualFoot_GetCopStr(),
                  DualFoot_GetSymmetryStr(),
                  DualFoot_GetFogJointStr());
}
