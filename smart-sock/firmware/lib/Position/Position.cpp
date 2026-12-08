/**
 * @file    Position.cpp
 * @brief   姿态解算模块 — 实现
 *
 *          包含两套独立的姿态检测系统：
 *          1. MPU6050（IMU）→ 小腿摆腿动作
 *          2. 足底压力传感器  → 单脚姿势判断 + 步态相位分析
 *
 *          两部分互不依赖，可单独使用。
 */

#include "Position.h"    // 本模块头文件
#include "Mpu6050.h"     // MPU6050 传感器驱动
#include <math.h>         // 数学库（fabsf）

// ============================================================
//              模块内部静态变量
// ============================================================

// ---- MPU6050 部分 ----
static float roll, pitch, yaw;           // 姿态角度
static float knee_gyro, turn_gyro;       // 膝轴和竖轴角速度
static SwingState swing_state = SWING_STILL;  // 当前摆腿状态

// ---- 足底压力部分 ----
static uint16_t s_footPoints[18] = {0};  // 18 个压力点缓存
static bool     s_footReady   = false;   // 是否有新压力数据
static bool     s_footIsLeft  = true;    // 当前缓存的脚是左脚还是右脚
static FootPostureState s_footPosture = FOOT_OFF;  // 当前脚掌姿态
static uint32_t s_footTotal   = 0;       // 总压力 g
static float    s_footFront   = 0.0f;    // 前掌+脚趾占比
static float    s_footHeel    = 0.0f;    // 脚跟占比

// ---- 步态相位 ----
static GaitPhase s_gaitPhase = GAIT_SWING;
static uint32_t  s_gaitPhaseStart = 0;
static uint32_t  s_gaitPhaseDuration = 0;
static float     s_continuousPhase = 0.0f;
static float     s_phaseConfidence = 0.0f;
static uint32_t  s_stepPeriodMs = 1000;
static uint32_t  s_lastHeelStrike = 0;

// ---- 冻步计时 ----
static uint32_t  s_freezeStart = 0;  // 冻步计时开始 (ms)

// ============================================================
//        MPU6050 摆腿动作检测
// ============================================================

// 初始化：初始化 MPU6050 并执行陀螺仪零偏校准
void Position_Init(void) {
    MPU6050_Init();          // 初始化硬件
    if (MPU6050_IsOK()) {
        MPU6050_Calibrate(); // 传感器正常则校准陀螺仪零偏
    }
}

// 检查 MPU6050 是否已连接
bool Position_IsOK(void) {
    return MPU6050_IsOK();
}

// 更新姿态数据：读取 MPU6050 → 计算摆腿状态
void Position_Update(void) {
    MPU6050_Update();  // 读取传感器并执行互补滤波

    float gy, gz;
    MPU6050_GetAngle(&roll, &pitch, &yaw);    // 获取姿态角度
    MPU6050_GetGyro(NULL, &gy, &gz);           // 获取 Y、Z 轴角速度（X 轴不需要）

    knee_gyro = gy;   // 膝轴角速度（前后摆）
    turn_gyro = gz;   // 竖轴角速度（左右转）

    // 判断摆腿状态：旋转优先级 > 前后摆
    if (turn_gyro > TURN_THRESHOLD) {
        swing_state = SWING_LEFT_TURN;           // 左转
    } else if (turn_gyro < -TURN_THRESHOLD) {
        swing_state = SWING_RIGHT_TURN;          // 右转
    } else if (knee_gyro > SWING_THRESHOLD) {
        swing_state = SWING_FORWARD;             // 前摆
    } else if (knee_gyro < -SWING_THRESHOLD) {
        swing_state = SWING_BACKWARD;            // 后摆
    } else {
        swing_state = SWING_STILL;               // 静止
    }
}

// ---- 姿态角度获取 ----
float Position_GetRoll(void)   { return roll; }
float Position_GetPitch(void)  { return pitch; }
float Position_GetYaw(void)    { return yaw; }
float Position_GetKneeGyro(void) { return knee_gyro; }
float Position_GetTurnGyro(void) { return turn_gyro; }

SwingState Position_GetSwingState(void) { return swing_state; }

// 获取摆腿状态的中文描述字符串
const char* Position_GetSwingStateStr(void) {
    switch (swing_state) {
        case SWING_FORWARD:    return "Forward";
        case SWING_BACKWARD:   return "Backward";
        case SWING_LEFT_TURN:  return "Left Turn";
        case SWING_RIGHT_TURN: return "Right Turn";
        default:               return "Still";
    }
}

// ============================================================
//         足底压力姿态判断
// ============================================================

// 18 个点的身体区域索引（0-based 数组下标）
// 区域映射关系（与 Foot 模块协议一致）：
static const uint8_t TOE_IDX[]    = {1, 7, 13, 17};      // 脚趾区域：4 个点
static const uint8_t FOREFOOT_IDX[] = {0, 6, 12, 16};    // 前掌区域：4 个点
static const uint8_t HEEL_IDX[]   = {2, 3, 8, 9};        // 脚跟区域：4 个点
static const uint8_t MIDFOOT_IDX[] = {5, 11, 15};        // 足弓中部：3 个点

// 内外侧索引（根据 s_footIsLeft 自动镜像）
// 左脚内侧（拇趾侧）：数组前半部分索引
static const uint8_t LEFT_MEDIAL[]   = {0, 1, 4, 5, 12, 13, 16, 17};
static const uint8_t LEFT_LATERAL[]  = {2, 3, 6, 7, 8, 9, 10, 11, 14, 15};
// 右脚镜像：内侧和外侧互换
static const uint8_t RIGHT_MEDIAL[]  = {2, 3, 6, 7, 8, 9, 10, 11, 14, 15};
static const uint8_t RIGHT_LATERAL[] = {0, 1, 4, 5, 12, 13, 16, 17};

// 辅助函数：对指定索引数组的压力值求和
static uint32_t sumIdx(const uint16_t* p, const uint8_t* idx, uint8_t n) {
    uint32_t s = 0;
    for (uint8_t i = 0; i < n; i++) s += p[idx[i]];
    return s;
}

// 喂入新的 18 点压力数据（由 Foot 模块在主循环中调用）
void Position_FeedFootPoints(const uint16_t* points, bool isLeftFoot) {
    if (points == nullptr) return;                      // 空指针保护
    memcpy(s_footPoints, points, sizeof(s_footPoints)); // 拷贝压力数据
    s_footIsLeft = isLeftFoot;                          // 记录左右脚
    s_footReady  = true;                                 // 标记数据已就绪
}

// 执行压力姿态判断：在 FeedFootPoints 之后调用
void Position_FootUpdate(void) {
    if (!s_footReady) {   // 没有新数据时所有值归零
        s_footPosture = FOOT_OFF;
        s_footTotal   = 0;
        s_footFront   = 0.0f;
        s_footHeel    = 0.0f;
        return;
    }

    // ---- 计算总压力和分区占比 ----
    s_footTotal = 0;
    for (uint8_t i = 0; i < 18; i++) s_footTotal += s_footPoints[i];

    if (s_footTotal < FOOT_OFF_THRESHOLD) {  // 总压力 < 20g → 离地
        s_footPosture = FOOT_OFF;
        s_footFront = 0.0f;
        s_footHeel  = 0.0f;
        return;
    }

    // 计算各区域压力
    uint32_t sumToe     = sumIdx(s_footPoints, TOE_IDX,     4);  // 脚趾
    uint32_t sumFore    = sumIdx(s_footPoints, FOREFOOT_IDX, 4); // 前掌
    uint32_t sumHeel    = sumIdx(s_footPoints, HEEL_IDX,    4);  // 脚跟
    uint32_t sumMid     = sumIdx(s_footPoints, MIDFOOT_IDX, 3);  // 中部

    // 计算占比
    s_footFront = (float)(sumToe + sumFore) / (float)s_footTotal;  // 前区占比
    s_footHeel  = (float)sumHeel / (float)s_footTotal;             // 后区占比

    // ---- 姿态分类 ----
    if (s_footFront > FOOT_RATIO_THRESHOLD && s_footHeel < (1.0f - FOOT_RATIO_THRESHOLD)) {
        s_footPosture = FOOT_TOE;     // 前部 > 55% 且 后部 < 45% → 踮脚
    } else if (s_footHeel > FOOT_RATIO_THRESHOLD && s_footFront < (1.0f - FOOT_RATIO_THRESHOLD)) {
        s_footPosture = FOOT_HEEL;    // 后部 > 55% → 脚跟
    } else if (s_footFront > 0.35f && s_footHeel > 0.25f) {
        s_footPosture = FOOT_FOREFOOT; // 前后都有、前掌稍高 → 前掌
    } else {
        s_footPosture = FOOT_FLAT;    // 前后相对均匀 → 平踩
    }

    // ---- 内外偏检测（仅在平踩或前掌时才判断）----
    if (s_footPosture == FOOT_FLAT || s_footPosture == FOOT_FOREFOOT) {
        const uint8_t* medialIdx;
        const uint8_t* lateralIdx;
        uint8_t medialN, lateralN;

        if (s_footIsLeft) {
            medialIdx  = LEFT_MEDIAL;   medialN  = sizeof(LEFT_MEDIAL);
            lateralIdx = LEFT_LATERAL;  lateralN = sizeof(LEFT_LATERAL);
        } else {
            medialIdx  = RIGHT_MEDIAL;  medialN  = sizeof(RIGHT_MEDIAL);
            lateralIdx = RIGHT_LATERAL; lateralN = sizeof(RIGHT_LATERAL);
        }

        uint32_t sumMedial  = sumIdx(s_footPoints, medialIdx,  medialN);   // 内侧压力
        uint32_t sumLateral = sumIdx(s_footPoints, lateralIdx, lateralN);  // 外侧压力

        if (sumMedial + sumLateral > 0) {
            float medRatio = (float)sumMedial / (float)(sumMedial + sumLateral);
            if (medRatio > 0.6f)      s_footPosture = FOOT_MEDIAL;  // 内侧占比 > 60% → 内偏
            else if (medRatio < 0.4f) s_footPosture = FOOT_LATERAL; // 内侧占比 < 40% → 外偏
        }
    }
}

// 获取当前压力姿态
FootPostureState Position_GetFootPosture(void) { return s_footPosture; }

// 获取压力姿态的中文描述字符串
const char* Position_GetFootPostureStr(void) {
    switch (s_footPosture) {
        case FOOT_FLAT:      return "Flat";
        case FOOT_FOREFOOT:  return "Forefoot";
        case FOOT_HEEL:      return "Heel";
        case FOOT_TOE:       return "Toe";
        case FOOT_MEDIAL:    return "Medial";
        case FOOT_LATERAL:   return "Lateral";
        default:             return "Off-ground";
    }
}

uint32_t Position_GetFootTotal(void) { return s_footTotal; }
float    Position_GetFootFrontRatio(void) { return s_footFront; }
float    Position_GetFootHeelRatio(void)  { return s_footHeel; }

// ============================================================
//              步态相位分析
// ============================================================

// 脚跟区域压力求和（0-based 数组索引 2,3,8,9）
static uint32_t sumHeel(const uint16_t* p) {
    return p[2] + p[3] + p[8] + p[9];
}

// 前掌+脚趾区域压力求和（数组索引 0,1,6,7,12,13,16,17）
static uint32_t sumForefoot(const uint16_t* p) {
    return p[0] + p[1] + p[6] + p[7] + p[12] + p[13] + p[16] + p[17];
}

// 步态相位更新：根据压力分布和持续时间判断当前步态阶段
void Position_GaitUpdate(void) {
    uint32_t now = millis();
    GaitPhase newPhase = s_gaitPhase;
    GaitPhase oldPhase = s_gaitPhase;

    if (!s_footReady) {
        newPhase = GAIT_SWING;   // 无压力数据 → 摆动相
    } else {
        uint32_t heelSum = sumHeel(s_footPoints);      // 脚跟总压力
        uint32_t foreSum = sumForefoot(s_footPoints);  // 前掌总压力

        // 规则判定
        if (s_footTotal < 20) {                                        // 总压 < 20g
            newPhase = GAIT_SWING;                                        // 摆动相（离地）
        } else if (heelSum >= HEEL_THRESHOLD && foreSum < FOREFOOT_THRESHOLD) {  // 脚跟≥30 前掌<30
            newPhase = GAIT_HEEL_STRIKE;                                  // 脚跟着地
        } else if (heelSum >= HEEL_THRESHOLD && foreSum >= FOREFOOT_THRESHOLD) { // 两者都≥30
            newPhase = GAIT_STANCE;                                       // 站立中期
        } else if (heelSum < HEEL_THRESHOLD && foreSum >= FOREFOOT_THRESHOLD) {  // 脚跟<30 前掌≥30
            newPhase = GAIT_PUSH_OFF;                                     // 蹬离期
        } else {
            newPhase = GAIT_SWING;
        }

        // ---- 拖步检测 ----
        if (newPhase == GAIT_STANCE || newPhase == GAIT_PUSH_OFF) {
            uint32_t stanceMs = (s_gaitPhase == newPhase) ? (now - s_gaitPhaseStart) : 0;

            // 身体是否在动：用 |turn_gyro| + |knee_gyro| 综合判断
            float bodyMotion = fabsf(knee_gyro) + fabsf(turn_gyro);
            if (stanceMs > DRAG_TIMEOUT_MS && bodyMotion < 20.0f) {
                newPhase = GAIT_DRAG;  // 站立超 1.5s 且身体几乎静止 → 拖步
            }
        }

        // ---- 冻步检测（含预判） ----
        // 运动量 = |膝轴gyro| + |竖轴gyro|
        //   预判(<400ms) → 冻步(<1s) → 解除(运动量回升)
        float bodyMotion = fabsf(knee_gyro) + fabsf(turn_gyro);
        if (bodyMotion < 10.0f) {
            if (s_freezeStart == 0) s_freezeStart = now;
            uint32_t stillMs = now - s_freezeStart;
            if (stillMs > FREEZE_RISK_MS && newPhase != GAIT_FREEZE) {
                newPhase = GAIT_FREEZE_RISK;   // 先预警
            }
            if (stillMs > FREEZE_TIMEOUT_MS) {
                newPhase = GAIT_FREEZE;        // 真正冻步
            }
        } else {
            s_freezeStart = 0;
        }
    }

    if (newPhase == GAIT_HEEL_STRIKE && oldPhase != GAIT_HEEL_STRIKE) {
        if (s_lastHeelStrike != 0) {
            uint32_t period = now - s_lastHeelStrike;
            if (period >= 300 && period <= 3000) {
                s_stepPeriodMs = (s_stepPeriodMs * 3 + period) / 4;
            }
        }
        s_lastHeelStrike = now;
        s_continuousPhase = 0.0f;
    } else if (s_lastHeelStrike != 0) {
        s_continuousPhase = fmodf((float)(now - s_lastHeelStrike) / s_stepPeriodMs, 1.0f);
    }
    if (s_footReady && s_footTotal >= FOOT_OFF_THRESHOLD) {
        s_phaseConfidence = (s_lastHeelStrike != 0) ? 0.9f : 0.55f;
        if (newPhase == GAIT_FREEZE_RISK || newPhase == GAIT_FREEZE) s_phaseConfidence *= 0.5f;
    } else {
        s_phaseConfidence = 0.25f;
    }

    // 相位切换时重置计时器
    if (newPhase != s_gaitPhase) {
        s_gaitPhase = newPhase;
        s_gaitPhaseStart = now;
    }
    s_gaitPhaseDuration = now - s_gaitPhaseStart;  // 计算当前相位持续时长
}

GaitPhase Position_GetGaitPhase(void) { return s_gaitPhase; }

// 获取步态相位的中文描述字符串
const char* Position_GetGaitPhaseStr(void) {
    switch (s_gaitPhase) {
        case GAIT_HEEL_STRIKE: return "Heel Strike";
        case GAIT_STANCE:      return "Stance";
        case GAIT_PUSH_OFF:    return "Push Off";
        case GAIT_DRAG:        return "Drag!";
        case GAIT_FREEZE:      return "Freeze!";
        case GAIT_FREEZE_RISK: return "Freeze Risk!";
        default:               return "Swing";
    }
}

uint32_t Position_GetGaitPhaseDuration(void) { return s_gaitPhaseDuration; }
float Position_GetContinuousPhase(void) { return s_continuousPhase; }
float Position_GetPhaseConfidence(void) { return s_phaseConfidence; }
uint32_t Position_GetStepPeriodMs(void) { return s_stepPeriodMs; }
