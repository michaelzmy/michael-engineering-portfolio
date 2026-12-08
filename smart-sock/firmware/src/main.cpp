/**
 * @file    main.cpp
 * @brief   压力 + 陀螺仪 + 马达触觉反馈 + 蓝牙
 *
 *          前进：全部马达轻微振动
 *          左转：左半侧马达振动
 *          右转：右半侧马达振动
 *          冻步：根据当前姿态播空间模式（前掌→上扫 / 脚跟→下扫 / 内外偏→左右扫）
 */

#include <Arduino.h>
#include "Foot.h"
#include "Position.h"
#include "Bluetooth.h"
#include "WebDisplay.h"
#include "Motor.h"
#include "DualFoot.h"
#include "Mpu6050.h"

static unsigned long g_lastVofa = 0;

// 低通滤波
static float g_fTotal = 0, g_fFront = 0, g_fHeel = 0;
#define FILTER_ALPHA  0.25f

// 状态追踪
static GaitPhase g_lastGait = GAIT_SWING;
static SwingState g_lastSwing = SWING_STILL;
static FootPostureState g_lastPosture = FOOT_OFF;
static bool g_first = true;

// 马达状态缓存
static uint8_t  g_mtrSpd[8] = {0};
static const char* g_mtrDesc = "";

// 前腿: 0(上左)1(上右) 2(下左)3(下右)
// 后腿: 4(上左)5(上右) 6(下左)7(下右)
#define LEFT_MASK  0x55   // 左半侧: 0,2,4,6
#define RIGHT_MASK 0xAA   // 右半侧: 1,3,5,7
#define ALL_MASK   0xFF

// 轻微振动速度
#define GENTLE_SPEED 80

// === 冻步测试模式（1=跳过陀螺仪 / 0=含陀螺仪冻步检测） ===
#define FOG_TEST 0

static void setMotors(uint8_t mask, uint8_t speed) {
    for (int i = 0; i < 8; i++) {
        Motor_SetSpeed(i, (mask & (1 << i)) ? speed : 0);
    }
}

static void runClosedLoopFeedback(void) {
    static uint32_t lastFeedback = 0;
    if (WebDisplay_GetMode() != 1 || g_lastGait == GAIT_FREEZE || Motor_IsPatternActive()) return;
    if (!DualFoot_IsPeerFresh() || Position_GetPhaseConfidence() < 0.70f ||
        DualFoot_GetStability() < 0.55f) return;
    float error = DualFoot_GetPhaseError();
    float magnitude = fabsf(error);
    if (magnitude < 0.12f || millis() - lastFeedback < 700) return;
    uint8_t speed = (uint8_t)constrain(100.0f + magnitude * 220.0f, 100.0f, 220.0f);
    Motor_StartPulse(error > 0.0f ? 0xAA : 0x55, speed, 90);
    lastFeedback = millis();
    Serial.printf("[PHASE] 误差=%.3f 稳定性=%.2f 触觉=%s\r\n",
                  error, DualFoot_GetStability(), error > 0.0f ? "右侧" : "左侧");
}

// ============================================================

void setup() {
    Serial.begin(115200);
    delay(500);
    Motor_Init();
    WebDisplay_Begin();
    Foot_Begin();

    Position_Init();
    if (!Position_IsOK()) {
        //Serial.println(F("[WARN] MPU6050 未检测到"));
    }

    // 双腿协同（ESP-NOW）
    DualFoot_Init();
    DualFoot_PrintMac();
    Serial.println(F("对端MAC填上面的本机MAC(互相)"));
    Serial.println(F("请在 DualFoot.h 设置 PEER_MAC_0~5 为对端MAC"));

    Serial.println(F("[MOTOR] 前进/转向/冻步模式启动"));
}

void loop() {
    Foot_Update();
    if (Foot_IsDataReady()) {
        const uint16_t* pts = Foot_GetPoints();
        bool isLeft = (Foot_GetSide() == FOOT_LEFT);

        Position_FeedFootPoints(pts, isLeft);
        Position_FootUpdate();
        Position_GaitUpdate();

        uint32_t total = Position_GetFootTotal();
        float front = Position_GetFootFrontRatio();
        float heel  = Position_GetFootHeelRatio();

        // 滤波
        g_fTotal = FILTER_ALPHA * total + (1 - FILTER_ALPHA) * g_fTotal;
        g_fFront = FILTER_ALPHA * front + (1 - FILTER_ALPHA) * g_fFront;
        g_fHeel  = FILTER_ALPHA * heel  + (1 - FILTER_ALPHA) * g_fHeel;
        uint32_t fTotal = (uint32_t)g_fTotal;

        GaitPhase gait = Position_GetGaitPhase();
        SwingState swing = Position_GetSwingState();
        FootPostureState posture = Position_GetFootPosture();

        // ---- 马达控制 ----
#if FOG_TEST
        // ===== 冻步测试模式：跳过陀螺仪判定，脚着地就走冻步逻辑 =====
        if (fTotal < 50) {
            setMotors(0, 0);
            if (g_first) {
                g_mtrDesc = "离地"; memset(g_mtrSpd, 0, 8);
                Serial.printf("[MOTOR] 离地  全停\r\n");
            }
            g_first = false;
        } else if (posture != g_lastPosture || g_first) {
            // 姿态变化触发（只有上扫/下扫/左右扫，不播脉冲）
            bool triggered = true;
            switch (posture) {
                case FOOT_FOREFOOT: case FOOT_TOE:
                    Motor_StartPattern(PATTERN_UP_SWEEP);
                    g_mtrDesc = "冻步-上扫"; break;
                case FOOT_HEEL:
                    Motor_StartPattern(PATTERN_DOWN_SWEEP);
                    g_mtrDesc = "冻步-下扫"; break;
                case FOOT_MEDIAL:
                    Motor_StartPattern(PATTERN_LEFT_SWEEP);
                    g_mtrDesc = "冻步-左扫"; break;
                case FOOT_LATERAL:
                    Motor_StartPattern(PATTERN_RIGHT_SWEEP);
                    g_mtrDesc = "冻步-右扫"; break;
                default:
                    triggered = false; break;
            }
            if (triggered) {
                for (int i = 0; i < 8; i++) g_mtrSpd[i] = 255;
                Serial.printf("[MOTOR] %s (姿态=%s)\r\n", g_mtrDesc, Position_GetFootPostureStr());
                BT_SendMotorData(g_mtrSpd, g_mtrDesc);
            }
            g_first = false; g_lastPosture = posture;
        } else if (!Motor_IsPatternActive() && posture != FOOT_FLAT && posture != FOOT_OFF) {
            // 姿态没变、模式播完 -> 循环重播
            switch (posture) {
                case FOOT_FOREFOOT: case FOOT_TOE:
                    Motor_StartPattern(PATTERN_UP_SWEEP); break;
                case FOOT_MEDIAL:
                    Motor_StartPattern(PATTERN_LEFT_SWEEP); break;
                case FOOT_LATERAL:
                    Motor_StartPattern(PATTERN_RIGHT_SWEEP); break;
                default: break;
            }
        }
#else
        // ===== 正常模式：前进/转向/冻步 =====
        // 仅真正冻步(静止>1s)才触发马达；正常行走(含冻步预判/短暂停顿)绝不动马达
        if (gait == GAIT_FREEZE) {
            if (g_lastGait != GAIT_FREEZE) {
                // 刚进入真冻步 → 按姿态播一次模式
                bool triggered = true;
                switch (posture) {
                    case FOOT_FOREFOOT: case FOOT_TOE:
                        Motor_StartPattern(PATTERN_UP_SWEEP);
                        g_mtrDesc = "冻步-上扫"; break;
                    case FOOT_HEEL:
                        Motor_StartPattern(PATTERN_DOWN_SWEEP);
                        g_mtrDesc = "冻步-下扫"; break;
                    case FOOT_MEDIAL:
                        Motor_StartPattern(PATTERN_LEFT_SWEEP);
                        g_mtrDesc = "冻步-左扫"; break;
                    case FOOT_LATERAL:
                        Motor_StartPattern(PATTERN_RIGHT_SWEEP);
                        g_mtrDesc = "冻步-右扫"; break;
                    default:
                        triggered = false; break;
                }
                if (triggered) {
                    for (int i = 0; i < 8; i++) g_mtrSpd[i] = 255;
                    Serial.printf("[MOTOR] %s (姿态=%s)\r\n", g_mtrDesc, Position_GetFootPostureStr());
                    BT_SendMotorData(g_mtrSpd, g_mtrDesc);
                }
            } else if (!Motor_IsPatternActive()) {
                // 模式播完仍冻步 → 循环重播
                switch (posture) {
                    case FOOT_FOREFOOT: case FOOT_TOE:
                        Motor_StartPattern(PATTERN_UP_SWEEP); break;
                    case FOOT_HEEL:
                        Motor_StartPattern(PATTERN_DOWN_SWEEP); break;
                    case FOOT_MEDIAL:
                        Motor_StartPattern(PATTERN_LEFT_SWEEP); break;
                    case FOOT_LATERAL:
                        Motor_StartPattern(PATTERN_RIGHT_SWEEP); break;
                    default: break;
                }
            }
            g_lastGait = gait; g_lastSwing = swing; g_first = false;

        } else {
            // 刚从冻步退出 → 强制关马达清模式
            if (g_lastGait == GAIT_FREEZE) {
                Motor_StopPattern();
                for (int i = 0; i < 8; i++) Motor_SetSpeed(i, 0);
            }
            if (g_first || strcmp(g_mtrDesc, "正常") != 0) {
                g_mtrDesc = "正常";
                memset(g_mtrSpd, 0, 8);
                BT_SendMotorData(g_mtrSpd, "正常");
            }
            g_lastGait = gait; g_lastSwing = swing; g_first = false;
        }
#endif

        // 打印马达状态 + 压力数据
        Serial.printf("[MOTOR] %s\r\n", g_mtrDesc);
        Foot_PrintFrame();
        float kneeGyro = Position_GetKneeGyro();
        float turnGyro = Position_GetTurnGyro();
        float bodyMotion = fabsf(kneeGyro) + fabsf(turnGyro);
        Serial.printf("  总压=%ug  前掌=%.2f  脚跟=%.2f  姿态=%s  步态=%s\r\n",
                      fTotal, g_fFront, g_fHeel,
                      Position_GetFootPostureStr(),
                      Position_GetGaitPhaseStr());
        Serial.printf("  膝轴=%.1f°/s  竖轴=%.1f°/s  运动量=%.1f  摆腿=%s  冻步状态=%s\r\n",
                      kneeGyro, turnGyro, bodyMotion,
                      Position_GetSwingStateStr(),
                      gait == GAIT_FREEZE ? "冻步!" :
                      (gait == GAIT_FREEZE_RISK ? "预判!" : "正常"));

        BT_SendFootData(Position_GetFootPostureStr(),
                        Position_GetGaitPhaseStr(),
                        fTotal, g_fFront, g_fHeel);

        // ---- 双腿协同：上报本机数据 ----
        DualFoot_SendLocal((uint8_t)posture, (uint8_t)gait, fTotal,
                           kneeGyro, turnGyro,
                           Position_GetContinuousPhase(),
                           Position_GetPhaseConfidence(),
                           Position_GetStepPeriodMs());

        Foot_ClearDataReady();
    }

    // MPU6050 + 蓝牙
    Position_Update();

    // ---- 陀螺仪数据持续打印（约 50ms 一次，便于观察板子动态） ----
    {
        static uint32_t lastGyroLog = 0;
        if (millis() - lastGyroLog >= 50) {
            lastGyroLog = millis();
            if (!MPU6050_IsOK()) {
                Serial.println(F("[GYRO][错误] MPU6050 未检测到/初始化失败！检查接线(SDA=GPIO16,SCL=GPIO17)与供电"));
            } else {
                float gx, gy, gz, ax, ay, az, rl, pi, ya;
                MPU6050_GetGyro(&gx, &gy, &gz);
                MPU6050_GetAccel(&ax, &ay, &az);
                MPU6050_GetAngle(&rl, &pi, &ya);
                Serial.printf("[GYRO] 角速度(°/s): X=%.1f Y=%.1f Z=%.1f | 加速度(g): X=%.2f Y=%.2f Z=%.2f | 角度(°): R=%.1f P=%.1f Y=%.1f\r\n",
                              gx, gy, gz, ax, ay, az, rl, pi, ya);
            }
        }
    }

    BT_SendSwingData(Position_GetSwingStateStr(),
                     Position_GetKneeGyro(),
                     Position_GetTurnGyro(),
                     Position_GetRoll(),
                     Position_GetPitch());
    BT_Run();

    // 马达：仅真冻步推进，正常行走不碰任何马达代码
    if (g_lastGait == GAIT_FREEZE || Motor_IsPatternActive()) Motor_Update();

    // ---- 双腿协同 ----
    DualFoot_Loop();
    runClosedLoopFeedback();
    // 周期性打印 ESP-NOW 通信状态 + 双腿动态信息（约 1Hz，便于观察）
    static uint32_t lastDualLog = 0;
    if (millis() - lastDualLog >= 1000) {
        lastDualLog = millis();
        DualFoot_PrintStatus();
    }
    if (DualFoot_HasPeer()) {
        // 推送到 Blinker
        BT_SendDualData(DualFoot_GetCopStr(),
                        DualFoot_GetSymmetryStr(),
                        DualFoot_GetFogJointStr(),
                        DualFoot_GetPeerTotal());
    }

    WebDisplay_Loop();
    delay(10);
}
