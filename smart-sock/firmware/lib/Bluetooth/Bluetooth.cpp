/**
 * @file    Bluetooth.cpp
 * @brief   蓝牙数据传输模块 — 实现
 *
 *          基于 Blinker BLE 将摆腿数据、足底压力数据和马达触觉数据推送到手机 App。
 *          推送频率约 5Hz（每 200ms 推送一次）。
 *
 *          数据组件（在 Blinker App 中添加对应键名即可显示）：
 *            摆腿: state, knee, turn, roll, pitch
 *            压力: posture, gait, total, front, heel
 *            马达: motor_desc, m0~m7
 */

#define BLINKER_BLE          // 定义 Blinker 使用 BLE 模式（而非 WiFi）
#define BLINKER_PRINT Serial // Blinker 的调试输出使用 Serial
#include <Blinker.h>         // 引入 Blinker 物联网库

// ============================================================
//             Blinker 数据组件 — 摆腿检测
// ============================================================
static char state_name[] = "state";   // 摆腿状态：Blinker App 上的数据键名
static char knee_name[]  = "knee";    // 膝轴角速度
static char turn_name[]  = "turn";    // 竖轴角速度
static char roll_name[]  = "roll";    // Roll 角度
static char pitch_name[] = "pitch";   // Pitch 角度

// 创建 Blinker 数据组件对象：Text 用于显示文字，Number 用于显示数字
static BlinkerText  STATE(state_name);     // 摆腿状态文字
static BlinkerNumber KNEE(knee_name);      // 膝轴角速度数值
static BlinkerNumber TURN(turn_name);      // 竖轴角速度数值
static BlinkerNumber ROLL(roll_name);      // Roll 角度数值
static BlinkerNumber PITCH(pitch_name);    // Pitch 角度数值

// ============================================================
//             Blinker 数据组件 — 足底压力
// ============================================================
static char posture_name[] = "posture";   // 脚掌姿态
static char gait_name[]    = "gait";      // 步态相位
static char total_name[]   = "total";     // 总压力
static char front_name[]   = "front";     // 前掌占比
static char heel_name[]    = "heel";      // 脚跟占比

static BlinkerText  POSTURE(posture_name); // 脚掌姿态文字
static BlinkerText  GAIT(gait_name);       // 步态相位文字
static BlinkerNumber TOTAL(total_name);    // 总压力数值
static BlinkerNumber FRONT(front_name);    // 前掌占比数值
static BlinkerNumber HEEL(heel_name);      // 脚跟占比数值

// ============================================================
//             Blinker 数据组件 — 双腿协同
// ============================================================
static char cop_name[]      = "cop";       // 重心偏移
static char symmetry_name[] = "symmetry";  // 步态对称性
static char fogjoint_name[] = "fogjoint";  // 冻步联合
static char peertotal_name[]= "peertotal"; // 对端总压

static BlinkerText  COP(cop_name);            // 重心文字
static BlinkerText  SYMMETRY(symmetry_name);  // 对称性文字
static BlinkerText  FOGJOINT(fogjoint_name);  // 冻步联合文字
static BlinkerNumber PEERTOTAL(peertotal_name);// 对端总压数值

// ============================================================
//             Blinker 数据组件 — 马达触觉反馈
// ============================================================
static char motor_desc_name[] = "motor_desc"; // 当前触觉模式描述
static char m0_name[] = "m0";  // 马达 0 转速
static char m1_name[] = "m1";  // 马达 1 转速
static char m2_name[] = "m2";  // 马达 2 转速
static char m3_name[] = "m3";  // 马达 3 转速
static char m4_name[] = "m4";  // 马达 4 转速
static char m5_name[] = "m5";  // 马达 5 转速
static char m6_name[] = "m6";  // 马达 6 转速
static char m7_name[] = "m7";  // 马达 7 转速

static BlinkerText  MOTOR_DESC(motor_desc_name);  // 触觉描述文字
static BlinkerNumber M0(m0_name);  // 马达 0 转速
static BlinkerNumber M1(m1_name);  // 马达 1 转速
static BlinkerNumber M2(m2_name);  // 马达 2 转速
static BlinkerNumber M3(m3_name);  // 马达 3 转速
static BlinkerNumber M4(m4_name);  // 马达 4 转速
static BlinkerNumber M5(m5_name);  // 马达 5 转速
static BlinkerNumber M6(m6_name);  // 马达 6 转速
static BlinkerNumber M7(m7_name);  // 马达 7 转速

// ============================================================
//                     模块内部变量
// ============================================================
// 摆腿数据缓存（减少内存分配和释放）
static const char* bt_state = "静止";   // 当前摆腿状态字符串指针
static float bt_knee  = 0;              // 当前膝轴角速度
static float bt_turn  = 0;              // 当前竖轴角速度
static float bt_roll  = 0;              // 当前 Roll 角度
static float bt_pitch = 0;              // 当前 Pitch 角度

// 足底压力数据缓存
static const char* bt_posture = "离地";  // 当前脚掌姿态
static const char* bt_gait    = "脚离地"; // 当前步态相位
static uint32_t bt_total = 0;           // 当前总压力
static float bt_front = 0;              // 当前前掌占比
static float bt_heel  = 0;              // 当前脚跟占比

// 马达触觉反馈数据缓存
static const char* bt_motor_desc = "无"; // 当前触觉描述
static uint8_t bt_motorSpeed[8] = {0};   // 8 个马达转速

// 双腿协同数据缓存
static const char* bt_cop      = "重心居中"; // 重心偏移
static const char* bt_symmetry = "步态对称"; // 步态对称性
static const char* bt_fogjoint = "无冻步";   // 冻步联合
static uint32_t bt_peerTotal = 0;             // 对端总压

static bool data_updated = false;        // 是否有新数据需要推送
static unsigned long last_push = 0;      // 上次推送的时间戳（用于限流）

// ============================================================
//         推送辅助函数：一次性将所有数据推送到手机
// ============================================================
static inline void bt_push_all(void) {
    // 推送摆腿数据
    STATE.print(bt_state);     // 发送 state 文字
    KNEE.print(bt_knee);       // 发送 knee 数值
    TURN.print(bt_turn);       // 发送 turn 数值
    ROLL.print(bt_roll);       // 发送 roll 数值
    PITCH.print(bt_pitch);     // 发送 pitch 数值
    // 推送足底压力数据
    POSTURE.print(bt_posture); // 发送 posture 文字
    GAIT.print(bt_gait);       // 发送 gait 文字
    TOTAL.print(bt_total);     // 发送 total 数值
    FRONT.print(bt_front);     // 发送 front 数值
    HEEL.print(bt_heel);       // 发送 heel 数值
    // 推送马达触觉数据
    MOTOR_DESC.print(bt_motor_desc); // 发送触觉描述文字
    M0.print(bt_motorSpeed[0]);
    M1.print(bt_motorSpeed[1]);
    M2.print(bt_motorSpeed[2]);
    M3.print(bt_motorSpeed[3]);
    M4.print(bt_motorSpeed[4]);
    M5.print(bt_motorSpeed[5]);
    M6.print(bt_motorSpeed[6]);
    M7.print(bt_motorSpeed[7]);
    // 推送双腿协同数据
    COP.print(bt_cop);           // 发送 cop 文字
    SYMMETRY.print(bt_symmetry); // 发送 symmetry 文字
    FOGJOINT.print(bt_fogjoint); // 发送 fogjoint 文字
    PEERTOTAL.print(bt_peerTotal);// 发送 peertotal 数值
}

// ============================================================
//         Blinker 数据请求回调（手机 App 请求数据时触发）
// ============================================================
void bt_dataRead(const String &data) {
    bt_push_all();   // 手机请求数据时，把所有当前值推送过去
}

// ============================================================
//                 接口函数实现
// ============================================================

// 初始化 Blinker：启动 BLE 广播，手机 App 可搜索到设备
void BT_Init(void) {
}

// 蓝牙事件处理：必须在 loop() 中高频调用
// 处理 Blinker 心跳保活、消息收发、数据推送限流等
void BT_Run(void) {
}

// 更新摆腿数据缓存（暂不推送，等待 BT_Run 中的定时推送）
void BT_SendSwingData(const char* state, float kneeGyro, float turnGyro,
                      float roll, float pitch) {
    bt_state = state;    // 保存字符串指针（注意：传入的字符串必须持久有效）
    bt_knee  = kneeGyro;
    bt_turn  = turnGyro;
    bt_roll  = roll;
    bt_pitch = pitch;
    data_updated = true;  // 标记数据已更新，BT_Run 会负责推送
}

// 更新足底压力数据缓存（同样由 BT_Run 负责推送）
void BT_SendFootData(const char* posture, const char* gait, uint32_t total,
                     float front, float heel) {
    bt_posture = posture;
    bt_gait    = gait;
    bt_total   = total;
    bt_front   = front;
    bt_heel    = heel;
    data_updated = true;
}

// 更新马达触觉反馈数据缓存（同样由 BT_Run 负责推送）
void BT_SendMotorData(const uint8_t* motorSpeed, const char* activeDesc) {
    bt_motor_desc = activeDesc;
    for (int i = 0; i < 8; i++) {
        bt_motorSpeed[i] = motorSpeed[i];
    }
    data_updated = true;
}

// 更新双腿协同数据缓存（同样由 BT_Run 负责推送）
void BT_SendDualData(const char* cop, const char* symmetry,
                     const char* fogJoint, uint32_t peerTotal) {
    bt_cop      = cop;
    bt_symmetry = symmetry;
    bt_fogjoint = fogJoint;
    bt_peerTotal = peerTotal;
    data_updated = true;
}

// 查询手机是否已通过蓝牙连接
bool BT_IsConnected(void) {
    return false;
}
