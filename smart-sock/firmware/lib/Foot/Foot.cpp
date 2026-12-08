/**
 * @file    Foot.cpp
 * @brief   足底压力传感器模块实现
 *
 *          通过 BLE 客户端模式连接压力传感器的蓝牙模块，
 *          接收 39 字节数据帧并解析出 18 个压力点数值。
 */

#include "Foot.h"          // 本模块头文件
#include <BLEDevice.h>     // ESP32 BLE 核心库
#include <BLEClient.h>     // BLE 客户端（主机模式）
#include <BLEUtils.h>      // BLE 工具函数
#include <stdint.h>         // 标准整数类型
#include <cstring>          // memset/memmove 等内存操作函数

// ============================================================
//                     BLE 连接常量
// ============================================================
#define SENSOR_MAC  "00:00:00:00:00:00"          // 压力鞋垫蓝牙模块的 MAC 地址（占位值，烧录前替换）
#define SVC_UUID    "0000fff0-0000-1000-8000-00805f9b34fb"  // 传感器 BLE 服务 UUID
#define DATA_UUID   "0000fff1-0000-1000-8000-00805f9b34fb"  // 压力数据特征值 UUID

// ============================================================
//                     模块内部变量（静态，文件作用域）
// ============================================================
static BLEClient*  s_client = nullptr;      // BLE 客户端对象指针
static bool        s_subscribed = false;     // 是否已成功订阅通知

// 协议解析缓冲区
static uint8_t  s_rxBuf[39];                // 接收缓冲区：存储一帧 39 字节
static uint8_t  s_rxIndex = 0;              // 当前缓冲区写入位置
static bool     s_inFrame = false;          // 是否正在接收一帧数据
static bool     s_dataReady = false;        // 是否已解析出完整一帧
static FootSide s_side = FOOT_LEFT;         // 当前帧的左右脚
static uint16_t s_points[FOOT_POINT_COUNT]; // 18 个压力点的解析结果

// ============================================================
//              协议解析内部函数
// ============================================================

// 重置解析器状态：清空缓冲区，等待新的帧头
static inline void resetParser(void) {
    s_rxIndex = 0;
    s_inFrame = false;
}

// 校验并解析一帧完整的 39 字节数据
// 返回 true 表示解析成功，false 表示校验和不符
static bool parseFrame(void) {
    uint16_t sum = 0;
    for (uint8_t i = 0; i < 38; i++) sum += s_rxBuf[i];  // 前 38 字节累加
    if ((sum & 0xFF) != s_rxBuf[38]) return false;         // 与第 39 字节（校验和）比较

    // 解析左右脚：第 2 个字节=0x02 为右脚，其余为左脚
    s_side = (s_rxBuf[1] == 0x02) ? FOOT_RIGHT : FOOT_LEFT;
    // 解析 18 个压力点：从第 3 字节开始，每点 2 字节，大端序（高位在前）
    for (uint8_t i = 0; i < FOOT_POINT_COUNT; i++)
        s_points[i] = ((uint16_t)s_rxBuf[2 + 2 * i] << 8) | s_rxBuf[3 + 2 * i];
    s_dataReady = true;  // 标记数据就绪
    return true;
}

// 帧同步丢失时重新搜索帧头 0xAA
static void resyncFrame(void) {
    for (uint8_t i = 1; i < 39; i++) {          // 从第 2 字节开始搜索
        if (s_rxBuf[i] == 0xAA) {               // 找到帧头标记
            uint8_t remain = 39 - i;             // 剩余未处理的数据长度
            memmove(s_rxBuf, s_rxBuf + i, remain);  // 将帧头及之后数据移到缓冲区开头
            s_rxIndex = remain;                  // 更新写入位置
            s_inFrame = true;                    // 标记已在帧内
            return;
        }
    }
    resetParser();  // 没找到帧头，完全复位解析器
}

// 处理接收到的每个字节：状态机方式解析 0xAA + 38 字节格式
static void processByte(uint8_t b) {
    if (!s_inFrame) {                            // 当前不在帧内，等待帧头
        if (b == 0xAA) {                         // 收到帧头标记
            s_rxBuf[0] = 0xAA;                    // 存入缓冲区
            s_rxIndex = 1;                        // 下一个字节位置
            s_inFrame = true;                     // 进入帧接收状态
        }
        return;
    }
    s_rxBuf[s_rxIndex++] = b;                    // 存入缓冲区，移动指针
    if (s_rxIndex >= 39) {                       // 收满 39 字节
        if (!parseFrame()) {                      // 尝试解析
            resyncFrame();                        // 解析失败，重新同步
            return;
        }
        resetParser();                            // 解析成功，复位等待下一帧
    }
}

// ============================================================
//          BLE 通知回调（当传感器通过蓝牙发送数据时触发）
// ============================================================
static void notifyCallback(BLERemoteCharacteristic* pChr, uint8_t* pData, size_t length, bool isNotify) {
    (void)pChr;     // 未使用的参数，抑制编译警告
    (void)isNotify;
    if (length == 0 || pData == nullptr) return;  // 数据无效则忽略
    for (size_t i = 0; i < length; i++) processByte(pData[i]);  // 逐字节送入解析器
}

// BLE 客户端连接/断开回调类
class FootClientCB : public BLEClientCallbacks {
    void onConnect(BLEClient* p) override {       // 连接建立时触发
        (void)p;
        Serial.println(F("[Foot] BLE 连接建立"));
    }
    void onDisconnect(BLEClient* p) override {    // 连接断开时触发
        (void)p;
        s_subscribed = false;                      // 标记为未订阅，下次自动重连
        Serial.println(F("[Foot] BLE 断开"));
    }
};

// ============================================================
//          内部 BLE 连接与订阅函数
// ============================================================
static bool bleConnectAndSubscribe(void) {
    if (s_client == nullptr) {                     // 首次调用时初始化 BLE 客户端
        static bool initDone = false;
        if (!initDone) {                           // 只初始化一次
            BLEDevice::init("ESP32_Foot");
            initDone = true;
        }
        s_client = BLEDevice::createClient();       // 创建 BLE 客户端
        s_client->setClientCallbacks(new FootClientCB());  // 设置连接回调
    }

    if (s_subscribed) return true;                 // 已经订阅成功，无需重复操作

    if (!s_client->isConnected()) {                // 如果未连接，发起 BLE 连接
        Serial.printf("[Foot] 连接 %s ...\r\n", SENSOR_MAC);
        if (!s_client->connect(BLEAddress(SENSOR_MAC))) {  // 按 MAC 地址连接
            Serial.println(F("[Foot] 连接失败"));
            return false;
        }
        delay(500);                                // 等待连接稳定
        Serial.println(F("[Foot] 连接成功"));
    }

    // 获取指定 UUID 的 BLE 服务
    BLERemoteService* pSvc = s_client->getService(SVC_UUID);
    if (pSvc == nullptr) {
        Serial.println(F("[Foot] 无 fff0 服务"));
        return false;
    }

    // 获取服务中的压力数据特征值
    BLERemoteCharacteristic* pChr = pSvc->getCharacteristic(DATA_UUID);
    if (pChr == nullptr) {
        Serial.println(F("[Foot] 无 fff1 特征"));
        return false;
    }
    Serial.printf("[Foot] fff1 handle=0x%04X\r\n", pChr->getHandle());

    // 注册通知回调：传感器有新数据时会通过通知推送给 ESP32
    Serial.print(F("[Foot] 注册通知... "));
    pChr->registerForNotify(notifyCallback);

    // 手动写 CCCD（客户端特征配置描述符）启用通知
    bool cccdOk = false;
    for (int retry = 0; retry < 3; retry++) {      // 最多重试 3 次
        BLERemoteDescriptor* cccd = pChr->getDescriptor(BLEUUID((uint16_t)0x2902));
        if (cccd != nullptr) {
            uint8_t val[] = {0x01, 0x00};           // 0x0001 = 启用通知
            cccd->writeValue(val, 2);                // 写入 CCCD
            cccdOk = true;
            break;
        }
        delay(200);                                  // 重试间隔
    }
    Serial.println(cccdOk ? F("CCCD OK") : F("CCCD 失败 (可能仍可用)"));

    s_subscribed = true;   // 标记订阅成功
    return true;
}

// ============================================================
//                       外部接口实现
// ============================================================

// 初始化压力传感器模块：复位解析器并建立 BLE 连接
void Foot_Begin(void) {
    resetParser();                                // 复位解析状态机
    s_dataReady = false;                          // 清除数据就绪标志
    memset(s_points, 0, sizeof(s_points));         // 清空压力数据
    bleConnectAndSubscribe();                     // 开始 BLE 连接
}

// 主循环中调用：如果未连接则每 3 秒尝试重连一次
void Foot_Update(void) {
    if (!s_subscribed) {
        static uint32_t lastTry = 0;
        if (millis() - lastTry > 3000) {           // 3 秒重试间隔
            lastTry = millis();
            bleConnectAndSubscribe();               // 尝试重新连接
        }
    }
}

// 是否有新的数据帧就绪
bool Foot_IsDataReady(void)       { return s_dataReady; }

// 清除数据就绪标志
void Foot_ClearDataReady(void)    { s_dataReady = false; }

// 获取当前帧的左右脚
FootSide Foot_GetSide(void)       { return s_side; }

// 返回 18 个压力点数组的指针
const uint16_t* Foot_GetPoints(void) { return s_points; }

// 获取指定编号的压力值（编号 1~18 对应协议中的点位编号）
uint16_t Foot_GetPoint(uint8_t index) {
    if (index == 0 || index > FOOT_POINT_COUNT) return 0;  // 超出范围返回 0
    return s_points[index - 1];  // 数组下标比编号小 1
}

// 串口打印当前帧数据，格式：Foot[L/R]: v1,v2,...,v18
void Foot_PrintFrame(void) {
    Serial.print(F("Foot["));
    Serial.print(s_side == FOOT_RIGHT ? F("R") : F("L"));  // 打印左右脚
    Serial.print(F("]: "));
    for (uint8_t i = 0; i < FOOT_POINT_COUNT; i++) {
        Serial.print(s_points[i]);       // 打印每个压力点的值
        if (i < FOOT_POINT_COUNT - 1) Serial.print(',');  // 逗号分隔
    }
    Serial.println();
}
