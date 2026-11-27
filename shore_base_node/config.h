/* =====================================================================
   config.h   岸基节点 · 全部可调参数
   ---------------------------------------------------------------------
   接线与射频参数刻意和船端（beidou_gps_test/config.h）保持一致，
   两块板子可以直接对测、也可以直接对接信标。

   本节点用五个模块：
     北斗定位 ATGM336H-5N（UART1） + LoRa SX1278（SPI，433MHz）
     + SYN6288 语音播报（UART2） + SSD1306 OLED 显示屏（4 线 SPI）
     + VL53L1X 激光测距（I2C）
   没有姿态、磁力计、蜂鸣器。
   ===================================================================== */

#ifndef SB_CONFIG_H
#define SB_CONFIG_H

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <SPI.h>
#include <VL53L1X.h>
#include <LoRa.h>

/* ---------------- 北斗定位模块 ATGM336H-5N（UART1） ----------------
   和船端相同：模块 TX -> GPIO17   模块 RX -> GPIO18   5V/GND
   接 ESP32 时模块上的 USB 口不要同时插电脑，那是同一路串口。        */
static const int      GPS_RX_PIN = 17;
static const int      GPS_TX_PIN = 18;
static const uint32_t GPS_BAUD   = 9600;

/* ---------------- LoRa SX1278（433MHz，SPI） ----------------
   和船端完全相同：SCK->GPIO14  MISO->GPIO19  MOSI->GPIO23
                    NSS->GPIO13  RST->GPIO27   DIO0 不接（轮询）
   射频参数两端必须一模一样，否则收不到：
     433MHz / SF10 / BW125kHz / 同步字 0x12 / 开启 CRC          */
static const int  LORA_SCK_PIN  = 14;
static const int  LORA_MISO_PIN = 19;
static const int  LORA_MOSI_PIN = 23;
static const int  LORA_NSS_PIN  = 13;
static const int  LORA_RST_PIN  = 27;
static const int  LORA_DIO0_PIN = -1;
static const long RF_FREQ = 433E6;
static const int  RF_SF   = 10;
static const long RF_BW   = 125E3;
static const int  RF_SYNC = 0x12;

/* ---------------- SYN6288 语音模块（UART2） ----------------
   接线和船端完全一致：模块 RXD <- GPIO16（必接）
                       模块 TXD -> GPIO4 （可选，接上能读到应答 0x41）
                       模块 VCC -> 5V，GND 共地，喇叭接 SPK+/SPK-
   GPIO16 / GPIO4 在本节点是空的（北斗 17/18，LoRa 13/14/19/23/27）。 */
static const int      SYN_RX_PIN = 4;
static const int      SYN_TX_PIN = 16;
static const uint32_t SYN_BAUD   = 9600;
static const uint8_t  SYN_VOLUME = 8;

/* ---------------- 激光测距模块 VL53L1X（I2C） ----------------
   和船端接法一致：VIN -> 3.3V（切勿接 5V）  GND -> GND
                   SDA -> GPIO21   SCL -> GPIO22
   OLED 已改为独立的 4 线 SPI，本节点 I2C 总线上只保留 VL53L1X。
   量程 0.04~4 米，用在岸侧做独立测距。                             */
static const int TOF_SDA_PIN = 21;
static const int TOF_SCL_PIN = 22;
#define TOF_LONG_RANGE 1        // 1 = 远距模式（最远约 4 米），0 = 短距
#define TOF_READ_MS    50       // 读取间隔（毫秒）

/* ---------------- OLED 显示屏（SSD1306 128x64，4 线 SPI） ----------------
   U8g2 使用软件 SPI，因此 SCK/MOSI 可以选任意普通 GPIO：
     GND  -> GND                 VCC   -> 3.3V（切勿接 5V）
     SCL  -> GPIO25（SPI SCK）   SDA/MOSI -> GPIO33
     RES  -> GPIO26              DC    -> GPIO32
     CS   -> 不接（模块若单独引出 CS，请接 GND）

   OLED 的数据线使用独立 GPIO33，不再与 LoRa 的 GPIO23 MOSI 共用。
   GPIO18/16/4 分别已被北斗 TX、语音 TX/RX 占用，不能拿来接这块屏。 */
static const int      OLED_SCK_PIN    = 25;
static const int      OLED_MOSI_PIN   = 33;
static const int      OLED_RESET_PIN  = 26;
static const int      OLED_DC_PIN     = 32;
static const uint32_t OLED_REFRESH_MS = 250;    // 两次刷屏的最短间隔

/* ---------------- 播报节奏（和船端取值一致） ---------------- */
static const uint32_t ANNOUNCE_MIN_GAP_MS = 8000;   // 两次播报最短间隔，避免语音排队
static const uint32_t ANNOUNCE_MAX_MS     = 20000;  // 坐标没变也最多 20 秒重播一次
static const float    ANNOUNCE_MIN_MOVE_M = 3.0f;   // 目标移动超过 3 米就重播

/* ---------------- 设备编号 ----------------
   告诉对方"这一帧是谁发的"，三端必须各不相同：
     船端 = 1      信标 = 11 / 12 / 13……      岸基 = 21 / 22……
   （岸基节点这台用 21；如果场地上有多台岸基，各给一个不同的号。） */
#ifndef DEV_ID
#define DEV_ID   21
#endif

/* ---------------- 船岸链路协议（文本，三端一致） ----------------
   前缀区分角色，第 2 个字段统一是发送者编号：

     信标 -> 所有： M,<信标ID>,<序号>,P,<定位有效 0/1>,<纬度>,<经度>
     船端 -> 所有： S,<船ID>,<序号>,P,<定位有效 0/1>,<纬度>,<经度>,
                      <对地速度节>,<航向度>,<卫星数>
     本节点 -> 所有：R,<岸基ID>,<序号>,P,<本节点定位有效 0/1>,<纬度>,<经度>
     应答 -> 对方： A,<自己ID>,<序号>,C,<自己定位有效 0/1>,<纬度>,<经度>

   为什么本节点用 R 不用 S：船端已经占了 S（本船广播），
   两个都用 S 的话船端分不清收到的到底是船还是岸基。
   R = Reference（参考站），语义也清楚。

   老格式（没有发送者编号）也认：
     M,<序号>,P,…        S,<序号>,P,…        A,<序号>,C,…
   判断办法：第 3 个字段直接以 P 或 C 开头就是老格式。这样旧固件的
   船端/信标也能接进来，不用三端同时换固件。                        */
/* 广播节奏。
   三端同时工作时信道很挤，所以本节点放慢到 8 秒一帧（原来是 2 秒）——
   船端那边并没有那么需要实时位置，8 秒够用，省下来的空口时间留给信标。
   按 SF10/BW125k 算，一帧约 0.5 秒，8 秒间隔的占空比约 6%。             */
static const uint32_t SHORE_SEND_MS  = 8000;    // 本节点广播 R 参考帧的间隔

/* 船端离线判定。放到 30 秒是因为：
   船端的广播要"给信标让路"（只挑信标静默的空档发），实际间隔可能是
   设定值的 1~2 倍；再加上本节点自己也是 8 秒一帧，太紧会误报离线。       */
static const uint32_t VESSEL_LOST_MS = 30000;   // 超过这么久没收到船端 S 帧就算离线
static const uint32_t BEACON_LOST_MS = 15000;   // 超过这么久没收到信标 M 帧就算离线

/* 同时跟踪几只信标。每只有自己的槽位，按编号区分，不会互相覆盖。
   文档按三只配置，这里留 4 个位置。                               */
#define MAX_BEACONS 4

/* ---------------- 多目标救援优先级（文档 8.4） ----------------
   多只信标同时落水时，按四项加权打分，分数越高越紧急，
   值班室按这个顺序决定先救谁。每一项先归一化（除以"满分量"），
   再按权重做加权平均；某一项暂时拿不到数据就不参与（权重自动归一化）。
   权重都填 0 表示这一项完全不算。                                */
#define PRIO_W_DRIFT       1.0f    // 漂移速度：漂得越快越紧急
#define PRIO_W_OFFSHORE    1.0f    // 离岸距离：离岸越远越难救
#define PRIO_W_BATTERY     1.0f    // 剩余电量：越低越紧急（信标还没上报，暂时自动跳过）
#define PRIO_W_VESSEL_DIST 1.0f    // 离最近船舶的距离：越远越难够到

static const float PRIO_DRIFT_FULL_MPS = 1.00f;    // 漂到 1 米/秒算满分
static const float PRIO_OFFSHORE_FULL_M = 500.0f;  // 离岸 500 米算满分
static const float PRIO_VESSEL_FULL_M   = 1000.0f; // 离船端 1000 米算满分

/* ---------------- WiFi ----------------
   小米路由器有两个 WiFi 名字：不带 _5G 的是 2.4GHz（ESP32 必需）。 */
#define WIFI_SSID   "Xiaomi_AE4D"
#define WIFI_PASS   "123456780"
#define WEB_PORT    80

/* 固定 IP：岸基节点用 .201，和船端（.200）区分开，互不冲突。
   前三段要和路由器同网段，小米路由器一般是 192.168.31.x，网关 .1。 */
#define USE_STATIC_IP 1
#define STATIC_IP_A   192
#define STATIC_IP_B   168
#define STATIC_IP_C   31
#define STATIC_IP_D   201
#define STATIC_GW_A   192
#define STATIC_GW_B   168
#define STATIC_GW_C   31
#define STATIC_GW_D   1

/* 路由器连不上时自己开热点兜底，保证网页一定能打开 */
#define AP_FALLBACK 1
#define AP_SSID     "Shore-Base"
#define AP_PASS     "12345678"

/* ---------------- 演示模式：开机直接开热点，不连路由器 ----------------
   0 = 正常连路由器（连不上才自动开热点，原来的行为）
   1 = 强制热点：开机跳过路由器，直接开 Shore-Base 热点，地址固定 192.168.4.1

   现场演示用 1 最稳，因为它把路由器整个踢出局了：
     · 不用求人开路由器、不用知道路由器密码
     · 不怕"无线隔离"（设备之间不能互访）
     · 不怕固定 IP 被别人占用、不怕 2.4G/5G 混在一起
   手机连上 Shore-Base（密码 12345678），浏览器打开 http://192.168.4.1 即可。

   ⚠ 开了之后节点就不再接路由器了。想改回连路由器，改回 0 重新烧录即可，
      接线一根都不用动。
   ⚠ 船端和岸基各是一个热点，一部手机同一时间只能连一个 —— 想同时看两个
      页面，准备两台设备（手机看船端、笔记本看岸基）。                    */
#define FORCE_AP 1

/* ---------------- 调试串口（USB） ---------------- */
static const uint32_t DBG_BAUD = 115200;

/* ---------------- 数据记录（黑匣子） ----------------
   每秒把一帧系统状态压进 RAM 环形缓冲，网页可下载 CSV、串口可 dump。
   只占内存不碰 flash —— flash 每秒写一次会磨损。
   容量 900 条 × 1 秒 ≈ 15 分钟；内存不够就调小。                    */
#define LOGBOOK_ENABLE   1
#define LOGBOOK_CAPACITY 900        // 记录条数
static const uint32_t LOG_INTERVAL_MS = 1000;   // 采样间隔
#define LOG_SERIAL_CSV   0          // 1 = 每秒也往串口打一行 CSV（默认关，免得刷屏）

#endif
