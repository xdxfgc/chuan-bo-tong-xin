/* =====================================================================
   motor.h   TB6612 电机驱动（单路 A 通道，网页控制启停）
   ---------------------------------------------------------------------
   启动：固定正转，网页可设置 0~45% 的 PWM 输出
   停止：AIN1/AIN2 同时拉高，短接刹车，让电机尽快停转
   保护：电机运行期间必须持续收到网页心跳；
         超过 MOTOR_HEARTBEAT_TIMEOUT_MS（10 秒）没有心跳就自动刹车；
         靠泊严重告警或距岸小于 0.5 米时自动刹车并锁存。

   接线见 config.h 的 MOTOR_* 段。上电默认停止。
   ===================================================================== */

#ifndef CB_MOTOR_H
#define CB_MOTOR_H

#include "config.h"

void  motorBegin();                 // 初始化引脚与 PWM（上电即刹车）
void  motorUpdate();                // 检查网页心跳超时

void  motorStart();                 // 按当前设定速度启动电机
void  motorStop();                  // 停止电机，立即短接刹车
void  motorSetSpeed(float duty);    // 设置速度，自动限制到 0~45%
void  motorHeartbeat();             // 收到网页心跳时刷新存活时间

bool  motorReady();                 // 驱动是否可用
bool  motorOn();                    // 电机当前是否处于运行状态
bool  motorAutoStopped();           // 是否因靠泊危险条件自动刹车
float motorSpeed();                 // 网页设定的速度
float motorOutput();                // 实际输出；停止时为 0
const char* motorStateText();       // “运行 30%” / “已刹车” / “未启用”

#endif
