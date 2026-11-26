/* =====================================================================
   motor.cpp   TB6612 电机驱动实现（网页控制启停）
   ---------------------------------------------------------------------
   A 通道真值表：
     AIN1=H AIN2=L  → 正转（启动）
     AIN1=H AIN2=H  → 短接刹车（停止）

   电机启动后使用网页设定的速度运行，服务端最大限制为 45%。
   网页通过 /data?motorHb=1 每秒发送一次心跳；运行期间连续 10 秒没有心跳，
   就立即刹车并回到停止状态。
   ===================================================================== */

#include "motor.h"

#if MOTOR_ENABLE

static bool          s_ready = false;
static bool          s_on    = false;
static unsigned long s_lastHeartbeatMs = 0;
static float         s_speed = MOTOR_MAX_DUTY;

static int runDuty() {
  int duty = (int)(s_speed * 255.0f + 0.5f);
  if (duty < 0)   duty = 0;
  if (duty > 255) duty = 255;
  return duty;
}

static void applyStart() {
  digitalWrite(MOTOR_AIN1_PIN, HIGH);
  digitalWrite(MOTOR_AIN2_PIN, LOW);
  ledcWrite(MOTOR_PWM_PIN, runDuty());
}

static void applyBrake() {
  digitalWrite(MOTOR_AIN1_PIN, HIGH);
  digitalWrite(MOTOR_AIN2_PIN, HIGH);
  ledcWrite(MOTOR_PWM_PIN, 255);
}

void motorBegin() {
  pinMode(MOTOR_AIN1_PIN, OUTPUT);
  pinMode(MOTOR_AIN2_PIN, OUTPUT);
  pinMode(MOTOR_PWM_PIN,  OUTPUT);

  /* ESP32 core 3.x 的 LEDC 写法：按引脚绑定 */
  ledcAttach(MOTOR_PWM_PIN, MOTOR_PWM_HZ, MOTOR_PWM_BITS);

  s_on = false;
  s_lastHeartbeatMs = 0;
  applyBrake();
  s_ready = true;

  Serial.printf("电机驱动已就绪：TB6612 AIN1=GPIO%d AIN2=GPIO%d PWMA=GPIO%d（%lu Hz）\n",
                MOTOR_AIN1_PIN, MOTOR_AIN2_PIN, MOTOR_PWM_PIN,
                (unsigned long)MOTOR_PWM_HZ);
  Serial.printf("网页速度范围 0~%.0f%%；停止采用短接刹车；"
                "心跳超时 %lu 秒自动刹车\n",
                MOTOR_MAX_DUTY * 100.0f,
                (unsigned long)(MOTOR_HEARTBEAT_TIMEOUT_MS / 1000UL));
}

void motorUpdate() {
  if (!s_ready || !s_on) return;

  if (millis() - s_lastHeartbeatMs > MOTOR_HEARTBEAT_TIMEOUT_MS) {
    s_on = false;
    applyBrake();
    Serial.printf("[电机] %.0f 秒没有收到网页心跳，已自动刹车\n",
                  MOTOR_HEARTBEAT_TIMEOUT_MS / 1000.0f);
  }
}

void motorStart() {
  if (!s_ready) return;
  if (s_speed <= 0.001f) {
    motorStop();
    Serial.println("[电机] 当前速度为 0%，保持刹车");
    return;
  }

  bool wasOn = s_on;
  s_on = true;
  s_lastHeartbeatMs = millis();
  applyStart();

  if (!wasOn) {
    Serial.printf("[电机] 网页启动，输出 %.0f%%\n",
                  s_speed * 100.0f);
  }
}

void motorStop() {
  bool wasOn = s_on;
  s_on = false;
  s_lastHeartbeatMs = 0;
  applyBrake();

  if (wasOn) Serial.println("[电机] 网页停止，已短接刹车");
}

void motorSetSpeed(float duty) {
  if (!(duty >= 0.0f)) duty = 0.0f;   // 负数或 NaN 一律按 0 处理
  if (duty > MOTOR_MAX_DUTY) duty = MOTOR_MAX_DUTY;
  s_speed = duty;

  if (!s_on) return;
  s_lastHeartbeatMs = millis();
  if (s_speed <= 0.001f) {
    s_on = false;
    applyBrake();
    Serial.println("[电机] 网页速度设为 0%，已短接刹车");
  } else {
    applyStart();
    Serial.printf("[电机] 网页速度改为 %.0f%%\n", s_speed * 100.0f);
  }
}

void motorHeartbeat() {
  if (s_on) s_lastHeartbeatMs = millis();
}

bool  motorReady() { return s_ready; }
bool  motorOn()    { return s_on; }
float motorSpeed() { return s_speed; }
float motorOutput() { return s_on ? s_speed : 0.0f; }

const char* motorStateText() {
  if (!s_ready) return "未启用";
  if (!s_on) return "已刹车";
  static char state[24];
  snprintf(state, sizeof(state), "运行 %.0f%%", s_speed * 100.0f);
  return state;
}

#else   /* MOTOR_ENABLE == 0：全部空实现，不占代码 */

void  motorBegin() {}
void  motorUpdate() {}
void  motorStart() {}
void  motorStop() {}
void  motorSetSpeed(float) {}
void  motorHeartbeat() {}
bool  motorReady() { return false; }
bool  motorOn()    { return false; }
float motorSpeed() { return 0.0f; }
float motorOutput() { return 0.0f; }
const char* motorStateText() { return "未启用"; }

#endif
