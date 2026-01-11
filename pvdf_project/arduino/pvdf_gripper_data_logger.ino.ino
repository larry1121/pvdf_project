#include <Servo.h>

// ===================== USER SETTINGS =====================
// 시리얼 속도(깨지면 115200으로 바꾸고 MATLAB도 동일하게)
static const uint32_t BAUD = 230400;

// PVDF 입력 핀
static const uint8_t PVDF_PIN = A0;

// 서보 핀 (MG996R signal)
static const uint8_t SERVO_PIN = 9;

// 스트리밍 샘플링 (끊기면 500 -> 250)
static const uint16_t STREAM_HZ = 500;
static const uint32_t STREAM_PERIOD_US = 1000000UL / STREAM_HZ;

// 서보 업데이트 주기(권장 50Hz)
static const uint16_t SERVO_HZ = 50;
static const uint32_t SERVO_PERIOD_US = 1000000UL / SERVO_HZ;

// 그리퍼 각도(본인 그리퍼에 맞게 조정)
static int OPEN_ANGLE  = 20;
static int CLOSE_ANGLE = 120;

// 서보 속도 deg/s (S### 로 변경 가능)
static int speed_dps = 120;

// ===================== STATE MACHINE =====================
// 0:OPEN, 1:CLOSING, 2:HOLD, 3:REGRIP, 4:OPENING, 5:FAULT
enum State : uint8_t { ST_OPEN=0, ST_CLOSING=1, ST_HOLD=2, ST_REGRIP=3, ST_OPENING=4, ST_FAULT=5 };
static State state = ST_OPEN;

// ===================== INTERNAL =====================
static Servo gripper;

static int targetAngle = 20;
static int32_t angleNow_x100 = 2000; // current angle *100

// PVDF simple processing
static float baseline = 0.0f;
static float hp = 0.0f;
static float powerEma = 0.0f;

// EMA gains (대략 baseline 200ms, power 20ms 정도)
static const float alphaBaseline = 0.01f;
static const float alphaPower    = 0.095f;

// command buffer
static char cmdBuf[32];
static uint8_t cmdLen = 0;

static uint32_t nextStreamUs = 0;
static uint32_t nextServoUs  = 0;

static inline int clampInt(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static void resetBaseline() {
  baseline = (float)analogRead(PVDF_PIN);
  hp = 0.0f;
  powerEma = 0.0f;
}

static void setTargetAngle(int ang) {
  targetAngle = clampInt(ang, 0, 180);
}

static void setOpen() {
  setTargetAngle(OPEN_ANGLE);
  state = ST_OPENING;
}

static void setClose() {
  setTargetAngle(CLOSE_ANGLE);
  state = ST_CLOSING;
}

static void setHold() {
  targetAngle = (int)(angleNow_x100 / 100);
  state = ST_HOLD;
}

// Commands supported:
// O : open
// C : close
// H : hold
// R : reset baseline
// G### : go angle
// S### : speed deg/s
// M# : mode (reserved)
static void processCommand(const char* cmd) {
  if (!cmd || cmd[0] == '\0') return;

  char c0 = cmd[0];
  if (c0 == 'O') { setOpen(); return; }
  if (c0 == 'C') { setClose(); return; }
  if (c0 == 'H') { setHold(); return; }
  if (c0 == 'R') { resetBaseline(); return; }

  if (c0 == 'G') {
    int ang = clampInt(atoi(cmd + 1), 0, 180);
    setTargetAngle(ang);

    int nowAng = (int)(angleNow_x100 / 100);
    state = (ang >= nowAng) ? ST_CLOSING : ST_OPENING;
    return;
  }

  if (c0 == 'S') {
    int sp = clampInt(atoi(cmd + 1), 10, 360);
    speed_dps = sp;
    return;
  }

  // M# reserved
}

static void updateServo() {
  if (state == ST_HOLD || state == ST_OPEN || state == ST_FAULT) return;

  int32_t step_x100 = (int32_t)speed_dps * 100 / (int32_t)SERVO_HZ;
  if (step_x100 < 20) step_x100 = 20;

  int32_t target_x100 = (int32_t)targetAngle * 100;
  int32_t err = target_x100 - angleNow_x100;

  if (err > 0) angleNow_x100 += (err <= step_x100) ? err : step_x100;
  else if (err < 0) {
    int32_t aerr = -err;
    angleNow_x100 -= (aerr <= step_x100) ? aerr : step_x100;
  }

  int ang = clampInt((int)(angleNow_x100 / 100), 0, 180);
  gripper.write(ang);

  if (angleNow_x100 == target_x100) {
    if (state == ST_OPENING) state = ST_OPEN;
    else if (state == ST_CLOSING || state == ST_REGRIP) state = ST_HOLD;
  }
}

// Output CSV: t_us,raw,angle,state,hp,power
static void streamSample() {
  uint32_t t = micros();
  uint16_t raw = (uint16_t)analogRead(PVDF_PIN);

  baseline += alphaBaseline * ((float)raw - baseline);
  hp = (float)raw - baseline;
  powerEma += alphaPower * (hp * hp - powerEma);

  uint16_t ang = (uint16_t)(angleNow_x100 / 100);

  Serial.print(t);
  Serial.print(',');
  Serial.print(raw);
  Serial.print(',');
  Serial.print(ang);
  Serial.print(',');
  Serial.print((uint8_t)state);
  Serial.print(',');
  Serial.print(hp, 2);
  Serial.print(',');
  Serial.println(powerEma, 2);
}

void setup() {
  Serial.begin(BAUD);
  delay(200);

  gripper.attach(SERVO_PIN);

  OPEN_ANGLE  = clampInt(OPEN_ANGLE, 0, 180);
  CLOSE_ANGLE = clampInt(CLOSE_ANGLE, 0, 180);

  angleNow_x100 = (int32_t)OPEN_ANGLE * 100;
  targetAngle = OPEN_ANGLE;
  state = ST_OPEN;
  gripper.write(OPEN_ANGLE);

  resetBaseline();

  uint32_t now = micros();
  nextStreamUs = now + STREAM_PERIOD_US;
  nextServoUs  = now + SERVO_PERIOD_US;

  Serial.println("READY");
  Serial.println("FORMAT: t_us,raw,angle,state,hp,power");
  Serial.println("CMD: O C H G### S### R");
}

void loop() {
  // read commands
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        processCommand(cmdBuf);
        cmdLen = 0;
      }
    } else {
      if (cmdLen < sizeof(cmdBuf) - 1) cmdBuf[cmdLen++] = c;
    }
  }

  uint32_t now = micros();

  if ((int32_t)(now - nextServoUs) >= 0) {
    nextServoUs += SERVO_PERIOD_US;
    updateServo();
  }

  if ((int32_t)(now - nextStreamUs) >= 0) {
    nextStreamUs += STREAM_PERIOD_US;
    streamSample();
  }
}
