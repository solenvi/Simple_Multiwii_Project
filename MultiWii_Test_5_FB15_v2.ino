/*
  MultiWiiCopter by Alexandre Dubus
  Modified & Simplified by John Lee, April 2023  --> Modified & Improved by Claude AI, Dec 2026
  Stable Code only for Arduino Nano, MPU-6050, RadioLink R8FM PPM Rx & T8S PPM Tx
  1306 BLDC Motor, 15A 4-in-1 ESC, 3S LiPo, 3045 Prop in QuadX Frame
  이 코드는 MPU6050_tockn 과 PPM 라이브러리가 포함되어야 정상 작동함.

  주의: PID 계산에 루프 시간(dt)이 들어가지 않으므로, 루프 시간이 달라지면 I, D 게인의 효과도 달라짐.

  Angle Mode 구조 : 상보필터 각도 -> 각도 오차 x LEVEL_P = 목표 각속도 -> Acro 와 같은 각속도 PID
  ACC 수평 보정 : 기체를 수평에 두고, 시동 전 Throttle 최대 + YAW 왼쪽 + PITCH 아래로 0.4초 ( EEPROM 저장 )
*/

#include <Wire.h>
#include <EEPROM.h>
#include <MPU6050_tockn.h>
#include "ppm.h"

/**************** 핀 배치 ****************/
const uint8_t PPM_PIN  = 2;
const uint8_t LED_PIN  = 8;                  // RED LED ( 배터리 부족 / 캘리브레이션 표시 )
const uint8_t VBAT_PIN = A0;

const uint8_t NUMBER_MOTOR = 4;
const uint8_t MOTOR_PIN[NUMBER_MOTOR] = {9, 10, 11, 3};   // REAR_R, FRONT_R, REAR_L, FRONT_L

/**************** ESC & 조종기 범위 ****************/
#define MINCOMMAND    1000      // 모터 정지 값
#define MINTHROTTLE   1050      // 시동 시 모터 최소 회전값
#define MAXTHROTTLE   1900      // Throttle 최대 값
#define MINCHECK      1115      // 스틱 최소 확인 값
#define MAXCHECK      1895      // 스틱 최대 확인 값
#define MIDRC         1500      // RC 중간 값
#define RC_DEADBAND   20        // 스틱 중립 부근의 미세한 변화 무시

// ESC 캘리브레이션 전용 펌웨어가 필요할 때만 주석 해제 ( 프로펠러 제거 필수, 비행 불가 )
//#define ESC_CALIB_CANNOT_FLY

/**************** 주기 & 시간 ****************/
const uint32_t RC_PERIOD_US      = 20000;    // 조종기 처리 주기 ( 50Hz )
const uint8_t  STICK_HOLD_COUNT  = 20;       // 스틱 명령 유지 시간 ( 20 x 20ms = 0.4초 )
const uint16_t RC_TIMEOUT_MS     = 1000;     // 이 시간 동안 PPM 신호가 없으면 시동 끔
const uint16_t GYRO_CALIB_COUNT  = 400;      // Gyro 캘리브레이션 샘플 수
const uint16_t ACC_CALIB_COUNT   = 400;      // ACC 수평 보정 샘플 수

/**************** 배터리 ****************/
const float VBAT_SCALE = 0.82 / 63;          // ADC 값 -> 전압(V)
const float VBAT_LOW   = 9.6;                // 3S 기준, 이 전압 미만이면 LED ON

/**************** 채널 & 축 ****************/
enum { ROLL, PITCH, YAW, THROTTLE, AUX1, AUX2, RC_CHANS };

/**************** PID Gain ****************/
//                       ROLL PITCH YAW
const uint8_t kP[3] = {   33,   33,  85 };
const uint8_t kI[3] = {   30,   30,  45 };
const uint8_t kD[3] = {   23,   23,   0 };

/**************** Angle Mode ****************/
const int16_t ANGLE_MAX      = 300;   // 스틱 최대 시 목표 기울기 ( 0.1도 단위, 300 = 30도 )
const uint8_t LEVEL_P        = 30;    // 각도 오차 10도 -> 목표 각속도 30 deg/s. 크면 빠르지만 진동, 작으면 느림
const int16_t LEVEL_RATE_MAX = 150;   // 수평 복귀 시 최대 각속도 ( deg/s )
const float   ACC_TAU        = 1.0;   // 상보필터 시정수 ( 초 ). 작으면 ACC 진동에 민감, 크면 Gyro 드리프트 보정이 느림

/**************** 상태 변수 ****************/
MPU6050 mpu6050(Wire);

bool angleMode = false;         // false : Acro ( Gyro Only ),  true : Angle ( Gyro + ACC )
bool armed     = false;

uint16_t calibratingG = GYRO_CALIB_COUNT;    // 0 이면 캘리브레이션 완료
uint16_t calibratingA = 0;

int16_t gyroZero[3];            // 캘리브레이션된 Gyro 영점 ( deg/s )
int16_t gyroData[3];            // 필터링된 각속도 ( deg/s )
int16_t angle[2];               // 상보필터 출력 기울기 ( ROLL, PITCH, 0.1도 단위 )
int32_t errorGyroI[3];

struct AccTrim {                // 센서 장착 기울기 보정값 ( 도 )
  uint16_t magic;
  float    angle[2];
};
const uint16_t ACC_TRIM_MAGIC = 0x5A01;
AccTrim accTrim = {ACC_TRIM_MAGIC, {0, 0}};

int16_t rcData[RC_CHANS] = {MIDRC, MIDRC, MIDRC, MINCOMMAND, MINCOMMAND, MINCOMMAND};   // [1000;2000]
int16_t rcCommand[4];           // THROTTLE [1050;1900], YAW [-500;+500]
                                // ROLL/PITCH : Acro [-100;+100] deg/s,  Angle [-ANGLE_MAX;+ANGLE_MAX] 0.1도
int16_t axisPID[3];
int16_t motor[NUMBER_MOTOR];

/**************** LED ****************/
void blinkLED(uint8_t num, uint8_t wait, uint8_t repeat) {
  for (uint8_t r = 0; r < repeat; r++) {
    for (uint8_t i = 0; i < num; i++) {
      digitalWrite(LED_PIN, HIGH);
      delay(wait);
      digitalWrite(LED_PIN, LOW);
    }
    delay(60);
  }
}

/**************** 배터리 전압 감시 ****************/
void checkBattery() {           // 루프 시간을 유지하기 위해 매 루프 실행
  float vbat = analogRead(VBAT_PIN) * VBAT_SCALE;
  digitalWrite(LED_PIN, vbat < VBAT_LOW ? HIGH : LOW);
}

/**************** 모터 출력 ****************/
void writeMotors() {            // [1000;2000] => [125;250]
  for (uint8_t i = 0; i < NUMBER_MOTOR; i++)
    analogWrite(MOTOR_PIN[i], motor[i] >> 3);
}

void writeAllMotors(int16_t value) {
  for (uint8_t i = 0; i < NUMBER_MOTOR; i++)
    motor[i] = value;
  writeMotors();
}

void initializeMotors() {
  for (uint8_t i = 0; i < NUMBER_MOTOR; i++)
    pinMode(MOTOR_PIN[i], OUTPUT);

#ifdef ESC_CALIB_CANNOT_FLY
  writeAllMotors(2000);
  delay(4000);
  writeAllMotors(MINCOMMAND);
  while (true) {                // 완료 후 LED 만 깜박이며 대기
    blinkLED(4, 20, 2);
    delay(5000);
  }
#endif

  writeAllMotors(2000);         // ESC 범위 인식용으로 최대 값을 100ms 동안 출력
  delay(100);
  writeAllMotors(MINCOMMAND);
  delay(600);
}

/**************** PID 적분값 초기화 ****************/
void resetIntegral() {
  for (uint8_t axis = 0; axis < 3; axis++)
    errorGyroI[axis] = 0;
}

/**************** 조종기 수신 ****************/
// 새 PPM 프레임을 rcData 에 저장. 신호가 RC_TIMEOUT_MS 이상 끊기면 false
bool readRC() {
  // rcData 순서 ( ROLL, PITCH, YAW, THROTTLE, AUX1, AUX2 ) 에 해당하는 PPM 채널
  static const uint8_t PPM_CHANNEL[RC_CHANS] = {1, 2, 4, 3, 5, 6};
  static int16_t  lastCycle = 0;
  static uint32_t lastFrameTime = 0;
  static bool     received = false;

  noInterrupts();               // 읽는 도중 PPM 인터럽트가 버퍼를 바꾸지 않도록 함
  int16_t cycle = ppm.cycle();
  // 첫 프레임 수신 전에는 라이브러리 버퍼가 없으므로 채널 수를 확인한 후에만 읽음
  bool newFrame = (cycle != lastCycle) && (ppm.count() >= RC_CHANS);
  if (newFrame) {
    for (uint8_t i = 0; i < RC_CHANS; i++)
      rcData[i] = ppm.read_channel(PPM_CHANNEL[i]);
  }
  interrupts();

  if (newFrame) {
    lastCycle = cycle;
    lastFrameTime = millis();
    received = true;
  } else if (millis() - lastFrameTime > RC_TIMEOUT_MS) {
    received = false;
  }
  return received;
}

/**************** 시동, 정지, 캘리브레이션, 비행모드 ( 50Hz ) ****************/
void processRC() {
  static uint8_t holdCount = 0;
  static bool    sotReady = false;       // AUX2 가 OFF 인 것을 확인한 후에만 SOT 허용

  if (!readRC()) {                       // 신호 끊김 -> 시동 끔
    armed = false;
    sotReady = false;
    holdCount = 0;
    resetIntegral();
    return;
  }

  bool throttleLow = rcData[THROTTLE] < MINCHECK;

  if (throttleLow || !armed)             // 지상에서 누적된 I 값으로 인한 경사 이륙 방지
    resetIntegral();

  // 스틱 명령 : Throttle 최소 상태에서 0.4초 유지
  bool yawLeft  = rcData[YAW] < MINCHECK;
  bool yawRight = rcData[YAW] > MAXCHECK;

  bool throttleHigh = rcData[THROTTLE] > MAXCHECK;
  bool pitchLow     = rcData[PITCH] < MINCHECK;

  bool calibCmd    = throttleLow && !armed && yawLeft && pitchLow;
  bool accCalibCmd = throttleHigh && !armed && yawLeft && pitchLow;
  bool disarmCmd   = throttleLow && armed && yawLeft;
  bool armCmd      = throttleLow && !armed && yawRight && rcData[PITCH] < MAXCHECK
                     && calibratingG == 0 && calibratingA == 0;

  if (calibCmd || accCalibCmd || disarmCmd || armCmd) {
    if (++holdCount == STICK_HOLD_COUNT) {
      if (calibCmd)         calibratingG = GYRO_CALIB_COUNT;
      else if (accCalibCmd) calibratingA = ACC_CALIB_COUNT;
      else if (disarmCmd)   armed = false;
      else                  armed = true;
    }
  } else {
    holdCount = 0;
  }

  // SOT ( Switch On Takeoff ) : AUX2(CH6) 를 OFF -> ON 하면 현재 Throttle 스틱 값으로 바로 이륙
  if (rcData[AUX2] <= MIDRC) {
    sotReady = true;
  } else if (sotReady) {
    sotReady = false;
    if (calibratingG == 0 && calibratingA == 0) armed = true;
  }

  angleMode = rcData[AUX1] > MIDRC;      // CH5
}

/**************** rcData -> rcCommand ( PID 목표값 ) ****************/
void computeCommand() {
  // Acro : 목표 각속도 ( 최대 100 deg/s ),  Angle : 목표 기울기 ( 최대 ANGLE_MAX )
  const int16_t rollPitchMax = angleMode ? ANGLE_MAX : 100;

  for (uint8_t axis = 0; axis < 3; axis++) {
    int16_t stick = rcData[axis] - MIDRC;
    int16_t value = min(abs(stick), 500);

    if (value < RC_DEADBAND) value = 0;
    if (axis != YAW) value = map(value, 0, 500, 0, rollPitchMax);

    rcCommand[axis] = (stick < 0) ? -value : value;
  }

  rcCommand[THROTTLE] = constrain(rcData[THROTTLE], MINTHROTTLE, MAXTHROTTLE);
}

/**************** Gyro 읽기, 캘리브레이션, 필터 ****************/
void computeGyro() {
  static int16_t gyroPrevious[3];
  static int32_t gyroSum[3];

  // 센서 장착 방향에 따른 축 변환 ( 소수점 이하는 버림 )
  int16_t gyroADC[3];
  gyroADC[ROLL]  =  mpu6050.getGyroY();
  gyroADC[PITCH] = -mpu6050.getGyroX();
  gyroADC[YAW]   = -mpu6050.getGyroZ();

  if (calibratingG > 0) {
    for (uint8_t axis = 0; axis < 3; axis++) {
      if (calibratingG == GYRO_CALIB_COUNT) gyroSum[axis] = 0;
      gyroSum[axis] += gyroADC[axis];
      gyroADC[axis]  = 0;
      gyroZero[axis] = 0;
    }
    if (calibratingG == 1) {
      for (uint8_t axis = 0; axis < 3; axis++) {
        gyroZero[axis] = gyroSum[axis] / GYRO_CALIB_COUNT;
      }
      resetIntegral();
      blinkLED(10, 15, 3);               // 캘리브레이션 완료 표시
    }
    calibratingG--;
  } else {
    for (uint8_t axis = 0; axis < 3; axis++)
      gyroADC[axis] -= gyroZero[axis];
  }

  for (uint8_t axis = 0; axis < 3; axis++) {     // 현재 값 2 : 이전 값 1 비율의 평균
    gyroData[axis] = (2 * gyroADC[axis] + gyroPrevious[axis]) / 3;
    gyroPrevious[axis] = gyroADC[axis];
  }
}

/**************** ACC 수평 보정값 EEPROM ****************/
void loadAccTrim() {
  AccTrim stored;
  EEPROM.get(0, stored);
  if (stored.magic == ACC_TRIM_MAGIC && !isnan(stored.angle[ROLL]) && !isnan(stored.angle[PITCH])
      && fabs(stored.angle[ROLL]) < 20 && fabs(stored.angle[PITCH]) < 20)
    accTrim = stored;           // 저장값이 없거나 비정상이면 보정 없이 ( 0도 ) 사용
}

/**************** 상보필터 ( 기울기, 0.1도 단위 ) ****************/
// angle = a x ( angle + Gyro x dt ) + ( 1 - a ) x ACC 각도,   a = ACC_TAU / ( ACC_TAU + dt )
void computeAngle() {
  static float    angleF[2];    // 도
  static float    accSum[2];
  static uint32_t lastTime = 0;
  static bool     initialized = false;

  uint32_t now = micros();
  float dt = (now - lastTime) * 1e-6;
  lastTime = now;

  // Gyro 축 변환 ( ROLL = +Y, PITCH = -X ) 과 같은 방향의 ACC 각도
  float accAngle[2];
  accAngle[ROLL]  =  mpu6050.getAccAngleY();
  accAngle[PITCH] = -mpu6050.getAccAngleX();

  if (calibratingA > 0) {                        // 수평 보정 : 기체를 수평에 두고 평균
    if (calibratingA == ACC_CALIB_COUNT) accSum[ROLL] = accSum[PITCH] = 0;
    accSum[ROLL]  += accAngle[ROLL];
    accSum[PITCH] += accAngle[PITCH];
    if (calibratingA == 1) {
      accTrim.angle[ROLL]  = accSum[ROLL]  / ACC_CALIB_COUNT;
      accTrim.angle[PITCH] = accSum[PITCH] / ACC_CALIB_COUNT;
      EEPROM.put(0, accTrim);
      initialized = false;                       // 보정된 ACC 각도로 다시 시작
      blinkLED(10, 50, 5);                       // 보정 완료 표시
      lastTime = micros();
    }
    calibratingA--;
  }

  accAngle[ROLL]  -= accTrim.angle[ROLL];
  accAngle[PITCH] -= accTrim.angle[PITCH];

  // 소수점을 버리지 않은 Gyro 값 ( deg/s )
  float rate[2];
  rate[ROLL]  =  mpu6050.getGyroY() - gyroZero[ROLL];
  rate[PITCH] = -mpu6050.getGyroX() - gyroZero[PITCH];

  // 기체가 가속 중이면 ( 크기가 1G 와 많이 다르면 ) ACC 각도를 믿지 않음
  float ax = mpu6050.getAccX(), ay = mpu6050.getAccY(), az = mpu6050.getAccZ();
  float acc2 = ax * ax + ay * ay + az * az;
  bool  accValid = acc2 > 0.85 * 0.85 && acc2 < 1.15 * 1.15;

  if (!initialized || dt > 0.05) {               // 시작 시, 또는 긴 지연 ( LED 깜박임 등 ) 후
    angleF[ROLL]  = accAngle[ROLL];
    angleF[PITCH] = accAngle[PITCH];
    initialized = true;
  } else {
    float a = ACC_TAU / (ACC_TAU + dt);
    for (uint8_t axis = 0; axis < 2; axis++) {
      angleF[axis] += rate[axis] * dt;
      if (accValid) angleF[axis] = a * angleF[axis] + (1 - a) * accAngle[axis];
    }
  }

  angle[ROLL]  = angleF[ROLL]  * 10;
  angle[PITCH] = angleF[PITCH] * 10;
}

/**************** PID ****************/
void computePID() {
  static int16_t lastGyro[3];
  static int16_t delta1[3];
  static int16_t delta2[3];

  for (uint8_t axis = 0; axis < 3; axis++) {
    int16_t PTerm, ITerm, DTerm;

    // 목표 각속도 ( deg/s ) : Acro 와 YAW 는 스틱 값, Angle Mode 의 ROLL, PITCH 는 기울기 오차로 계산
    int32_t setpoint = rcCommand[axis];
    if (angleMode && axis != YAW) {
      int32_t angleError = rcCommand[axis] - angle[axis];        // 0.1도 단위
      setpoint = constrain(angleError * LEVEL_P / 100, -LEVEL_RATE_MAX, LEVEL_RATE_MAX);
    }

    // 각속도 PID ( 두 모드 공통 ). 남은 기울기 오차는 I 항이 보정
    int32_t error = setpoint - gyroData[axis];   // 16비트 곱셈 오버플로 방지를 위해 int32_t 사용

    PTerm = constrain(error * kP[axis] / 100, -500, 500);

    errorGyroI[axis] = constrain(errorGyroI[axis] + error, -16000, 16000);
    ITerm = errorGyroI[axis] * kI[axis] / 8000;

    // D 항 : 최근 3회 변화량의 합
    int16_t delta    = gyroData[axis] - lastGyro[axis];
    int16_t deltaSum = delta1[axis] + delta2[axis] + delta;
    lastGyro[axis] = gyroData[axis];
    delta2[axis]   = delta1[axis];
    delta1[axis]   = delta;
    DTerm = -((int32_t)deltaSum * kD[axis]) / 24;

    axisPID[axis] = PTerm + ITerm + DTerm;
  }

  // Yaw jump 현상 방지
  int16_t yawLimit = 100 + abs(rcCommand[YAW]);
  axisPID[YAW] = constrain(axisPID[YAW], -yawLimit, yawLimit);
}

/**************** 모터 믹싱 ( QuadX ) ****************/
void mixMotors() {
  if (!armed) {
    writeAllMotors(MINCOMMAND);
    return;
  }
  if (rcData[THROTTLE] < MINCHECK) {             // 시동 후 Throttle 최소 -> 최소 회전
    writeAllMotors(MINTHROTTLE);
    return;
  }

  const int16_t throttle = rcCommand[THROTTLE];
  motor[0] = throttle - axisPID[ROLL] + axisPID[PITCH] - axisPID[YAW];   // REAR_R
  motor[1] = throttle - axisPID[ROLL] - axisPID[PITCH] + axisPID[YAW];   // FRONT_R
  motor[2] = throttle + axisPID[ROLL] + axisPID[PITCH] + axisPID[YAW];   // REAR_L
  motor[3] = throttle + axisPID[ROLL] - axisPID[PITCH] - axisPID[YAW];   // FRONT_L

  int16_t maxMotor = motor[0];                   // 음수가 될 수 있으므로 반드시 signed
  for (uint8_t i = 1; i < NUMBER_MOTOR; i++)
    maxMotor = max(maxMotor, motor[i]);

  // 최대 값을 넘으면 모터 간 차이를 유지하면서 전체를 낮춤
  const int16_t excess = max(maxMotor - MAXTHROTTLE, 0);
  for (uint8_t i = 0; i < NUMBER_MOTOR; i++)
    motor[i] = constrain(motor[i] - excess, MINTHROTTLE, MAXTHROTTLE);

  writeMotors();
}

/**************** Setup ****************/
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  ppm.begin(PPM_PIN, false);

  Wire.begin();
  mpu6050.begin();
  mpu6050.calcGyroOffsets(true);                 // 기체를 움직이지 말 것
  loadAccTrim();

  initializeMotors();
}

/**************** Main Loop ****************/
void loop() {
  static uint32_t rcTime = 0;

  mpu6050.update();

  if (micros() - rcTime >= RC_PERIOD_US) {
    rcTime = micros();
    processRC();
  }

  computeGyro();
  computeAngle();                // Acro 에서도 계산해 두어야 Angle 전환 시 바로 정확한 기울기 사용
  computeCommand();
  checkBattery();
  computePID();
  mixMotors();
}
