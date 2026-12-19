#include <Arduino.h>
#include <Arduino_LSM9DS1.h>

// ==========================
// 외부 심볼
// ==========================
extern const int ECHO_LEFT;
extern const int TRIG_LEFT;
extern const int ECHO_FRONT;
extern const int TRIG_FRONT;
extern const int ECHO_RIGHT;
extern const int TRIG_RIGHT;

extern const int MOT_L_A;
extern const int MOT_L_B;
extern const int MOT_R_A;
extern const int MOT_R_B;

extern const int PIN_LIGHT;

// 모드 (main.ino에서 정의)
#define MODE_STOP     0
#define MODE_MAP      1
#define MODE_FASTRUN  2
extern int g_mode;

// getSensorClass는 main.ino에서 TFLM으로 구현
int getSensorClass();

// ==========================
// 튜닝 파라미터 (네 잘된 코드 그대로)
// ==========================
const int WALL_THRESHOLD = 12; // (사용 X, 남겨둠)
const int rotateR = 65;
const int rotateL = 67;
const int rotateU = 142;
const int s_time  = 600;

// 광재직진 파라미터
const float WALL_MAX_DIST = 15.0;
const float KP_CENTER     = 1.5;
const float KP_SIDE       = 1.5;
const float LEFT_TARGET   = 6.0;
const float RIGHT_TARGET  = 5.0;
const float STOP_DIST     = 10.0;

const int BASE_L = 135;
const int BASE_R = 150;

// 상태 변수
bool isTurning = false;
int  is_island = 0;   // 0: 출발 대기/탐색, 1: 섬 탈출 중, 2: 복귀/도착
int  TR_count  = 0;
int  prevClass = -1;

// ==========================
// 프로토타입
// ==========================
float getDistance(int trigPin, int echoPin);
float getDistanceOnce(int trigPin, int echoPin);
float getDistanceFiltered(int trigPin, int echoPin);

void motor(int L, int R);
void stopRobot();
void moveStraightStep();
void gyroTurnRight(float targetAngle);
void gyroTurnLeft(float targetAngle);
void gyroUTurn(float targetAngle);
void spinRight180();
void spinLeft180();
bool isBlackCell();
void escapeCorner(int duration);

// ==========================
// RESET (모드에 따라 초기 상태 다르게)
// ==========================
void resetMazeState() {
  // 공통 초기화
  stopRobot();
  isTurning = false;
  prevClass = -1;

  // 모드에 따라 is_island / TR_count 설정
  if (g_mode == MODE_MAP) {
    // Map Loading: 완전 처음부터
    is_island = 0;
    TR_count  = 0;
  }
  else if (g_mode == MODE_FASTRUN) {
    // Fast Run: 이미 섬 한 바퀴 돌고 TR_count >= 4인 상태로 간주
    is_island = 1;
    TR_count  = 4;
  }
  else {
    // STOP 모드
    is_island = 0;
    TR_count  = 0;
  }

  Serial.print("[RESET] mode=");
  Serial.print(g_mode);
  Serial.print(" is_island=");
  Serial.print(is_island);
  Serial.print(" TR_count=");
  Serial.println(TR_count);
}

// ==========================
// 메인 미로 한 스텝 (네 원래 loop 내용 그대로 옮김)
// ==========================
void runMazeStep() {
  if (isTurning) return;

  int currentClass = getSensorClass();

  // 연속 직진 최적화
  if (currentClass == 0 && prevClass == 0) {
    moveStraightStep();
    return;
  }

  // 상황 변경 시 동작
  if (currentClass != prevClass) {
    // 1. 일단 정지
    stopRobot();
    delay(100);

    // 2. 약간 전진 (중앙 진입)
    escapeCorner(500);

    // 4. 상태 업데이트 후 리턴
    prevClass = currentClass;
    return; 
  }

  if (currentClass == 0) {
    moveStraightStep();
  } 
  else {
    // === 여기부터 네가 “잘된 코드”라고 준 switch문 1:1 복붙 ===
    switch (currentClass) {
      // ------------------------------------------------
      // Case 0: 직진 통로
      // ------------------------------------------------
      case 0: 
        moveStraightStep();
        break;

      // ------------------------------------------------
      // Case 1: 우회전 코너 (앞 막힘, 우 뚫림)
      // ------------------------------------------------
      case 1: 
        gyroTurnRight(rotateR);
        escapeCorner(s_time);
        break;

      // ------------------------------------------------
      // Case 2: 좌회전 코너 (앞 막힘, 좌 뚫림)
      // ------------------------------------------------
      case 2: 
        gyroTurnLeft(rotateL);
        escapeCorner(s_time);
        break;

      // ------------------------------------------------
      // Case 3: 직진/좌회전 갈림길 (오른쪽 막힘)
      // ------------------------------------------------
      case 3: 
        if (is_island == 0) {
          moveStraightStep();
        }
        else if (is_island == 1 && TR_count >= 4) { 
          gyroTurnLeft(rotateL);
          escapeCorner(s_time);
          is_island = 2; 
        }
        else if (is_island == 2) {
          moveStraightStep();
        }
        else {
          moveStraightStep();
        }
        break;

      // ------------------------------------------------
      // Case 4: 직진/우회전 갈림길 (왼쪽 막힘)
      // ------------------------------------------------
      case 4: 
        if (is_island == 0) {
          gyroTurnRight(rotateR);
          escapeCorner(s_time);
          TR_count++;
        }
        else if (is_island == 1 && TR_count >= 4) {
          moveStraightStep(); 
          is_island = 2;
        }
        else if (is_island == 2) {
          gyroTurnRight(rotateR);
          escapeCorner(s_time);
        }
        else { 
          gyroTurnRight(rotateR); 
          escapeCorner(s_time);
        }
        break;

      // ------------------------------------------------
      // Case 5: 십자/T자 (3면 뚫림)
      // ------------------------------------------------
      case 5: 
        if (is_island == 0) {
          gyroTurnRight(rotateR);
          escapeCorner(s_time);
          TR_count++;
        }
        else if (is_island == 1 && TR_count >= 4) {
          gyroTurnLeft(rotateL);
          escapeCorner(s_time);
          is_island = 2;
        }
        else if (is_island == 2) {
          gyroTurnRight(rotateR);
          escapeCorner(s_time);
        }
        else {
          gyroTurnRight(rotateR);
          escapeCorner(s_time);
        }
        break;

      // ------------------------------------------------
      // Case 6: 막다른 길 (3면 막힘)
      // ------------------------------------------------
      case 6: 
        // [1] 출발지점 확인 (Start)
        if (isBlackCell() && is_island == 0) {
          is_island = 1;   
          gyroUTurn(rotateU);  
          moveStraightStep();
        }
        // [2] 도착지점 확인 (End)
        else if (isBlackCell() && is_island == 2) {
          stopRobot();
          while(1) { stopRobot(); } 
        }
        // [3] 일반적인 막다른 길
        else {
          gyroUTurn(rotateU);
        }
        break;

      // ------------------------------------------------
      // Case 7: T자형 (앞 막힘, 좌우 뚫림)
      // ------------------------------------------------
      case 7: 
        if (is_island == 0) {
          gyroTurnRight(rotateR);
          escapeCorner(s_time);
          TR_count++;
        }
        else if (is_island == 1 && TR_count >= 4) {
          gyroTurnLeft(rotateL);
          escapeCorner(s_time);
          is_island = 2;
        }
        else if (is_island == 2) {
          gyroTurnRight(rotateR);
          escapeCorner(s_time);
        }
        else {
          gyroTurnRight(rotateR);
          moveStraightStep();
        }
        break;
    }
    prevClass = -1;
  }
}

// ===================== 광재직진 =========================
void moveStraightStep() {
  float distL = getDistanceFiltered(TRIG_LEFT,  ECHO_LEFT);
  float distF = getDistanceFiltered(TRIG_FRONT, ECHO_FRONT);
  float distR = getDistanceFiltered(TRIG_RIGHT, ECHO_RIGHT);

  Serial.print("L: "); Serial.print(distL);
  Serial.print("  F: "); Serial.print(distF);
  Serial.print("  R: "); Serial.println(distR);

  if (distF < STOP_DIST) {
    stopRobot();
    delay(50);   
    return;      
  }

  float speedL = BASE_L;
  float speedR = BASE_R;

  bool leftWall  = (distL > 0 && distL < WALL_MAX_DIST);
  bool rightWall = (distR > 0 && distR < WALL_MAX_DIST);

  if (leftWall && rightWall) {
    float error = distL - distR;
    float turn  = KP_CENTER * error;
    speedL = BASE_L - turn;
    speedR = BASE_R + turn;
  } 
  else if (leftWall && !rightWall) {
    float error = distL - LEFT_TARGET;
    float turn  = 1.5 * error;
    speedL = BASE_L - turn;
    speedR = BASE_R + turn;
  } 
  else if (!leftWall && rightWall) {
    float error = distR - RIGHT_TARGET;
    float turn  = 1.5 * error;
    speedL = BASE_L + turn;
    speedR = BASE_R - turn;
  } 
  else {
    speedL = BASE_L;
    speedR = BASE_R;
  }

  motor((int)speedL, (int)speedR);
  delay(50);
}
// ========================== 광재직진 끝 =============================

// ======================== 광재 초음파 ==============================
float getDistanceOnce(int trigPin, int echoPin) {
  digitalWrite(trigPin, HIGH); delayMicroseconds(10); digitalWrite(trigPin, LOW);
  unsigned long cycletime = pulseIn(echoPin, HIGH, 5000); 
  if (cycletime == 0) return 50.0; 
  float distance = cycletime * 0.017; 
  return distance;
}

float getDistanceFiltered(int trigPin, int echoPin) {
  const int N = 3;
  float sum = 0;
  for (int i = 0; i < N; i++) {
    sum += getDistanceOnce(trigPin, echoPin);
    delay(10);
  }
  return sum / N;
}

// ========== 원래 쓰던 distance ============
float getDistance(int trigPin, int echoPin) {
  digitalWrite(trigPin, HIGH); delayMicroseconds(10); digitalWrite(trigPin, LOW);
  float cycletime = pulseIn(echoPin, HIGH, 3000);
  if (cycletime == 0) return 50.0;
  return ((340.0 * cycletime) / 10000.0) / 2.0;
}

// ======================== 모터 / 회전 ==============================
void motor(int L, int R) {
  L = constrain(L, -255, 255); 
  R = constrain(R, -255, 255);
  if (L >= 0) { analogWrite(MOT_L_A, L); analogWrite(MOT_L_B, 0); } 
  else        { analogWrite(MOT_L_A, 0); analogWrite(MOT_L_B, -L); }
  if (R >= 0) { analogWrite(MOT_R_A, R); analogWrite(MOT_R_B, 0); } 
  else        { analogWrite(MOT_R_A, 0); analogWrite(MOT_R_B, -R); }
}

void stopRobot() { motor(0, 0); }

void gyroTurnRight(float targetAngle) {
  isTurning = true;
  spinRight180();

  float currentAngle = 0;
  unsigned long lastTime = millis();

  while (currentAngle < targetAngle) {
    float x, y, z;
    if (IMU.gyroscopeAvailable()) {
      IMU.readGyroscope(x, y, z);
      unsigned long currentTime = millis();
      float dt = (currentTime - lastTime) / 1000.0;
      lastTime = currentTime;
      if (abs(z) > 1.0) currentAngle += abs(z) * dt;
    }
  }
  stopRobot();
  delay(200); 
  isTurning = false;
}

void gyroTurnLeft(float targetAngle) {
  isTurning = true;
  spinLeft180();

  float currentAngle = 0;
  unsigned long lastTime = millis();

  while (currentAngle < targetAngle) {
    float x, y, z;
    if (IMU.gyroscopeAvailable()) {
      IMU.readGyroscope(x, y, z);
      unsigned long currentTime = millis();
      float dt = (currentTime - lastTime) / 1000.0;
      lastTime = currentTime;
      if (abs(z) > 1.0) currentAngle += abs(z) * dt;
    }   
  }
  stopRobot();
  delay(200); 
  isTurning = false;
}

void gyroUTurn(float targetAngle) {
  isTurning = true;
  float currentAngle = 0;
  unsigned long lastTime = millis();
  
  spinRight180();

  while (currentAngle < targetAngle) {
    float x, y, z;
    if (IMU.gyroscopeAvailable()) {
      IMU.readGyroscope(x, y, z);
      unsigned long currentTime = millis();
      float dt = (currentTime - lastTime) / 1000.0;
      lastTime = currentTime;
      if (abs(z) > 1.0) currentAngle += abs(z) * dt;
    }
  }
  stopRobot();
  delay(200); 
  isTurning = false;
}

void spinLeft180() {
  analogWrite(MOT_L_A, 0);    analogWrite(MOT_L_B, 200);
  analogWrite(MOT_R_A, 200);  analogWrite(MOT_R_B, 0);
}

void spinRight180() {
  analogWrite(MOT_L_A, 200);  analogWrite(MOT_L_B, 0);
  analogWrite(MOT_R_A, 0);    analogWrite(MOT_R_B, 200);
}

bool isBlackCell() {
  return (digitalRead(PIN_LIGHT) == HIGH);
}

void escapeCorner(int duration) {
  isTurning = true;
  motor(155, 170); 
  delay(duration);       
  stopRobot();  
  delay(200);
  isTurning = false;         
}
