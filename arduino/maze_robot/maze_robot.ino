#include <Arduino.h>
#include <ArduinoBLE.h>
#include <Arduino_LSM9DS1.h>

// 앱버튼 구현을 위한 모드 정의
#define MODE_STOP     0
#define MODE_MAP      1
#define MODE_FASTRUN  2

int g_mode = MODE_STOP;    // maze_logic 쪽에서 extern 해서 씀


// 핀 정의 (전역설정 후 다른 코드에서는 extern)
const int ECHO_LEFT  = 2;
const int TRIG_LEFT  = 3;
const int ECHO_FRONT = 4;
const int TRIG_FRONT = 5;
const int ECHO_RIGHT = 6;
const int TRIG_RIGHT = 7;

const int MOT_L_A = A5;
const int MOT_L_B = A6;
const int MOT_R_A = A3;
const int MOT_R_B = A4;

const int PIN_LIGHT = 8;

// 사용하는 함수 선언

// TFLM
void tflm_initialization();
int  runTFLMInference();

// 미로 알고리즘 및 로직
void runMazeStep();    // maze_logic.ino 에서 구현
void resetMazeState(); // maze_logic.ino 에서 구현

extern bool isTurning; // maze_logic.ino 에서 정의


// BLE 주소 설정
BLEService Service("180B");
BLEByteCharacteristic switchCharacteristic("2A58", BLERead | BLEWrite);

// getSensorClass() – 딥러닝 결과를 class로 사용
int getSensorClass() {
  static int lastClass = 0;
  static unsigned long lastInferMs = 0;
  const unsigned long MIN_PERIOD = 300;   // class 결과 시간 조정

  // 회전, 직진 중에는 class 판단 방지
  if (isTurning) {
    return lastClass;
  }

  unsigned long now = millis();
  if (now - lastInferMs < MIN_PERIOD) {
    return lastClass;
  }

  int cls = runTFLMInference();   // 0~7 클래스
  if (cls >= 0 && cls <= 7) {
    lastClass = cls;
  }

  lastInferMs = now;
  return lastClass;
}

// 앱 구동을 위한 BLE 처리
void handleBLECommand() {
  if (!switchCharacteristic.written()) return;

  uint8_t cmd = switchCharacteristic.value();
  if (cmd == 1) {
    // Map Loading 시작
    g_mode = MODE_MAP;
    resetMazeState();       // is_island = 0, TR_count = 0 으로 초기화
    Serial.println("[CMD] MODE_MAP 시작");
  }
  else if (cmd == 2) {
    // Fast Run 시작
    g_mode = MODE_FASTRUN;
    resetMazeState();       // 여기서 is_island=1, TR_count=4 로 잡게 만들 거임
    Serial.println("[CMD] MODE_FASTRUN 시작");
  }
  else if (cmd == 3) {
    g_mode = MODE_STOP;
    resetMazeState();
    Serial.println("[CMD] MODE_STOP");
  }
}

// void setup
void setup() {
  Serial.begin(9600);

  if (!IMU.begin()) {
    Serial.println("IMU init fail");
    while (1);
  }

  // 센서 핀
  pinMode(TRIG_LEFT,  OUTPUT); pinMode(ECHO_LEFT,  INPUT);
  pinMode(TRIG_FRONT, OUTPUT); pinMode(ECHO_FRONT, INPUT);
  pinMode(TRIG_RIGHT, OUTPUT); pinMode(ECHO_RIGHT, INPUT);

  // 모터 핀
  pinMode(MOT_L_A, OUTPUT); pinMode(MOT_L_B, OUTPUT);
  pinMode(MOT_R_A, OUTPUT); pinMode(MOT_R_B, OUTPUT);

  // 빛빛 센서
  pinMode(PIN_LIGHT, INPUT);

  // BLE 초기화
  if (!BLE.begin()) {
    Serial.println("BLE init fail");
    while (1);
  }
  BLE.setLocalName("MazeRobot");
  BLE.setAdvertisedService(Service);
  Service.addCharacteristic(switchCharacteristic);
  BLE.addService(Service);
  switchCharacteristic.writeValue((byte)0);
  BLE.advertise();

  Serial.println("BLE ready");

  // TFLM 초기화
  tflm_initialization();
}

// void loop
void loop() {
  BLEDevice central = BLE.central();

  if (central) {
    Serial.print("Connected to: ");
    Serial.println(central.address());
  }

  while (central.connected()) {
    BLE.poll();
    handleBLECommand();

    if (g_mode == MODE_STOP) {
    }
    else if (g_mode == MODE_MAP || g_mode == MODE_FASTRUN) {
      // 미로 로직 시작
      runMazeStep();
    }

    delay(10);
  }
}
