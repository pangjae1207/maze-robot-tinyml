# 초음파 센서 + TinyML 미로 탐색 로봇

초음파 센서 3개(전방·좌·우)의 거리값으로 현재 길의 모양을 분류하고, 그 결과에 따라 스스로 미로를 주행하는 로봇입니다.
분류 모델은 Arduino Nano 33 BLE 보드 위에서 TensorFlow Lite Micro로 직접 돌립니다 (온디바이스 추론).

2025-2 임베디드시스템실험 기말 프로젝트 · 2인 팀 (1조)

기간: 2025.11 ~ 2025.12 · 역할: (작성 필요) · 기술: Python, TensorFlow/Keras, TFLite Micro, Arduino

![미로 탐색 로봇](docs/maze_robot.jpg)

## 무엇을 했나

| 단계 | 내용 | 결과 (노트북 기록 기준) |
| --- | --- | --- |
| 1. 카메라 방식 | 48×48 저해상도 이미지 + MobileNetV2 전이학습 | int8 변환 후 검증 정확도 41.7%: 실주행에 쓰기 어려움 |
| 2. 재설계 | 카메라를 버리고 초음파 3개 거리값으로 입력 교체 | 센서값을 직접 수집·라벨링 |
| 3. 최종 모델 | 최근 20스텝 × 센서 3개 시퀀스를 LSTM으로 8개 클래스 분류 | int8 TFLite 테스트 정확도 90.0% (테스트 200개) |
| 4. 주행 | 분류 결과에 따른 회전 + 좌우 거리 차이 P제어로 직진 보정 | 미로 주행 |

인식이 안 될 때 모델을 더 만지는 대신 **입력 자체를 바꾼 것**이 이 프로젝트의 핵심입니다.

### 분류 클래스

| 번호 | 상황 | 번호 | 상황 |
| --- | --- | --- | --- |
| 0 | 직진만 가능 | 4 | T자 (앞·오른쪽 열림) |
| 1 | 오른쪽만 가능 | 5 | 십자 교차로 |
| 2 | 왼쪽만 가능 | 6 | 막다른 길 |
| 3 | T자 (앞·왼쪽 열림) | 7 | 앞 막힘, 좌우만 열림 |

거리가 8cm보다 크면 "열림"으로 보고 라벨을 붙였습니다 (`collect/collect_sensor_log.py`).

## 구조

```
collect/collect_sensor_log.py   아두이노 시리얼로 센서값을 받아 라벨을 붙여 CSV로 저장
data/raw_sensor_log_labeled.csv 수집한 센서 로그 (front_cm, left_cm, right_cm, label)
train/01_camera_baseline.ipynb  1차: 카메라 이미지 분류 (Colab)
train/02_sensor_lstm_draft.ipynb 중간: 센서 시퀀스 LSTM 초안 (출력 지움)
train/03_sensor_lstm_final.ipynb 최종: 센서 LSTM 학습 → int8 양자화 → C 헤더 변환
arduino/maze_robot/
├── maze_robot.ino       핀 정의, BLE 모드 전환(정지 / 탐색 / 빠른 주행), 메인 루프
├── maze_logic.ino       클래스별 주행 로직, 자이로 회전, P제어 직진
├── tflm_inference.ino   TFLite Micro 초기화와 추론
└── maze_sensor.h        학습한 모델 (xxd로 변환한 바이트 배열)
```

## 실행 방법

### 데이터 수집
```bash
pip install pyserial
python collect/collect_sensor_log.py   # 포트(PORT)는 파일 안에서 수정
```

### 학습
`train/03_sensor_lstm_final.ipynb`를 Colab에서 엽니다. 노트북은 Google Drive의 `Dataset/` 폴더에서 CSV를 읽으므로 경로를 맞춰 주세요. 마지막 셀이 `maze_sensor.h`를 만듭니다.

### 보드에 올리기
1. Arduino IDE에서 보드를 **Arduino Nano 33 BLE**로 고릅니다.
2. 라이브러리: `ArduinoBLE`, `Arduino_LSM9DS1`, `Arduino_TensorFlowLite`
3. `arduino/maze_robot/maze_robot.ino`를 열고 업로드합니다.

## 하드웨어

- Arduino Nano 33 BLE (nRF52840, 내장 IMU LSM9DS1로 회전 각도 측정)
- 초음파 센서 3개 (전방 D4/D5, 좌 D2/D3, 우 D6/D7: ECHO/TRIG)
- DC 모터 2개 (좌 A5/A6, 우 A3/A4)

## 한계

- 학습 데이터는 수업 미로 한 곳에서 수집했습니다. 다른 미로나 벽 재질에서는 다시 수집이 필요합니다.
- 회전 각도, P제어 이득, 모터 속도는 이 로봇에 맞춰 손으로 조정한 값입니다.
- 학습용 `sensor_dataset.npz`(시퀀스로 자른 데이터)는 저장소에 없습니다. 원본 CSV에서 다시 만들 수 있습니다.

## 피드백

보시고 의견이 있으면 [피드백 남기기](https://github.com/pangjae1207/maze-robot-tinyml/issues/new?template=feedback.yml)로 편하게 남겨 주세요. 좋았던 점, 아쉬운 점, 질문 모두 환영합니다.
