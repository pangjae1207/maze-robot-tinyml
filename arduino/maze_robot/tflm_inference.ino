#include <Arduino.h>
#include <math.h>

#include "maze_sensor.h"

#include <TensorFlowLite.h>
#include <tensorflow/lite/micro/all_ops_resolver.h>
#include <tensorflow/lite/micro/micro_interpreter.h>
#include <tensorflow/lite/micro/micro_log.h>
#include <tensorflow/lite/micro/system_setup.h>
#include <tensorflow/lite/schema/schema_generated.h>

// 핀은 main.ino에서 정의 → 여기선 extern
extern const int TRIG_LEFT;
extern const int ECHO_LEFT;
extern const int TRIG_FRONT;
extern const int ECHO_FRONT;
extern const int TRIG_RIGHT;
extern const int ECHO_RIGHT;

#define SEQ_LEN     20
#define NUM_SENSORS 3

static const tflite::Model*       tflu_model        = nullptr;
static tflite::MicroInterpreter*  tflu_interpreter  = nullptr;
static TfLiteTensor*              tflu_i_tensor     = nullptr;
static TfLiteTensor*              tflu_o_tensor     = nullptr;

static constexpr int tensor_arena_size = 25 * 1024;
static uint8_t* tensor_arena = NULL;

float   tflu_in_scale     = 1.0f;
int32_t tflu_in_zeropoint = 0;

// 초음파 한 번 측정 (딥러닝 입력용)
static float tflmGetDistance(int trigPin, int echoPin) {
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  float cycletime = pulseIn(echoPin, HIGH, 3000);
  if (cycletime == 0) return 50.0f;

  float distance = ((340.0f * cycletime) / 10000.0f) / 2.0f;
  return distance;
}

/****************************************************
 * TFLM 초기화
 ****************************************************/
void tflm_initialization() {

  Serial.println("TFLu initialization - start");

  if (!tensor_arena)
    tensor_arena = new uint8_t[tensor_arena_size];

  tflu_model = tflite::GetModel(maze_sensor_tflite);

  if (tflu_model->version() != TFLITE_SCHEMA_VERSION) {
    Serial.println("Schema mismatch");
    while (1);
  }

  static tflite::AllOpsResolver resolver;
  static tflite::MicroInterpreter static_interpreter(
    tflu_model, resolver, tensor_arena, tensor_arena_size);

  tflu_interpreter = &static_interpreter;

  if (tflu_interpreter->AllocateTensors() != kTfLiteOk) {
    Serial.println("Tensor alloc fail");
    while (1);
  }

  tflu_i_tensor = tflu_interpreter->input(0);
  tflu_o_tensor = tflu_interpreter->output(0);

  if (tflu_i_tensor->type == kTfLiteInt8) {
    auto* q = reinterpret_cast<TfLiteAffineQuantization*>(tflu_i_tensor->quantization.params);
    tflu_in_scale     = q->scale->data[0];
    tflu_in_zeropoint = q->zero_point->data[0];
  }

  Serial.println("TFLu initialization - done");
}

/****************************************************
 * 추론 1번 실행 → class (0~7) 리턴
 ****************************************************/
int runTFLMInference() {

  if (!tflu_interpreter || !tflu_i_tensor || !tflu_o_tensor) {
    Serial.println("TFLu not ready");
    return -1;
  }

  // ===== 입력 채우기 =====
  if (tflu_i_tensor->type == kTfLiteFloat32) {

    float* in = tflu_i_tensor->data.f;

    for (int t = 0; t < SEQ_LEN; t++) {
      float dF = tflmGetDistance(TRIG_FRONT, ECHO_FRONT);
      float dL = tflmGetDistance(TRIG_LEFT , ECHO_LEFT );
      float dR = tflmGetDistance(TRIG_RIGHT, ECHO_RIGHT);

      int base = t * NUM_SENSORS;
      in[base + 0] = dF / 100.0f;
      in[base + 1] = dL / 100.0f;
      in[base + 2] = dR / 100.0f;

      delay(50);
    }
  }
  else if (tflu_i_tensor->type == kTfLiteInt8) {

    int8_t* in = tflu_i_tensor->data.int8;

    for (int t = 0; t < SEQ_LEN; t++) {
      float dF = tflmGetDistance(TRIG_FRONT, ECHO_FRONT);
      float dL = tflmGetDistance(TRIG_LEFT , ECHO_LEFT );
      float dR = tflmGetDistance(TRIG_RIGHT, ECHO_RIGHT);

      int base = t * NUM_SENSORS;

      in[base + 0] = (int8_t)roundf((dF / 100.0f) / tflu_in_scale + tflu_in_zeropoint);
      in[base + 1] = (int8_t)roundf((dL / 100.0f) / tflu_in_scale + tflu_in_zeropoint);
      in[base + 2] = (int8_t)roundf((dR / 100.0f) / tflu_in_scale + tflu_in_zeropoint);

      delay(50);
    }
  }

  // ===== 추론 =====
  if (tflu_interpreter->Invoke() != kTfLiteOk) {
    Serial.println("Invoke failed");
    return -1;
  }

  // ===== 출력에서 최대 class 찾기 =====
  int numc = tflu_o_tensor->dims->data[tflu_o_tensor->dims->size - 1];
  int   best    = 0;
  float bestVal = -1e9;

  if (tflu_o_tensor->type == kTfLiteFloat32) {

    float* out = tflu_o_tensor->data.f;
    for (int i = 0; i < numc; i++) {
      if (out[i] > bestVal) {
        bestVal = out[i];
        best    = i;
      }
    }
  }
  else if (tflu_o_tensor->type == kTfLiteInt8) {

    int8_t* out = tflu_o_tensor->data.int8;
    for (int i = 0; i < numc; i++) {
      float v = (float)out[i];
      if (v > bestVal) {
        bestVal = v;
        best    = i;
      }
    }
  }

  Serial.print("[TFLM] class = ");
  Serial.println(best);

  return best;   // 0~7
}
