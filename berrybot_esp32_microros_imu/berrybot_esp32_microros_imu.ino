// ESP32 - micro-ROS /turtle1/cmd_vel -> UART ile RP2040
// + MPU6050 jiroskop geri beslemesi (PI ile donus hizi kontrolu)
//
// Baglanti: ESP32 UART_TX_PIN -> RP2040 GP5 (RX)
//           ESP32 UART_RX_PIN <- RP2040 GP4 (TX)
//           MPU6050: VCC=3V3, GND=GND, SDA=SDA_PIN, SCL=SCL_PIN

#include <Wire.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>

// ---- Ag ayarlari ----
#define WIFI_SSID   "WIFI_ADI"     // bu kısımları kendi kurulumunuza göre konfigüre etmeniz gerekir
#define WIFI_PASS   "WIFI_SIFRESI"
#define AGENT_IP    "192.168.1.1"  // micro-ROS agent calisan PC nin IP adresi
#define AGENT_PORT  8888

// ---- Pinler ----
#define UART_RX_PIN 16
#define UART_TX_PIN 17
#define SDA_PIN     8
#define SCL_PIN     9
#define MPU_ADDR    0x68

// ---- Zamanlama ----
#define CMD_TIMEOUT_MS 500   // cmd_vel gelmezse dur
#define CTRL_PERIOD_MS 20    // kontrol dongusu: 50 Hz

// ---- Kalibrasyon (kendi olctugun degerleri yaz) ----
#define UNIT_TO_M   0.05f    // turtlesim 1 birim = kac metre
#define V_MAX       0.20f    // PWM 255'te hiz (m/s)
#define TRACK_W     0.080f    // tekerlekler arasi mesafe (m)
#define PWM_MIN     100       // motorun kalkabildigi en dusuk PWM

// ---- PI ayarlari ----
#define KP          0.5f     // oransal (w hatasi basina duzeltme)
#define KI          0.5f     // integral
#define INTEG_LIM   1.0f     // integral sinirlama (anti-windup)
#define GYRO_SIGN   1.0f     // sola donerken w_gyro negatifse -1.0 yap

rcl_subscription_t subscriber;
geometry_msgs__msg__Twist twistMsg;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

volatile float v_cmd = 0;        // m/s
volatile float w_cmd = 0;        // rad/s
volatile unsigned long lastTwist = 0;

float gyroOffset = 0;
bool imuOk = false;

// ---------- MPU6050 ----------
float rawGyroZ() {               // rad/s, ofset cikarilmamis
  static float lastGood = 0;
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47);              // GYRO_ZOUT_H
  Wire.endTransmission(false);
  if (Wire.requestFrom(MPU_ADDR, 2, true) != 2) return lastGood;
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  int16_t raw = (int16_t)((hi << 8) | lo);
  lastGood = (raw / 131.0f) * (PI / 180.0f);
  return lastGood;
}

float readGyroZ() {
  float w = (rawGyroZ() - gyroOffset) * GYRO_SIGN;
  if (fabsf(w) < 0.01f) w = 0;   // olu bolge
  return w;
}

bool imuInit() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);              // uyandir
  Wire.write(0);
  if (Wire.endTransmission(true) != 0) return false;

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1A);              // DLPF ~42 Hz
  Wire.write(0x03);
  Wire.endTransmission(true);
  delay(100);

  // Ofset: robot acilista SABIT durmali
  float sum = 0;
  for (int i = 0; i < 500; i++) { sum += rawGyroZ(); delay(3); }
  gyroOffset = sum / 500.0f;
  return true;
}

// ---------- Hiz donusumu ----------
int toPwm(float wheel_mps) {
  int p = (int)(wheel_mps / V_MAX * 255.0f);
  if (abs(p) < 8) return 0;
  if (abs(p) < PWM_MIN) p = (p > 0) ? PWM_MIN : -PWM_MIN;
  return constrain(p, -255, 255);
}

void mix(float v, float w, int &l, int &r) {
  float vl = v - w * TRACK_W / 2.0f;
  float vr = v + w * TRACK_W / 2.0f;
  float m = max(fabsf(vl), fabsf(vr)) / V_MAX;
  if (m > 1.0f) { vl /= m; vr /= m; }   // egrilik bozulmasin
  l = toPwm(vr);
  r = toPwm(vl);
}

// ---------- micro-ROS ----------
void twistCallback(const void *msgin) {
  const geometry_msgs__msg__Twist *t = (const geometry_msgs__msg__Twist *)msgin;
  v_cmd = t->linear.x * UNIT_TO_M;
  w_cmd = t->angular.z;
  lastTwist = millis();
}

// ---------- Kontrol gorevi (micro-ROS'tan bagimsiz) ----------
void controlTask(void *) {
  const float dt = CTRL_PERIOD_MS / 1000.0f;
  float integ = 0;
  unsigned long lastPrint = 0;
  TickType_t last = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(CTRL_PERIOD_MS));

    float v = v_cmd, w = w_cmd;
    if (millis() - lastTwist > CMD_TIMEOUT_MS) { v = 0; w = 0; }

    float wm = imuOk ? readGyroZ() : w;   // IMU yoksa duzeltme yok
    int l = 0, r = 0;

    if (fabsf(v) < 0.001f && fabsf(w) < 0.01f) {
      integ = 0;                          // dur
    } else {
      float e = w - wm;
      integ = constrain(integ + e * dt, -INTEG_LIM, INTEG_LIM);
      float wOut = w + KP * e + KI * integ;
      mix(v, wOut, l, r);
    }

    Serial2.printf("M,%d,%d\n", l, r);

    if (millis() - lastPrint > 500) {
      lastPrint = millis();
      Serial.printf("w_cmd=%.2f w_gyro=%.2f L=%d R=%d\n", w, wm, l, r);
    }
  }
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);

  Wire.begin(SDA_PIN, SCL_PIN);
  Serial.println("Jiroskop kalibrasyonu: robotu SABIT tut...");
  imuOk = imuInit();
  Serial.println(imuOk ? "IMU hazir" : "IMU BULUNAMADI, geri besleme kapali");

  set_microros_wifi_transports(WIFI_SSID, WIFI_PASS, AGENT_IP, AGENT_PORT);
  delay(2000);

  allocator = rcl_get_default_allocator();
  rclc_support_init(&support, 0, NULL, &allocator);
  rclc_node_init_default(&node, "berrybot_esp32", "", &support);

  rclc_subscription_init_best_effort(
    &subscriber, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
    "turtle1/cmd_vel");

  rclc_executor_init(&executor, &support.context, 1, &allocator);
  rclc_executor_add_subscription(&executor, &subscriber, &twistMsg,
                                 &twistCallback, ON_NEW_DATA);

  xTaskCreate(controlTask, "ctrl", 4096, NULL, 2, NULL);
}

void loop() {
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
}
