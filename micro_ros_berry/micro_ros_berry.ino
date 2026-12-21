// BerryBot RP2040 - ESP32'den UART ile motor komutu alir
// Arduino-Pico cekirdegi. UART1: GP4 (TX) / GP5 (RX)
// Protokol (satir tabanli): "M,sol,sag\n"  deger: -255..255 (+ = ileri)

#define MOTOR_B1 22
#define MOTOR_B2 23
#define MOTOR_A2 24
#define MOTOR_A1 25
#define PWM_A    15   // sag motor hiz
#define PWM_B    21   // sol motor hiz

#define CMD_TIMEOUT_MS 500

unsigned long lastCmd = 0;
bool stopped = true;

void setMotor(int in1, int in2, int pwm, int v) {
  v = constrain(v, -255, 255);
  if (v > 0)      { digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  }
  else if (v < 0) { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
  else            { digitalWrite(in1, LOW);  digitalWrite(in2, LOW);  }
  analogWrite(pwm, abs(v));
}

// A motoru = sag, B motoru = sol (fabrika kodundaki gibi)
void drive(int left, int right) {
  setMotor(MOTOR_B1, MOTOR_B2, PWM_B, left);
  setMotor(MOTOR_A1, MOTOR_A2, PWM_A, right);
}

void setup() {
  Serial.begin(115200);
  Serial2.setTX(4);
  Serial2.setRX(5);
  Serial2.begin(115200);

  pinMode(MOTOR_A1, OUTPUT);
  pinMode(MOTOR_A2, OUTPUT);
  pinMode(MOTOR_B1, OUTPUT);
  pinMode(MOTOR_B2, OUTPUT);
  pinMode(PWM_A, OUTPUT);
  pinMode(PWM_B, OUTPUT);
  drive(0, 0);
}

void loop() {
  if (Serial2.available()) {
    String line = Serial2.readStringUntil('\n');
    int l, r;
    if (sscanf(line.c_str(), "M,%d,%d", &l, &r) == 2) {
      drive(l, r);
      lastCmd = millis();
      stopped = false;
    }
  }

  // Watchdog: ESP32'den mesaj gelmezse dur
  if (!stopped && millis() - lastCmd > CMD_TIMEOUT_MS) {
    drive(0, 0);
    stopped = true;
    Serial.println("Zaman asimi: motorlar durduruldu");
  }
}