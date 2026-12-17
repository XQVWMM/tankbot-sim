// Maju lurus (tes 5 detik)
// TankBot ESP32 + DRV8833, open loop (tanpa encoder). Serial Monitor 115200 baud.
// Diulang terus, dengan jeda 5 detik sebelum setiap putaran.
#include <math.h>

const int AIN1 = 26, AIN2 = 27;  // motor kiri
const int BIN1 = 33, BIN2 = 32;  // motor kanan
const int STBY = 25;

const float B    = 0.20f;  // lebar trek efektif (m). CONTOH, ganti dengan hasil uji putar
const float VMAX = 0.60f;  // makin besar = PWM makin kecil = motor makin pelan
const float DT   = 0.01f;  // s
const int PWM_MIN = 100;   // PWM terkecil agar motor mau berputar
const int LANGKAH = 577;   // 500 = 5 s. Untuk 3 m: 500 * 3 / jarak hasil tes (m)

bool gerakkan = true;      // false = hitung saja, true = motor ikut bergerak

struct Pose { float x, y, th; };

float wrapPi(float a) { return atan2f(sinf(a), cosf(a)); }

void motor(int in1, int in2, float v) {
  int pwm = 0;
  if (fabsf(v) > 0.005f)
    pwm = PWM_MIN + (int)((255 - PWM_MIN) * fminf(fabsf(v) / VMAX, 1.0f));
  analogWrite(in1, v > 0 ? pwm : 0);
  analogWrite(in2, v < 0 ? pwm : 0);
}

void berhenti() {
  motor(AIN1, AIN2, 0);
  motor(BIN1, BIN2, 0);
}

void stepRobot(Pose &p, float v, float w) {
  float vL = v - w * B / 2, vR = v + w * B / 2;
  float s = fmaxf(fabsf(vL), fabsf(vR)) / VMAX;
  if (s > 1) { vL /= s; vR /= s; }

  if (gerakkan) {
    motor(AIN1, AIN2, vL);
    motor(BIN2, BIN1, vR);  // motor kanan terpasang terbalik: maju = BIN2
    delay((int)(DT * 1000));
  }

  float vc = (vL + vR) / 2, wc = (vR - vL) / B;
  float mid = p.th + wc * DT / 2;
  p.x += vc * cosf(mid) * DT;
  p.y += vc * sinf(mid) * DT;
  p.th = wrapPi(p.th + wc * DT);
}

void jalankan(Pose &p) {
  for (int i = 0; i < LANGKAH; i++) stepRobot(p, 0.2f, 0);
  berhenti();
}

void setup() {
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  berhenti();
  digitalWrite(STBY, HIGH);

  Serial.begin(115200);
  delay(1000);
}

void loop() {
  berhenti();
  Serial.println("Mulai 5 detik lagi");
  delay(25000);
  Pose p = {0, 0, 0};
  jalankan(p);
  Serial.println("SELESAI, diulang lagi");
}