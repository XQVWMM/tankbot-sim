// Putar 360 derajat di tempat (berlawanan jarum jam)
// TankBot ESP32 + DRV8833, open loop (tanpa encoder). Serial Monitor 115200 baud.
// Diulang terus, dengan jeda 6 detik sebelum setiap putaran.
#include <math.h>

const int AIN1 = 26, AIN2 = 27;  // motor kiri
const int BIN1 = 33, BIN2 = 32;  // motor kanan
const int STBY = 25;

const float B    = 0.20f;  // lebar trek efektif (m). CONTOH, ganti dengan hasil uji putar
const float VMAX = 0.30f;  // kecepatan maks per trek (m/s). CONTOH, ganti
const float DT   = 0.01f;  // s
const int PWM_MIN = 100;   // PWM terkecil agar motor mau berputar

bool gerakkan = false;     // false = hitung saja, true = motor ikut bergerak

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

bool jalankan(Pose &p) {
  const float W = 2.0f;          // rad/s
  const float DETIK_PUTAR = 2.05f;  // lama putar robot (detik)
  int n = (int)(2 * PI / W / DT + 0.5f);                  // model: 360 derajat
  if (gerakkan) n = (int)(DETIK_PUTAR / DT + 0.5f);       // robot: 170 langkah
  for (int i = 0; i < n; i++) stepRobot(p, 0, W);
  berhenti();
  return true;
}

void setup() {
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  berhenti();
  digitalWrite(STBY, HIGH);

  Serial.begin(115200);
  delay(1000);

  // Cek mandiri: simulasikan dulu dengan motor diam
  gerakkan = false;
  Pose sim = {0, 0, 0};
  bool pass = jalankan(sim) && (fabsf(sim.x) < 0.001f && fabsf(sim.y) < 0.001f && fabsf(sim.th) < 0.02f);
  Serial.printf("Model: x=%.3f y=%.3f th=%.1f deg -> %s\n",
                sim.x, sim.y, sim.th * RAD_TO_DEG, pass ? "LULUS" : "GAGAL");
  gerakkan = pass;  // motor hanya jalan kalau cek mandiri lulus
}

void loop() {
  if (!gerakkan) return;
  berhenti();
  Serial.println("Mulai 6 detik lagi");
  delay(12000);
  Pose p = {0, 0, 0};
  jalankan(p);
  berhenti();
  Serial.println("SELESAI, diulang lagi");
}
