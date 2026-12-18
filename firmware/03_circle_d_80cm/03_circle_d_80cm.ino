const int AIN1 = 26, AIN2 = 27;  //motor kiri
const int BIN1 = 33, BIN2 = 32;  //motor kanan
const int STBY = 25;

void kiri(int a, int b)  { analogWrite(AIN1, a); analogWrite(AIN2, b); }
void kanan(int a, int b) { analogWrite(BIN1, a); analogWrite(BIN2, b); }

void setup() {
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);
}

void loop() {
  delay(5000);
  kiri(255, 0);    //roda luar -> penuh
  kanan(150, 255);   //roda dalam -> pelan (motor tidak berputar jika analogWrite dibawah 110)
  delay(4750);
  kiri(0, 0);
  kanan(0, 0);
  delay(2000);
}