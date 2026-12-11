//==============================================================================
//  TES MOTOR DC (DRV8833): arah putar dan PWM minimum tiap roda
//==============================================================================
//  Tujuan : memastikan kedua roda berputar ke arah yang benar dan mengukur PWM minimum (gesekan statis)
//           tiap roda. Tidak memakai IMU. ANGKAT RODA dari lantai sebelum menjalankan!
//  Build  : pio run -e test_motor -t upload   lalu   pio device monitor   (kirim perintah + Enter)
//  Pin    : kiri IN1 = GPIO4, IN2 = GPIO5 | kanan IN1 = GPIO6, IN2 = GPIO7
//  Driver : DRV8833 slow-decay, PWM 20 kHz 8 bit (sama dengan program utama)
//           maju: IN1 = 255, IN2 = 255 - pwm   mundur: IN2 = 255, IN1 = 255 - pwm   berhenti: keduanya 255
//
//  Perintah:
//    F<pwm>  kedua roda MAJU dengan PWM tsb selama 1 detik (mis. F150)
//    B<pwm>  kedua roda MUNDUR selama 1 detik
//    L<pwm>  hanya roda KIRI maju     R<pwm>  hanya roda KANAN maju
//    1       cari PWM minimum roda KIRI   (daya naik pelan; tekan sembarang tombol saat roda mulai berputar)
//    2       cari PWM minimum roda KANAN  3  kedua roda sekaligus
//    u / U   balik arah roda kiri / kanan (lihat arah yang benar di bawah)   x  berhenti
//
//  Arah yang benar: saat robot condong ke DEPAN, roda harus berputar sehingga robot maju (roda maju).
//  Uji 'F': kedua roda harus berputar ke arah yang sama (robot akan MAJU bila diletakkan di lantai).
//  Bila ada roda yang salah, tekan u (kiri) atau U (kanan). Di program utama gunakan perintah u / U yang sama.
//==============================================================================
#include <Arduino.h>

constexpr uint8_t LEFT_IN1 = 4, LEFT_IN2 = 5, RIGHT_IN1 = 6, RIGHT_IN2 = 7;
constexpr uint8_t PINS[] = {LEFT_IN1, LEFT_IN2, RIGHT_IN1, RIGHT_IN2};
constexpr uint32_t PWM_FREQ = 20000;

int leftSign = 1, rightSign = 1;  // +1 / -1: balik arah per roda
String line;

// Satu motor, kecepatan -255..255 (tanda = arah), slow-decay.
void setMotor(uint8_t in1, uint8_t in2, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0)      { ledcWrite(in1, 255); ledcWrite(in2, 255 - speed); }
  else if (speed < 0) { ledcWrite(in2, 255); ledcWrite(in1, 255 + speed); }
  else                { ledcWrite(in1, 255); ledcWrite(in2, 255); }  // rem aktif
}

void drive(int left, int right) {
  setMotor(LEFT_IN1, LEFT_IN2, left * leftSign);
  setMotor(RIGHT_IN1, RIGHT_IN2, right * rightSign);
}

// Putar selama 'ms' milidetik lalu berhenti.
void pulse(int left, int right, int ms) {
  drive(left, right);
  delay(ms);
  drive(0, 0);
}

// Naikkan daya perlahan (10..255, 120 ms per langkah). which: 1 = kiri, 2 = kanan, 3 = keduanya.
void findStartPower(int which) {
  const char *name = which == 1 ? "KIRI" : which == 2 ? "KANAN" : "KEDUA RODA";
  Serial.printf("Cari PWM minimum roda %s. Tekan sembarang tombol (lalu Enter) saat roda MULAI berputar.\n", name);
  while (Serial.available()) Serial.read();
  for (int pwm = 10; pwm <= 255; ++pwm) {
    drive(which == 2 ? 0 : pwm, which == 1 ? 0 : pwm);
    Serial.printf("pwm %d\n", pwm);
    for (int i = 0; i < 12; ++i) {
      delay(10);
      if (Serial.available()) {
        drive(0, 0);
        while (Serial.available()) Serial.read();
        Serial.printf(">>> Roda %s mulai berputar pada PWM %d. Pakai nilai ini + margin 5-10 sebagai PWM minimum.\n", name, pwm);
        return;
      }
    }
  }
  drive(0, 0);
  Serial.println("Roda tidak berputar. Periksa catu motor, kabel, dan pin nSLEEP DRV8833.");
}

void printMenu() {
  Serial.println("\n=== TES MOTOR DRV8833 (angkat roda dari lantai!) ===");
  Serial.println("F<pwm> B<pwm> = kedua roda maju/mundur 1 s | L<pwm> R<pwm> = satu roda maju");
  Serial.println("1 / 2 / 3 = cari PWM minimum kiri / kanan / keduanya | u / U = balik arah kiri / kanan | x = berhenti");
}

void handle(const String &cmd) {
  if (cmd.length() == 0) return;
  const char c = cmd[0];
  const int v = constrain(cmd.substring(1).toInt(), 0, 255);
  switch (c) {
    case 'F': Serial.printf("Kedua roda MAJU pwm %d\n", v);   pulse(v, v, 1000); break;
    case 'B': Serial.printf("Kedua roda MUNDUR pwm %d\n", v); pulse(-v, -v, 1000); break;
    case 'L': Serial.printf("Roda KIRI maju pwm %d\n", v);    pulse(v, 0, 1000); break;
    case 'R': Serial.printf("Roda KANAN maju pwm %d\n", v);   pulse(0, v, 1000); break;
    case '1': findStartPower(1); break;
    case '2': findStartPower(2); break;
    case '3': findStartPower(3); break;
    case 'u': leftSign = -leftSign;  Serial.printf("Arah roda kiri dibalik (leftSign = %+d)\n", leftSign); break;
    case 'U': rightSign = -rightSign; Serial.printf("Arah roda kanan dibalik (rightSign = %+d)\n", rightSign); break;
    case 'x': drive(0, 0); Serial.println("Berhenti"); break;
    default: printMenu(); break;
  }
}

void setup() {
  for (uint8_t pin : PINS) { pinMode(pin, OUTPUT); digitalWrite(pin, LOW); }
  Serial.begin(115200);
  delay(1500);
  for (uint8_t pin : PINS) ledcAttach(pin, PWM_FREQ, 8);
  drive(0, 0);
  printMenu();
}

void loop() {
  while (Serial.available()) {
    const char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { handle(line); line = ""; }
    else if (ch >= 32 && ch <= 126 && line.length() < 16) line += ch;
  }
}
