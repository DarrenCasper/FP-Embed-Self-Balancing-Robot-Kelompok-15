//==============================================================================
//  TES KALIBRASI IMU (MPU6050): cek offset akselerometer dan giroskop
//==============================================================================
//  Tujuan : memastikan MPU6050 terbaca benar dan melihat offset giroskop / orientasi pemasangan
//           sebelum menjalankan program utama. Tidak menggerakkan motor.
//  Cara   : letakkan robot DIAM pada posisi tegak (titik seimbang), upload, buka serial monitor 115200.
//           Kirim 'c' untuk mengulang kalibrasi, 'l' untuk aliran sudut langsung (kirim 'x' berhenti).
//  Build  : pio run -e test_imu -t upload   lalu   pio device monitor
//  Pin    : SDA = GPIO8, SCL = GPIO9 (sama dengan program utama)
//
//  Yang dicek (dan kriteria lulus):
//    1. WHO_AM_I = 0x68 (MPU6050) atau 0x74 / 0x70 (varian lain).
//    2. Besar gravitasi sqrt(ax^2+ay^2+az^2) mendekati 1 g (0,90 - 1,10).
//    3. Simpangan baku giroskop kecil (< 1 deg/s) saat diam; bila besar berarti ada getaran / sambungan longgar.
//    4. Offset giroskop (rata-rata) dilaporkan. Program utama mengkalibrasinya otomatis saat boot,
//       jadi nilai ini hanya informasi; offset > 5 deg/s patut dicurigai.
//    5. Sudut pitch dari akselerometer dengan rumus yang sama dengan program utama.
//==============================================================================
#include <Arduino.h>
#include <Wire.h>

constexpr uint8_t SDA_PIN = 8;
constexpr uint8_t SCL_PIN = 9;
constexpr uint32_t I2C_HZ = 50000;      // sama dengan program utama
constexpr float ACC_LSB_PER_G = 16384.0f;  // +-2 g
constexpr float GYRO_LSB_PER_DPS = 131.0f; // +-250 deg/s
// Tanda sumbu: -1 bila IMU terpasang dengan sumbu X dan Z terbalik (Z menunjuk ke bawah). Samakan dengan
// accAxisSign di src/main.cpp.
constexpr float ACC_AXIS_SIGN = -1.0f;
constexpr int SAMPLES = 500;

uint8_t imuAddr = 0x68;

bool readRegs(uint8_t reg, uint8_t *data, uint8_t n) {
  Wire.beginTransmission(imuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(imuAddr, n) != n) return false;
  for (uint8_t i = 0; i < n; ++i) data[i] = Wire.read();
  return true;
}

bool writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(imuAddr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

int16_t s16(const uint8_t *b) { return static_cast<int16_t>((b[0] << 8) | b[1]); }

// Satu pembacaan: akselerometer (g) dan giroskop (deg/s) dari register 0x3B..0x48.
bool readSample(float acc[3], float gyro[3]) {
  uint8_t d[14];
  if (!readRegs(0x3B, d, sizeof d)) return false;
  acc[0] = s16(d) / ACC_LSB_PER_G;
  acc[1] = s16(d + 2) / ACC_LSB_PER_G;
  acc[2] = s16(d + 4) / ACC_LSB_PER_G;
  gyro[0] = s16(d + 8) / GYRO_LSB_PER_DPS;
  gyro[1] = s16(d + 10) / GYRO_LSB_PER_DPS;
  gyro[2] = s16(d + 12) / GYRO_LSB_PER_DPS;
  return true;
}

bool initImu() {
  uint8_t id = 0;
  imuAddr = 0x68;
  if (!readRegs(0x75, &id, 1)) {
    imuAddr = 0x69;
    if (!readRegs(0x75, &id, 1)) {
      Serial.println("GAGAL: MPU6050 tidak menjawab di 0x68 / 0x69. Periksa 3V3, GND, SDA=GPIO8, SCL=GPIO9.");
      return false;
    }
  }
  Serial.printf("WHO_AM_I = 0x%02X di alamat 0x%02X  ->  %s\n", id, imuAddr,
                (id == 0x68 || id == 0x70 || id == 0x74) ? "OK" : "ID tidak dikenal (cek apakah chip tiruan)");
  writeReg(0x6B, 0x01);  // bangunkan sensor, clock PLL
  delay(50);
  writeReg(0x1A, 0x03);  // low-pass digital ~44 Hz
  return true;
}

// Kalibrasi: rata-rata dan simpangan baku dari SAMPLES pembacaan saat robot diam.
void runCalibration() {
  Serial.printf("\nMengukur %d sampel (~%d ms). Jaga robot DIAM...\n", SAMPLES, SAMPLES * 3);
  double sum[6] = {0}, sumSq[6] = {0};
  int n = 0, failed = 0;
  for (int i = 0; i < SAMPLES; ++i) {
    float a[3], g[3];
    if (readSample(a, g)) {
      const float v[6] = {a[0], a[1], a[2], g[0], g[1], g[2]};
      for (int k = 0; k < 6; ++k) { sum[k] += v[k]; sumSq[k] += static_cast<double>(v[k]) * v[k]; }
      ++n;
    } else {
      ++failed;
    }
    delay(3);
  }
  if (n < SAMPLES / 2) {
    Serial.printf("GAGAL: hanya %d dari %d pembacaan berhasil (error I2C). Periksa kabel / solderan.\n", n, SAMPLES);
    return;
  }
  float mean[6], sd[6];
  for (int k = 0; k < 6; ++k) {
    mean[k] = sum[k] / n;
    sd[k] = sqrt(max(0.0, sumSq[k] / n - static_cast<double>(mean[k]) * mean[k]));
  }
  const float gravity = sqrtf(mean[0] * mean[0] + mean[1] * mean[1] + mean[2] * mean[2]);
  const float pitch = atan2f(ACC_AXIS_SIGN * mean[0], ACC_AXIS_SIGN * mean[2]) * 57.29578f;

  Serial.println("--------------------------------------------------");
  Serial.printf("Pembacaan gagal : %d dari %d\n", failed, SAMPLES);
  Serial.printf("Akselerometer   : ax %+.3f  ay %+.3f  az %+.3f g   (simpangan baku %.4f %.4f %.4f)\n",
                mean[0], mean[1], mean[2], sd[0], sd[1], sd[2]);
  Serial.printf("Giroskop offset : gx %+.2f  gy %+.2f  gz %+.2f deg/s  (simpangan baku %.2f %.2f %.2f)\n",
                mean[3], mean[4], mean[5], sd[3], sd[4], sd[5]);
  Serial.printf("                  (mentah: gy = %+.1f LSB; ini yang dikurangkan program utama)\n", mean[4] * GYRO_LSB_PER_DPS);
  Serial.printf("Besar gravitasi : %.3f g\n", gravity);
  Serial.printf("Sudut pitch     : %+.2f deg  (rumus program utama, ACC_AXIS_SIGN = %+.0f)\n", pitch, ACC_AXIS_SIGN);
  Serial.println("--------------------------------------------------");

  bool ok = true;
  if (gravity < 0.90f || gravity > 1.10f) { Serial.println("PERINGATAN: gravitasi di luar 0,90-1,10 g (robot bergerak, atau sensor/rentang salah)."); ok = false; }
  if (sd[3] > 1.0f || sd[4] > 1.0f || sd[5] > 1.0f) { Serial.println("PERINGATAN: giroskop tidak tenang (> 1 deg/s). Robot bergerak / bergetar / sambungan longgar."); ok = false; }
  if (fabsf(mean[3]) > 5 || fabsf(mean[4]) > 5 || fabsf(mean[5]) > 5) { Serial.println("PERINGATAN: offset giroskop > 5 deg/s (wajar untuk chip tertentu, dikoreksi saat boot)."); }
  if (fabsf(mean[2]) < 0.5f) { Serial.println("PERINGATAN: sumbu Z bukan sumbu vertikal utama. Pemasangan IMU berbeda dari yang diasumsikan."); ok = false; }
  if (mean[2] * ACC_AXIS_SIGN < 0) { Serial.println("PERINGATAN: tanda ACC_AXIS_SIGN kemungkinan salah (az*sign < 0). Ganti nilainya di sini dan di main.cpp."); ok = false; }
  Serial.println(ok ? "HASIL: LULUS - sensor terbaca benar." : "HASIL: ADA PERINGATAN - periksa pesan di atas.");
  Serial.println("Perintah: c = ulangi, l = sudut langsung, x = berhenti");
}

// Aliran sudut langsung: miringkan robot ke depan; sudut harus NAIK (positif) saat condong ke depan.
void liveAngle() {
  Serial.println("Aliran sudut (kirim 'x' untuk berhenti). Miringkan robot ke DEPAN: sudut harus positif.");
  while (true) {
    if (Serial.available() && Serial.read() == 'x') break;
    float a[3], g[3];
    if (readSample(a, g)) {
      Serial.printf("pitch %+7.2f deg   gy %+8.2f deg/s\n", atan2f(ACC_AXIS_SIGN * a[0], ACC_AXIS_SIGN * a[2]) * 57.29578f, g[1]);
    }
    delay(100);
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== TES KALIBRASI IMU MPU6050 ===");
  Wire.begin(SDA_PIN, SCL_PIN, I2C_HZ);
  if (initImu()) runCalibration();
}

void loop() {
  if (!Serial.available()) return;
  const char c = Serial.read();
  if (c == 'c') runCalibration();
  if (c == 'l') liveAngle();
}
