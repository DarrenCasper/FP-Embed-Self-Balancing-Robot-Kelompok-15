//==============================================================================
//  ROBOT SELF-BALANCING  -  ESP32-S3 + MPU6050 + DRV8833 (2 motor DC TT, tanpa encoder)
//  Praktikum Sistem Tertanam - kontrol keseimbangan sudut (pitch)
//==============================================================================
//
//  RINGKASAN
//  - Sudut kemiringan dibaca dari MPU6050 (akselerometer + giroskop), digabung dengan filter
//    Kalman (atau filter komplementer) pada 200 Hz.
//  - Kontroler PID pada sudut: u = Kp*error + Ki*integral + Kd*laju_sudut (laju dari giroskop).
//  - Keluaran PID dipetakan ke PWM motor (deadband PID, daya minimum untuk melawan gesekan statis,
//    kurva halus, soft-start) dan ada "catch boost" (daya penuh saat kemiringan besar).
//  - Driver DRV8833 dalam mode slow-decay, PWM 20 kHz, 8 bit.
//  - Perintah lewat USB serial atau Bluetooth LE (Nordic UART, nama "balancebot").
//    WiFi + halaman web bersifat opsional (USE_WIFI).
//
//  PIN
//    Motor kiri  : IN1 = GPIO4, IN2 = GPIO5      Motor kanan : IN1 = GPIO6, IN2 = GPIO7
//    MPU6050     : SDA = GPIO8, SCL = GPIO9 (I2C 50 kHz, alamat 0x68)
//
//  URUTAN BERKAS (daftar isi)
//    1. Opsi radio & pin            6. Pengaturan tersimpan (NVS)     11. Perintah (handleCommand)
//    2. Sensor IMU & filter Kalman  7. IMU: baca, init, kalibrasi     12. Halaman web (opsional)
//    3. Parameter kontrol           8. Motor (driver DRV8833)         13. setup()
//    4. Variabel keadaan            9. Perintah bantu & status        14. loop()  <- kontrol 200 Hz
//    5. Output (USB/BLE/WiFi)      10. Auto-tune & kalibrasi
//
//  PERINTAH UTAMA (ketik lalu Enter; kirim '?' untuk daftar lengkap)
//    g = arm   x = stop   z = jadikan sudut sekarang sebagai target (pegang robot di titik seimbang)
//    p/i/d = Kp Ki Kd   m/M = PWM min/max   O = deadband PID   C/W = sudut/daya catch boost
//    F B L R S = kemudi jarak jauh   T = auto-tune   c = cari PWM minimum   V = uji arah roda
//
//  CATATAN: nilai yang disimpan di flash (NVS) menimpa nilai bawaan di kode ini. Kirim 'r' untuk
//  menghapus pengaturan tersimpan dan kembali ke nilai bawaan.
//==============================================================================
#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>   // dipakai juga bila WiFi nonaktif: tipe WiFiClient
#include <Wire.h>

//==============================================================================
// 1. OPSI RADIO DAN PIN
//==============================================================================
// Bluetooth LE serial (layanan Nordic UART, nama perangkat "balancebot"). Bisa dipakai dari aplikasi HP
// (nRF Connect / Serial Bluetooth Terminal) atau dari komputer (tools/ble.py) tanpa meninggalkan WiFi komputer.
#ifndef USE_BLE
#define USE_BLE 1
#endif
// WiFi access point + halaman web + port TCP. Mati secara bawaan: berbagi satu radio dengan Bluetooth,
// dan komputer tidak bisa terhubung ke internet sekaligus ke WiFi robot. Ubah ke 1 untuk halaman web.
#ifndef USE_WIFI
#define USE_WIFI 0
#endif
#if USE_WIFI
#include <WebServer.h>
#endif
#if USE_BLE
#include <BLE.h>
#include <freertos/stream_buffer.h>
#endif

// Pin (sama dengan program uji di test/): motor kiri GPIO4/5, motor kanan GPIO6/7, I2C GPIO8/9.
constexpr uint8_t leftIn1 = 4;
constexpr uint8_t leftIn2 = 5;
constexpr uint8_t rightIn1 = 6;
constexpr uint8_t rightIn2 = 7;
constexpr uint8_t sdaPin = 8;
constexpr uint8_t sclPin = 9;
constexpr uint8_t motorPins[] = {leftIn1, leftIn2, rightIn1, rightIn2};

//==============================================================================
// 2. SENSOR IMU (MPU6050) DAN FILTER KALMAN
//==============================================================================
// Rentang bawaan MPU6050: akselerometer +-2 g (16384 LSB/g), giroskop +-250 deg/s (131 LSB per deg/s).
// I2C clock. Lower = more tolerant of long/loose wires and motor noise (error 264 = the sensor did not answer).
// One IMU read (14 bytes) takes about 1.6 ms at 100 kHz, 3.2 ms at 50 kHz, 8 ms at 20 kHz (the loop period is 5 ms).
constexpr uint32_t I2C_HZ = 50000;
constexpr float gyroLsbPerDps = 131.0f;
constexpr float radToDeg = 57.29578f;
// From the tilt data: AX positive = leaning forward, AZ = up.
// Pitch rate (deg/s, positive = leaning forward) = -GY. Flip if the rate has the wrong sign.
constexpr float gyroSign = -1.0f;
// The current IMU is mounted with its X and Z axes reversed (Z points down): set -1 to flip both, +1 for the old mounting.
constexpr float accAxisSign = -1.0f;

// Filter Kalman 2 keadaan (sudut + bias giroskop).
// Fuses the gyro (smooth, drifts) with the accelerometer (noisy, no drift) and also estimates the
// gyro's own bias. R = how noisy the accelerometer angle is: higher = smoother but slower to follow it.
struct Kalman {
  float qAngle = 0.001f, qBias = 0.003f;
  float angle = 0.0f, bias = 0.0f;
  float p00 = 0.0f, p01 = 0.0f, p10 = 0.0f, p11 = 0.0f;
  float update(float measured, float gyroRate, float dt, float rMeasure) {
    const float r = gyroRate - bias;
    angle += dt * r;
    p00 += dt * (dt * p11 - p01 - p10 + qAngle);
    p01 -= dt * p11;
    p10 -= dt * p11;
    p11 += qBias * dt;
    const float k0 = p00 / (p00 + rMeasure);
    const float k1 = p10 / (p00 + rMeasure);
    const float y = measured - angle;
    angle += k0 * y;
    bias += k1 * y;
    const float t00 = p00, t01 = p01;
    p00 -= k0 * t00;
    p01 -= k0 * t01;
    p10 -= k1 * t00;
    p11 -= k1 * t01;
    return angle;
  }
};
Kalman kalman;
bool useKalman = true;   // command 'K1' / 'K0': Kalman filter instead of the complementary filter
float kalmanR = 0.03f;   // command 'N': accelerometer noise (deg^2)

//==============================================================================
// 3. PARAMETER KONTROL
//    Konstanta (constexpr) tidak bisa diubah saat berjalan; variabel di bawahnya bisa diubah lewat
//    perintah dan disimpan ke flash. Nilai bawaan di sini = hasil tuning terbaik dari pengujian.
//==============================================================================
constexpr unsigned long loopUs = 5000;   // 200 Hz
constexpr float compAlpha = 0.99f;       // complementary filter: gyro weight
constexpr float fallAngleDeg = 75.0f;    // cut motor drive at this pitch from upright
constexpr float restingFallAngleDeg = 50.0f;  // the frame can stop a fall before it reaches 75 deg
constexpr unsigned long restingFallMs = 500;  // allow a brief recovery attempt above 50 deg
constexpr float armWindowDeg = 12.0f;    // manual arm: must be this close to target
constexpr float autoArmWindowDeg = 4.0f; // auto arm: must be this close to target...
constexpr float autoArmMaxRate = 20.0f;  // ...and moving slower than this (deg/s)...
constexpr int autoArmSteadyLoops = 60;   // ...for this many loops (60 x 5 ms = 0.3 s)
constexpr unsigned long fallCooldownMs = 1000; // wait after a fall before auto re-arming
constexpr float integralLimit = 60.0f;   // max Ki contribution (duty counts)
// Auto-trim: while balancing, the target slowly follows the angle where the wheels stop
// pushing, so the robot finds its own balance point (no need to set it with 'z').
constexpr float trimRateDegPerSec = 4.0f; // target speed at full wheel effort
// --- Motor ---
// (If you tuned min/max earlier, the saved values win: send 'r' once, or use the sliders.)
// One minimum power for BOTH motors (command 'm', or 'c' to find it with the wheels lifted).
constexpr float MIN_PWM = 100.0f;     // PWM minimum agar gearbox mulai berputar (gesekan statis): roda kiri ~77, kanan ~120
constexpr float MAX_PWM = 160.0f;     // batas daya normal: motor TT 3-6 V pada baterai 8,4 V (160/255 = ~5,3 V)
constexpr uint32_t PWM_FREQ = 20000;  // 20 kHz: above hearing, 8-bit resolution (0-255)
// Smoother, calmer motors:
constexpr float rateDeadband = 3.0f;        // gyro rates below this (deg/s) are treated as noise
constexpr float catchRecoverRate = 40.0f;   // catch boost is skipped while swinging back faster than this (deg/s)
constexpr float derivLimit = 120.0f;        // the damping term can never push harder than this
constexpr float TRIM_MAX = 0.5f;          // auto-trim may move the target at most this far from the value you set (deg)
constexpr float VTERM_MAX = 220.0f;       // the speed-damping term can never push harder than this
constexpr float wheelTc = 0.15f;          // time constant of the wheel-speed estimate (s). A guess: no encoders
// Remote driving (commands F B L R S; each must be repeated, it stops by itself without them)
constexpr float leanStartSlew = 6.0f;     // deg/s: how fast the lean builds up when driving starts
constexpr float leanStopSlew = 14.0f;     // deg/s: how fast the lean is taken out when driving stops
constexpr float turnSlew = 350.0f;        // PWM/s: how fast the turn builds up
constexpr unsigned long driveTimeoutMs = 600;

// --- Parameter yang bisa diubah saat berjalan (disimpan ke flash, bertahan setelah reboot) ---
float Kp = 20.0f;   // gain proporsional (hasil tuning terbaik)
float Ki = 0.0f;    // gain integral (0: tidak dipakai)
float Kd = 0.2f;    // gain turunan, memakai laju sudut giroskop
float catchAngle = 6.0f; // lean beyond this many degrees -> wheels drive at catchPower toward the lean (0 = off, command 'C')
float maxLean = 1.5f;   // deg of extra forward/backward lean while driving (command 'E')
float maxTurn = 75.0f;  // PWM difference between the wheels when turning (command 'Q')
float yawKp = 0.0f;     // straight-line yaw hold: turn += yawKp * yaw rate (command 'y', sign depends on the IMU mounting)
float Kv = 0.0f;        // speed damping from the estimated wheel speed (command 'v', experimental, 0 = off)
float slewRate = 1500.0f; // soft start: the motor power may rise at most this fast, PWM per second (command 'G', 0 = off)
float softPow = 1.0f;     // gentle curve: small errors get much less power than big ones (command 'X', 1 = linear)
float kickDuty = 0.0f;        // reversal kick: when the correction flips direction, the wheels start at least this strong (command 'J', 0 = off)
unsigned long kickMs = 80;    // ...for this many ms (command 'j')
float pidBand = 25.0f;       // PID outputs smaller than this give NO motor power (command 'O'); above it the power jumps to the minimum
float catchPower = 255.0f; // duty used by the catch boost (command 'W'); never below the max power
float angleTolerance = 0.5f; // +- degrees around the target that count as "balanced" (command 'D')
// Start from MIN_PWM / MAX_PWM above; the sliders and the 'm' / 'M' / 'c' commands change them live.
float motorMaxDuty = MAX_PWM; // top PWM (command 'M')
float motorMinDuty = MIN_PWM; // PWM needed to overcome stiction, both motors (command 'm')
float targetAngle = 0.0f;    // angle at which the robot balances (auto-trimmed, or 't'/'z')
bool autoTrim = false;       // let the target drift to find the balance point (command 'A1'); off = target stays exactly where you set it
bool autoArm = true;         // arm by itself when it is held upright (command 'a1')

// Wheel direction. Positive output = IN1 PWM (the direction the bench test drove).
// Balik dengan 'u' / 'U' agar positive output drives each wheel the way the robot leans.
int leftSign = 1;
int rightSign = 1;

//==============================================================================
// 4. VARIABEL KEADAAN (nilai sesaat yang dihitung di loop kontrol)
//==============================================================================
uint8_t imuAddr = 0x68;
float gyroBias = 0.0f; // raw GY units
float angle = 0.0f;    // deg, positive = leaning forward
float rate = 0.0f;     // deg/s
float rawAngle = 0.0f;  // accelerometer-only angle (for the plot)
int16_t lastGz = 0;     // raw gyro Z of the last IMU read
int16_t lastAx = 0, lastAy = 0, lastAz = 0, lastGx = 0, lastGy = 0; // raw values of the last IMU read (for 'P3')
float gzBias = 0.0f;
float yawRate = 0.0f;   // deg/s around the vertical axis
float trimBase = 0.0f;  // the target the auto-trim started from
int driveReq = 0;       // -1 backward, 0 stand, +1 forward
int turnReq = 0;        // -1 left, 0 straight, +1 right
unsigned long lastDriveMs = 0, lastTurnMs = 0;
float leanOffset = 0.0f, turnCmd = 0.0f, vhat = 0.0f; // slewed lean, slewed turn, wheel speed estimate
float logP = 0, logI = 0, logD = 0, logV = 0;
int logL = 0, logR = 0;
int lastSgn = 0;              // direction of the last correction (+1 forward, -1 backward)
unsigned long kickStartedMs = 0;
float softBase = 0.0f; // pitch duty before catch, kick and turning
unsigned long dtMaxUs = 0; // longest control period since the last plot line
float integral = 0.0f;
float trimAvg = 0.0f;     // slow average of the wheel effort, drives the auto-trim
bool armed = false;
bool tuning = false;      // auto-tune ('T') is running
bool tunePending = false; // tune fell too early: restarts by itself once held upright again
bool calibrating = false; // min-power calibration ('c') is running
bool manualStop = false;  // 'x' pressed: hold off until manually armed or auto-arm is enabled again
int steadyLoops = 0;
int imuFailures = 0;
unsigned long fellAtMs = 0;
unsigned long belowRestingFallAtMs = 0;
unsigned long lastLoopUs = 0;
unsigned long lastPrintMs = 0;
String cmdLine;
bool needSave = false;
int plotMode = 0;        // 'P1' / 'P2': numbers for the serial plotter (P2 = all terms), 'P0' off
int lastDuty = 0;         // last motor command (for the plot)
unsigned long lastPlotMs = 0;
Preferences prefs;

//==============================================================================
// 5. OUTPUT DAN INPUT PERINTAH (USB, Bluetooth, WiFi)
//==============================================================================
// WiFi (opsional, USE_WIFI): gabung ke jaringan ini lalu buka http://192.168.4.1/ (atau: nc 192.168.4.1 23)
constexpr char apSsid[] = "balancebot";
constexpr char apPassword[] = "balance123"; // at least 8 characters
constexpr uint16_t tcpPort = 23;
WiFiServer tcpServer(tcpPort);
WiFiClient tcpClient;
#if USE_WIFI
WebServer web(80);
#endif

// Commands from the web page wait here until the control loop picks them up.
struct Cmd {
  char text[24];
};
QueueHandle_t cmdQueue;

#if USE_BLE
BLEStream bleStream;
StreamBufferHandle_t bleOut = nullptr; // text waiting to be sent; a task on the other core sends it
#endif

// Everything printed goes to USB (only if a host is connected), to Bluetooth and to the WiFi client.
class Tee : public Print {
 public:
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t *buf, size_t n) override {
    if (Serial) Serial.write(buf, n);
    if (tcpClient && tcpClient.connected()) tcpClient.write(buf, n);
#if USE_BLE
    // Never wait for the radio: the 200 Hz balance loop must not stall. Data is dropped if the queue is full.
    if (bleOut && bleStream.isConnected()) xStreamBufferSend(bleOut, buf, n, 0);
#endif
    return n;
  }
};
Tee out;

#if USE_WIFI
// Sampel terakhir untuk grafik di halaman web: 50 per detik, sekitar 10 detik terakhir.
struct Sample {
  int16_t angle100, target100, rate10, motor;
};
constexpr int ringSize = 512;
Sample ring[ringSize];
volatile uint32_t ringHead = 0; // total sampel yang sudah ditulis
unsigned long lastSampleMs = 0;
#endif

// Apakah ada perintah yang menunggu (USB, WiFi atau antrean web)? Dipakai untuk menghentikan kalibrasi.
bool inputPending() {
  return Serial.available() || (tcpClient && tcpClient.connected() && tcpClient.available()) ||
         uxQueueMessagesWaiting(cmdQueue) > 0;
}

// Membuang semua perintah yang menunggu (dipakai sebelum dan sesudah kalibrasi interaktif).
void flushInput() {
  while (Serial.available()) Serial.read();
  while (tcpClient && tcpClient.connected() && tcpClient.available()) tcpClient.read();
  xQueueReset(cmdQueue);
}

//==============================================================================
// 6. PENGATURAN TERSIMPAN (NVS / flash)
//==============================================================================
void saveSettings() {
  prefs.putFloat("kp", Kp);
  prefs.putFloat("ki", Ki);
  prefs.putFloat("kd", Kd);
  prefs.putFloat("tol", angleTolerance);
  prefs.putFloat("catch", catchAngle);
  prefs.putBool("trim", autoTrim);
  prefs.putFloat("min", motorMinDuty);
  prefs.putFloat("catchP", catchPower);
  prefs.putFloat("slew", slewRate);
  prefs.putFloat("band", pidBand);
  prefs.putFloat("kick", kickDuty);
  prefs.putULong("kickms", kickMs);
  prefs.putFloat("spow", softPow);
  prefs.putBool("kal", useKalman);
  prefs.putFloat("kr", kalmanR);
  prefs.putFloat("lean", maxLean);
  prefs.putFloat("turn", maxTurn);
  prefs.putFloat("yaw", yawKp);
  prefs.putFloat("kv", Kv);
  prefs.putFloat("max", motorMaxDuty);
  prefs.putFloat("tgt", targetAngle);
  prefs.putInt("ls", leftSign);
  prefs.putInt("rs", rightSign);
  prefs.putBool("auto", autoArm);
}

// Memuat parameter tersimpan dari flash; bila belum ada, nilai bawaan di kode tetap dipakai.
void loadSettings() {
  Kp = prefs.getFloat("kp", Kp);
  Ki = prefs.getFloat("ki", Ki);
  Kd = prefs.getFloat("kd", Kd);
  angleTolerance = prefs.getFloat("tol", angleTolerance);
  catchAngle = prefs.getFloat("catch", catchAngle);
  autoTrim = prefs.getBool("trim", autoTrim);
  motorMinDuty = prefs.getFloat("min", motorMinDuty);
  catchPower = prefs.getFloat("catchP", catchPower);
  slewRate = prefs.getFloat("slew", slewRate);
  pidBand = prefs.getFloat("band", pidBand);
  kickDuty = prefs.getFloat("kick", kickDuty);
  kickMs = prefs.getULong("kickms", kickMs);
  softPow = prefs.getFloat("spow", softPow);
  useKalman = prefs.getBool("kal", useKalman);
  kalmanR = prefs.getFloat("kr", kalmanR);
  maxLean = prefs.getFloat("lean", maxLean);
  maxTurn = prefs.getFloat("turn", maxTurn);
  yawKp = prefs.getFloat("yaw", yawKp);
  Kv = prefs.getFloat("kv", Kv);
  motorMaxDuty = prefs.getFloat("max", motorMaxDuty);
  targetAngle = prefs.getFloat("tgt", targetAngle);
  trimBase = targetAngle;
  leftSign = prefs.getInt("ls", leftSign);
  rightSign = prefs.getInt("rs", rightSign);
  autoArm = prefs.getBool("auto", autoArm);
}

//==============================================================================
// 7. IMU: pembacaan register, inisialisasi, pemulihan, kalibrasi giroskop
//==============================================================================
bool readRegisters(uint8_t address, uint8_t first, uint8_t *data, uint8_t length) {
  Wire.beginTransmission(address);
  Wire.write(first);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(address, length) != length) {
    return false;
  }
  for (uint8_t i = 0; i < length; ++i) data[i] = static_cast<uint8_t>(Wire.read());
  return true;
}

// Menulis satu byte ke satu register perangkat I2C.
bool writeRegister(uint8_t address, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

// Menggabungkan dua byte (MSB dulu) menjadi bilangan bertanda 16 bit.
int16_t s16(const uint8_t *b) {
  return static_cast<int16_t>((static_cast<uint16_t>(b[0]) << 8) | b[1]);
}

// Reads AX, AZ and GY. Returns false on I2C failure.
bool readImu(int16_t &ax, int16_t &az, int16_t &gy) {
  uint8_t d[14];
  if (!readRegisters(imuAddr, 0x3B, d, sizeof(d))) return false;
  lastAx = ax = s16(d);
  lastAy = s16(d + 2);
  lastAz = az = s16(d + 4);
  lastGx = s16(d + 8);
  lastGy = gy = s16(d + 10);
  lastGz = s16(d + 12);
  return true;
}

// Mencari MPU6050 (alamat 0x68 atau 0x69), memeriksa WHO_AM_I, membangunkannya dan memasang low-pass digital ~44 Hz.
bool initImu() {
  uint8_t id = 0;
  imuAddr = 0x68;
  if (!readRegisters(imuAddr, 0x75, &id, 1)) {
    imuAddr = 0x69;
    if (!readRegisters(imuAddr, 0x75, &id, 1)) return false;
  }
  if (id != 0x68 && id != 0x74) return false;
  if (!writeRegister(imuAddr, 0x6B, 0x01)) return false; // wake, PLL clock
  delay(50);
  writeRegister(imuAddr, 0x1A, 0x03); // digital low-pass ~44 Hz
  return true;
}

// Restarts the I2C bus and the sensor (used when the sensor stops answering).
bool recoverImu() {
  Wire.end();
  delay(10);
  Wire.begin(sdaPin, sclPin, I2C_HZ);
  return initImu();
}

// Kalibrasi giroskop: rata-rata 400 pembacaan saat robot diam = bias (offset). Dipanggil tiap boot; robot harus diam.
void calibrateGyro() {
  out.println("Calibrating gyro, keep the robot still...");
  long sum = 0, sumZ = 0;
  int n = 0;
  for (int i = 0; i < 400; ++i) {
    int16_t ax, az, gy;
    if (readImu(ax, az, gy)) {
      sum += gy;
      sumZ += lastGz;
      ++n;
    }
    delay(3);
  }
  gyroBias = n ? static_cast<float>(sum) / n : 0.0f;
  gzBias = n ? static_cast<float>(sumZ) / n : 0.0f;
  prefs.putFloat("biasZ", gzBias);
  prefs.putFloat("bias", gyroBias);
  prefs.putBool("biasOk", n > 100);
  out.printf("Gyro bias (GY): %.1f\n", gyroBias);
}

//==============================================================================
// 8. MOTOR (driver DRV8833)
//==============================================================================
// DRV8833 in slow-decay (drive / brake) mode:
//   forward: IN1 = 255 (high), IN2 = 255 - pwm      reverse: IN2 = 255 (high), IN1 = 255 - pwm
//   stop:    IN1 = IN2 = 255 (active brake)
void setMotor(uint8_t in1, uint8_t in2, int speed) { // -255..255
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    ledcWrite(in1, 255);
    ledcWrite(in2, 255 - speed);
  } else if (speed < 0) {
    ledcWrite(in2, 255);
    ledcWrite(in1, 255 + speed); // 255 - |speed|
  } else {
    ledcWrite(in1, 255);
    ledcWrite(in2, 255);
  }
}

// Menggerakkan roda kiri dan kanan dengan daya masing-masing; leftSign/rightSign membalik arah tiap roda.
void driveWheels(int left, int right) {
  setMotor(leftIn1, leftIn2, left * leftSign);
  setMotor(rightIn1, rightIn2, right * rightSign);
}

// Menggerakkan kedua roda dengan daya yang sama.
void driveMotors(int speed) { driveWheels(speed, speed); }

// Menghentikan kedua motor (rem aktif: kedua pin 255) dan mengosongkan nilai log.
void stopMotors() {
  driveMotors(0);
  logL = logR = lastDuty = 0;
}

// Start a reversal immediately in the requested direction and slew increases from the running minimum.
float softDuty(float current, float target, float dt) {
  if (slewRate <= 0.0f || target == 0.0f) return target;
  const float previousMagnitude = current * target > 0.0f ? fabsf(current) : 0.0f;
  const float ceiling = fmaxf(motorMinDuty, previousMagnitude + slewRate * dt);
  return copysignf(fminf(fabsf(target), ceiling), target);
}

// Boleh di-arm? Sudut harus di bawah batas jatuh dan dekat target (dalam 'windowDeg' derajat).
bool canArm(float windowDeg) {
  return fabsf(angle) < restingFallAngleDeg && fabsf(angle - targetAngle) <= windowDeg;
}

//==============================================================================
// 9. PERINTAH BANTU: bantuan, status, log
//==============================================================================
const char *resetName = "?"; // why the chip last restarted (set in setup, shown by '?')

// Mencetak daftar perintah.
void printHelp() {
  out.printf("Last reset: %s | uptime %lu ms\n", resetName, millis());
  out.println("Halaman web (hanya bila USE_WIFI=1): gabung WiFi 'balancebot', buka http://192.168.4.1/");
  out.println("Commands (end with Enter): g = arm | x = stop | z = set target to current angle");
  out.println("p<val> i<val> d<val> t<val> m<val> M<val> D<val> = Kp Ki Kd target minPower maxPower tolerance(deg)");
  out.println("C<deg> = catch boost lean angle (0 = off) | W<val> = catch boost power");
  out.println("O<val> = PID deadband: demand below this gives no motor power at all (stops chatter around upright)");
  out.println("J<pwm> / j<ms> = reversal kick: when the correction flips direction the wheels start at least this strong for this long (J0 = off)");
  out.println("G<pwm/s> soft-start ramp (0 = off) | X<1..3> gentle curve for small errors (1 = linear)");
  out.println("K1 / K0 = Kalman filter on / off (off = complementary filter) | N<val> = Kalman accelerometer noise R (higher = smoother)");
  out.println("Drive (repeat while holding, stops 0.6 s after): F forward | B backward | L left | R right | S stop");
  out.println("E<deg> max drive lean | Q<pwm> max turn | y<val> yaw hold (signed, try small +/-) | v<val> speed damping Kv | P2 = full log");
  out.println("f / b = wheel test forward / backward (wheels lifted)");
  out.println("T = auto-tune Kp and Kd (hold the robot upright first; x cancels)");
  out.println("Z = load balance baseline (while stopped; keeps the target, motor minimum and directions)");
  out.println("c = auto-find the minimum motor power (wheels lifted, press a key when they turn)");
  out.println("P1 / P0 = serial plotter output on / off (numbers only)");
  out.println("a1 / a0 = auto-arm on / off (arms itself when held upright)");
  out.println("u / U = flip left / right wheel direction | r = erase saved settings, use code defaults | ? = help");
  out.println("(settings are saved automatically; saved values override the defaults in the code)");
}

// Mencetak satu baris status: sudut, laju, target, gain, daya min/max, catch boost, arah roda, keadaan.
void printStatus() {
  out.printf("angle %.2f  rate %.1f  target %.2f  Kp %.2f Ki %.3f Kd %.3f tol %.1f min %.0f max %.0f catch %.1f@%.0f  L%+d R%+d  auto %s  %s\n",
             angle, rate, targetAngle, Kp, Ki, Kd, angleTolerance, motorMinDuty, motorMaxDuty, catchAngle, catchPower, leftSign, rightSign,
             autoArm ? "on" : "off",
             tuning ? "TUNING (Kp changes by itself)" : armed ? "ARMED" : tunePending ? "waiting to retune" : "off");
}

// Mencetak semua parameter dalam satu baris (dipakai plotter sebagai catatan untuk laporan).
void printCaptureSettings() {
  out.printf("settings,Kp:%.3f,Ki:%.3f,Kd:%.3f,tol:%.2f,target:%.2f,minPwm:%.0f,maxPwm:%.0f,"
             "catchAngle:%.2f,catchPower:%.0f,slew:%.0f,softPow:%.2f,kick:%.0f,kickMs:%lu,"
             "Kv:%.2f,yawKp:%.2f,driveLean:%.2f,maxTurn:%.0f,leftSign:%d,rightSign:%d,"
             "kalman:%d,kalmanR:%.3f,autoTrim:%d,autoArm:%d\n",
             Kp, Ki, Kd, angleTolerance, targetAngle, motorMinDuty, motorMaxDuty,
             catchAngle, catchPower, slewRate, softPow, kickDuty, kickMs,
             Kv, yawKp, maxLean, maxTurn, leftSign, rightSign, useKalman, kalmanR, autoTrim, autoArm);
}

//==============================================================================
// 10. AUTO-TUNE (Ziegler-Nichols loop tertutup, perintah 'T') DAN KALIBRASI/UJI MOTOR
//==============================================================================
// Balances with Kp only and raises Kp until the robot swings steadily. The swing's
// strength (Ku = the Kp where it happens) and period (Tu) give the gains:
//   Kp = 0.6 * Ku,  Kd = Kp * Tu / 8,  Ki = 0.
float tuneStartKp = 6.0f; // where the next run begins (raised automatically if it fell too early)
float oldKp = 0, oldKi = 0, oldKd = 0;
unsigned long tuneStepMs = 0, tuneSettleUntilMs = 0, tuneCrossMs = 0;
int tuneSide = 0;
float tunePeak = 0;
float tuneHalf[6];
int tuneCount = 0;
int tuneSteady = 0;

// Membatalkan auto-tune dan mengembalikan gain lama.
void abortTune(const char *why) {
  if (!tuning) return;
  tuning = false;
  Kp = oldKp;
  Ki = oldKi;
  Kd = oldKd;
  out.printf("Auto-tune stopped (%s). Previous gains restored.\n", why);
}

// Auto-tune selesai: hitung Kp = 0,6*Ku, Kd = Kp*Tu/8, Ki = 0, lalu simpan.
void finishTune(float ku, float tu) {
  tuning = false;
  Kp = 0.6f * ku;
  Kd = Kp * tu / 8.0f;
  Ki = 0.0f;
  integral = 0;
  saveSettings();
  out.printf("Auto-tune done: Ku %.1f, Tu %.2f s  ->  Kp %.2f, Kd %.3f, Ki 0 (saved).\n", ku, tu, Kp, Kd);
  out.println("Fine-tune from here: swings -> raise d, too slow to react -> raise p.");
}

// Rata-rata durasi setengah ayunan yang tercatat (untuk menghitung periode Tu).
float tuneMeanHalf() {
  float sum = 0;
  for (int i = 0; i < tuneCount; ++i) sum += tuneHalf[i];
  return tuneCount ? sum / tuneCount : 0.0f;
}

// Memulai auto-tune: robot dipegang tegak; Kp dinaikkan bertahap sampai berayun stabil.
void startTune() {
  if (armed || tuning) {
    out.println("Send x first, then hold the robot upright and send T.");
    return;
  }
  if (!canArm(armWindowDeg)) {
    out.println("Hold the robot upright (send z at the balance point) before T.");
    return;
  }
  oldKp = Kp;
  oldKi = Ki;
  oldKd = Kd;
  Kp = tuneStartKp;
  Ki = 0.0f;
  Kd = 0.0f;
  integral = 0;
  tuneCount = 0;
  tuneSide = 0;
  tunePeak = 0;
  tuneCrossMs = 0;
  tuneStepMs = millis();
  tuneSettleUntilMs = millis() + 800;
  tuning = true;
  manualStop = false;
  armed = true;
  out.printf("AUTO-TUNE started at Kp %.1f. Hold the robot loosely; it will swing more and more.\n", Kp);
  out.println("It stops by itself when it finds the swing, or send x to cancel.");
}

// Called every control loop while armed and tuning.
void tuneUpdate() {
  const unsigned long ms = millis();
  const float err = angle - targetAngle;
  tunePeak = fmaxf(tunePeak, fabsf(err));

  int side = tuneSide;
  if (err > 0.4f) side = 1;
  else if (err < -0.4f) side = -1;

  if (side != tuneSide) {
    if (tuneSide != 0 && ms > tuneSettleUntilMs) {
      const float half = (ms - tuneCrossMs) / 1000.0f;
      if (tunePeak >= 1.0f && half >= 0.08f && half <= 1.5f) {
        if (tuneCount == 6) {
          for (int i = 1; i < 6; ++i) tuneHalf[i - 1] = tuneHalf[i];
          --tuneCount;
        }
        tuneHalf[tuneCount++] = half;
      } else {
        tuneCount = 0; // too small or irregular: not a steady swing
      }
    }
    tuneSide = side;
    tuneCrossMs = ms;
    tunePeak = 0;
  }

  if (tuneCount == 6) {
    float lo = tuneHalf[0], hi = tuneHalf[0];
    for (int i = 1; i < 6; ++i) {
      lo = fminf(lo, tuneHalf[i]);
      hi = fmaxf(hi, tuneHalf[i]);
    }
    if (hi / lo < 1.35f) { // six similar half-swings in a row: a steady oscillation
      finishTune(Kp, 2.0f * tuneMeanHalf());
      return;
    }
  }

  if (ms - tuneStepMs > 2500) { // no steady swing yet: more gain
    Kp = fmaxf(Kp + 0.5f, Kp * 1.12f);
    tuneStepMs = ms;
    tuneSettleUntilMs = ms + 700;
    tuneCount = 0;
    if (Kp > 150.0f) {
      armed = false;
      stopMotors();
      abortTune("no steady swing found up to Kp 150; check wheel direction and motor power");
      return;
    }
    out.printf("tune: Kp %.1f\n", Kp);
  }
}

// The robot fell over while tuning.
void tuneFell() {
  if (!tuning) return;
  if (tuneCount >= 3) {
    // It was already swinging with a regular rhythm and then grew: past the limit. Back off a bit.
    out.println("Fell while swinging: using the swing measured so far.");
    finishTune(Kp * 0.85f, 2.0f * tuneMeanHalf());
  } else {
    const float failedKp = Kp;
    tuneStartKp = fmaxf(tuneStartKp, Kp * 1.3f);
    tuning = false;
    Kp = oldKp; // back to your own gains until the next attempt starts
    Ki = oldKi;
    Kd = oldKd;
    tunePending = true;
    tuneSteady = 0;
    out.printf("Tune: fell at Kp %.1f (too low). Hold it upright again and it restarts by itself at Kp %.1f. Send x to cancel.\n",
               failedKp, tuneStartKp);
  }
}

// Ramps both wheels up slowly. Send any key (then Enter, or the web button) as soon as BOTH
// wheels are turning; that power level (plus a small margin) is saved as the minimum motor power.
void runCalibration() {
  armed = false;
  stopMotors();
  out.println("Min-power calibration (wheels lifted!). Power rises slowly.");
  out.println("Send any key + Enter (or press the web button) as soon as BOTH wheels are turning.");
  flushInput();

  for (int duty = 10; duty <= 255; ++duty) {
    driveMotors(duty);
    out.printf("power %d\n", duty);
    for (int i = 0; i < 12; ++i) { // 12 x 10 ms = 120 ms per step
      delay(10);
      if (inputPending()) {
        stopMotors();
        flushInput();
        motorMinDuty = constrain(static_cast<float>(duty) + 8.0f, 0.0f, 200.0f);
        out.printf("Wheels started at %d. Saved min power = %.0f (+8 margin).\n", duty, motorMinDuty);
        out.println("On the floor the robot is heavier: raise it with m<val> if the wheels still hum.");
        saveSettings();
        return;
      }
    }
  }
  stopMotors();
  out.println("Wheels never turned. Check the motor supply, wiring and the DRV8833 nSLEEP pin.");
}

// Membungkus runCalibration() dengan penanda 'calibrating'.
void calibrateMinDuty() {
  calibrating = true;
  runCalibration();
  calibrating = false;
}

// Direction self-test: spins both wheels up, first with positive power and then with negative power, and
// watches the pitch gyro. Spinning the wheels up makes the body twist the opposite way, so with the right
// wiring a POSITIVE power must make the angle go DOWN (that is what lets a forward lean be corrected).
// Hold the robot loosely in the air, wheels free, not armed.
float meanRateDuring(int power, int ms) {
  driveMotors(power);
  float sum = 0.0f;
  int n = 0;
  const unsigned long t0 = millis();
  while (millis() - t0 < static_cast<unsigned long>(ms)) {
    int16_t ax, az, gy;
    if (readImu(ax, az, gy)) {
      sum += gyroSign * (gy - gyroBias) / gyroLsbPerDps;
      ++n;
    }
    delay(3);
  }
  stopMotors();
  return n ? sum / n : 0.0f;
}

void directionTest(int power) {
  out.printf("Direction test at power %d: hold the robot LOOSELY in the air, wheels free. Starting in 2 s...\n", power);
  delay(2000);
  const float rest = meanRateDuring(0, 150);
  const float pos = meanRateDuring(power, 150);
  delay(400);
  const float rest2 = meanRateDuring(0, 150);
  const float neg = meanRateDuring(-power, 150);
  stopMotors();
  const float d1 = pos - rest, d2 = neg - rest2;
  out.printf("rate at rest %.1f / %.1f, positive power %.1f (change %+.1f), negative power %.1f (change %+.1f) deg/s\n",
             rest, rest2, pos, d1, neg, d2);
  if (d1 < -2.0f && d2 > 2.0f) {
    out.println("RESULT: OK - positive power turns the angle down, negative up. The wheel direction is right.");
  } else if (d1 > 2.0f && d2 < -2.0f) {
    out.println("RESULT: REVERSED - positive power turns the angle UP. Flip both wheels (u and U) or change the sign.");
  } else {
    out.println("RESULT: unclear (the body barely moved). Hold it more loosely, or repeat with V200.");
  }
}

// Menjalankan satu perintah teks (huruf pertama = perintah, sisanya = angka). Lihat printHelp().
void handleCommand(const String &line) {
  if (line.length() == 0) return;
  const char c = line[0];
  const float v = line.substring(1).toFloat();
  switch (c) {
    case 'g':
      if (!canArm(armWindowDeg)) {
        out.println("Hold the robot closer to upright (or press z) before arming.");
      } else {
        integral = 0;
        armed = true;
        manualStop = false;
        out.println("ARMED");
      }
      break;
    case 'x':
      armed = false;
      manualStop = true;
      stopMotors();
      abortTune("cancelled");
      tunePending = false;
      needSave = true; // keeps the balance point the robot found
      out.println("Stopped");
      break;
    case 'z': targetAngle = angle; trimBase = angle; needSave = true; break;
    case 'V':
      if (!armed) directionTest(v > 0.0f ? static_cast<int>(constrain(v, 60.0f, 255.0f)) : 180);
      break;
    case 'Z':
      if (armed) {
        out.println("Stop the robot before loading the balance baseline.");
        break;
      }
      manualStop = true;
      tunePending = false;
      // Muat kembali pengaturan terbaik hasil tuning (sama dengan nilai bawaan di kode ini).
      Kp = 20.0f;
      Ki = 0.0f;
      Kd = 0.2f;
      integral = 0.0f;
      angleTolerance = 0.5f;
      pidBand = 25.0f;
      motorMinDuty = MIN_PWM;
      motorMaxDuty = MAX_PWM;
      catchAngle = 6.0f;
      catchPower = 255.0f;
      softPow = 1.0f;
      slewRate = 1500.0f;
      kickDuty = Kv = yawKp = 0.0f;
      autoTrim = false;
      needSave = true;
      out.println("Balance baseline loaded. Hold the robot upright and arm it to test.");
      break;
    case 'p': Kp = v; needSave = true; break;
    case 'i': Ki = v; integral = 0; needSave = true; break;
    case 'd': Kd = v; needSave = true; break;
    case 'm': motorMinDuty = constrain(v, 0.0f, 200.0f); needSave = true; break;
    case 'M': motorMaxDuty = constrain(v, motorMinDuty + 10.0f, 255.0f); needSave = true; break;
    case 'K': useKalman = (v != 0.0f); kalman.angle = angle; kalman.bias = 0.0f; needSave = true; break;
    case 'N': kalmanR = constrain(v, 0.001f, 5.0f); needSave = true; break;
    case 'O': pidBand = constrain(v, 0.0f, 100.0f); needSave = true; break;
    case 'J': kickDuty = constrain(v, 0.0f, 255.0f); needSave = true; break;
    case 'j': kickMs = static_cast<unsigned long>(constrain(v, 0.0f, 300.0f)); needSave = true; break;
    case 'G': slewRate = constrain(v, 0.0f, 5000.0f); needSave = true; break;
    case 'X': softPow = constrain(v, 1.0f, 3.0f); needSave = true; break;
    case 'W': catchPower = constrain(v, 100.0f, 255.0f); needSave = true; break;
    case 'F': driveReq = 1; lastDriveMs = millis(); break;
    case 'B': driveReq = -1; lastDriveMs = millis(); break;
    case 'L': turnReq = -1; lastTurnMs = millis(); break;
    case 'R': turnReq = 1; lastTurnMs = millis(); break;
    case 'S': driveReq = 0; turnReq = 0; break;
    case 'E': maxLean = constrain(v, 0.0f, 3.0f); needSave = true; break;
    case 'Q': maxTurn = constrain(v, 0.0f, 150.0f); needSave = true; break;
    case 'y': yawKp = constrain(v, -5.0f, 5.0f); needSave = true; break;
    case 'v': Kv = constrain(v, -300.0f, 300.0f); needSave = true; break;
    case 't': targetAngle = v; trimBase = v; needSave = true; break;
    case 'D': angleTolerance = constrain(v, 0.0f, 5.0f); needSave = true; break;
    case 'A': autoTrim = (v != 0.0f); trimBase = targetAngle; needSave = true; break;
    case 'C': catchAngle = constrain(v, 0.0f, 25.0f); needSave = true; break;
    case 'c': calibrateMinDuty(); break;
    case 'T': startTune(); break;
    case 'b':
      if (!armed) {
        out.println("Backward wheel test (lift the wheels): both should spin the OTHER way, as strongly as with f.");
        driveMotors(-200);
        delay(300);
        stopMotors();
      }
      break;
    case 'P':
      plotMode = constrain(static_cast<int>(v), 0, 4);
      if (plotMode == 2) printCaptureSettings();
      break;
    case 'a': autoArm = (v != 0.0f); manualStop = false; needSave = true; break;
    case 'u': leftSign = -leftSign; needSave = true; break;
    case 'U': rightSign = -rightSign; needSave = true; break;
    case 'f':
      if (!armed) {
        out.println("Wheel test (lift the wheels): both should spin the way the robot leans forward.");
        driveMotors(200);
        delay(300);
        stopMotors();
      }
      break;
    case 'r':
      // Forget all saved settings and restart: the defaults in this file apply again.
      armed = false;
      stopMotors();
      prefs.clear();
      out.println("Saved settings erased. Restarting with the defaults from the code...");
      delay(300);
      ESP.restart();
      break;
    case '?': printHelp(); break;
    default: break;
  }
  if (needSave) {
    saveSettings();
    needSave = false;
  }
  if (!plotMode) printStatus();
}

// Collects characters into a command line; runs it on Enter.
void feedChar(char ch) {
  if (ch == '\n' || ch == '\r') {
    handleCommand(cmdLine);
    cmdLine = "";
  } else if (ch >= 32 && ch <= 126 && cmdLine.length() < 24) { // ignores telnet control bytes
    cmdLine += ch;
  }
}

#if USE_WIFI
#include "web_page.h"
//==============================================================================
// 12. HALAMAN WEB (opsional, hanya dikompilasi bila USE_WIFI = 1)
//==============================================================================
// Mengirim halaman HTML (isi di web_page.h).
void handleRoot() { web.send_P(200, "text/html", PAGE); }

// Mengirim satu baris status (parameter dan keadaan) diikuti sampel grafik baru: dipolling halaman web.
void handleData() {
  const uint32_t head = ringHead;
  uint32_t from = static_cast<uint32_t>(web.arg("from").toInt());
  if (from > head || head - from > 150) from = head > 150 ? head - 150 : 0;
  String s;
  s.reserve(2400);
  char line[360];
  // Keep the former quiet and hold fields at zero for existing dashboard clients.
  snprintf(line, sizeof line, "%lu,%d,%d,%d,%.2f,%.3f,%.3f,%.0f,%.0f,%.2f,%d,%d,%d,%d,%.2f,0,0,%d,%.1f,%.0f,%.0f,%.1f,%.0f,%.2f,%.0f,%d,%.3f,%.0f,%.2f,%.0f,%lu,%.0f\n",
           static_cast<unsigned long>(head), armed, tuning, autoArm, Kp, Ki, Kd, motorMinDuty, motorMaxDuty,
           targetAngle, leftSign, rightSign, tunePending, calibrating, angleTolerance, autoTrim, catchAngle, motorMinDuty,
           catchPower, maxLean, maxTurn, yawKp, Kv, useKalman, kalmanR, slewRate, softPow, kickDuty, kickMs, pidBand);
  s += line;
  for (uint32_t i = from; i < head; ++i) {
    const Sample &p = ring[i % ringSize];
    snprintf(line, sizeof line, "%d,%d,%d,%d\n", p.angle100, p.target100, p.rate10, p.motor);
    s += line;
  }
  web.send(200, "text/plain", s);
}

// Menerima perintah dari halaman web (/c?c=...) dan memasukkannya ke antrean untuk loop kontrol.
void handleCmd() {
  const String c = web.arg("c");
  if (c.length() == 0 || c.length() >= sizeof(Cmd::text)) {
    web.send(400, "text/plain", "bad");
    return;
  }
  Cmd cmd;
  memset(&cmd, 0, sizeof cmd);
  c.toCharArray(cmd.text, sizeof cmd.text);
  xQueueSend(cmdQueue, &cmd, 0);
  web.send(200, "text/plain", "ok");
}


// Server web berjalan di core lain agar tidak pernah menunda loop keseimbangan 200 Hz.
void webTask(void *) {
  for (;;) {
    web.handleClient();
    vTaskDelay(2);
  }
}
#endif

#if USE_BLE
// Sends the queued text over Bluetooth, on the other core.
void bleTask(void *) {
  static uint8_t chunk[200];
  for (;;) {
    const size_t n = xStreamBufferReceive(bleOut, chunk, sizeof chunk, pdMS_TO_TICKS(20));
    if (n > 0 && bleStream.isConnected()) bleStream.write(chunk, n);
  }
}
#endif

//==============================================================================
// 13. setup(): dijalankan sekali saat robot menyala
//==============================================================================
void setup() {
  // Motors off first, before anything else.
  for (uint8_t pin : motorPins) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  Serial.begin(115200);
  delay(100);

  cmdQueue = xQueueCreate(8, sizeof(Cmd));

  const esp_reset_reason_t why = esp_reset_reason();
  // Did the chip restart by itself (power dip, crash, watchdog) rather than a normal power-on?
  const bool selfRestart = why == ESP_RST_BROWNOUT || why == ESP_RST_PANIC ||
                           why == ESP_RST_INT_WDT || why == ESP_RST_TASK_WDT || why == ESP_RST_WDT;

  resetName = why == ESP_RST_POWERON ? "power-on" : why == ESP_RST_BROWNOUT ? "BROWNOUT (power dip)"
              : why == ESP_RST_PANIC ? "crash" : why == ESP_RST_SW ? "software"
              : (why == ESP_RST_TASK_WDT || why == ESP_RST_INT_WDT || why == ESP_RST_WDT) ? "watchdog" : "other/usb";
  prefs.begin("bal", false);
  loadSettings();

#if USE_BLE
  bleOut = xStreamBufferCreate(4096, 1);
  if (bleStream.begin("balancebot")) {
    xTaskCreatePinnedToCore(bleTask, "ble", 4096, nullptr, 1, nullptr, 0);
  }
#endif
#if USE_WIFI
  WiFi.onEvent([](arduino_event_id_t event, arduino_event_info_t) {
    if (!Serial) return;
    if (event == ARDUINO_EVENT_WIFI_AP_STACONNECTED) Serial.println("[wifi] device joined");
    if (event == ARDUINO_EVENT_WIFI_AP_STADISCONNECTED) Serial.println("[wifi] device left");
  });
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);                     // no radio power-save: steadier link
  WiFi.softAP(apSsid, apPassword, 1, 0, 4); // channel 1, visible, max 4 clients
  tcpServer.begin();
  tcpServer.setNoDelay(true);

  web.on("/", handleRoot);
  web.on("/d", handleData);
  web.on("/c", handleCmd);
  web.begin();
  xTaskCreatePinnedToCore(webTask, "web", 8192, nullptr, 1, nullptr, 0);
#endif

  // Same start-up order as the bench test: I2C first, then PWM.
  Wire.begin(sdaPin, sclPin, I2C_HZ);
  for (uint8_t pin : motorPins) {
    ledcAttach(pin, PWM_FREQ, 8);
  }
  stopMotors(); // active brake until the controller is armed

  // Keep trying until the sensor answers (motors stay off meanwhile).
  int attempt = 0;
  while (!initImu()) {
    ++attempt;
    if (attempt % 10 == 0) {
      out.printf("IMU not answering (attempt %d). Check 3V3, GND, SDA=GPIO8, SCL=GPIO9. Retrying...\n", attempt);
      recoverImu();
    }
    delay(250);
  }
  out.printf("IMU found at 0x%02X\n", imuAddr);

  if (selfRestart && prefs.getBool("biasOk", false)) {
    // Restarted while running: reuse the saved gyro offset so it can resume at once.
    gyroBias = prefs.getFloat("bias", 0.0f);
    gzBias = prefs.getFloat("biasZ", 0.0f);
    out.printf("Self-restart (%s): reusing gyro bias %.1f, no recalibration.\n",
               why == ESP_RST_BROWNOUT ? "BROWNOUT, power dip" : "crash/watchdog", gyroBias);
  } else {
    calibrateGyro();
  }

  int16_t ax, az, gy;
  if (readImu(ax, az, gy)) angle = atan2f(accAxisSign * ax, accAxisSign * az) * radToDeg;
  kalman.angle = angle;

  out.printf("Boot reason: %s (%d)\n",
             why == ESP_RST_POWERON ? "power-on" : why == ESP_RST_BROWNOUT ? "BROWNOUT (power dip!)"
             : why == ESP_RST_PANIC ? "crash" : why == ESP_RST_SW ? "software reset"
             : (why == ESP_RST_TASK_WDT || why == ESP_RST_INT_WDT || why == ESP_RST_WDT) ? "watchdog" : "other",
             static_cast<int>(why));
#if USE_WIFI
  out.printf("WiFi: join '%s' (password '%s'), then open http://%s/ or connect to port %u\n",
             apSsid, apPassword, WiFi.softAPIP().toString().c_str(), tcpPort);
#endif
#if USE_BLE
  out.println("Bluetooth LE: connect to 'balancebot' (Nordic UART service).");
#endif
  printHelp();
  printStatus();
  lastLoopUs = micros();
}

//==============================================================================
// 14. loop(): loop kontrol 200 Hz (baca IMU -> estimasi sudut -> PID -> motor -> telemetri)
//==============================================================================
void loop() {
  // 1) Terima perintah dari USB, Bluetooth, WiFi dan antrean web.
  while (Serial.available()) feedChar(Serial.read());

#if USE_BLE
  while (bleStream.available()) feedChar(bleStream.read());
#endif
#if USE_WIFI
  if (!tcpClient || !tcpClient.connected()) {
    WiFiClient incoming = tcpServer.accept();
    if (incoming) {
      tcpClient = incoming;
      tcpClient.setNoDelay(true);
      out.println("WiFi connected.");
      printHelp();
      printStatus();
    }
  }
  while (tcpClient && tcpClient.connected() && tcpClient.available()) feedChar(tcpClient.read());
#endif

  Cmd queued;
  while (xQueueReceive(cmdQueue, &queued, 0) == pdTRUE) handleCommand(String(queued.text));

  // 2) Jaga periode kontrol 5 ms (200 Hz); dtMaxUs mencatat periode terpanjang untuk diagnosis.
  const unsigned long now = micros();
  if (now - lastLoopUs < loopUs) return;
  const float dt = (now - lastLoopUs) * 1e-6f;
  if (now - lastLoopUs > dtMaxUs) dtMaxUs = now - lastLoopUs;
  lastLoopUs = now;

  // 3) Baca IMU. Beberapa kegagalan beruntun ditoleransi (motor tetap pada perintah terakhir); bila terus gagal, motor mati.
  int16_t ax, az, gy;
  if (!readImu(ax, az, gy)) {
    ++imuFailures;
    // A few dropped reads in a row are tolerated: keep the last motor command.
    if (armed && imuFailures < 20) return;
    // Sensor stopped answering: motors off, restart the bus and keep trying.
    if (armed) out.println("IMU read failed - motors off, retrying.");
    armed = false;
    steadyLoops = 0;
    stopMotors();
    abortTune("IMU read failed");
    if (imuFailures % 20 == 0) recoverImu();
    return;
  }
  imuFailures = 0;

  // 4) Estimasi sudut pitch dan laju sudut: Kalman (bawaan) atau filter komplementer.
  rate = gyroSign * (gy - gyroBias) / gyroLsbPerDps;
  yawRate = (lastGz - gzBias) / gyroLsbPerDps;
  const float accAngle = atan2f(accAxisSign * ax, accAxisSign * az) * radToDeg;
  rawAngle = accAngle;
  if (useKalman) {
    angle = kalman.update(accAngle, rate, dt, kalmanR);
    rate -= kalman.bias; // gyro rate with the estimated drift removed
  } else {
    angle = compAlpha * (angle + rate * dt) + (1.0f - compAlpha) * accAngle;
    kalman.angle = angle; // keeps the Kalman state in step, so switching on is smooth
  }

  const unsigned long nowMs = millis();
  const float tilt = fabsf(angle);
  if (!armed || tilt < restingFallAngleDeg) belowRestingFallAtMs = nowMs;

  // 5) Kontrol keseimbangan, hanya saat armed. Pertama cek apakah robot sudah jatuh.
  if (armed) {
    if (tilt >= fallAngleDeg || nowMs - belowRestingFallAtMs >= restingFallMs) {
      armed = false;
      steadyLoops = 0;
      fellAtMs = nowMs;
      stopMotors();
      if (tuning) {
        out.println("Fell over - motors off.");
      } else {
        out.println(autoArm ? "Fell over - motors off. Will re-arm when held upright."
                            : "Fell over - motors off. Press g to arm again.");
      }
      tuneFell();     // prints its own line after the fall message
      saveSettings(); // keeps the balance point the robot found
    } else {
      if (tuning) {
        tuneUpdate();
        if (!armed) return;
      }
      // Remote driving: a forward request leans the setpoint forward (slowly), so the balance loop
      // itself accelerates the robot. Requests expire if they are not repeated.
      if (nowMs - lastDriveMs > driveTimeoutMs) driveReq = 0;
      if (nowMs - lastTurnMs > driveTimeoutMs) turnReq = 0;
      const float leanGoal = tuning ? 0.0f : driveReq * maxLean;
      const float leanStep = (fabsf(leanGoal) > fabsf(leanOffset) ? leanStartSlew : leanStopSlew) * dt;
      leanOffset += constrain(leanGoal - leanOffset, -leanStep, leanStep);
      const float error = angle - (targetAngle + leanOffset); // leaning forward -> drive wheels forward
      // PID: galat dikurangi pita toleransi; suku D memakai laju giroskop langsung (bukan turunan sudut).
      // Tolerance band: errors inside it count as zero, and bigger ones are measured from its edge,
      // so there is no jump. Gyro noise below rateDeadband is ignored too. (Plain response while tuning.)
      const float tol = tuning ? 0.0f : angleTolerance;
      const float errEff = fabsf(error) <= tol ? 0.0f : error - copysignf(tol, error);
      const float rateEff = fabsf(rate) <= rateDeadband ? 0.0f : rate - copysignf(rateDeadband, rate);

      integral += Ki * errEff * dt;
      integral = constrain(integral, -integralLimit, integralLimit);

      const float dTerm = constrain(Kd * rateEff, -derivLimit, derivLimit);
      const float vTerm = tuning ? 0.0f : constrain(Kv * vhat, -VTERM_MAX, VTERM_MAX);
      float pidOut = Kp * errEff + integral + dTerm + vTerm;
      logP = Kp * errEff; logI = integral; logD = dTerm; logV = vTerm;
      pidOut = constrain(pidOut, -255.0f, 255.0f);

      if (!tuning && autoTrim && driveReq == 0) {
        // Auto-trim the balance point. If the wheels keep pushing backward on average, the robot is
        // creeping backward, so the target must move FORWARD (lean more) - and vice versa.
        trimAvg += (pidOut - trimAvg) * dt / 1.0f; // ~1 s average
        targetAngle -= trimRateDegPerSec * (trimAvg / 255.0f) * dt;
        targetAngle = constrain(targetAngle, trimBase - TRIM_MAX, trimBase + TRIM_MAX);
      }

      // Map nonzero PID demand onto the configured motor power range.
      float requestedDuty = 0.0f;
      const float a = fabsf(pidOut);
      if (a >= pidBand && a > 0.0f) {
        const float mag = motorMinDuty + powf((a - pidBand) / (255.0f - pidBand), softPow) * (motorMaxDuty - motorMinDuty);
        requestedDuty = copysignf(mag, pidOut);
      }
      softBase = tuning ? requestedDuty : softDuty(softBase, requestedDuty, dt);
      float baseDuty = softBase;

      // Blend in extra catch power only when the PID is also asking to drive into the lean.
      // Fade it out as the robot swings back toward its target.
      if (!tuning && catchAngle > 0.0f && fabsf(error) > catchAngle && error * pidOut > 0.0f) {
        const float leanScale = fminf((fabsf(error) - catchAngle) / catchAngle, 1.0f);
        const float returnRate = error > 0.0f ? -rate : rate;
        const float rateScale = 1.0f - constrain(returnRate / catchRecoverRate, 0.0f, 1.0f);
        const float reserve = fmaxf(catchPower, motorMaxDuty) - fabsf(baseDuty);
        baseDuty += copysignf(leanScale * rateScale * reserve, pidOut);
      }
      // The optional reversal kick acts in the new correction direction, within the normal power cap.
      const int sgn = pidOut > 5.0f ? 1 : pidOut < -5.0f ? -1 : 0;
      if (sgn != 0) {
        if (lastSgn != 0 && sgn != lastSgn && !tuning && kickDuty > 0.0f) {
          kickStartedMs = nowMs;
        }
        lastSgn = sgn;
      }
      if (!tuning && sgn != 0 && kickStartedMs != 0 && nowMs - kickStartedMs < kickMs) {
        const float kick = fminf(kickDuty, motorMaxDuty);
        baseDuty = copysignf(fmaxf(fabsf(baseDuty), kick), pidOut);
        softBase = baseDuty;
      }
      const int duty = static_cast<int>(baseDuty);

      // Wheel speed estimate (no encoders): a first-order lag of the drive above the dead zone.
      const float dz = motorMinDuty;
      const float ueff = fabsf(duty) > dz ? copysignf((fabsf(duty) - dz) / (255.0f - dz), static_cast<float>(duty)) : 0.0f;
      vhat += (ueff - vhat) * dt / wheelTc;

      // Turning (and straight-line yaw hold): a PWM difference between the wheels. Balance has priority:
      // the difference is limited so that neither wheel is pushed past full power.
      const float turnGoal = tuning ? 0.0f : turnReq * maxTurn;
      turnCmd += constrain(turnGoal - turnCmd, -turnSlew * dt, turnSlew * dt);
      float turn = turnCmd;
      if (!tuning && turnReq == 0) {
        // Yaw hold may only trim the two wheels apart, never reverse one: limited to the balance demand.
        float hold = constrain(yawKp * yawRate, -0.5f * maxTurn, 0.5f * maxTurn);
        hold = constrain(hold, -fabsf(static_cast<float>(duty)), fabsf(static_cast<float>(duty)));
        turn += hold;
      }
      const float room = 255.0f - fabsf(static_cast<float>(duty));
      turn = constrain(turn, -room, room);
      const int dutyL = constrain(duty - static_cast<int>(turn), -255, 255);
      const int dutyR = constrain(duty + static_cast<int>(turn), -255, 255);
      logL = dutyL; logR = dutyR;
      driveWheels(dutyL, dutyR);
      lastDuty = duty;
    }
  } else {
    // 6) Tidak armed: reset keadaan, lalu auto-arm bila robot dipegang tegak dan diam 0,3 detik.
    lastDuty = 0;
    trimAvg = 0.0f;
    leanOffset = turnCmd = vhat = 0.0f;
    softBase = 0.0f;
    lastSgn = 0;
    kickStartedMs = 0;
    driveReq = turnReq = 0;
    logP = logI = logD = logV = 0.0f;
    logL = logR = 0;

    // Auto-tune restart after an early fall: held upright and still for 0.3 s.
    if (tunePending) {
      if (millis() - fellAtMs > fallCooldownMs && canArm(autoArmWindowDeg) &&
          fabsf(rate) < autoArmMaxRate) {
        if (++tuneSteady >= autoArmSteadyLoops) {
          tuneSteady = 0;
          tunePending = false;
          startTune();
        }
      } else {
        tuneSteady = 0;
      }
    }
    // Auto re-arm: held upright and still for 0.3 s, and not just after a fall.
    if (autoArm && !manualStop && millis() - fellAtMs > fallCooldownMs &&
        canArm(autoArmWindowDeg) && fabsf(rate) < autoArmMaxRate) {
      if (++steadyLoops >= autoArmSteadyLoops) {
        steadyLoops = 0;
        integral = 0;
        armed = true;
        out.println("AUTO-ARMED");
      }
    } else {
      steadyLoops = 0;
    }
  }

  // 7) Telemetri. (a) Sampel grafik untuk halaman web, 50 kali per detik (hanya bila USE_WIFI).
#if USE_WIFI
  if (millis() - lastSampleMs >= 20) {
    lastSampleMs = millis();
    Sample &s = ring[ringHead % ringSize];
    s.angle100 = static_cast<int16_t>(constrain(angle * 100.0f, -32000.0f, 32000.0f));
    s.target100 = static_cast<int16_t>(constrain(targetAngle * 100.0f, -32000.0f, 32000.0f));
    s.rate10 = static_cast<int16_t>(constrain(rate * 10.0f, -32000.0f, 32000.0f));
    s.motor = static_cast<int16_t>(lastDuty);
    ringHead = ringHead + 1;
  }
#endif

  // (b) Log teks untuk plotter: P1/P2/P3/P4 (lihat perintah 'P'); bila mati, status singkat tiap 0,5-1 detik.
  if (plotMode > 0) {
    if (millis() - lastPlotMs >= 20) { // 50 points per second
      lastPlotMs = millis();
      if (plotMode == 4) {
        // Compact log for Bluetooth: ms, angle, setpoint, rate, motor, armed (about 30 bytes)
        out.printf("T,%lu,%.2f,%.2f,%.1f,%d,%d\n", millis(), angle, targetAngle + leanOffset, rate, lastDuty, armed ? 1 : 0);
      } else if (plotMode == 3) {
        // Raw IMU axes in g and deg/s (to work out how the sensor is mounted)
        out.printf("ax:%.3f,ay:%.3f,az:%.3f,gx:%.1f,gy:%.1f,gz:%.1f\n", lastAx / 16384.0f, lastAy / 16384.0f,
                   lastAz / 16384.0f, (lastGx - 0) / gyroLsbPerDps, (lastGy - gyroBias) / gyroLsbPerDps,
                   (lastGz - gzBias) / gyroLsbPerDps);
      } else if (plotMode == 1) {
        out.printf("angle:%.2f,raw:%.2f,target:%.2f,rate:%.1f,motor:%d\n", angle, rawAngle, targetAngle, rate, lastDuty);
      } else {
        out.printf("angle:%.2f,raw:%.2f,target:%.2f,set:%.2f,rate:%.1f,yaw:%.1f,P:%.0f,I:%.0f,D:%.0f,V:%.0f,vhat:%.2f,"
                   "pwmL:%d,pwmR:%d,dtMax:%lu,armed:%d,ms:%lu\n",
                   angle, rawAngle, targetAngle, targetAngle + leanOffset, rate, yawRate, logP, logI, logD, logV, vhat,
                   logL, logR, dtMaxUs, armed ? 1 : 0, nowMs);
        dtMaxUs = 0;
      }
    }
  } else if (millis() - lastPrintMs > (armed ? 500 : 1000)) {
    lastPrintMs = millis();
    printStatus();
  }
}
