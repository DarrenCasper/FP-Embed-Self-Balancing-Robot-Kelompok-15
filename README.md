# Laporan Self-Balancing Robot 

## Identitas Kelompok
Kelompok: 15
| No | Nama lengkap | NRP |
| --- | --- | --- |
| 1 | Darren Dexter Thio | 5024241006 |
| 2 | Muhammad Pasha Ramadhan | 5024241024 |
| 3 | Sarah Shafira Maulida | 5024241035 |

## 1. Latar Belakang dan Tujuan

Robot dua roda yang bobotnya bertumpu di atas sumbu roda adalah sistem **inverted pendulum**: tidak stabil secara alami, dan simpangan sudut sekecil apa pun akan membesar karena gravitasi. Pada model linear sudut kecil:

$$\ddot{\theta} \approx \frac{g}{l}\,\theta - \frac{\ddot{x}}{l}$$

dengan g = gravitasi, l = jarak pusat massa ke sumbu roda, θ = sudut kemiringan, x = posisi roda. Suku g/l positif sehingga sistem punya kutub tak stabil. Robot hanya bisa tegak bila roda dipercepat ke arah jatuhnya badan, dikerjakan oleh pengendali umpan balik yang membaca sudut dari IMU.

**Tujuan:**

- Membangun robot penyeimbang dua roda dengan ESP32-S3, MPU6050, dan DRV8833.
- Mendapatkan estimasi sudut stabil dari akselerometer dan giroskop.
- Menyetel PID sampai robot tegak dan bergerak maju tanpa jatuh.

| Target performa | Nilai |
| --- | --- |
| Jarak tempuh maju tanpa jatuh | 8 cm |
| Kecepatan berjalan maju | 5 m/s |
| Durasi seimbang di tempat | 10 detik |

## 2. Spesifikasi Hardware dan BOM

| Komponen | Spesifikasi | Jumlah | Harga satuan (Rp) | Subtotal (Rp) |
| --- | --- | --- | --- | --- |
| Mikrokontroler | ESP32-S3 | 1 | 103.000 | 103.000 |
| Sensor IMU | MPU6050 (6 sumbu, I²C, alamat 0x68) | 1 | 30.000 | 30.000 |
| Motor driver | DRV8833 dual H-bridge | 1 | 17.000 | 17.000 |
| Motor DC + Roda | 5V | 2 | 18.000 | 36.000 |
| Regulator | L7805 (5 V, linear) | 1 | 3.500 | 3.500 |
| Placeholder Baterai | DC 5V | 2 | 8.000 | 16.000 |
| Material cassis | PLA | 5 | 8.720 | 43.600 |
| Lain-lain | Kabel, header, saklar, baut, kapasitor | 1 set | 20.000 | 20.000 |
| **Total biaya riil** | | | | **269.100** |

## 3. Arsitektur Sistem dan Wiring

### 3.1 Blok Diagram

![Blok diagram sistem kontrol robot self-balancing](assets/diagram/blok_diagram_sistem.png)

*Gambar 3.1. Blok diagram sistem kontrol (sumber: `assets/diagram/blok_diagram_sistem.svg`).* Target sudut dikurangi sudut terukur menghasilkan galat `e`; kontroler PID mengubahnya menjadi perintah `u`, lalu dipetakan menjadi PWM dan dikirim lewat driver DRV8833 ke dua motor. Gerakan roda mengubah kemiringan badan robot, dibaca oleh IMU MPU6050, dan filter Kalman mengubah data mentahnya menjadi sudut θ (umpan balik) dan laju sudut ω (untuk suku D).

### 3.2 Wiring

![Diagram koneksi ESP32-S3, MPU6050, DRV8833, motor, dan baterai](assets/skematik/diagram_koneksi.png)

*Gambar 3.2. Diagram koneksi (sumber: `assets/skematik/diagram_koneksi.svg`).* Ini diagram koneksi yang disusun dari pin pada kode, bukan skematik EDA.

**Pinout ESP32-S3**

| Pin ESP32-S3 | Terhubung ke | Fungsi |
| --- | --- | --- |
| GPIO 4 | DRV8833 IN1 / AIN1 | PWM motor kiri, arah 1 |
| GPIO 5 | DRV8833 IN2 / AIN2 | PWM motor kiri, arah 2 |
| GPIO 6 | DRV8833 IN3 / BIN1 | PWM motor kanan, arah 1 |
| GPIO 7 | DRV8833 IN4 / BIN2 | PWM motor kanan, arah 2 |
| GPIO 8 | MPU6050 SDA | Data I²C |
| GPIO 9 | MPU6050 SCL | Clock I²C |
| 3V3 | MPU6050 VCC | Catu sensor 3,3 V |
| GND | Ground bersama (L7805, DRV8833, MPU6050) | Referensi 0 V |
| 5V | Dikosongkan saat uji lewat USB | Tidak dipakai saat USB |

**Jalur daya dan koneksi lain**

| Dari | Ke |
| --- | --- |
| Baterai + dan − | L7805 VIN dan GND |
| Baterai + | DRV8833 VCC / VM / VIN (daya motor langsung dari baterai) |
| L7805 OUT (5 V) | Pin 5V ESP32-S3 |
| Baterai − / L7805 GND | DRV8833 GND, ESP32-S3 GND, MPU6050 GND (ground bersama) |
| DRV8833 OUT1 dan OUT2 | Dua kabel motor kiri |
| DRV8833 OUT3 dan OUT4 | Dua kabel motor kanan |
| DRV8833 EEP / SLP | HIGH |
| MPU6050 AD0 | Ground, alamat I²C 0x68 |

### 3.3 Manajemen Daya

Baterai masuk ke L7805 yang menghasilkan rel 5 V untuk DRV8833 (daya motor). Sensor memakai rel 3,3 V dari regulator onboard ESP32-S3 lewat pin 3V3, jadi MPU6050 tidak tersambung langsung ke rel motor. Semua modul berbagi ground. L7805 butuh tegangan masuk minimal sekitar 7 V dan dibatasi arus sekitar 1 A. Kapasitor di sekitar regulator: 330μ.

## 4. Implementasi Metode (Inti Teknis)

### 4.1 Akuisisi Data dan Filtering

**Akuisisi.** MPU6050 dibaca lewat I²C (SDA GPIO 8, SCL GPIO 9, alamat 0x68, clock 50 kHz). Rentang yang dipakai: akselerometer ±2 g (16384 LSB/g) dan giroskop ±250 °/s (131 LSB per °/s), dengan low-pass digital internal ±44 Hz. Setiap siklus kontrol membaca 14 byte sekaligus (akselerometer, suhu, giroskop). **Periode sampling 5 ms (200 Hz)**; periode terukur pada robot: median 5029 µs. Bila satu pembacaan gagal, motor tetap pada perintah terakhir; baru setelah 20 kegagalan beruntun (sekitar 100 ms) motor dimatikan dan bus I²C dipulihkan.

**Dua sumber sudut dan masalahnya**

| Sumber | Kelebihan | Kelemahan |
| --- | --- | --- |
| Akselerometer, `atan2` dari sumbu X dan Z | Tidak drift, sudut absolut | Sangat berisik saat motor bergetar; terganggu percepatan linear saat roda mendorong keras |
| Giroskop, integral laju sudut | Halus dan responsif | Bias (offset) ikut terintegrasi dan menyebabkan drift |

IMU pada robot ini terpasang dengan sumbu X dan Z terbalik (Z menunjuk ke bawah), sehingga sudut dihitung `θ_acc = atan2(−ax, −az)` dan laju pitch `ω = −(gy − bias)/131`. Sudut positif berarti robot condong ke depan.

**Kalibrasi bias giroskop.** Saat robot dinyalakan dalam keadaan diam, 400 pembacaan dirata-rata (sekitar 1,2 detik) menjadi bias giroskop, lalu dikurangkan dari setiap pembacaan berikutnya.

**Filter Kalman (bawaan).** Dua keadaan: sudut θ dan bias giroskop b. Prediksi memakai giroskop, koreksi memakai akselerometer, dan bias terus diperkirakan sehingga drift yang tersisa ikut dikoreksi.

$$\hat{\theta}_{k|k-1} = \hat{\theta}_{k-1} + \Delta t\,(\omega_k - \hat{b}_{k-1}), \qquad \hat{\theta}_k = \hat{\theta}_{k|k-1} + K_\theta\,(\theta_{acc} - \hat{\theta}_{k|k-1}), \qquad \hat{b}_k = \hat{b}_{k-1} + K_b\,(\theta_{acc} - \hat{\theta}_{k|k-1})$$

Gain `K` dihitung dari kovarians (matriks 2×2) tiap siklus. Parameter: derau proses sudut Q_angle = 0,001, derau proses bias Q_bias = 0,003, dan derau pengukuran akselerometer **R = 0,03**. R yang lebih besar membuat sudut lebih mengikuti giroskop (lebih halus, tetapi koreksi lebih lambat).

```cpp
float accAngle = atan2f(accAxisSign * ax, accAxisSign * az) * radToDeg;   // sudut dari akselerometer
rate  = gyroSign * (gy - gyroBias) / gyroLsbPerDps;                       // laju sudut dari giroskop
angle = kalman.update(accAngle, rate, dt, kalmanR);                       // fusi: prediksi giro + koreksi akselerometer
rate -= kalman.bias;                                                      // laju sudut dengan drift terkoreksi
```

**Filter komplementer (alternatif, `K0`).** Sebagai pembanding tersedia filter komplementer dengan α = 0,99 pada Δt = 5 ms (konstanta waktu τ = αΔt/(1−α) ≈ 0,5 s):

$$\theta_k = \alpha\,(\theta_{k-1} + \omega\,\Delta t) + (1-\alpha)\,\theta_{acc}$$

**Pengamatan pada robot.** Saat robot dipegang tangan, derau sudut antar-sampel (selisih dua sampel berurutan) dari akselerometer mentah sekitar 10°, sedangkan setelah difilter sekitar 0,3° (Kalman) dan 0,6° (komplementer). Perbandingan ini memakai gerakan tangan yang berbeda di tiap rekaman, jadi hanya indikatif, bukan pengukuran terkontrol. Laju sudut giroskop konsisten dengan perubahan sudut hasil filter (korelasi 0,97), yang menunjukkan tanda dan skala giroskop benar. Keterbatasan yang diketahui: saat roda mendorong dengan daya besar, akselerometer ikut membaca percepatan linear sebagai kemiringan, sehingga sudut hasil filter bisa meleset sesaat.

### 4.2 Sistem Kontrol

**Algoritma: PID pada sudut.** Galat `e = θ − θ_set` bernilai positif saat robot condong ke depan, dan keluaran positif menggerakkan roda maju ke arah kemiringan (roda harus bergerak ke arah jatuhnya badan). Suku D memakai laju sudut dari giroskop langsung, bukan turunan numerik sudut, agar tidak memperbesar derau.

$$u = K_p\,e + K_i\int e\,dt + K_d\,\omega, \qquad e = \theta - \theta_{set}$$

Pelengkap di sekitar PID:

- **Pita toleransi ±0,5°** di sekitar setpoint: galat di dalam pita dianggap nol, dan galat di luar diukur dari tepinya sehingga tidak ada lompatan.
- Laju sudut di bawah 3 °/s dianggap derau; suku D dibatasi ±120; suku integral dibatasi ±60 (anti-windup).
- **Deadband PID = 25**: bila |u| < 25, motor tidak diberi daya sama sekali. Ini menghilangkan getaran cepat di sekitar posisi tegak yang muncul saat sinyal kecil langsung dipetakan ke PWM minimum.

**Pemetaan ke PWM motor.** Motor TT memiliki gesekan statis besar (PWM awal berputar terukur sekitar 77 untuk roda kiri dan 120 untuk roda kanan), sehingga satu PWM minimum bersama dipakai untuk kedua roda:

$$PWM = PWM_{min} + \left(\frac{|u| - 25}{255 - 25}\right)^{p}(PWM_{max} - PWM_{min}), \qquad |u| \ge 25,\; p = 1$$

Daya naik paling cepat 1500 PWM/s (*soft-start*) agar tidak melonjak. **Catch boost:** bila kemiringan melewati 6°, daya ditambah hingga penuh (255) pada kemiringan 12°, kecuali robot sudah berayun kembali lebih cepat dari 40 °/s. Arah ditentukan dengan menukar PWM antara pin IN1/IN2 (kiri) dan IN3/IN4 (kanan) pada mode *slow-decay* DRV8833, PWM 20 kHz 8 bit. Motor dimatikan bila sudut melewati 75°.

**Proses tuning.**

1. **Verifikasi arah roda** dengan giroskop (perintah `V`): daya positif harus menurunkan sudut. Hasilnya benar pada tiga percobaan.
2. **Cari PWM minimum** tiap roda (roda diangkat), lalu pilih satu nilai bersama (100).
3. **Setpoint**: robot dipegang di titik seimbang lalu `z` menjadikan sudut itu target.
4. **Kp dan Kd** disetel bertahap, mulai dari Kp = 10, Kd = 1. Hasil awal: motor berbalik arah ±100 PWM sekitar 8 kali per detik (getaran cepat). Penyebabnya pemetaan yang melompat langsung ke PWM minimum; diperbaiki dengan *deadband PID* dan Kd diturunkan.
5. **Percobaan variasi** (tiap baris: waktu robot berdiri bebas setelah dilepas, dua percobaan):

| Konfigurasi | Waktu berdiri bebas |
| --- | --- |
| Kp 20, Kd 0,2, deadband 25, catch 6° | 9,5 s; 12 s |
| Kp 20, Kd 0,3, deadband 30 | 4,4 s; 8,0 s |
| catch boost mulai 3° | 8,6 s; 6,6 s |
| PWM maks 220 | 11,0 s; 2,5 s |
| derau Kalman R = 1 | 5,9 s; 9,2 s |
| suku kecepatan Kv = +60 | 1,6–2,3 s (memburuk) |
| suku kecepatan Kv = −30 | 1,1–2,3 s; satu percobaan 8,2 s (memburuk) |

Selisih antar-konfigurasi masih sebanding dengan sebaran antar-percobaan (hanya dua percobaan tiap baris), sehingga tidak ada konfigurasi yang terbukti jelas lebih baik; konfigurasi pertama dipilih sebagai nilai akhir. Robot jatuh setelah mulai condong 4–5° ke satu arah dan tidak pulih meski roda sudah 170–255 PWM. Metode auto-tune Ziegler–Nichols tersedia (perintah `T`), tetapi nilai akhir diperoleh dari penyetelan manual di atas.

**Parameter akhir**

| Parameter | Nilai akhir |
| --- | --- |
| Kp | 20 |
| Ki | 0 |
| Kd | 0,2 (laju sudut giroskop) |
| Setpoint sudut seimbang | [isi]° (ukur ulang dengan `z`; nilai teramati pada percobaan −8,5° sampai −14,2°, contoh terakhir −12,8°, tergantung pose saat dipegang dan pemasangan IMU) |
| Pergeseran setpoint untuk maju | 1,5° (nilai bawaan; belum diuji di lantai) |
| Toleransi sudut | 0,5° |
| Deadband PID | 25 |
| Filter | Kalman, Q_angle 0,001, Q_bias 0,003, R 0,03 (komplementer α = 0,99 sebagai alternatif) |
| PWM minimum / maksimum | 100 / 160 |
| Catch boost | mulai 6°, daya 255 |
| Soft-start | 1500 PWM/s |
| Frekuensi dan resolusi PWM | 20 kHz, 8 bit |
| Frekuensi loop kontrol | 200 Hz |

## 5. Analisis Kendala dan Evaluasi

- Keterbatasan Pengalaman
   
   Solusi: Memperdalam pemahaman melalui studi literatur, referensi proyek serupa, serta melakukan konsultasi dan evaluasi secara berkala.

- Proses Tuning Belum Optimal

   Solusi: Melakukan tuning parameter secara bertahap melalui pengujian berulang hingga diperoleh respons sistem yang stabil dan optimal.

- Struktur Mekanik Robot

   Solusi: Melakukan evaluasi terhadap desain rangka, distribusi massa, dan posisi komponen agar struktur robot lebih kokoh dan seimbang.

- Ketidaksesuaian Standar Perakitan Rangkaian

   Solusi: Memperbaiki tata letak dan koneksi komponen berdasarkan datasheet serta diagram rangkaian, kemudian melakukan pemeriksaan dan pengujian sebelum sistem dioperasikan.

## 6. Kesimpulan dan Video Demonstrasi

- Robot berbasis ESP32-S3, MPU6050, dan DRV8833 berhasil menjaga keseimbangan dengan complementary filter dan PID. [sesuaikan dengan hasil]
- Parameter akhir: Kp = [isi], Ki = [isi], Kd = [isi], setpoint = [isi]°.
- Kendala utama: [isi], diatasi dengan [isi].

**Video demonstrasi:** https://drive.google.com/drive/folders/1Kdnc7Cs6BltRcfSUN1RL3Y3paeoLm6MK