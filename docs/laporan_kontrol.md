# Sistem Kontrol dan Hasil Pengujian — Robot Self-Balancing

> Draf. Bagian bertanda **[ISI]** harus diisi dari hasil pengukuran sendiri; angka tidak boleh dikarang.

## 1. Sistem Kontrol

### 1.1 Perangkat
ESP32-S3, IMU MPU6050 (I2C, akselerometer ±2 g, giroskop ±250 °/s, low-pass internal ±44 Hz), driver motor DRV8833, dua motor DC TT gearbox tanpa encoder. Satu-satunya sensor adalah IMU, sehingga yang dikendalikan hanya **sudut kemiringan (pitch)**, bukan posisi atau kecepatan roda.

### 1.2 Estimasi sudut (filter komplementer)
Sudut dari akselerometer, `θ_acc = atan2(AX, AZ)`, tidak drift tetapi berisik saat robot bergetar atau berakselerasi. Sudut dari integrasi giroskop halus tetapi drift. Keduanya digabung pada 200 Hz (dt = 5 ms):

`θ = α · (θ + ω · dt) + (1 − α) · θ_acc`, dengan α = 0,99

Konstanta waktu filter τ = α·dt/(1−α) ≈ 0,5 s: untuk getaran cepat, giroskop dipercaya; untuk drift jangka panjang, akselerometer yang mengoreksi. Bias giroskop dikalibrasi saat robot diam ketika dinyalakan.

### 1.3 Algoritma kendali: PID pada sudut
Galat `e = θ − θ_setpoint` (positif = miring ke depan, roda harus maju ke arah kemiringan agar robot tertopang).

`u = Kp · e + Ki · ∫e dt + Kd · ω`

- Suku turunan memakai **laju sudut ω langsung dari giroskop**, bukan turunan numerik sudut, agar tidak memperbesar derau. Laju di bawah 3 °/s dianggap derau, dan suku ini dibatasi ±120.
- Suku integral dibatasi ±60 (anti-windup). Ki dibiarkan 0 bila setpoint sudah tepat.
- Pita toleransi ±D° di sekitar setpoint: galat di dalam pita dianggap nol dan galat di luar pita diukur dari tepi pita, sehingga tidak ada lompatan keluaran.
- Keluaran dibatasi ±255, lalu dipetakan ke PWM tiap roda.

### 1.4 Kompensasi motor
- **Daerah mati (stiction)**: satu PWM minimum untuk kedua motor (hasil kalibrasi/uji). Keluaran PID dipetakan ke `PWM_min … PWM_max`, jadi permintaan sekecil apa pun sudah menggerakkan roda. Satu nilai bersama dipilih karena lebih stabil daripada mengatur tiap roda sendiri.
- **DRV8833 slow-decay**, PWM 20 kHz 8 bit (maju: IN1 = 255, IN2 = 255 − pwm; mundur kebalikannya; berhenti: keduanya 255).
- **Catch boost** bertambah secara bertahap sejak galat mencapai ambang `C`. Daya tambahan mengikuti arah koreksi PID dan berkurang saat robot berayun kembali.
- **Pengaman** mengerem motor pada kemiringan 75°, setelah kemiringan minimal 50° selama 0,5 detik, atau setelah kegagalan pembacaan IMU berturut-turut.

### 1.4b Kendali jarak jauh (lintasan lurus / sinusoidal)
- Perintah `F`, `B`, `L`, `R`, `S` (tombol di halaman web atau tombol panah). Perintah harus diulang tiap ≤ 0,6 s; bila berhenti dikirim, robot kembali berdiri sendiri (fail-safe).
- Maju/mundur dengan **memiringkan setpoint** (maks. `E` derajat, naik 6 °/s, turun 14 °/s), sehingga loop keseimbangan sendiri yang mempercepat robot. Tidak ada perintah PWM langsung ke roda.
- Belok dengan selisih PWM kedua roda (maks. `Q`, naik 350 PWM/s), dibatasi agar keseimbangan tetap prioritas (tidak melewati 255).
- Jalan lurus: peredam laju yaw dari giroskop sumbu Z (`y`, tanda tergantung pemasangan IMU).
- Auto-trim setpoint dibatasi ±0,5° dari setpoint yang diset, dan reset saat setpoint diubah.
- Penaksir kecepatan roda tanpa encoder (model orde-1 dari perintah PWM di atas daerah mati) → suku redaman kecepatan `Kv` (eksperimental, default 0 = mati).

### 1.5 Proses tuning
1. Uji arah roda (`f`, `b`): roda harus berputar ke arah kemiringan; arah dibalik per roda bila salah.
2. Uji daya awal (`c`, roda diangkat) → PWM minimum bersama **[ISI: nilai akhir]**.
3. Setpoint: robot ditahan pada titik seimbang lalu `z` (target = sudut sekarang), dipakai sebagai setpoint tetap.
4. Auto-tune Ziegler–Nichols closed-loop (`T`): Kp dinaikkan sampai robot berayun stabil → Ku dan periode Tu; `Kp = 0,6·Ku`, `Kd = Kp·Tu/8`, `Ki = 0`.
5. Penyempurnaan manual dengan slider pada halaman web: Kp dinaikkan sampai reaksi cukup cepat, Kd dinaikkan sampai ayunan teredam (grafik menampilkan puncak ayunan dan vonis teredam/tidak), tidak ada getaran frekuensi tinggi.

Perintah `Z` atau tombol **Load balance baseline** memuat Kp = 54,5, Ki = 0, Kd = 1,2 dan toleransi 0,3°. Profil memakai batas PWM 155 dengan minimum dan arah motor hasil kalibrasi. Jika minimum yang tersimpan di atas 145, batasnya disetel 10 tingkat di atas minimum. Profil memakai setpoint yang tersimpan dan menonaktifkan kick, yaw hold, estimasi redaman kecepatan, auto-trim, serta pembatas kenaikan PWM untuk uji keseimbangan awal.

### 1.6 Parameter akhir (nilai bawaan di `src/main.cpp`; setpoint diukur per robot)

| Parameter | Nilai |
|---|---|
| Kp | 20 |
| Ki | 0 |
| Kd | 0,2 (memakai laju sudut giroskop) |
| Setpoint sudut | **[ISI]°** — titik seimbang robot ini (perintah `z` saat robot dipegang di titik seimbang) |
| Toleransi sudut | 0,5° |
| Deadband PID (`O`) | 25 (keluaran PID < 25 → motor mati) |
| PWM min / maks | 100 / 160 |
| Catch boost (sudut / daya) | 6° / 255 |
| Soft-start | 1500 PWM/s |
| Filter | Kalman (R = 0,03), loop 200 Hz |
| Speed term Kv, reversal kick, yaw hold | nonaktif (diuji, tidak membantu) |

## 2. Hasil Pengujian dan Data Eksperimen

### 2.1 Grafik Serial Plotter (sudut raw vs filtered, respon osilasi)
Firmware mengirim `angle` (filtered), `raw` (akselerometer), `target`, `rate`, `motor`. Rekam dan buat grafiknya:

```
python3 tools/plotter.py 20 --arm                              # berdiri diam
python3 tools/plotter.py 20 --arm --drive F:4,S:3,B:4,S:3      # maju 4 s, diam, mundur 4 s
```

Hasil disimpan di `tools/out/`. Setiap pengujian menghasilkan grafik `plot_*.svg`, sampel `data_*.csv` dan pengaturan awal `settings_*.json`. Firmware dengan log lengkap menyertakan waktu dari ESP32. Skrip juga mencetak rata-rata galat, simpangan baku, periode osilasi, derau raw vs filtered, persentase saturasi PWM pitch, dan interval kontrol terpanjang.

| Rekaman | Sampel | Setpoint | Kp / Kd perkiraan | Pengamatan |
|---|---:|---:|---:|---|
| 17:30:02 | 289 | 0,10° | — | PWM nol sepanjang rekaman. Pitch terfilter 68,5° hingga 81,0°. |
| 17:39:30 | 298 | 0,10° | 58,5 / 1,2 | Aktif pada 235 sampel. Galat mencapai +73,6° saat aktif. PWM pitch mencapai +255 pada 86 sampel. |
| 18:00:38 | 393 | 0,10° | 54,5 / 1,2 | Galat mencapai −58,2°. PWM pitch ada di ±100 pada 82% sampel. Interval kontrol terpanjang 103,45 ms. |
| 18:00:56 | 396 | 0,10° | 54,5 / 1,2 | Galat puncak 4,8° pada rentang 0,5–4,5 detik, lalu mencapai +14,4°. PWM pitch ada di ±100 pada 40% sampel. |

Kp dan Kd diperkirakan dari suku P dan D di CSV. Baris dengan log lengkap menunjukkan suku I nol. Rekaman lama memakai waktu sampel yang diperkirakan dari durasi pengambilan data.

Cantumkan grafik pada saat robot **berusaha seimbang**, dan jelaskan: raw berisik/bergetar, filtered halus; amplitudo osilasi **[ISI]°**, periode **[ISI]** s; teredam/tidak **[ISI]**.

### 2.2 Tabel pengujian di lintasan **[ISI: ukur sendiri dengan meteran dan stopwatch]**

| Percobaan | Jarak tempuh (m) | Waktu tempuh (s) | Status (berhasil/jatuh) |
|---|---|---|---|
| 1 | | | |
| 2 | | | |
| 3 | | | |
| … | | | |
| n | | | |

Jarak dan waktu dicatat dari saat robot dilepas sampai finis atau jatuh. Robot ini tidak punya encoder, sehingga jarak harus diukur manual di lintasan.
