# assets/ — aset gambar untuk laporan

| Folder | Isi | Status |
|---|---|---|
| `diagram/` | `blok_diagram_sistem.svg` / `.png` — blok diagram sistem kontrol (target → PID → pemetaan daya → driver → motor → robot → IMU → Kalman → umpan balik) | sudah ada |
| `skematik/` | `diagram_koneksi.svg` / `.png` — diagram koneksi (wiring) ESP32-S3, MPU6050, DRV8833, motor, baterai | sudah ada, **periksa dengan rangkaian fisik** |
| `foto/` | foto fisik robot (depan, samping, atas, wiring, dekat IMU/driver) | **isi sendiri** |

SVG bisa dibuka di browser / Word / Inkscape (gambar vektor, tajam saat diperbesar); PNG disediakan untuk dimasukkan langsung ke laporan.

## Yang perlu dilengkapi
1. **Foto fisik robot** — simpan di `foto/` dengan nama jelas, contoh: `robot_depan.jpg`, `robot_samping.jpg`, `robot_atas.jpg`, `wiring_dalam.jpg`.
2. **Skematik rangkaian** — `diagram_koneksi` dibuat dari pin pada kode (motor GPIO4–7, I2C GPIO8/9) dan catu yang kami pakai
   (baterai 2S → DRV8833, regulator 5 V atau USB → ESP32). Ini **diagram koneksi, bukan skematik EDA**. Bila dosen meminta skematik
   dengan simbol komponen, gambar ulang di KiCad/EasyEDA dan simpan di sini. Periksa juga tiga hal ini pada rangkaian nyata:
   asal 3V3 untuk MPU6050, pin nSLEEP DRV8833 ke 3V3, dan kapasitor pada VM.
3. **Grafik hasil uji** (opsional) — hasil `tools/plotter.py` (SVG, di `tools/out/`) bisa disalin ke sini.
