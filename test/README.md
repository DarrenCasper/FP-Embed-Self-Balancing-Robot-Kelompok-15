# test/ — kode uji modul (terpisah dari program utama)

Dua program kecil untuk memeriksa perangkat keras **sebelum** menjalankan program utama di `src/`.
Keduanya punya environment PlatformIO sendiri di `platformio.ini`, jadi tidak ikut ter-build dengan `src/main.cpp`.

| Folder | Fungsi | Perintah build + upload |
|---|---|---|
| `imu_offset_check/` | Cek MPU6050: WHO_AM_I, besar gravitasi, offset dan derau giroskop, sudut pitch, arah condong | `pio run -e test_imu -t upload` |
| `motor_test/` | Uji arah putar kedua roda dan cari PWM minimum (gesekan statis) tiap roda | `pio run -e test_motor -t upload` |

Lalu buka monitor: `pio device monitor` (115200 baud). Perintah tiap program tercetak saat menyala.

## Urutan yang disarankan
1. **IMU**: robot diam dan tegak → harus lulus ("HASIL: LULUS"). Lalu kirim `l`, miringkan robot ke depan: sudut harus **positif**.
2. **Motor**: angkat roda. `F150`: kedua roda berputar ke arah yang sama (robot akan maju). Balik per roda dengan `u` / `U` bila salah.
3. Cari PWM minimum: `1` (kiri), `2` (kanan). Pakai nilai terbesar + margin sebagai PWM minimum di program utama (`m<nilai>`).
4. Upload program utama: `pio run -t upload`.

> Catatan: folder ini bukan unit test bawaan PlatformIO (`pio test`); tiap program adalah sketsa mandiri.
