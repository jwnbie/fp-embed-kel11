# Catatan Tuning Ambalancing (robot balancing ESP32)

Ringkasan hasil tuning dan temuan hardware terakhir, supaya tim bisa melanjutkan.

## Parameter terbaik saat ini

Sudah menjadi nilai default di firmware (`DEF_*` di `Ambalancing/src/main.cpp`) dan tersimpan di flash robot.

| Parameter | Nilai | Keterangan |
|---|---|---|
| Kp | 40 | Kp 30 sudah dicoba, tidak lebih baik |
| Ki | 0 | Ki 0.1 / 0.2 belum dites |
| Kd | 0.4 | 0.6 dan 1.0 lebih buruk (ayunan besar, saturasi lebih banyak) |
| balance (trim) | 0 | Trim -2 sampai +1 sudah dicoba, tidak lebih baik |
| offset | 27.89 | Sudut tegak hasil kalibrasi |
| Min PWM kiri (+ / -) | 108 / 108 | `minpwml` / `minpwmln` |
| Min PWM kanan (+ / -) | 130 / 130 | `minpwmr` / `minpwmrn` |
| mbias | 0 | |
| PWM motor | 1 kHz, 8 bit | |

Hasil dengan set ini (rekaman 15 s, saat itu min PWM kiri masih 100): std sudut ~3.3°, rata-rata PID ~-5, saturasi ~7 %, berdiri terlama ~8 s.
Robot belum bisa berdiri lama: hampir semua jatuh adalah condong lambat ke **belakang** (sisi baterai)
dengan motor sudah penuh (PID +255).

## Cara tuning lewat WiFi

1. Nyalakan robot (saklar baterai ON; motor tidak jalan dari USB saja).
2. Laptop konek ke WiFi robot **Ambalancing_mk2** (password: `AP_PASS` di `main.cpp`).
   Internet laptop lewat USB tethering HP selama tuning.
3. Buka dashboard di browser laptop: http://192.168.4.1. **ARM/DISARM hanya dari dashboard.**
4. Perintah teks dengan `tools/robot.py` (Python standar, tanpa library tambahan):
   - `python tools/robot.py get` : baca semua parameter dan status
     (`armed`, `fallen`, `fallid`, `loopmax_us`, `mpufail`, `wdtrip`, `uptime_ms`, `reset`, ...).
   - `python tools/robot.py set kd=0.5` : ubah parameter. Key: `kp ki kd balance offset mbias
     minpwml minpwmln minpwmr minpwmrn` (`minpwm` / `minpwmn` = kedua motor untuk arah itu).
   - `python tools/robot.py stream 25` : rekam stream 20 Hz ke `logs/tcp_<waktu>.csv` dan
     tampilkan ringkasan (sampel balancing, rata-rata PID, rata-rata/std sudut, saturasi, dll).
   - `python tools/robot.py fall` : ambil rekaman 3 detik (100 Hz) sebelum jatuh terakhir.
     Hanya bisa saat robot tidak sedang balancing.
   - `save` (simpan ke flash) dan `fold` ditolak saat ARMED. `arm`, `motortest`, `calib`, `reset`
     sengaja tidak bisa lewat perintah teks.

Aturan kerja yang kami pakai:
- Satu perubahan parameter per percobaan; catat hasilnya.
- Selalu `get` dulu sebelum dan sesudah percobaan: kalau `uptime_ms` kecil, robot reboot dan parameter
  yang belum disimpan kembali ke nilai flash.
- Nilai normal: `loopmax_us` ~5000-6000, `mpufail` dan `wdtrip` tidak naik.
- Stream 20 Hz tidak bisa melihat getaran cepat (~11-13 Hz); untuk itu pakai rekaman `fall` 100 Hz.

## Temuan hardware penting

1. **Kabel motor kanan putus** (kemungkinan karena jatuh), lalu setelah disambung **polaritasnya
   terbalik** (roda saling melawan, robot berputar). Semua hasil tuning sebelum perbaikan tidak valid.
   Cek dengan uji motor kedua roda: arah **+** harus menggulirkan robot ke sisi **baterai**,
   arah **-** ke sisi ESP32.
2. **PWM 1 kHz, bukan 20 kHz.** L9110S jelek di frekuensi tinggi; di 20 kHz motor baru berputar
   di PWM ~175, di 1 kHz sekitar 100-135. Suara dengung 1 kHz itu normal.
3. **Min PWM per motor dan per arah.** `mbias` diterapkan sebelum deadband, jadi tidak bisa
   menyamakan motor di PWM rendah. Sekarang ada `minpwml/minpwmln/minpwmr/minpwmrn`
   (bisa diisi dari dashboard atau "Cari Min PWM" per sisi).
4. **Arah + (ke sisi baterai) lebih lemah di PWM rendah pada kedua motor** (mulai berputar di ~120,
   arah - di ~100). Kode drive simetris: arah + memakai input IB (GPIO26 kiri, GPIO14 kanan),
   arah - memakai input IA (GPIO25, GPIO27). Karena motor dipasang cermin, kelemahan yang sama di
   arah robot yang sama mengarah ke sisi IB/OB modul L9110S atau kabelnya, bukan motornya.
   (Menaikkan min PWM arah + saja tidak membantu.)
5. **Motor hanya dapat ~4.6 V pada PWM 255** (diukur di output motor kiri, sama untuk + dan -),
   padahal baterai 2S ~8.2 V. Saturasi motor saat robot condong adalah batas yang diharapkan.
   Dugaan kuat: **VCC modul L9110S tersambung ke jalur 5 V**, bukan ke baterai.
6. Sesekali baca MPU6050 gagal (`mpufail`), kadang sampai watchdog motor 50 ms trip (`wdtrip`).

## Langkah berikut

1. Ukur VCC-GND langsung di modul L9110S dan tegangan baterai saat pulsa PWM 255.
   - VCC ~5 V: pindahkan VCC modul ke baterai (setelah saklar). Batasi PWM maksimum (mis. ~180)
     supaya motor TT (3-6 V) tidak kelebihan tegangan.
   - VCC ~baterai tapi motor tetap ~4.6 V: drop L9110S terlalu besar, ganti driver. Usul **DRV8833**
     (antarmuka IN1/IN2 sama dengan L9110S, MOSFET, drop kecil, hampir tanpa ubah kode).
     TB6612FNG juga bisa, tapi butuh pin dan kode tambahan.
2. Tes tukar IA/IB: tukar kabel input IA<->IB **dan** kabel motor di output pada kedua kanal
   (arah robot tetap sama). Kalau kelemahan pindah ke arah -, penyebabnya sisi B modul L9110S.
3. Perbaiki pembacaan MPU: timeout I2C kecil (`Wire.setTimeOut`) dan I2C 100 kHz.
4. Setelah kedua arah sama kuat: ukur ulang min PWM per motor/arah, lalu tuning ulang dari set di
   atas: Kd, trim, lalu Ki (0.1, 0.2), lalu Kp.
