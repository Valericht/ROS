# Point — sisa pekerjaan uji lapangan Omni-3X (2026-11-25)

## Sudah dikerjakan (build & tes host lulus)
- `include/config.h`
  - `ODOM_SLOPE_COS_ENABLE = true` — waypoint = jarak horizontal lantai.
  - `ODOM_TRUST_FREEZE_ENABLE = false` — freeze odometri justru menambah kurang-jauh; pulsa encoder tetap dihitung.
  - `ODOM_SCALE_UP = 0.874` — (350-44)/350 dari uji lapangan.
  - `IMU_PITCH_SIGN = -1` tetap (nose-up positif, sesuai video: naik ramp pitch +10).
- `src/navigation.cpp` — proyeksi cos dan freeze digerbang di balik flag di atas.
- `host_test/test_ramp.cpp` — 2 tes L7 baru (arah skala UP/DOWN, pulang-pergi 350 cm menutup) + ekspektasi tes cos lama disesuaikan dengan `ODOM_SCALE_UP`.
- `README.md` — catatan 44 cm, tabel kalibrasi L7 terisi (bertanda perlu diukur ulang), konfirmasi tanda pitch.

## Sisa — harus di lapangan (tidak bisa dari host)
- [ ] Uji ulang rute yang sama (naik ramp lalu kembali). Target: selisih akhir < 10 cm (meteran).
- [ ] Ukur 3 kali **ramp naik**: meteran vs dashboard pada 350 cm; hitung faktor = meteran/dashboard. Ganti `ODOM_SCALE_UP` bila menyimpang > 5% dari 0.874.
- [ ] Ukur 3 kali **ramp turun**; isi `ODOM_SCALE_DOWN` bila menyimpang > 5% dari 1.0.
- [ ] Ukur 3 kali **lantai maju/mundur** (300 cm); isi `ODOM_SCALE_FWD`/`BWD` bila menyimpang > 3% dari 1.0.
- [ ] Catat apakah pitch yang tampil tetap +10 deg saat naik dan tidak berubah tanda di puncak (histeresis 5/3 deg).
- [ ] Cek `SLOPE_SPEED_FACTOR` (0.6) / `SLOPE_DESCENT_FACTOR` (0.5): apakah robot terlalu lambat/cepat di ramp; sesuaikan bila perlu.
- [ ] Konfirmasi `PWM_FREQ = 10000` tidak menambah bacaan ultrasonik palsu (komentar: 10 kHz paling sedikit palsu).

## Catatan
- Jangan ubah `prd.md` / PRD v2.1 (`IMU_PITCH_SIGN = -1` — kini konsisten dengan kode).
- Tidak ada commit (sesuai aturan; commit hanya bila diminta).
- Perintah verifikasi (jalankan dari `omni3x_ros/omni3x`): `bash host_test/run_host_tests.sh` dan `~/.platformio/penv/bin/pio run` (pio sistem `/usr/bin/pio` rusak: PlatformIO 4.3.4 vs click baru).
- Status 2026-11-25: host 134/134 lulus; firmware build SUCCESS (RAM 16.2%, Flash 28.4%).
- AGENTS.md: jangan ubah angka lapangan di luar `config.h`; `ODOM_SCALE_*` sudah berada di `config.h` (tempat yang benar).
