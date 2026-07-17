# Flight Controller Core (Portfolio Project #1)

Simulasi core software untuk flight controller drone — PID controller +
attitude estimator (complementary filter) — ditulis dengan gaya coding dan
proses verifikasi yang meniru praktik software safety-critical (terinspirasi
DO-178C / MISRA C), untuk portofolio transisi dari .NET ke embedded/critical
systems.

## Kenapa project ini?

Bukan sekadar "PID controller di C" — yang dipamerkan di sini adalah **proses**-nya:

- **Requirements traceability**: `docs/REQUIREMENTS.md` — tiap baris kode
  bisa ditelusuri balik ke requirement (HLR/LLR), dan tiap requirement
  ditelusuri ke test case yang membuktikannya.
- **Defensive coding**: semua fungsi publik menolak input non-finite (NaN/Inf)
  dan mengembalikan status code, tidak pernah crash diam-diam.
- **No dynamic memory**: semua state dialokasikan oleh caller (stack/static),
  tidak ada `malloc`/`free` di jalur eksekusi.
- **Static analysis bersih**: sudah dicek dengan `cppcheck --enable=all`.
- **Anti-windup PID**: bukan implementasi PID naif — integral term di-guard
  supaya tidak runaway saat output tersaturasi (masalah klasik yang sering
  diabaikan di implementasi "portfolio" biasa).

## Struktur

```
drone-flight-controller/
├── docs/
│   └── requirements.md      # HLR/LLR + traceability ke test
├── include/
│   ├── pid_controller.h
│   └── attitude_estimator.h
├── src/
│   ├── pid_controller.c
│   └── attitude_estimator.c
├── tests/
│   └── test_all.c           # verification cases, hand-rolled harness
└── Makefile
```

## Build & Test

```bash
make test
```

Compile dengan `-Wall -Wextra -Werror -pedantic` (warning = error, gaya
embedded/critical systems yang ketat).

## Roadmap Pengembangan Lanjutan

Untuk mendekati level "beneran" dipakai industri, langkah berikut yang
sedang/akan dikerjakan:

- [ ] Port ke target embedded sungguhan (STM32 + FreeRTOS) via HAL, bukan
      cuma simulasi di PC.
- [ ] Ganti test harness manual dengan Unity/CMock, tambah MC/DC coverage
      report (`gcov`/`lcov`).
- [ ] Jalankan MISRA C checker penuh (`cppcheck --addon=misra`), bereskan
      semua deviation dengan justifikasi tertulis.
- [ ] Tambah Kalman filter sebagai alternatif attitude estimator, bandingkan
      trade-off dengan complementary filter.
- [ ] Integrasi dengan simulator drone (misal Gazebo + PX4 SITL) supaya bisa
      di-demo end-to-end, bukan cuma unit test.
- [ ] Tulis Software Design Description (SDD) terpisah dari kode.

## Catatan Jujur

Ini bukan software bersertifikasi dan tidak boleh dipakai di drone/pesawat
sungguhan. Tujuannya murni sebagai portofolio yang menunjukkan pemahaman
*proses* dan *disiplin* yang dipakai di industri safety-critical, bukan
sekadar "bisa nulis C".