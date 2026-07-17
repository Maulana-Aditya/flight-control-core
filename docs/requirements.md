# Software Requirements — Flight Controller Core

Dokumen ini mencontoh praktik traceability ala DO-178C (disederhanakan untuk
portofolio, bukan dokumen sertifikasi resmi). Setiap requirement punya ID unik
yang dirujuk di kode (komentar) dan di test.

## 1. High-Level Requirements (HLR)

| ID       | Deskripsi | Rationale |
|----------|-----------|-----------|
| HLR-001  | Sistem harus menghitung sinyal koreksi (PID) dari error antara setpoint dan nilai terukur, dengan frekuensi kontrol tetap. | Dasar kestabilan attitude control. |
| HLR-002  | Output PID harus dibatasi (saturated) pada rentang aktuator yang valid. | Mencegah aktuator menerima perintah di luar batas fisik. |
| HLR-003  | Sistem harus mengestimasi sudut roll dan pitch dari data gyroscope dan accelerometer menggunakan complementary filter. | Sensor tunggal (gyro atau accel saja) tidak cukup andal. |
| HLR-004  | Semua fungsi publik harus menolak (reject) input non-finite (NaN/Inf) dan mengembalikan status error, bukan crash. | Ketahanan terhadap kegagalan sensor upstream. |
| HLR-005  | Tidak boleh ada alokasi memori dinamis (malloc/free) di jalur eksekusi runtime. | Predictability memory untuk sistem real-time. |

## 2. Low-Level Requirements (LLR)

| ID       | Turunan dari | Deskripsi |
|----------|--------------|-----------|
| LLR-001a | HLR-001 | `pid_update()` menghitung error = setpoint - measurement. |
| LLR-001b | HLR-001 | `pid_update()` mengakumulasi integral term dengan anti-windup ketika output tersaturasi. |
| LLR-001c | HLR-001 | `pid_update()` menghitung derivative term dari (error - prev_error) / dt. |
| LLR-002a | HLR-002 | Output PID di-clamp ke [output_min, output_max] sebelum dikembalikan. |
| LLR-003a | HLR-003 | `attitude_update()` menggabungkan integrasi gyro dengan sudut dari accelerometer menggunakan bobot alpha (default 0.98 gyro / 0.02 accel). |
| LLR-004a | HLR-004 | Setiap fungsi publik memvalidasi input dengan `isfinite()` sebelum diproses. |
| LLR-005a | HLR-005 | Semua struct dialokasikan oleh caller (stack/static), library hanya menerima pointer. |

## 3. Traceability ke Test

| Requirement | Test Case |
|-------------|-----------|
| LLR-001a, LLR-001b, LLR-001c | `test_pid_basic_response`, `test_pid_integral_windup` |
| LLR-002a | `test_pid_output_saturation` |
| LLR-003a | `test_attitude_converges_to_accel_when_static` |
| LLR-004a | `test_reject_nan_input` |

## 4. Catatan untuk Pengembangan Lanjutan

Untuk mendekati praktik industri sungguhan, langkah berikutnya:
- Tambahkan MC/DC coverage report (pakai `gcov`/`lcov`).
- Jalankan static analysis MISRA C subset (`cppcheck --addon=misra`).
- Tulis Software Design Description (SDD) yang memetakan LLR ke arsitektur modul.
- Tambahkan Software Verification Cases & Procedures (SVCP) terpisah dari kode implementasi (di industri nyata, tim verifikasi independen dari tim development).