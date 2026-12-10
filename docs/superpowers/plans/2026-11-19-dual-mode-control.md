# Dual-Mode Motor Control (Open Loop & Closed Loop) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

Sistem kontrol motor DC disederhanakan menjadi dua mode operasi eksklusif:
1. **Open Loop**: Mengendalikan motor secara langsung via nilai PWM (-100% s.d. 100%).
2. **Closed Loop**: Mengendalikan kecepatan putaran motor (RPM) menggunakan algoritma PID dengan parameter Target RPM, Kp, Ki, Kd, dan Sampling Time.

Antarmuka GUI akan membagi kontrol ini ke dalam dua tab terpisah (`Open Loop` dan `Closed Loop`), dan firmware Arduino Uno akan mengeksekusi kontrol motor sesuai mode aktif yang diterima melalui protokol serial biner.

---

## File Structure & Proposed Changes

- **Firmware:**
  - `ardu_control_motor_fw/src/main.cpp`:
    - Perbarui struct `SerialPacket_Rx_t` dengan menambahkan `mode`, `pwm`, menghapus `ff_m` dan `ff_c`.
    - Perbarui `readSerialPacket()` untuk memparsing frame baru (CRC32 disesuaikan).
    - Perbarui logika kontrol motor dalam `loop()`: percabangan `mode == 0` (Open Loop) dan `mode == 1` (Closed Loop).
    - Reset integral PID saat berada di mode Open Loop untuk mencegah windup saat berpindah mode.
- **GUI Desktop:**
  - `GUI/GUI_new.py`:
    - Perbarui protokol payload Tx (`RX_PAYLOAD_FORMAT`) sesuai struct biner firmware baru.
    - Ubah tata letak kontrol kiri menjadi `QTabWidget` dengan tab "Open Loop" dan "Closed Loop".
    - Tab Open Loop: Spinbox PWM (-100% s.d. 100%) dan tombol pintas Stop/Reset 0%.
    - Tab Closed Loop: Spinbox Target RPM, Kp, Ki, Kd, dan Waktu Sampling (s).
    - Sinkronisasi event pergantian tab (`currentChanged`) agar otomatis mengubah mode aktif yang dikirim ke serial.
    - Update kurva target grafik agar adaptif terhadap mode aktif.
- **Dokumentasi:**
  - `README.md`: Perbarui deskripsi protokol frame biner dan fitur sistem.

---

## Tasks

### Task 1: Update Firmware Packet Protocol and Mode Execution Logic

**Files:**
- `ardu_control_motor_fw/src/main.cpp`

- [x] **Step 1: Ubah definisi struct `SerialPacket_Rx_t`**
  Ganti definisi struct Rx dengan menambahkan field `mode` dan `pwm`, serta menghapus `ff_m` dan `ff_c`:
  ```cpp
  typedef struct {
    uint8_t sof[MARKER_LEN]; // 0xAA, 0xBB, 0xCC

    uint8_t mode;            // 0: Open Loop, 1: Closed Loop
    float pwm;               // -100.0 s.d 100.0 (%)
    float target_rpm;        // Target RPM
    float kp;                // Proportional gain
    float ki;                // Integral gain
    float kd;                // Derivative gain
    float sample_time;       // Sampling time (s)

    uint32_t crc;            // CRC32
    uint8_t eof[MARKER_LEN]; // 0xCC, 0xBB, 0xAA
  } __attribute__((packed)) SerialPacket_Rx_t;
  ```

- [x] **Step 2: Sesuaikan parsing di `readSerialPacket()`**
  Pastikan saat paket valid diterima:
  - Nilai parameter PID (`kp`, `ki`, `kd`, `sample_time`) dan `target_rpm` di-set ke objek PID.
  - Nilai `Rx_data.mode` dan `Rx_data.pwm` tersimpan di `Rx_data`.

- [x] **Step 3: Implementasikan percabangan kontrol Open Loop vs Closed Loop di `loop()`**
  - Hitung kecepatan RPM aktual dari encoder pada setiap interval waktu cuplik (`sample_time`).
  - Jika `Rx_data.mode == 0` (Open Loop):
    - Konversi persentase PWM (-100 s.d 100%) ke rentang -255 s.d 255: `motor.output = (Rx_data.pwm / 100.0f) * 255.0f`.
    - Batasi dengan `constrain(motor.output, -255.0f, 255.0f)`.
    - Reset integral PID `pid.integral = 0.0f;` dan `pid.prev_meas = motor.rpm;` agar saat berpindah ke Closed Loop tidak terjadi lonjakan output.
  - Jika `Rx_data.mode == 1` (Closed Loop):
    - Jalankan `PID_Compute(&pid, motor.rpm, 0.0f)`.
    - `motor.output = pid.out;`.
  - Pastikan watchdog (500 ms) tetap memproteksi motor jika komunikasi putus.

- [x] **Step 4: Kompilasi firmware dengan PlatformIO**
  Jalankan perintah build untuk memverifikasi tidak ada kesalahan kompilasi:
  ```powershell
  & "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" run -d ardu_control_motor_fw
  ```
  Pastikan status: `SUCCESS`.

---

### Task 2: Refactor GUI Protocol and Tabbed Control Interface

**Files:**
- `GUI/GUI_new.py`

- [x] **Step 1: Perbarui format protokol biner di `SerialWorker`**
  - Ubah `RX_PAYLOAD_FORMAT` menjadi `"<3sBffffff"`:
    - `3s`: SOF
    - `B`: mode (uint8, 0 atau 1)
    - `f`: pwm (-100.0 s.d 100.0)
    - `f`: target_rpm
    - `f`: kp
    - `f`: ki
    - `f`: kd
    - `f`: sample_time
  - Perbarui dictionary `active_params` di `SerialWorker`:
    ```python
    self.active_params = {
        "mode": 0,           # 0: Open Loop, 1: Closed Loop
        "pwm": 0.0,          # -100.0 s.d 100.0 %
        "target_rpm": 0.0,
        "kp": 3.0,
        "ki": 0.1,
        "kd": 0.0,
        "sample_time": 0.01
    }
    ```
  - Perbarui method `update_active_parameters()` dan `send_packet()` untuk mengemas format baru.

- [x] **Step 2: Bangun Tab Interface pada UI (`init_ui`)**
  - Ganti grup `param_group` lama dengan `QTabWidget`:
    - **Tab 1 ("Open Loop")**:
      - Spinbox PWM (`QDoubleSpinBox`), range `-100.0` s.d `100.0`, default `0.0`, suffix ` %`.
      - Tombol "Kirim PWM" dan tombol cepat "Stop Motor (0%)".
    - **Tab 2 ("Closed Loop")**:
      - Spinbox Target RPM (`-600.0` s.d `600.0`).
      - Spinbox Kp, Ki, Kd (`0.0` s.d `100.0`).
      - Spinbox Waktu Sampling (`0.001` s.d `1.0`, default `0.01`, suffix ` s`).
      - Tombol "Kirim Parameter PID".
  - Tambahkan handler `currentChanged` pada `QTabWidget`:
    - Tab 0 terpilih -> `active_params["mode"] = 0` (Open Loop).
    - Tab 1 terpilih -> `active_params["mode"] = 1` (Closed Loop).
    - Kirim parameter saat tab berpindah.

- [x] **Step 3: Sesuaikan visualisasi grafik dan telemetri**
  - Jika mode Open Loop aktif, kurva setpoint target pada grafik dapat diselaraskan atau disembunyikan/diberi indikator sesuai kebutuhan agar grafik tetap informatif.
  - Uji kompilasi sintaks Python:
    ```powershell
    python -m py_compile GUI\GUI_new.py
    ```

---

### Task 3: Sinkronisasi dan Dokumentasi

**Files:**
- `README.md`

- [x] **Step 1: Perbarui dokumentasi di `README.md`**
  - Sesuaikan tabel protokol Host ke Arduino (Command Frame):
    - Tampilkan field `mode` (uint8) dan `pwm` (float).
    - Hapus referensi `ff_m` dan `ff_c`.
  - Tambahkan dokumentasi penggunaan Tab Open Loop & Tab Closed Loop.

- [x] **Step 2: Verifikasi akhir**
  - Kompilasi ulang firmware PlatformIO.
  - Jalankan cek sintaks Python GUI.
  - Review seluruh perubahan via `git diff`.
