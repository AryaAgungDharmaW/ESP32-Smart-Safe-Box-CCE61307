# Smart Digital Safe Box Berbasis ESP32 (Smart Access Control System)

**Tugas Akhir Mata Kuliah Mikroprosesor dan Mikrokontroler (CCE61307)**  
Program Studi Teknik Komputer — Fakultas Ilmu Komputer — Universitas Brawijaya, Malang (2026)  
**Dosen Pengampu:** Nur Hazbiy Shaffan, S.T., M.T.

## Identitas Kelompok 2

| No | Nama Anggota | NIM |
|---:|---|---|
| 1 | Abdallah Ilham Zamzami | `255150300111002` |
| 2 | Muhammad Al-Fadli Akbar | `255150300111004` |
| 3 | Arya Agung Dharma Wisesa | `255150307111006` |
| 4 | Christopher Ridzy Sasono | `255150300111007` |

---

## Ringkasan Proyek

Prototipe brankas elektronik (*Smart Access Control System*) berbasis **DOIT ESP32 DEVKIT V1 (30-Pin)** pada bodi kotak kayu triplek berengsel dengan autentikasi **Keypad 4×4**, antarmuka **LCD 16×2 I2C**, aktuator grendel **Motor Servo SG90**, dua lapis sensor anti-pembobolan (**Magnetic Door Switch MC-38** via *External Interrupt* & **Modul Sensor Cahaya LDR 4-Pin** via *ADC 12-bit + Moving Average*), serta **Active Buzzer 5 V** dengan driver transistor NPN **BC547 + Resistor 1 kΩ**.

Seluruh firmware (`ESP32_ProjectMnM/ESP32_ProjectMnM.ino`, **1.103 baris kode**, 10 modul fungsional) dijalankan **100% non-blocking** berbasis **6-State Finite State Machine (FSM)** dan dilindungi **Task Watchdog Timer (TWDT 5 detik)** dengan pemulihan otomatis ke *Safe State* terkunci (`50°`).

### Implementasi Fisik Prototipe

| Tampak Depan (LCD & Keypad) | Rangkaian & Mekanik Bagian Dalam |
| :---: | :---: |
| ![Tampak Depan Brankas](docs/foto_depan_brankas.png) | ![Tampak Dalam Rangkaian](docs/foto_dalam_rangkaian.png) |

---

## Arsitektur, Skematik Wiring & Flowchart Program

### 1. Diagram Blok Arsitektur Sistem
![Diagram Blok Sistem](docs/diagram_blok_sistem.png)

### 2. Diagram Skematik & Pengkabelan (ESP32 30-Pin)
![Diagram Skematik Wiring](docs/diagram_skematik_wiring.png)

### 3. Flowchart & 6-State Finite State Machine (FSM)
![Flowchart FSM Program](docs/flowchart_fsm_program.png)

---

## Pemetaan Pin & Keamanan Kelistrikan

| Periferal | Pin ESP32 30-Pin | Mode / Antarmuka | Catu Daya | Keterangan |
|---|---|---|---|---|
| **LCD 16×2 I2C (`0x27`)** | `D21` (SDA), `D22` (SCL) | TWI / I2C (`100 kHz`) | `5 V` (`VIN`) | Status kunci, bintang PIN, countdown, *idle sleep* 30 dtk |
| **Keypad Membran 4×4** | R1–R4: `D13, D14, D27, D26`<br>C1–C4: `D25, D33, D32, D19` | Digital Matrix GPIO | — | Debounce `20 ms`; angka `0–9`, `*`, `#`, `A` (ganti PIN) |
| **Motor Servo SG90** | `D18` (Signal) | PWM LEDC (`50 Hz`) | `5 V` (`VIN`) | Terkalibrasi `50°` (`1027 µs`, `5,14%`) kunci ↔ `140°` (`1977 µs`, `9,88%`) buka |
| **MC-38 Door Switch (NC)** | `D23` + `GND` | `INPUT_PULLUP` + Ext-ISR (`CHANGE`) | — | Debounce `60 ms`, jeda tutup `1500 ms`, anti-buka paksa |
| **Modul LDR 4-Pin (`AO`)** | `D34` (`ADC1_CH6`) | ADC 12-bit (`ADC_11db`) | **`3,3 V` (`3V3`)** | Wajib `3,3 V` agar aman bagi ADC; *moving average* 8 sampel (`5 Hz`) |
| **Driver BC547 + Buzzer 5 V** | `D4` → `R 1 kΩ` → Base (`B`) | Digital Output (`GPIO_DRIVE_CAP_3`) | `5 V` ke Buzzer `+` | *Low-side switch* (`C` → Buzzer `-`, `E` → `GND`); $I_B = 2,6\text{ mA}$ aman bagi GPIO |

> Seluruh pin *strapping* ESP32 (`D0`, `D2`, `D5`, `D12`, `D15`) tidak digunakan agar proses boot dan flashing selalu stabil. Seluruh modul disatukan pada **Common GND**.

---

## Penerapan 10/10 Materi Mikrokontroler (CCE61307)

1. **Arsitektur & Sistem:** DOIT ESP32 DEVKIT V1 Dual-Core `240 MHz`, pemisahan rel daya `5 V` & `3,3 V`, driver transistor BC547.
2. **GPIO & Debouncing:** Keypad 4×4 (`20 ms`), MC-38 (`INPUT_PULLUP` + `60 ms`), output buzzer non-blocking.
3. **Interrupt & Event:** Internal Hardware Timer ISR `1 Hz` (`onTimer1SecISR`) + External Interrupt MC-38 (`onDoorSensorISR`) dengan `IRAM_ATTR` dan spinlock `portMUX_TYPE`.
4. **Timer, Counter & PWM:** Basis tick `1 Hz` (uptime, auto-lock, lockout), PWM Servo SG90 `50 Hz` (`500–2400 µs`).
5. **ADC & Sensor Processing:** ADC 12-bit `D34`, *ring buffer moving average* 8 sampel (`200 ms`), *Smart Arming* gelap 2 dtk, kalibrasi `CALLDR`.
6. **Komunikasi Serial:** Bus I2C `100 kHz` (`I2CCHECK` deteksi `ACK`/`NACK`) + konsol UART `115200 bps` (14 perintah interaktif).
7. **Memori Nonvolatile:** ESP32 NVS Flash (`Preferences`) menyimpan PIN, durasi auto-lock, threshold & polaritas LDR, status anti-tamper, serta 4 counter statistik.
8. **Watchdog & Reliability:** Task Watchdog Timer (`5 detik`), pembacaan `esp_reset_reason()`, *Safe State Boot* (`50°`), lockout 3× salah PIN (`15 detik`).
9. **Clock & Power Management:** Pembacaan CPU clock `240 MHz` + *Idle LCD Backlight Sleep* otomatis setelah 30 detik tidak aktif di `STATE_LOCKED`.
10. **Logika & Integrasi:** 6-State FSM eksplisit (`STATE_LOCKED`, `STATE_UNLOCKED`, `STATE_CHANGE_PIN`, `STATE_ALARM_LOCKOUT`, `STATE_ALARM_TAMPER`, `STATE_FEEDBACK`) 100% non-blocking.

---

## Petunjuk Kompilasi, Unggah & Penggunaan

### Prasyarat Arduino IDE
- **Board Package:** `esp32` by Espressif Systems (kompatibel otomatis untuk **ESP32 Core v2.x maupun v3.x** via direktif `#if ESP_ARDUINO_VERSION_MAJOR >= 3`).
- **Target Board:** `DOIT ESP32 DEVKIT V1` (`esp32:esp32:esp32doit-devkit-v1`).
- **Library Eksternal (Library Manager):**
  1. `Keypad` by Mark Stanley & Alexander Brevig
  2. `LiquidCrystal I2C` by Frank de Brabander
  3. `ESP32Servo` by Kevin Harrington & John K. Bennett
- **Library Bawaan ESP32:** `Wire`, `Preferences`, `esp_task_wdt`, `esp_system`, `driver/gpio`.

### Langkah Kompilasi & Unggah
1. Buka file [`ESP32_ProjectMnM/ESP32_ProjectMnM.ino`](ESP32_ProjectMnM/ESP32_ProjectMnM.ino) di Arduino IDE.
2. Pilih board **DOIT ESP32 DEVKIT V1** dan port COM ESP32.
3. Klik **Verify / Upload**.
   - **Hasil Verifikasi Kompilasi (Arduino CLI, `exit code 0`):**
     - Flash: `363.574 byte` (**27%** dari `1.310.720 byte`)
     - Global RAM: `25.176 byte` (**7%** dari `327.680 byte`)
4. Buka **Serial Monitor** pada **`115200 baud`** dengan Line Ending **`Newline`**.
5. **PIN Default:** `1234` (tekan `#` untuk konfirmasi, `*` untuk hapus / kunci manual, `A` saat terbuka untuk ganti PIN 4–6 digit).

### Daftar Perintah Konsol UART (`115200 bps`)

| Perintah | Fungsi |
|---|---|
| `HELP` | Menampilkan daftar seluruh perintah UART |
| `STATUS` | Info lengkap FSM, CPU clock, uptime ISR, LCD I2C, PWM servo, auto-lock, & sensor |
| `SENSORS` / `LDR` | Detail status MC-38 (`LOW`/`HIGH`, `Ext-ISR`, `Armed`) & ADC LDR (`Raw`, `Avg`, `V`, `%`) |
| `STATS` | Membaca 4 counter statistik persisten dari NVS Flash (`Sukses`, `Gagal`, `Alarm`, `Tamper`) |
| `I2CCHECK` | Uji konektivitas bus I2C ke alamat LCD `0x27` (`ACK` / `NACK`) |
| `LDRMON` | Toggle log live ADC LDR setiap 1 detik |
| `CALLDR` | Kalibrasi otomatis ambang batas gelap LDR saat kotak tertutup dan simpan ke NVS |
| `LDRTH <100-3995>` | Atur nilai threshold ADC LDR secara manual ke NVS |
| `LDRMODE LOW\|HIGH` | Atur polaritas modul LDR (terang = ADC rendah atau tinggi) |
| `TAMPER ON\|OFF` | Aktif/nonaktifkan sensor anti-tamper sementara untuk kalibrasi |
| `AUTOLOCK <detik>` | Atur durasi auto-lock (`0` = nonaktif, `5–300` detik) ke NVS |
| `RESETPIN` | Kembalikan PIN ke default `1234` |
| `RESETALARM` | Matikan alarm aktif dan kembali ke `STATE_LOCKED` |
| `RESETSTATS` | Nolkan counter statistik di NVS Flash |
| `TESTWDT` | Simulasi *hang* terkontrol untuk menguji auto-reboot Watchdog Timer (`5 detik`) |

---

## Ringkasan Hasil Pengujian Fisik (T1–T9: 9/9 Lulus)

Seluruh pengujian dijalankan langsung pada prototipe fisik melalui Serial Monitor `115200 bps` (bukti tangkapan layar lengkap tersedia pada folder [`docs/pengujian_T1_T9/`](docs/pengujian_T1_T9/)):

| Kode | Aspek Pengujian | Ringkasan Pengukuran Aktual | Status |
|---|---|---|---|
| **T1** | Functional & I/O | PIN `1234#` diterima (`140°`, `1977 µs`, `9,88%`), kunci manual `*` (`50°`, `1027 µs`, `5,14%`), ganti PIN 6 digit `241206#` tersimpan di NVS | **Lulus** |
| **T2** | Ext-ISR MC-38 | Deteksi buka/tutup pintu (`Total ISR 11→61` & `7`), `STANDBY → ARMED`, jeda stabilisasi `1500 ms` (`DOOR_CLOSED_AUTOLOCK`), buka paksa memicu `ALARM_TAMPER` | **Lulus** |
| **T3** | Timer ISR & PWM | `CPU 240 MHz`, `Uptime(ISR)` stabil `112 → 161 dtk`, PWM `50 Hz` presisi di `50°` (`1027 µs / 5,14%`) & `140°` (`1977 µs / 9,88%`) | **Lulus** |
| **T4** | ADC & LDR | Kontras gelap (`Avg 3208–3877`, `2,59–3,12 V`) vs disorot terang (`Raw 795`, `Avg 891`, `0,72 V`, `78%`) memicu `ALARM_TAMPER` (`ADC=1258`); `CALLDR` memperbarui `Th=2930` | **Lulus** |
| **T5** | I2C & UART | `I2CCHECK` menjawab `ACK (0x27)` normal dan `NACK` saat kabel `SDA/SCL` dilepas tanpa menyebabkan hang pada UART/FSM | **Lulus** |
| **T6** | NVS Persistence | PIN baru `1472`, `Auto-Lock 15 dtk`, `Th=2930`, dan `STATS` (`130/33/96/90`) bertahan 100% utuh setelah reboot/putus daya | **Lulus** |
| **T7** | Reliability & WDT | Lockout 3× salah PIN (`15 dtk`) pulih otomatis; `TESTWDT` memicu `task_wdt` (`CPU 1`, `t=288302 ms`) dan auto-reboot `5 dtk` ke *Safe State* `50°` (`TASK_WDT`) | **Lulus** |
| **T8** | Power & BC547 | Stabil di `240 MHz` tanpa `BROWNOUT`; `LCD Backlight OFF` otomatis setelah `30 dtk` idle dan menyala kembali saat aktif; buzzer 5 V via BC547 nyaring | **Lulus** |
| **T9** | Integrasi Penuh | Siklus kontinu end-to-end (buka PIN → buka/tutup pintu → jeda `1500 ms` → `Backlight OFF` → tamper cahaya → disarm PIN → `AUTO_LOCK_TIMER` ke `50°`) sukses tanpa crash | **Lulus** |

---

## Struktur Repository

```text
ESP32-Smart-Safe-Box-CCE61307/
├── README.md
├── .gitignore
├── ESP32_ProjectMnM/
│   └── ESP32_ProjectMnM.ino
└── docs/
    ├── diagram_blok_sistem.png
    ├── diagram_skematik_wiring.png
    ├── flowchart_fsm_program.png
    ├── foto_depan_brankas.png
    ├── foto_dalam_rangkaian.png
    └── pengujian_T1_T9/
        ├── T1a_input_pin_benar.png
        ├── T1b_kunci_manual.png
        ├── T1c_ganti_pin.png
        ├── T2a_smart_autolock.png
        ├── T2b_buka_paksa.png
        ├── T3_timer_pwm.png
        ├── T4_adc_ldr.png
        ├── T5_i2c_uart.png
        ├── T6a_autolock_30s.png
        ├── T6b_autolock_15s.png
        ├── T7_reliability_wdt.png
        ├── T8_power_buzzer.png
        └── T9_integration.png
```
