# ALTAY-Turret-FCS-APS-ECU — ALTAY Ana Muharebe Tankı Birleşik Kule Görev Bilgisayarı (VOLKAN-II Atış Kontrol + AKKOR Aktif Koruma + 1 kHz RTOS + MIL-STD-1553B + ARM Cortex-M4F)

[![C11](https://img.shields.io/badge/Firmware-ISO%20C11%20Zero--Heap%20MISRA-00599C?style=flat-square&logo=c)](https://en.cppreference.com/w/c)
[![C++20](https://img.shields.io/badge/6--DOF%20HIL%20Sim-C%2B%2B20-00599C?style=flat-square&logo=cplusplus)](https://isocpp.org/)
[![ARM](https://img.shields.io/badge/Target%20MCU-ARM%20Cortex--M4F%20Bare--Metal-0091BD?style=flat-square)](firmware/bsp/cortex_m4)
[![Bus](https://img.shields.io/badge/Data%20Bus-MIL--STD--1553B%20Dual%20A%2FB-1F4E79?style=flat-square)](docs/ICD.md)
[![Qt 6](https://img.shields.io/badge/Tactical%20HMI-Qt%206%20%2F%20QML-41CD52?style=flat-square&logo=qt)](apps/turret_hmi)
[![Static Analysis](https://img.shields.io/badge/cppcheck-0%20Warnings-2EA44F?style=flat-square)](#doğrulama-ve-ölçüm-sonuçları)

**ALTAY-Turret-FCS-APS-ECU**, ALTAY Ana Muharebe Tankı (AMT) için geliştirilen; **VOLKAN-II sınıfı 2-eksenli kule/namlu stabilizasyonu, 120 mm L/55 RK4 dış balistik bilgisayarı, 3B Kalman hedef takip filtresi, DO-178C/MIL-STD-882E çift kanal lockstep atış emniyet kilidi** ile **AKKOR sınıfı Hard-Kill Aktif Koruma Sistemi (APS) ve otomatik karşı-ateş kule yönlendirmesini** tek bir **1 kHz deterministik Rate-Monotonic RTOS** ve **çift yedekli MIL-STD-1553B veri yolu** altında birleştiren gömülü sistem yazılımıdır.

---

## Sistem Mimarisi

```text
+---------------------------------------------------------------------------------------+
|              ALTAY TURRET MISSION ECU (Zero-Heap MISRA-C11 Firmware Core)             |
|                                                                                       |
|  [ 1 kHz Rate-Monotonic Statik RTOS | WCET İzleme | Hardware Watchdog Gating ]        |
|   ├─ Task 1 (1000 Hz): VOLKAN-II 2-Eksen Kaskad Stabilizasyon + AKKOR 360° Radar/APS  |
|   ├─ Task 2 ( 200 Hz): 3B Kalman Hedef Takibi + Mahalanobis LRF Clutter Gating        |
|   ├─ Task 3 ( 100 Hz): 120mm L/55 RK4 Dış Balistik (APFSDS-T / HEAT-MP / HE-FRAG)     |
|   ├─ Task 4 (  50 Hz): Çift Kanal Lockstep Emniyet Oylaması & Hunter-Killer Hakemi    |
|   └─ Task 5 (  10 Hz): CBIT Sağlık İzleme & MIL-STD-1553B Durum Telemetrisi           |
|                                                                                       |
|  [ Çift Yedekli MIL-STD-1553B Veri Yolu (Bus A / Bus B Otomatik Failover + Parity) ]  |
|   RT1: VOLKAN-II FCS  |  RT2: AKKOR APS  |  RT3: INS/IMU  |  RT4: GPS/CITV/LRF | RT5  |
+------------------------------------+--------------------------------------------------+
                                     | HAL Soyutlama Katmanı (hal_platform.h)
                 +-------------------+-------------------+
                 v                                       v
+----------------------------------+   +-----------------------------------------------+
|  ARM Cortex-M4F Bare-Metal BSP   |   | C++20 6-DOF Tank/Arazi/Tehdit HIL Simülatörü  |
|  - STM32F407VG Linker (.ld)      |   | - 0–65 km/s Engebeli Arazi + 120mm Geri Tepme |
|  - FPU + 1 kHz SysTick + DWT     |   | - Hareketli Hedef + ATGM/RPG 3B Tehdit Fiziği |
|  - IWDG Watchdog + Statik SRAM   |   | - Canlı Qt 6/QML Nişancı + AKKOR Radar Konsol |
+----------------------------------+   +-----------------------------------------------+
```

---

## Öne Çıkan Gömülü Mühendislik Yetkinlikleri

1. **Sıfır-Heap Rate-Monotonic Gerçek Zamanlı Zamanlayıcı (`firmware/rtos/`):**
   - `malloc`/`free` kullanmadan 5 periyodik gerçek zamanlı görevin faz-kaydırmalı (`0..4 ms`) çizelgelenmesi (`Liu-Layland U = %32.85`), görev bazlı WCET takibi ve kritik deadline aşımında donanım watchdog beslemesinin kesilmesi.
2. **Çift Yedekli MIL-STD-1553B Veri Yolu (`firmware/bus/`):**
   - 16-bit Komut/Durum/Veri kelimeleri, tek eşlik (`odd parity`), `BC→RT`, `RT→BC`, `RT→RT` (AKKOR `RT2 →` VOLKAN-II `RT1`), Bus Monitor dairesel kayıt ve Bus A arızasında Bus B'ye kesintisiz otomatik geçiş.
3. **VOLKAN-II Sınıfı Atış Kontrol & 2-Eksen Stabilizasyon (`firmware/fcs/`):**
   - **Kaskad Konum + Hız PI + Jiro İvme İleri Beslemesi + Kalman Hedef Hızı İleri Beslemesi** ile 40 km/s engebeli arazide **`0.196 mrad` RMS** stabilizasyon hassasiyeti.
   - **120 mm L/55 RK4 Dış Balistik:** `APFSDS-T` (1720 m/s), `HEAT-MP` (1140 m/s), `HE-FRAG` (950 m/s); barut sıcaklığı, namlu EFC aşınması, hava yoğunluğu, yan rüzgar, yan eğim (cant) ve hareketli hedef önleme açısı.
   - **Çift Kanal Lockstep Emniyet & Hunter-Killer:** Bağımsız Kanal A/B oylaması, arka motor güvertesi (`±35°`) dinamik `+3°` yükseliş sınırlaması, `Coincidence Gate (< 0.35 mrad)` ve Komutan Öncelikli Müdahale / CITV Devir.
4. **AKKOR Sınıfı Hard-Kill APS & Otomatik Karşı-Ateş Yönlendirme (`firmware/aps/`):**
   - 3B En Yakın Yaklaşma (CPA) ıska mesafesi ayrımı (`> 4.5 m` zararsız geçen roketlere mühimmat harcamaz), **`1 ms`** önleme zarfı tepki süresi, yakın dost piyade / açık kapak Blast-Zone güvenlik kilidi (Soft-Kill sis havanına otomatik geçiş) ve tehdit kaynağına `MIL-STD-1553B` üzerinden otomatik kule yönlendirme.
5. **ARM Cortex-M4F Bare-Metal BSP (`firmware/bsp/cortex_m4/`):**
   - Gerçek `altay_ecu_cm4.ld` linker script'i (`1 MB Flash / 128 KB SRAM`), `startup_cm4.c`, FPU etkinleştirme, `SysTick` 1 kHz kesmesi ve `arm-none-eabi-gcc` CMake cross-compile toolchain dosyası.
6. **Derinlemesine Güvenlik Sertleştirmesi (Defense-in-Depth Hardening):**
   - **Sensör `NaN/Inf` Koruması:** Bozuk IMU/LRF ölçümlerinde 0 tork güvenli duruş, integratör zehirlenmesi engeli.
   - **AKKOR M-of-N Kinematik Anti-Spoofing:** Tek-karelik RF/EW sahte hedefleri ve fiziksel olarak imkânsız sıçramaları reddederek mühimmat boşaltma (DoS) saldırısını önler (`3 ms` tepki).
   - **MIL-STD-1553B Anti-Replay & Anahtarlı MAC:** Kritik `RT2→RT1 (SA4)` mesajlarında 16-bit monotonik sayaç + anahtarlı CRC-16/CCITT doğrulaması.
   - **ARM Cortex-M4F Donanım MPU + Stack Canary + Flash PBIT:** SRAM Execute-Never (`XN`), 32 baytlık donanım stack taşma kalkanı (`MemManage_Handler`) ve açılış Flash CRC-16 bütünlük denetimi.
   - **HIL UDP `HMAC-SHA256` Kimlik Doğrulaması:** 256-bit oturum anahtarı ve sabit-zamanlı `HMAC-SHA256` + anti-replay sayaç koruması.
7. **Canlı Qt 6 / QML Nişancı Nişangahı + 360° AKKOR Radar + HIL Konsolu (`apps/turret_hmi/`):**
   - 6-DOF arazi ufkuna karşı sabitlenen nişangah, canlı `1 kHz` stabilizasyon hata osiloskopu, 360° AKKOR radar ekranı, ATGM/RPG/Bus-A/Lockstep arıza enjektörleri.

---

## Kurulum, Derleme ve Çalıştırma

```powershell
# 1. C11 Firmware + C++20 6-DOF HIL Derleme (Strict -Werror)
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build

# 2. V&V Doğrulama Testleri (CTest) ve 10 sn 1 kHz HIL Benchmark
ctest --test-dir build --output-on-failure -V
.\build\altay_hil_runner.exe --benchmark

# 3. Statik Analiz (cppcheck C11)
cppcheck --std=c11 --enable=warning,style,performance,portability --error-exitcode=1 `
  -I firmware/common/include -I firmware/rtos/include -I firmware/bus/include `
  -I firmware/fcs/include -I firmware/aps/include -I firmware/ecu/include `
  firmware/common/src firmware/rtos/src firmware/bus/src `
  firmware/fcs/src firmware/aps/src firmware/ecu/src

# 4. Canlı Qt 6 / QML ALTAY Nişancı + AKKOR APS HIL Konsolu
python -m pip install -r requirements.txt
powershell -ExecutionPolicy Bypass -File .\start_altay_ecu.ps1

# 5. ARM Cortex-M4F Bare-Metal Cross-Compile (arm-none-eabi-gcc kurulu ortamda)
cmake -B build-arm -G Ninja -DCMAKE_TOOLCHAIN_FILE=firmware/bsp/cortex_m4/arm-none-eabi-cm4.cmake -DALTAY_BUILD_ARM_FIRMWARE=ON -DALTAY_BUILD_HOST_SIM=OFF
cmake --build build-arm
```

---

## Doğrulama ve Ölçüm Sonuçları

| Test / Metrik | Kapsam | Ölçülen Sonuç |
| :--- | :--- | :--- |
| **CTest V&V (`VV_01` → `VV_04`)** | RM-RTOS, MIL-STD-1553B, RK4 Balistik, Kalman, Lockstep, AKKOR APS, 6-DOF HIL, **Red-Team Güvenlik Sertleştirmesi** | **4 / 4 Suit (11/11 Senaryo) PASS (%100)** |
| **Engebeli Arazi 1 kHz Stabilizasyon** | 40 km/s engebeli arazi + hareketli hedef takibi + 120 mm atış | **RMS `0.196 mrad`** (`< 0.35 mrad` kapı) · **Hedef İsabeti: 1/1** |
| **AKKOR Hard-Kill APS & Auto-Slew** | ATGM-Kornet önleme, 12 m ıska ayrımı, piyade blast kilidi, `RT2→RT1` auto-slew | **Tepki: `1 ms`** (`< 5 ms`) · **0 Gövde İsabeti** |
| **10 sn (10.000 tik @ 1 kHz) Benchmark** | Tam ECU + 6-DOF fizik + 23.100 MIL-STD-1553B işlemi + Bus A→B failover | **`10.54 ms`** (`1.05 µs/tik`) · **WCET `82 µs` · 0 Overrun** |
| **Statik Analiz & Derleyici Güvenliği** | `cppcheck` + GCC `-Wall -Wextra -Wpedantic -Wconversion -Wshadow -Wdouble-promotion -Werror` | **0 Hata · 0 Uyarı** |
| **Qt 6 / QML Canlı UDP HIL Konsolu** | `PySide6` QML + canlı 1 kHz HIL UDP (`47600/47601`) | **0 QML Uyarısı · Canlı Doğrulandı** |

---

## Teknik Dokümantasyon
- [Sistem Gereksinimleri, V&V İzlenebilirlik & MIL-STD-882E Tehlike Matrisi (docs/SRS.md)](docs/SRS.md)
- [Yazılım Mimari, RTOS Zamanlama & Kontrol Tasarım Belgesi (docs/SDD.md)](docs/SDD.md)
- [Arayüz Kontrol Belgesi — MIL-STD-1553B & HIL UDP (docs/ICD.md)](docs/ICD.md)
