# Yazılım Mimari ve Tasarım Belgesi (SDD) — ALTAY Turret Mission ECU

## 1. Katmanlı Gömülü Mimari (HAL İzolasyonu)
Aynı sıfır-heap C11 çekirdek (`libaltay_firmware.a`), donanım soyutlama katmanı (`hal_platform.h`) sayesinde iki farklı hedefte kaynak kodu değişmeden çalışır:
1. **Hedef Silicon (ARM Cortex-M4F / STM32F407VG sınıfı):** `firmware/bsp/cortex_m4/` altında gerçek `startup_cm4.c`, FPU (`CPACR`), 1 kHz `SysTick`, `DWT_CYCCNT` mikrosaniye sayacı, `IWDG` watchdog ve `altay_ecu_cm4.ld` (1 MB Flash / 128 KB SRAM) ile `.elf`/`.bin` üretir.
2. **Host 6-DOF HIL Simülatörü (Windows / Linux):** `hil_sim/` C++20 6-DOF tank arazi/kule/ATGM fizik motoru ile 1000 Hz kapalı döngü doğrulama ve Qt 6 QML konsolu.

```mermaid
flowchart TB
    subgraph RTOS["1 kHz Rate-Monotonic Statik RTOS (Zero-Heap C11)"]
        T1["Task 1 (1000 Hz): 2-Eksen Stabilizasyon + AKKOR APS Radar"]
        T2["Task 2 (200 Hz): 3B Kalman Hedef Takip + Mahalanobis Gate"]
        T3["Task 3 (100 Hz): 120mm L/55 RK4 Dış Balistik Bilgisayarı"]
        T4["Task 4 (50 Hz): Çift Kanal Lockstep Emniyet + Hunter-Killer"]
        T5["Task 5 (10 Hz): CBIT & MIL-STD-1553B Durum Yayını"]
    end
    BUS["Çift Yedekli MIL-STD-1553B Veri Yolu (Bus A / Bus B)"]
    HAL["HAL Soyutlama Katmanı (hal_platform.h)"]
    ARM["ARM Cortex-M4F BSP (SysTick / DWT / IWDG / .ld)"]
    HIL["C++20 6-DOF Tank & Tehdit HIL + Qt 6 QML HMI"]

    RTOS <--> BUS
    RTOS --> HAL
    HAL --> ARM
    HAL --> HIL
```

---

## 2. 1 kHz Rate-Monotonic Zamanlama Bütçesi (Liu & Layland Analizi)
Faz kaydırmalı (`phase_ticks = 0, 1, 2, 3, 4`) statik çizelgeleme ile harmonik pikler engellenir:

| Öncelik | Görev Adı | Periyot | Frekans | Faz | Bütçe (WCET) | Kullanım ($C_i/T_i$) | Kritik |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| 0 | `STAB_APS_1KHZ` | 1 ms | 1000 Hz | 0 ms | 250 µs | 25.00% | Evet |
| 1 | `KALMAN_200HZ` | 5 ms | 200 Hz | 1 ms | 200 µs | 4.00% | Evet |
| 2 | `BALLIST_100HZ` | 10 ms | 100 Hz | 2 ms | 300 µs | 3.00% | Hayır |
| 3 | `SAFETY_HK_50HZ` | 20 ms | 50 Hz | 3 ms | 150 µs | 0.75% | Evet |
| 4 | `CBIT_1553_10HZ` | 100 ms | 10 Hz | 4 ms | 100 µs | 0.10% | Hayır |
| **Toplam** | — | — | — | — | — | **%32.85** (< %74.3 RM sınırı) | — |

---

## 3. VOLKAN-II Kaskad 2-Eksen Stabilizasyon Kontrol Kanunu
- **Dış Konum Döngüsü ($\omega_p \approx 12\text{ rad/s}$):** Eylemsiz nişan hattı hatası + Kalman hedef açısal hız ileri beslemesi (`cmd_az_rate_ff = v_cross / R`) sayesinde hareketli hedeflerde sıfıra yakın takip gecikmesi.
- **İç Eylemsiz Hız Döngüsü ($\omega_v \approx 45\text{ rad/s}$):** Dış döngüden >3.5 kat hızlı PI + anti-windup kontrolcü (`> 65°` faz marjı).
- **Gövde Jiro İvme İleri Beslemesi:** $\tau_{ff} = -K_f (J \dot{\omega}_{hull} + B \omega_{hull})$ ile arazi tümsek/çukur darbeleri konum hatası oluşmadan bastırılır.

---

## 4. AKKOR APS ↔ VOLKAN-II Karşı-Ateş Entegrasyonu
1. `task_1000hz_stab_and_aps` 3B en yakın yaklaşma (CPA) hesabıyla `miss_distance <= 4.5 m` ölümcül tehdidi ayırır.
2. Tehdit `6..34 m` / `TTI <= 0.15 s` önleme zarfına girdiğinde `1 ms` içinde Sol/Sağ döner lançeri ateşler.
3. Aynı anda tehdidin fırlatıldığı yön vektörü (`origin_az`, `origin_el`) `MIL-STD-1553B RT2 -> RT1 (SA4)` üzerinden VOLKAN-II'ye iletilir ve Hunter-Killer hakemi kuleyi otomatik `ALTAY_HK_APS_COUNTERFIRE_SLEW` moduna alır.

---

## 5. Derinlemesine Savunma (Defense-in-Depth) Güvenlik Sertleştirmeleri
- **Sensör `NaN/Inf` Koruması:** `stabilizer.c`, `ballistics.c`, `kalman_tracker.c` ve `akkor_aps.c` girişlerinde tüm `float` ölçümler `altay_isfinite_f()` ile denetlenir; bozuk sensör tork çıkışını sıfırlar ve CBIT bayrağını düşürür.
- **AKKOR M-of-N Kinematik Süreklilik (EW Anti-Spoofing):** Her radar izi, ateşleme ve Auto-Slew öncesinde 3 ardışık 1 ms taramada fiziksel hız-konum sürekliliğini (`jump <= 2.5 m`) doğrulamak zorundadır.
- **MIL-STD-1553B Uygulama Katmanı MAC & Anti-Replay:** `mil1553_sec_seal()` / `mil1553_sec_verify()` fonksiyonları kritik `SA4` mesajlarına 16-bit monotonik sayaç + anahtarlı CRC-16/CCITT etiketi ekler.
- **ARM Cortex-M4F Donanım MPU & Stack Canary:** `startup_cm4.c` Flash'ı salt-okunur/çalıştırılabilir, SRAM'i **Execute-Never (`XN=1`)**, yığın tabanındaki 32 baytlık koruma bölgesini **No-Access** olarak yapılandırır (`MemManage_Handler` güvenli duruş + `g_canary_head/tail` + açılış Flash PBIT CRC-16).
- **HIL UDP `HMAC-SHA256` Oturum Kimlik Doğrulaması:** `hmi_app.py` oturum başına 256-bit rastgele anahtar üretir (`ALTAY_HIL_SESSION_KEY`), `apps/hil_runner/main.cpp` sabit-zamanlı `HMAC-SHA256` ve artan `seq` denetimiyle sahte/tekrarlı yerel UDP paketlerini reddeder.
