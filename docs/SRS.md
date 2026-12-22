# Sistem Gereksinimleri Belgesi (SRS) & Tehlike Analizi — ALTAY Kule Görev ECU (VOLKAN-II FCS + AKKOR APS)

## 1. Kapsam ve Standart Referansları
Bu belge, ALTAY Ana Muharebe Tankı (AMT) sınıfı birleşik **Kule Görev Bilgisayarı (Turret Mission ECU)** gömülü yazılımının fonksiyonel, gerçek zamanlı ve güvenlik-kritik gereksinimlerini tanımlar.
- **Yazılım Güvenilirliği:** DO-178C (DAL-B eşdeğeri determinizm) / MISRA-C:2012 (sıfır dinamik bellek, sınırlı döngüler)
- **Sistem Güvenliği:** MIL-STD-882E / IEC 61508 (Çift kanal lockstep oylama, hata-emniyetli kilitlenme)
- **Askeri Veri Yolu:** MIL-STD-1553B (Çift Yedekli Bus A/B, BC/RT/BM)

---

## 2. Gereksinim ve Doğrulama (V&V) İzlenebilirlik Matrisi

| Gereksinim ID | Kategori | Gereksinim Özeti | Hedef Metrik | Doğrulama Testi | Sonuç |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **SRS-RTOS-001** | Gerçek Zaman | 5 periyodik görev Rate-Monotonic öncelik sırasıyla 1 kHz taban tikte çalıştırılmalıdır. | Liu-Layland U < %69 (`%32.85`) | `VV_01_RTOS_MIL1553B` | **PASS** |
| **SRS-RTOS-002** | Watchdog | Kritik görev zaman aşımı (overrun) halinde donanım watchdog beslemesi kesilmelidir. | 0 kaçak besleme | `VV_01_RTOS_MIL1553B` | **PASS** |
| **SRS-1553-001** | Veri Yolu | 16-bit Komut/Durum/Veri kelimeleri tek eşlik (odd parity) ile doğrulanmalıdır. | %100 tek-bit hata tespiti | `VV_01_RTOS_MIL1553B` | **PASS** |
| **SRS-1553-002** | Yedeklilik | MIL-STD-1553B Bus A fiziksel arızasında Bus B'ye kesintisiz failover yapılmalıdır. | 0 paket kaybı, 1 failover | `VV_01_RTOS_MIL1553B` | **PASS** |
| **SRS-FCS-001** | Stabilizasyon | 40 km/s engebeli arazide 2 eksenli stabilizasyon RMS hatası `< 0.35 mrad` olmalıdır. | Ölçülen: **`0.196 mrad`** | `VV_03_Safety_AKKOR_HIL_E2E` | **PASS** |
| **SRS-FCS-002** | Mekanik Koruma | Kule arka motor güvertesi (`±35°`) üzerindeyken namlu yükselişi `+3°` altına inemez. | Dinamik `-8° → +3°` kilidi | `VV_02_FCS_Ballistics_Kalman` | **PASS** |
| **SRS-BAL-001** | Dış Balistik | 120 mm L/55 (`APFSDS-T`, `HEAT-MP`, `HE-FRAG`) RK4 integrasyonu + rüzgar/eğim/önleme. | 2000 m APFSDS TOF `1.18 s` | `VV_02_FCS_Ballistics_Kalman` | **PASS** |
| **SRS-TRK-001** | Kalman Takip | 3B Kalman filtresi hareketli hedef hızını yakınsamalı, LRF gürültüsünü Mahalanobis kapısı ile reddetmelidir. | `15.00 m/s` hız tahmini, %100 outlier reddi | `VV_02_FCS_Ballistics_Kalman` | **PASS** |
| **SRS-SAF-001** | Lockstep Emniyet | Kanal A ve Kanal B atış izinleri uyuşmazsa `FAULT_LOCKSTEP` kilitlenip solenoid kesilmelidir. | 0 istenmeyen ateşleme | `VV_03_Safety_AKKOR_HIL_E2E` | **PASS** |
| **SRS-APS-001** | AKKOR Hard-Kill | 3B CPA ıska mesafesi `> 4.5 m` olan mühimmatta karşı-tedbir harcanmamalı, ölümcül ATGM `< 5 ms` tepkiyle önlenmelidir. | **`1 ms`** tepki, 0 gövde isabeti | `VV_03_Safety_AKKOR_HIL_E2E` | **PASS** |
| **SRS-APS-002** | Blast Güvenliği | Yakın dost piyade veya açık kapak varken Hard-Kill engellenip Soft-Kill sis havanı tetiklenmelidir. | %100 Hard-Kill engeli | `VV_03_Safety_AKKOR_HIL_E2E` | **PASS** |
| **SRS-INT-001** | Karşı-Ateş Slew | AKKOR tehdit kaynağını `MIL-STD-1553B RT2→RT1` ile VOLKAN-II'ye aktarıp kuleyi otomatik yönlendirmelidir. | Otomatik `AKKOR_AUTO_SLEW` | `VV_03_Safety_AKKOR_HIL_E2E` | **PASS** |
| **SRS-SEC-001** | Sensör Sanitizasyon | Bozuk sensörden gelen `NaN/Inf` değerleri integratörleri zehirlemeden reddedilip 0 tork güvenli moda geçilmelidir. | 0 `NaN` yayılımı | `VV_04_Security_Hardening` | **PASS** |
| **SRS-SEC-002** | EW Anti-Spoofing | AKKOR, tek-kare RF decoy veya kinematik süreksiz (teleport) sahte hedeflere karşı-tedbir harcamamalıdır. | 3-tik M-of-N (`≤ 3 ms` tepki) | `VV_04_Security_Hardening` | **PASS** |
| **SRS-SEC-003** | 1553B Anti-Replay | Kritik `RT2→RT1 (SA4)` mesajları 16-bit monotonik sayaç + anahtarlı CRC-16 MAC ile doğrulanmalıdır. | %100 replay/tahrifat reddi | `VV_04_Security_Hardening` | **PASS** |
| **SRS-SEC-004** | MPU & UDP HMAC | ARM Cortex-M4F MPU (`XN` SRAM + 32B Stack Guard) + Flash PBIT CRC-16 + HIL UDP `HMAC-SHA256`. | 0 yetkisiz/replay komut | `VV_04` + Canlı E2E | **PASS** |

---

## 3. MIL-STD-882E Güvenlik ve Tehlike Analizi (Hazard Matrix)

| Tehlike ID | Tehlike Tanımı | Şiddet | Önleyici Yazılım Mekanizması |
| :--- | :--- | :--- | :--- |
| **HAZ-01** | İstenmeyen 120 mm top ateşlemesi (tek-nokta MCU arızası) | Catastrophic (I) | Çift Kanal (A+B) bağımsız ters-mantık oylaması + kilitli `FAULT_LOCKSTEP` (yalnızca `SAFE` konumunda sıfırlanabilir). |
| **HAZ-02** | Kule arkasında namlunun motor güvertesine çarpması | Critical (II) | `altay_stab_min_elevation_rad()` dinamik `+3°` alt sınır + Coincidence Gate & atış engeli (`ALTAY_INH_DECK_NO_FIRE`). |
| **HAZ-03** | Yakın dost piyade / açık kapak varken AKKOR parçacık tesiri | Catastrophic (I) | `blast_inhibit_active` donanım interlock hattı Hard-Kill lançerlerini keser, Soft-Kill sis havanına düşer. |
| **HAZ-04** | MIL-STD-1553B veri yolu hasarı (şarapnel / EMI) | Critical (II) | Çift yedekli Bus A/B otomatik geçiş + her 16-bit kelimede tek eşlik (odd parity) denetimi. |
| **HAZ-05** | 1 kHz kontrol döngüsünün kilitlenmesi | Critical (II) | Sabit bellek, dinamik tahsis yok, WCET bütçe izleme ve donanım IWDG watchdog kesintisi. |
