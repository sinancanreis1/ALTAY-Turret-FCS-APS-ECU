# Arayüz Kontrol Belgesi (ICD) — MIL-STD-1553B & HIL UDP Protokolü

## 1. MIL-STD-1553B Uzak Terminal (RT) Adres Haritası

| RT Adresi | Alt Sistem | Rol |
| :---: | :--- | :--- |
| **BC / RT 1** | VOLKAN-II Atış Kontrol Bilgisayarı | Bus Controller & Birincil Görev RT |
| **RT 2** | AKKOR Aktif Koruma Sistemi (APS) | 360° Radar & Karşı-Tedbir Kontrolcüsü |
| **RT 3** | INS / Gövde & Kule Çift Jiro IMU | Atalet ve Açısal Hız Ölçümleri |
| **RT 4** | Nişancı (GPS) / Komutan (CITV) / LRF | Optik Nişan Hattı ve Lazer Mesafe |
| **RT 5** | Elektrikli Kule & Namlu Sürücü Amplifikatörü | Yanca/Yükseliş Tork Komut Alıcısı |

---

## 2. MIL-STD-1553B Alt Adres (SA) ve Kelime Yerleşimi

| Transfer | Kaynak → Hedef | SA | Kelime Sayısı | Periyot | Kelime Formatı (16-bit + Tek Eşlik) |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **MSG-01** | `RT3 → BC` | `SA 1` | 6 | 1 ms (1 kHz) | `W0`: Hull Yaw, `W1`: Pitch, `W2`: Roll, `W3`: Turret Rel Az, `W4`: Gun Rel El, `W5`: Hull Yaw Rate (`int16`, ölçek `0.1 mrad`) |
| **MSG-02** | `BC → RT5` | `SA 3` | 2 | 1 ms (1 kHz) | `W0`: Azimuth Torque Cmd (`int16 Nm`), `W1`: Elevation Torque Cmd (`int16 Nm`) |
| **MSG-03** | `RT4 → BC` | `SA 2` | 4 | 5 ms (200 Hz) | `W0`: LRF Valid (`0/1`), `W1`: Slant Range (`uint16 m`), `W2`: Target LOS Az (`0.1 mrad`), `W3`: Target LOS El (`0.1 mrad`) |
| **MSG-04** | `RT2 → RT1` | `SA 4` | 5 | 20 ms (50 Hz) | `W0`: Auto-Slew Cue (`0/1`), `W1`: Origin Az (`0.1 mrad`), `W2`: Origin El (`0.1 mrad`), `W3`: Rolling Seq (`uint16`), `W4`: Keyed CRC-16 MAC |
| **MSG-05** | `BC → RT1` | `SA 6` | 4 | 100 ms (10 Hz) | `W0`: Fire State, `W1`: HK Mode, `W2`: APS Ammo (`L | R<<8`), `W3`: CBIT Magic (`0xA55A` OK / `0xDEAD` FAULT) |

---

## 3. HIL UDP Telemetri & Komut Arayüzü (Localhost)
- **Telemetri Akışı (ECU/HIL → Qt 6 HMI):** `UDP 127.0.0.1:47600` (50 Hz JSON paketi — her çerçeve 20 adet 1 ms gerçek zamanlı ECU tiki içerir).
- **Operatör & Arıza Enjeksiyon Komutları (Qt 6 HMI → ECU/HIL):** `UDP 127.0.0.1:47601`
  - Oturum kimlik doğrulamalı çerçeve formatı: `AUTH <monotonic_seq> <hmac_sha256_tag16> <COMMAND>` (oturum anahtarı `ALTAY_HIL_SESSION_KEY` ortam değişkeni ile paylaşılır; imzasız, bozuk veya eski `seq` içeren paketler sabit-zamanlı doğrulamayla reddedilir).
  - Desteklenen komutlar: `MASTER_ARM <0|1>`, `FIRE`, `STAB <0|1>`, `AMMO <0|1|2>`, `CITV_HANDOVER <0|1> <az_deg>`, `SPAWN_ATGM <az_deg>`, `SPAWN_RPG <az_deg>`, `SPAWN_MISS <az_deg>`, `RELOAD_APS`, `INFANTRY <0|1>`, `HATCHES <0|1>`, `BUS_A_FAULT <0|1>`, `LOCKSTEP_FAULT <0|1>`, `CLEAR_FAULT`, `SPEED <kph>`, `ROUGH <0..1.5>`, `RESET`.
