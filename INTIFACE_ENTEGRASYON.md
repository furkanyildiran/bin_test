# ESP32-S3 → Intiface (buttplug.io) WebSocket Entegrasyonu

Bu doküman, ESP32-S3 projesini Intiface uygulamasına WebSocket üzerinden bağlayıp
titreşim komutu gönderme sürecini özetler. Sohbet kapatıldığında kaldığın yerden
devam edebilmen için hazırlanmıştır.

---

## 1. Genel Mimari

- **Intiface** = WebSocket **sunucusu** (varsayılan `ws://<bilgisayar_ip>:12345/buttplug`).
- **ESP32-S3** = WebSocket **istemcisi**; Intiface'e bağlanır ve JSON (buttplug protokolü) komutları gönderir.
- ESP32 ile Intiface'i çalıştıran bilgisayar **aynı LAN ağında** olmalı.

Buttplug komut akışı:
1. `RequestServerInfo` → sunucuya bağlan
2. `StartScanning` → cihazları tara
3. Cihaz eklenince / `ScanningFinished` gelince → `VibrateCmd` gönder

---

## 2. Yapılan Değişiklikler

### `platformio.ini`
```ini
[env:esp32-s3-devkitc-1]
platform = espressif32
board = esp32-s3-devkitc-1
framework = espidf
monitor_speed = 115200
```

### `components/esp_websocket_client/`
- `esp_websocket_client` bileşeni buraya **elle gömüldü**.
- Sebep: PlatformIO, `idf_component.yml` için IDF bileşen yöneticisini çalıştırmıyor;
  bu yüzden `lib_deps` veya `idf_component.yml` işe yaramadı.
- Bileşen kaynağı: `espressif/esp-protocols` deposu → `components/esp_websocket_client`
  (registry: `espressif/esp_websocket_client`, indirilen sürüm ~1.8.0).

### `src/main.c`
Sıfırdan yazıldı. İçerik: WiFi bağlantısı + WebSocket istemcisi + buttplug komutları.

---

## 3. `src/main.c` — Önemli Noktalar

- Başındaki `#define`'lar yapılandırma için:
  - `WIFI_SSID`, `WIFI_PASS`
  - `INTIFACE_HOST` (bilgisayarın LAN IP'si, örn. `192.168.1.100`)
  - `INTIFACE_PORT` (12345), `INTIFACE_PATH` (`/buttplug`)
  - `VIBRATE_DEVICE_INDEX` (0), `VIBRATE_SPEED` (0.0–1.0)
- WebSocket API akışı (bu bileşen sürümünde):
  1. `esp_websocket_client_init(&ws_cfg)`
  2. `esp_websocket_register_events(ws, WEBSOCKET_EVENT_ANY, handler, NULL)`
  3. `esp_websocket_client_start(ws)`
  - NOT: `esp_websocket_client_start` bir **handle** alır, config değil.
  - NOT: fonksiyon adı `esp_websocket_register_events` (client_register değil).

### Gönderilen JSON'lar
```json
{"RequestServerInfo":{"Id":1,"ClientName":"ESP32-S3","MessageVersion":3}}
{"StartScanning":{"Id":2}}
{"VibrateCmd":{"Id":3,"DeviceIndex":0,"Speeds":[{"Index":0,"Speed":0.50}]}}
```

---

## 4. Kullanmadan Önce Yapılacaklar

1. `src/main.c` içindeki `#define` değerlerini düzenle (WiFi, PC IP, port/path, hız).
2. Intiface'de **WebSocket Server**'ı aç (port 12345, path `/buttplug`).
3. ESP32 ile PC aynı ağda olmalı.
4. Yükle: `pio run -t upload`
5. Seri log: `pio device monitor` (115200 baud)

---

## 5. Doğrulama / Derleme

- Derleme başarılı: `pio run` → SUCCESS
  - RAM: ~11.3%, Flash: ~82.5%
- Flash uyarısı: "Expected 8MB, found 2MB" → kartın flash boyutu 2MB algılanıyor;
  gerekirse `sdkconfig.defaults` içinde flash boyutunu ayarla.

---

## 6. Sık Karşılaşılan Sorunlar

| Sorun | Çözüm |
|-------|-------|
| `esp_websocket_client.h: No such file` | Bileşen `components/esp_websocket_client/` içinde olmalı; `.pio` temizlenip `pio run`. |
| `idf_component.yml` okunmuyor | PlatformIO IDF bileşen yöneticisini çalıştırmaz; bileşeni `components/` altına göm. |
| `esp_websocket_client_start` tip hatası | Önce `init` + `register_events`, sonra `start(handle)`. |
| Bağlanamıyor | PC IP/port/path doğru mu, aynı ağda mı, Intiface WebSocket açık mı kontrol et. |

---

## 7. Sonraki Adımlar (Fikirler)

- `VibrateCmd` yerine protokol v3 `ScalarCmd` kullan.
- Titreşim süresi/gecikmesi ekle (örn. N saniye sonra `StopVibrateCmd` / `ScalarCmd` 0 hız).
- Birden fazla cihaz/motor kontrolü.
- Buttplug `MessageVersion` uyumluluğunu Intiface sürümüne göre ayarla.
- WiFi kimlik bilgilerini `sdkconfig` veya NVS'den okumaya taşı.

---

## 8. Hızlı Komutlar

```powershell
pio run              # derle
pio run -t upload    # yükle
pio device monitor   # seri izleme (115200)
```