# Robotaksi — MQTT / ESP-NOW Mimarisi

```
PC --MQTT/Ethernet--> Servo kart --ESP-NOW--> Ana kart (motor)
PC <--MQTT/Ethernet-- Servo kart <--ESP-NOW-- Ana kart (motor)
```

Ana kart artık WiFi router gerekmeden sürülebiliyor: tüm komutlar ve geri
bildirim, servo kartın Ethernet↔ESP-NOW köprüsünden geçiyor.

## Kurulum

1. Broker: `sudo apt install mosquitto mosquitto-clients && sudo systemctl enable --now mosquitto`
2. [servo.ino:45](servo.ino#L45) içindeki `MQTT_BROKER_IP`'yi ayarla.
3. Arduino IDE'de `PubSubClient` kütüphanesini kur.
4. `servo.ino` ve `Robotaksi_2025_mDNS_11x1.ino` **ayrı sketch klasörlerinde**
   derlenmeli (ikisi de `setup()`/`loop()` tanımlıyor).

## Komut topic'leri (PC → Servo kart → ESP-NOW → Ana kart)

| Topic | Payload | Örnek |
|---|---|---|
| `/oGaca/surus` | `SN` + 4 haneli komut | `SN0500` |
| `/oGaca/diferansiyel` | `1` / `0` | açık / kapalı |
| `/oGaca/sinyal` | `sol` / `sag` / `kapali` | manuel sinyal |
| `/oGaca/farlar` | `1` / `0` | açık / kapalı |

Servo kartın kendi 6 servosu ve enkoderleri için ayrıca `/oGaca/komut`,
`/oGaca/yanit`, `/oGaca/sol-encoder`, `/oGaca/sag-encoder` topic'leri var
(bkz. aşağıdaki "Servo komutları" bölümü).

## Geri bildirim topic'leri (Ana kart → ESP-NOW → Servo kart → PC)

| Topic | Değer |
|---|---|
| `/oGaca/geri-bildirim/mod` | `otonom` / `manuel` |
| `/oGaca/geri-bildirim/hiz-sol` | sol arka motor hızı |
| `/oGaca/geri-bildirim/hiz-sag` | sağ arka motor hızı |
| `/oGaca/geri-bildirim/son-komut-ms` | son komutun `millis()` zaman damgası |
| `/oGaca/geri-bildirim/diferansiyel` | `acik` / `kapali` |
| `/oGaca/geri-bildirim/sinyal` | `sol` / `sag` / `kapali` |
| `/oGaca/geri-bildirim/farlar` | `acik` / `kapali` |

200ms'de bir yayınlanır.

## Örnek

```bash
mosquitto_sub -h 192.168.3.100 -t "/oGaca/geri-bildirim/#" -v
mosquitto_pub -h 192.168.3.100 -t /oGaca/surus -m "SN0500"
mosquitto_pub -h 192.168.3.100 -t /oGaca/sinyal -m "sol"
mosquitto_pub -h 192.168.3.100 -t /oGaca/diferansiyel -m "1"
```

```python
import paho.mqtt.client as mqtt

c = mqtt.Client()
c.connect("192.168.3.100", 1883)

c.on_message = lambda cl, ud, m: print(m.topic, m.payload.decode())
c.subscribe("/oGaca/geri-bildirim/#")

c.publish("/oGaca/surus", "SN0500")
c.publish("/oGaca/sinyal", "sag")
c.publish("/oGaca/farlar", "1")

c.loop_forever()
```

## Güvenlik

Ana kart, en son sürüş komutundan 500ms geçtiyse (bağlantı koptuysa)
otomatik durur — `ESP_NOW_KOMUT_ZAMAN_ASIMI_MS` ile ayarlanır
(Robotaksi_2025_mDNS_11x1.ino).

## Bilinen eksik: Farlar pini

Ana karttaki tüm kullanılabilir GPIO'lar zaten dolu; farlar komutu
yazılımda hazır ama `FAR_PIN` şu an `-1` (devre dışı). Gerçek pimi
[Robotaksi_2025_mDNS_11x1.ino:257](Robotaksi_2025_mDNS_11x1.ino#L257)
içine yazınca aktif olur.

## Servo komutları

| Topic | Payload | Yanıt |
|---|---|---|
| `/oGaca/komut` | `S<1-6>,<500-2500>` veya `ENC` | `/oGaca/yanit` |
| `/oGaca/sol-encoder` | — | sol enkoder, 100ms'de bir |
| `/oGaca/sag-encoder` | — | sağ enkoder, 100ms'de bir |

## Lisans ve izin

Telif hakkı (c) 2027 Muhammed Okbi. Bu proje [Muhammed Okbi Lisansı 1.0](LICENSE) ile paylaşılır.

- **Kişisel kullanım:** ticari olmayan, kendi başına kullanım serbesttir.
- **Okul, üniversite, araştırma ve kurumlar:** ya Muhammed Okbi adı görünür biçimde yazılır ya da önceden yazılı izin alınır.
- **Paylaşma:** değiştirilmiş olsa bile her kopyada lisans ve şu satır kalır:
  `Copyright (c) 2027 Muhammed Okbi (https://github.com/Muhammedokbi)`
- **Ticari kullanım:** para kazanmak için veya şirkette kullanmadan önce yazılı izin şarttır.
- **İzin için iletişim:** [https://muhammedokbi.github.io/profile/](https://muhammedokbi.github.io/profile/)
- Başkalarına ait kütüphane, model, görsel ve yazı tipleri bu lisansa girmez, kendi lisanslarında kalır.

**English:** Personal noncommercial use is free. Schools, universities, researchers and institutions must either visibly credit Muhammed Okbi or get prior written permission. Shared copies must keep the license and the copyright line above. Commercial use needs prior written permission: [contact](https://muhammedokbi.github.io/profile/). Third-party parts keep their own licenses.
