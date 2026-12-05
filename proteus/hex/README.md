# Proteus hex dosyaları

| Dosya | Hangi Arduino | Not |
|---|---|---|
| `patient_unit.ino.hex` | Hasta Ünitesi (ARD1) | `LINK_TIMER_RX=1` ile derlendi |
| `caregiver_station.ino.hex` | Bakıcı İstasyonu (ARD2) | `LINK_TIMER_RX=1` ile derlendi |
| `link_rx_probe.ino.hex` | Sadece test için ARD2 | D9'u dinler, gelen baytları ve D9 değişimlerini terminale yazar |

## Neden `LINK_TIMER_RX=1`?

Gerçek kartta iki Arduino arasındaki link, D9/D10 üzerinde **SoftwareSerial** kullanır. SoftwareSerial veriyi D9'un pin değişim kesmesi (PCINT0) ile yakalar.

Proteus'taki ATmega328P modelinde bu kesme hiç tetiklenmiyor. `link_rx_probe` testinde şu sonuç alındı: `PCICR=1`, `PCMSK0=10`, D9 yüzlerce kez değişiyor, ama alınan bayt sayısı 0. Bu yüzden Proteus'ta iki ünite birbirini hiç duymuyordu.

`LINK_TIMER_RX=1` ile derlenince link'in alıcısı, D9'u **Timer2 kesmesiyle** her bitte 4 kez okur (9600 baud için 38,4 kHz). Gönderme yine kesmeler kapalıyken bit bit yapılır. Mesaj formatı, ACK ve tekrar mantığı değişmez. Kod: `firmware/*/link.cpp`.

Bayrak tanımlanmazsa (Arduino IDE'den normal yükleme) kod eskisi gibi SoftwareSerial kullanır. Yani gerçek kartın davranışı değişmez.

## Yeniden derleme

Arduino CLI ile:

```powershell
arduino-cli compile --fqbn arduino:avr:uno --build-property "compiler.cpp.extra_flags=-DLINK_TIMER_RX=1" --output-dir build firmware/patient_unit
arduino-cli compile --fqbn arduino:avr:uno --build-property "compiler.cpp.extra_flags=-DLINK_TIMER_RX=1" --output-dir build firmware/caregiver_station
```

Arduino IDE kullanıyorsanız, `link.cpp`'deki `#define LINK_TIMER_RX 0` satırını derlemeden önce geçici olarak `1` yapın. Bu dosya iki ünitenin klasöründe de birebir aynı olmalı. Sonra **Sketch → Export Compiled Binary** ile hex'i alın ve satırı tekrar `0` yapın.

Diğer ayarlar `config.h`'deki varsayılanlar: `DEMO_MODE 1`, `LCD_PARALLEL 0`.

Rapor için tek cümle: *"In Proteus the link receiver samples D9 with a Timer2 interrupt, because the simulator's ATmega328P model does not raise the pin-change interrupt used by SoftwareSerial; on the real board SoftwareSerial is used."*
