# CLAUDE.md — AI Vision-Guided Robotic Sorting Cell with LiDAR Safety

## Proje Özeti
Tamamen simülasyonda çalışan bir üretim hücresi. Konveyördeki ürünler kamera + YOLO ile
OK/NOK olarak sınıflandırılır; PLC kontrolünde robot kol NOK ürünleri ayırır; 2D LiDAR
insan girişinde hattı yavaşlatır/durdurur; tüm sistem web panelinden izlenir.
Fiziksel donanım yoktur. Platform: **Windows**.

Bu proje bir iş başvurusu portfolyosu içindir. Kod okunabilir, modüler ve iyi
dokümante edilmiş olmalı; proje sahibi her parçayı mülakatta açıklayabilmelidir.

## Teknoloji Yığını
| Katman | Araç |
|---|---|
| 3D simülasyon | Webots (world dosyası `.wbt` metin olarak yazılır, kontrolcüler Python) |
| PLC | CODESYS Control Win V3, Structured Text (IEC 61131-3), OPC UA sunucusu |
| AI | Python, Ultralytics YOLO, OpenCV |
| Haberleşme | OPC UA — Python tarafında `asyncua` |
| Web paneli | FastAPI + WebSocket + sade HTML/CSS/JS (framework yok) |

## Mimari
```
Webots (kamera, LiDAR, UR5e robot, konveyör, ürünler, insan figürü)
   │
   ▼
Python köprüsü ──► YOLO çıkarım servisi
   │
   ├──► OPC UA ◄──► CODESYS PLC (tüm kontrol kararları)
   │
   └──► FastAPI web paneli
```
**Temel ilke:** Kontrol ve güvenlik kararlarını yalnızca PLC verir. Python sadece
algılama, veri köprüsü ve görselleştirme yapar. İzleme katmanı kontrol mantığını
değiştirmez.

## Klasör Yapısı
```
/webots/            worlds/, controllers/, protos/
/plc/               ST kaynak dosyaları (POU başına bir dosya), PLCopenXML export
/ai/                dataset üretimi, eğitim, çıkarım, metrikler
/bridge/            OPC UA istemcisi, Webots <-> PLC eşleme
/web/               FastAPI uygulaması, static/
/docs/              tag listesi, durum diyagramı, alarm listesi, test senaryoları
/tests/             Python birim/entegrasyon testleri
README.md
requirements.txt
```

## Fonksiyonel Gereksinimler
1. Ürünler konveyöre rastgele aralıklarla gelir; bir kısmında rastgele kusur vardır
   (çizik, renk hatası, eksik parça).
2. Kamera görüntüsü YOLO'ya gider; sonuç (OK/NOK + güven skoru) OPC UA ile PLC'ye yazılır.
3. PLC durum makinesi: `Idle, Running, Paused, Fault, Manual, EStop`.
   NOK ürün robot bölgesine gelince konveyör durur, robota pick komutu gider,
   işlem bitince konveyör yeniden başlar.
4. LiDAR iki bölge tanımlar:
   - Uyarı bölgesi → konveyör ve robot hızı %30
   - Tehlike bölgesi → koruyucu duruş
   - Bölge boşalınca **Reset + Start** olmadan yeniden başlamaz.
5. Alarmlar (latched, onaylanabilir, öncelikli): kamera iletişim kaybı, robot zaman aşımı,
   LiDAR hatası, OPC UA bağlantı kaybı, E-Stop.
6. İletişim kaybında panel eski veriyi göstermez; veri kalite göstergesi (Good/Stale/Bad) olur.
7. Web paneli: canlı kamera + tespit kutuları, OK/NOK sayaçları, hat durumu, aktif alarmlar,
   LiDAR bölge görselleştirmesi, Start/Stop/Reset butonları.

## Sentetik Veri
- Webots içinde domain randomization ile otomatik etiketli veri seti (YOLO formatı).
- Rastgele: ışık, ürün konumu/açısı, renk, kusur tipi ve boyutu.
- Hedef ~2000 görüntü, train/val/test ayrımı.
- Eğitim sonrası raporla: mAP50, precision, recall, confusion matrix → `/docs/model_report.md`

## Kodlama Kuralları
**PLC (Structured Text)**
- Modüler yapı: konveyör, robot arayüzü, LiDAR güvenlik, alarm yönetimi ayrı FB'ler.
- Değişken önekleri: `i_` giriş, `o_` çıkış, `s_` statik, `c_` sabit.
- Güvenlik: fail-safe mantık, E-Stop sonrası Reset + Start şartı, beklenmedik yeniden başlama yok.
- Her FB başında kısa açıklama bloğu.

**Python**
- Python 3.11+, type hint, PEP 8, her modülde kısa docstring.
- Ayarlar (IP, port, tag adları, eşikler) `config.yaml` içinde; kod içinde sabit adres yok.
- Loglama `logging` modülü ile.

**OPC UA tag adlandırma**
- `Cell.Conveyor.Run`, `Cell.Vision.Result`, `Cell.Robot.PickCmd`, `Cell.Safety.Zone` gibi
  hiyerarşik adlar. Tüm tag'ler `/docs/tag_list.md` içinde tutulur.

## Çalışma Şekli (ÖNEMLİ)
- Aşamalar sırayla yapılır:
  1. Webots sahnesi
  2. Sentetik veri + YOLO eğitimi
  3. CODESYS PLC kodu + OPC UA sunucusu
  4. Python köprüsü (önce yalnızca OPC UA bağlantı testi)
  5. Robot entegrasyonu
  6. LiDAR güvenlik
  7. Web paneli
  8. Test + dokümantasyon + README
- **Her aşamanın sonunda dur:** ne yaptığını, önemli kod kısımlarını ve tasarım
  kararlarının nedenlerini kısaca açıkla; benim test etmemi bekle.
- Tasarım kararlarında (protokol, kütüphane, mimari) seçenekleri artı/eksileriyle sun ve bana sor.
- CODESYS ve Webots GUI'sinde elle yapmam gereken adımları (proje oluşturma, OPC UA
  ayarı, kod içe aktarma, lisans/kurulum) numaralı adımlarla yaz.
- Büyük ve tek parça kod yerine küçük, test edilebilir parçalar üret.
- Varsayım yaptığında açıkça belirt.

## Teslimatlar
- Çalışan GitHub reposu, `requirements.txt`, kurulum ve çalıştırma adımları
- README: mimari diyagramı, ekran görüntüleri, model metrikleri, demo videosu linki
- `/docs`: tag listesi, durum diyagramı, alarm listesi, test senaryoları ve sonuçları
- Demo senaryoları: normal çalışma, NOK ayırma, insan girişi, iletişim kaybı

## Not
İleride PLC tarafının Siemens TIA Portal (S7-1500 + PLCSIM Advanced) ile yapılabilmesi
için ST kodu mümkün olduğunca standart IEC 61131-3 olarak yazılmalı, CODESYS'e özgü
kütüphane kullanımı en aza indirilmeli ve README'de not edilmelidir.
