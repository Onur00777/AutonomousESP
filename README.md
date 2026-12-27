# AutonomousESP

ESP32 Autonomous Racing HIL

ESP32, sanal aracın kontrol ünitesi (VCU) olarak çalışır. Tarayıcı rastgele pist üretir, LiDAR ölçümlerini karta iletir ve karttan dönen komutları araç fiziğine uygular. Chrome veya Edge ile `index.html` dosyasını aç.

## Pist üretimi

Zar düğmesi yeni bir rastgele pist oluşturur. Bir pisti tekrar açmak için zorluk seviyesini seç, 0 ile 4294967295 arasındaki pist kodunu gir ve **Pist oluştur** düğmesine bas. Aynı kod ve seviye aynı geometriyi üretir.

| Seviye | Genişlik | Hedef minimum viraj yarıçapı |
| --- | ---: | ---: |
| Kolay | 5 m | 9 m |
| Orta | 4,5 m | 6 m |
| Zor | 4 m | 4 m |

Mavi koniler sürüş yönüne göre sol sınırı, sarı koniler sağ sınırı gösterir. Koniler pistin merkez hattı boyunca yaklaşık 3,2 m arayla çiftler halinde yerleştirilir.

## Sürüş

**ESP32 bağla** düğmesiyle kartın USB portunu seç. İlk geçerli sürüş komutuyla araç hareket eder. **Duraklat** simülasyonu dondurur. **Sıfırla** aracı başlangıca alır ve tur sürelerini sıfırlar. Yeni pist üretildiğinde veya simülasyon devam ettirildiğinde kart yeni bir tarama üzerinden karar verir.

**Kokpit** perspektif kamerayı, mini haritayı ve ESP32'nin hesapladığı sürüş çizgisini gösterir. **Araç takibi** üstten kamerayı araca sabitler. **Genel** tüm pisti gösterir. **LiDAR** ham noktaları, sürüş çizgisini ve hedefi araç koordinatlarında gösterir.

İlk hareketle tur süresi başlar. Tur sayacı, pistin dörtte bir, yarı ve dörtte üç noktalarındaki kontrol çizgileri sırayla geçildikten sonra başlangıç çizgisi doğru yönde geçilince artar. Araç merkezinin pist dışına çıkması ek sürtünme yaratır. ESP32, konilere yaklaşan sürüş seçeneklerine ceza verir. Simülatörde konilerle fiziksel çarpışma modellenmiyor.

## Simülasyon sınırları

- `track.js` kapalı bir kübik B-spline üretir. Viraj yarıçapını ve uzak pist bölümleri arasındaki mesafeyi kontrol eder. Pist geometrisi simülatörün dünya modelidir.
- `physics.js` 120 Hz sabit adımlı kinematik bisiklet modeliyle aracın hareketini hesaplar. Self-Drive'daki örnek elektrikli araç profili kullanılır. Sürücü dahil kütle 300 kg, güç 80 kW, dingil mesafesi 1,65 m, azami çekiş kuvveti 3300 N ve lastik sürtünme katsayısı 1,45'tir. Yanal ve boyuna kuvvetler aynı tutunma sınırını paylaşır.
- `app.js` ESP32'nin gaz, fren ve direksiyon komutlarını uygular. `render.js` dünyayı ve aracı çizer. Bağlantı kesilirse veya son geçerli komutun dayandığı tarama 200 ms'den eskiyse simülatör frene basar.

## Sanal LiDAR

**LiDAR** görünümü, ESP32'ye gönderilen ölçümleri araç merkezli olarak çizer. Ön taraf sağa bakar. Yeşil noktalar yüzeylerden dönen ölçümlerdir. Pist geometrisi, koni renkleri, araç konumu, hız ve direksiyon komutları pakete girmez.

`lidar.js` her 50 ms simülasyon süresinde 360 ışın üretir. Her ışın, 0,16 m yarıçaplı daire olarak modellenen konilerin en yakın yüzeyini ölçer. Menzil 0,1–15 m arasındadır. Taramalar aynı andaki araç pozundan alınır. Sensör gürültüsü açıkken geçerli ölçümlere yaklaşık 20 mm standart sapmalı hata eklenir ve ölçümlerin %3'ü rastgele düşürülür. Gürültüyü kapatmak aynı pistte ideal ölçümleri karşılaştırmayı sağlar.

## ESP32 bağlantısı

1. Arduino IDE'de ESP32 kart paketini kur. [LidarReceiver.ino](firmware/LidarReceiver/LidarReceiver.ino) dosyasını aç, kartını ve USB portunu seçip yükle. Kartın yerleşik USB bağlantısını kullanıyorsan `Serial` için USB CDC seçeneğini etkinleştir.
2. Seri Monitör'ü kapat. Chrome veya Edge'de `index.html` dosyasını aç. **ESP32 bağla** düğmesine basıp kartın USB seri portunu seç.
3. Simülasyon çalışırken **Tarama** ve **VCU komutu** sayıları artar. **LiDAR** sekmesi ham ölçümleri yeşil, VCU'nun seçtiği hedefi turuncu gösterir. Kart bağlı olmadan da ham ölçümleri görebilirsin.

CP210x üzerinden bağlanan ESP32-S3 (8 MB flash, 8 MB OPI PSRAM) için Arduino CLI kart tanımı aşağıdaki gibidir. Bu bağlantıda USB CDC kapalıdır.

```text
esp32:esp32:esp32s3:FlashSize=8M,PSRAM=opi,PartitionScheme=default_8MB,CDCOnBoot=default
```

## ESP32 sürüş algoritması

[Driver.h](firmware/LidarReceiver/Driver.h) ardışık ölçümleri kümeler ve koni merkezlerini tahmin eder. Önceki komutları [araç modelinde](firmware/LidarReceiver/Vehicle.h) uygular, ardından iki taramadaki ortak konileri eşleştirerek hız tahminini düzeltir. Geçici olarak görünmeyen konileri en fazla 15 tarama boyunca yerel koordinatlarda tutar.

[Corridor.h](firmware/LidarReceiver/Corridor.h) koni çiftlerini genişlik, yön ve süreklilik üzerinden sıralar. Viraj eğriliğine göre çizgiyi içeri veya dışarı kaydırır. Görünür yolun sonundan geriye doğru fren mesafesini hesaplayarak hız sınırını belirler.

Kontrolcü Pure Pursuit ile ilk direksiyon açısını hesaplar. Ardından 15 direksiyon ve hız kombinasyonunu 0,7 saniye ileriye simüle eder. Çizgi sapması, konilere yaklaşma ve komut değişimini değerlendirip en düşük maliyetli seçeneğin ilk komutunu uygular. Uygun koridor bulamazsa frenler.

Algoritma her taramadan yerel bir koridor çıkarır. Kalıcı haritalama ve turlar arası öğrenme sonraki aşamalardır. Mevcut model, iki kenarı konilerle belirlenmiş pistler için tasarlandı.

## LDR2 paket biçimi

USB seri bağlantısı 921600 baud, 8N1. Her paket 736 bayt ve bütün sayısal alanlar little-endian. Seri port meşgulse eski ölçümleri biriktirmek yerine o tarama atlanır. Sıra numarası atlanan taramaları gösterir.

| Baytlar | Tür | İçerik |
| --- | --- | --- |
| 0–3 | ASCII | `LDR2` |
| 4–7 | uint32 | Tarama sıra numarası |
| 8–11 | uint32 | Son sıfırlamadan beri simülasyon zamanı, ms. 0 yeni sürüşü başlatır. |
| 12–731 | uint16[360] | Milimetre cinsinden mesafeler. 0 geçerli dönüş olmadığını gösterir. |
| 732–735 | uint32 | İlk 732 baytın CRC-32/ISO-HDLC değeri |

Dizi indeksi derece cinsinden açıdır. 0° ön, 90° sağ, 180° arka, 270° sol. [LidarDecoder.h](firmware/LidarReceiver/LidarDecoder.h) bozuk paketleri atar ve sonraki başlığı arar.

## VCU2 dönüş paketi

ESP32, geçerli her tarama için 56 baytlık bir yanıt gönderir. Sayısal alanlar little-endian. Tarayıcı CRC'yi, komut aralıklarını ve sıra numarasını kontrol eder.

| Baytlar | Tür | İçerik |
| --- | --- | --- |
| 0–3 | ASCII | `VCU2` |
| 4–7 | uint32 | Yanıtın dayandığı LDR2 sıra numarası |
| 8–9 | int16 | Direksiyon, −1000 sol ile +1000 sağ arası |
| 10–13 | uint16[2] | Gaz ve fren, ayrı ayrı 0–1000 |
| 14–17 | int16[2] | Hedefin ileri ve sağ yönlerdeki uzaklığı, mm |
| 18–19 | uint16 | Algılanan küme sayısı |
| 20–23 | uint16[2] | Tahmini hız ve hedef hız, mm/s |
| 24–51 | int16[7][2] | Sürüş çizgisi, ileri ve sağ yönlerde mm. Kullanılmayan noktalar (0, 0). |
| 52–55 | uint32 | İlk 52 baytın CRC-32/ISO-HDLC değeri |

## Donanımsız doğrulama

Node.js ve bir C++11 derleyicisiyle aşağıdaki komutları proje kökünde çalıştır. Test, ışın geometrisini, gürültüyü, CRC kontrolünü ve kayıp bayt sonrası yeniden eşleşmeyi denetler. İkinci komutu Windows'ta PowerShell 7.4 veya daha yeni bir sürümde ya da CMD'de çalıştır.

```sh
g++ -std=c++11 tests/decoder.cpp -o decoder
node tests/lidar.cjs | ./decoder
```

Kapalı çevrim testi, kartta kullanılan C++ kodunu ayrı bir işlemde çalıştırır. Test sürücüsü taramaları bu işleme gönderir ve yanıtları araç fiziğine uygular. Tarayıcı uygulaması yalnızca USB üzerinden gelen komutları kullanır.

```sh
g++ -std=c++11 -O2 tests/vcu.cpp -o vcu
node tests/drive.cjs ./vcu
```
