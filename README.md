# AutonomousESP

ESP32 Autonomous Racing HIL · V2

Rastgele kapalı pistler üretip aracı klavyeyle sürebileceğin bir tarayıcı simülatörü. Kurulum gerektirmez. Chrome veya Edge ile `index.html` dosyasını aç.

## Pist üretimi

Zar düğmesi yeni bir rastgele pist oluşturur. Bir pisti tekrar açmak için zorluk seviyesini seç, 0 ile 4294967295 arasındaki pist kodunu gir ve **Pist oluştur** düğmesine bas. Aynı kod ve seviye aynı geometriyi üretir.

| Seviye | Genişlik | Hedef minimum viraj yarıçapı |
| --- | ---: | ---: |
| Kolay | 5 m | 9 m |
| Orta | 4,5 m | 6 m |
| Zor | 4 m | 4 m |

Mavi koniler sürüş yönüne göre sol sınırı, sarı koniler sağ sınırı gösterir. Koniler pistin merkez hattı boyunca yaklaşık 3,2 m arayla çiftler halinde yerleştirilir.

## Sürüş

| Tuş | İşlev |
| --- | --- |
| W veya ↑ | Gaz |
| S veya ↓ | Fren |
| A / D veya ← / → | Sola / sağa dön |
| Boşluk | Duraklat veya devam et |
| R | Aracı başlangıca al ve tur sürelerini sıfırla |

**Araç takibi** kamerayı araca sabitler. **Genel** tüm pisti gösterir. Sağdaki düğmelerle yakınlaştırabilir, uzaklaştırabilir ve pisti ekrana sığdırabilirsin.

İlk hareketle tur süresi başlar. Tur sayacı, pistin dörtte bir, yarı ve dörtte üç noktalarındaki kontrol çizgileri sırayla geçildikten sonra başlangıç çizgisi doğru yönde geçilince artar. Araç merkezinin pist dışına çıkması ek sürtünme yaratır. Koniler görsel işaretlerdir ve çarpışma fiziği V1 kapsamı dışındadır.

## Simülasyon sınırları

- `track.js` kapalı bir kübik B-spline üretir. Viraj yarıçapını ve uzak pist bölümleri arasındaki mesafeyi kontrol eder. Pist geometrisi simülatörün dünya modelidir.
- `physics.js` 120 Hz sabit adımlı kinematik bisiklet modeliyle aracın hareketini hesaplar. Birimler metre, saniye ve radyandır. Ekranda sağa doğru x, aşağı doğru y artar. Pozitif direksiyon sağa döner.
- `app.js` klavyeden gaz, fren ve direksiyon komutlarını alır. `render.js` dünyayı ve aracı çizer.

## Sanal LiDAR

**LiDAR** görünümü, ESP32'ye gönderilen ölçümleri araç merkezli olarak çizer. Ön taraf sağa bakar. Yeşil noktalar yüzeylerden dönen ölçümlerdir. Pist geometrisi, koni renkleri, araç konumu, hız ve direksiyon komutları pakete girmez.

`lidar.js` her 50 ms simülasyon süresinde 360 ışın üretir. Her ışın, 0,16 m yarıçaplı daire olarak modellenen konilerin en yakın yüzeyini ölçer. Menzil 0,1–15 m arasındadır. Taramalar aynı andaki araç pozundan alınır. Sensör gürültüsü açıkken geçerli ölçümlere yaklaşık 20 mm standart sapmalı hata eklenir ve ölçümlerin %3'ü rastgele düşürülür. Gürültüyü kapatmak aynı pistte ideal ölçümleri karşılaştırmayı sağlar.

## ESP32 bağlantısı

1. Arduino IDE'de ESP32 kart paketini kur. [LidarReceiver.ino](firmware/LidarReceiver/LidarReceiver.ino) dosyasını aç, kartını ve USB portunu seçip yükle. Kartın yerleşik USB bağlantısını kullanıyorsan `Serial` için USB CDC seçeneğini etkinleştir.
2. Seri Monitör'ü kapat. Chrome veya Edge'de `index.html` dosyasını aç. **ESP32 bağla** düğmesine basıp kartın USB seri portunu seç.
3. Simülasyon çalışırken **Gönderilen** ve **Onaylanan** sayıları artar. Alıcı CRC kontrolünden geçen her paket için `LDR2 OK <sıra numarası>` satırı döndürür. Kart bağlı olmadan da LiDAR görünümünü kullanabilirsin.

V2'de araç hâlâ klavyeyle sürülür. Karttaki `scan.distances` dizisi ileride koni algılama ve otonom sürüş algoritmasının girdisi olacak. V3'te ESP32'nin gaz, fren ve direksiyon komutları fizik modeline bağlanacak.

## LDR2 paket biçimi

USB seri bağlantısı 921600 baud, 8N1. Her paket 736 bayt ve bütün sayısal alanlar little-endian. Seri port meşgulse eski ölçümleri biriktirmek yerine o tarama atlanır. Sıra numarası atlanan taramaları gösterir.

| Baytlar | Tür | İçerik |
| --- | --- | --- |
| 0–3 | ASCII | `LDR2` |
| 4–7 | uint32 | Tarama sıra numarası |
| 8–11 | uint32 | Sayfa açılışından beri simülasyon zamanı, ms |
| 12–731 | uint16[360] | Milimetre cinsinden mesafeler. 0 geçerli dönüş olmadığını gösterir. |
| 732–735 | uint32 | İlk 732 baytın CRC-32/ISO-HDLC değeri |

Dizi indeksi derece cinsinden açıdır. 0° ön, 90° sağ, 180° arka, 270° sol. [LidarDecoder.h](firmware/LidarReceiver/LidarDecoder.h) bozuk paketleri atar ve sonraki başlığı arar.

## Donanımsız doğrulama

Node.js ve bir C++11 derleyicisiyle aşağıdaki komutları proje kökünde çalıştır. Test, ışın geometrisini, gürültüyü, CRC kontrolünü ve kayıp bayt sonrası yeniden eşleşmeyi denetler. İkinci komutu Windows'ta PowerShell 7.4 veya daha yeni bir sürümde ya da CMD'de çalıştır.

```sh
g++ -std=c++11 tests/decoder.cpp -o decoder
node tests/lidar.cjs | ./decoder
```
