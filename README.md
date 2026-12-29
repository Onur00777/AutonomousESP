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

### Pisti fareyle çizme

**Pisti kendin çiz** düğmesi çizim ekranını açar. Farenin sol tuşunu basılı tutup turu tek seferde çiz. Bıraktığında yol yumuşatılır, kapanır ve konileri yerleştirilir. **Düzenle** ile beyaz noktaları sürükleyebilir, yola tıklayıp nokta ekleyebilir, çift tıklayıp nokta silebilirsin. **Başlangıç** ile başlangıç çizgisini seçersin, seçmezsen en düz yere konur. Yol genişliği, sürüş yönü, geri alma (Ctrl+Z) ve temizleme de buradadır. Son çizim tarayıcıda saklanır.

Çizilen pist, aynı genişlikteki rastgele pistlerle aynı en küçük viraj yarıçapını kullanır (4 m, 6 m veya 9 m). Uzunluk 140–430 m olmalıdır, çünkü kart haritayı 120 m'den sonra kapatır ve belleği sınırlıdır. Daha keskin virajlar otomatik açılır. Düzeltilemeyen yerler kırmızı görünür ve o pistte sürüş başlatılamaz.

## Sürüş

**ESP32 bağla** düğmesiyle kartın USB portunu seç. İlk geçerli sürüş komutuyla araç hareket eder. **Duraklat** simülasyonu dondurur. **Sıfırla** aracı başlangıca alır ve tur sürelerini sıfırlar. Yeni pist üretildiğinde veya simülasyon devam ettirildiğinde kart yeni bir tarama üzerinden karar verir.

**Kokpit** perspektif kamerayı, mini haritayı ve ESP32'nin hesapladığı sürüş çizgisini gösterir. **Araç takibi** üstten kamerayı araca sabitler. **Genel** tüm pisti gösterir. **LiDAR** ham noktaları, sürüş çizgisini ve hedefi araç koordinatlarında gösterir.

İlk hareketle tur süresi başlar. Tur sayacı, pistin dörtte bir, yarı ve dörtte üç noktalarındaki kontrol çizgileri sırayla geçildikten sonra başlangıç çizgisi doğru yönde geçilince artar. Araç merkezinin pist dışına çıkması ek sürtünme yaratır. ESP32, konilere yaklaşan sürüş seçeneklerine ceza verir. Çarpılan koni devrilir, araca kuvvet uygulamaz.

## Takım aracı (IST27)

Takım aracının verileri gizlidir ve bu depoda bulunmaz. `private/ist27.js` dosyası olan bilgisayarda sayfada **Araç** seçimi görünür. Dosya yoksa yalnızca standart araç vardır ve firmware de onsuz derlenir.

`fourwheel.js` dört tekerli araç modelidir: Magic Formula lastik, kayma, yük aktarımı, teker başına motor, güç sınırı, kayma denetimi ve tork vektörleme. İçinde araç verisi yoktur. `tests/profile.cjs` bu modeli ölçer ve kartın kullanacağı profili `firmware/LidarReceiver/Ist27.h` dosyasına yazar. Bu iki dosya git'e girmez. Bunlarla derlenen firmware de veriyi içerir, paylaşılmamalıdır.

```sh
node tests/profile.cjs
g++ -std=c++11 -O2 tests/vcu.cpp -o vcu
node tests/team.cjs ./vcu --tracks 1-60 --laps 6
```

Kart, takım aracını paketin başlığından tanır: standart araçta `LDR2`, takım aracında `LDRT`. Paketin geri kalanı aynıdır.

## IMU ve teker hızı

`sensors.js` her taramayla birlikte son 100 ms'nin 12 IMU ve teker hızı ölçümünü gönderir. Ölçümler gürültülüdür, her koşuda farklı sabit hataları vardır. Kart gerçek hızı veya zemini bilmez.

- **Hareket filtresi** ([Motion.h](firmware/LidarReceiver/Motion.h)): Frende en hızlı, gazda en yavaş teker en az kayandır, hız ona göre düzeltilir. Dört teker birbirini denetler, uymayan sensör kullanılmaz. IMU donarsa kart yalnızca LiDAR ve araç modeliyle sürmeye devam eder.
- **Tutunma:** Lastikler kaymaya başlayınca ölçülen ivme zeminin sınırını gösterir. Tahmin düşünce hız hemen azalır, araç sorunsuz tutundukça yavaşça yükselir.
- **Çekiş sınırı:** En az iki teker fazla kayarsa gaz ve fren kısılır. Tek tekeri yakalayan hızlı döngü 20 Hz'de yapılamaz, araç modelinin motor denetiminde kalır.

Sayfadaki **Zemin** ve **Sensör arızası** seçenekleri bunları sürüş sırasında denemek içindir.

```sh
node tests/team.cjs ./vcu --car standard --grip 0.85 --tracks 1-30 --laps 3
node tests/team.cjs ./vcu --car standard --fault imu --tracks 1-12 --laps 3
```

Paket başlığı `LDS2` (takım aracında `LDST`) olur ve 904 bayttır: sensörsüz paketin CRC'sinden önce 12 örnek, her biri 7 × int16 (ax, ay cm/s², dönüş hızı mrad/s, dört teker hızı cm/s). Yanıt `VCU3` 64 bayttır, `VCU2`'ye tutunma, kayma, çekiş sınırı ve sensör durumunu ekler. Eski paketler de çalışır.

## Bozuk pist ve kopan bağlantı

- **Eksik koni:** Bir sırada boşluk varsa yol karşı sıradan devam ettirilir. Koni ancak iki tarama üst üste görünmezse ve arabaya yakınsa eksik sayılır. LiDAR'ın tek seferlik kaçırdığı koninin yeri önceki taramadan alınır.
- **Devrilen koni:** Görünmesi gerekirken görünmeyen koni haritadan gizlenir. Yolun dışına düşen koni haritanın yanlış olduğunu göstermez.
- **Güvenli duruş:** Yol kaybolursa veya 200 ms komut gelmezse araç direksiyonu birden düzeltmez, yavaşça bırakarak frenler.

Sayfadaki **Pisti boz** düğmeleri koni eksiltir ve devirir. **Genel** ve **Araç takibi** görünümünde koniye tıklamak onu devirir. Aracın çarptığı koni de devrilir. `cones.js` bunları orijinal pisti değiştirmeden yapar.

```sh
node tests/team.cjs ./vcu --car standard --missing 12 --tracks 1-40 --laps 2
node tests/team.cjs ./vcu --car standard --knock 8 --cut 0.7 --tracks 1-24 --laps 3
```

## Görevler

Sayfadaki **Görev** seçimi Formula Student etaplarını başlatır. `missions.js` pistleri kurar ve hakemlik yapar: süreleri ölçer, aracın kuralın izin verdiği mesafede durup durmadığına bakar.

| Görev | Biter | Durma, en çok |
| --- | --- | ---: |
| Autocross | 1 tur | 30 m |
| Trackdrive | 10 tur | 30 m |
| Acceleration | 75 m | 75 m |
| Skidpad | sağda 2, solda 2 tur | 25 m |

Autocross ve Trackdrive'da kart turları başladığı yere göre kendisi sayar ve çizginin 23 m gerisinde durmayı hedefler. Acceleration ve Skidpad'in şekli kuraldan bellidir. Bu yüzden kart yol aramaz, [KnownLayout.h](firmware/LidarReceiver/KnownLayout.h) içindeki çizgiyi sürer ve konileri yalnızca konumunu düzeltmek için kullanır. Skidpad'de her yandaki ikinci tur ölçülür.

```sh
node tests/team.cjs ./vcu --car standard --mission skidpad --tracks 1-12
node tests/team.cjs ./vcu --car standard --mission trackdrive --laps 10 --tracks 1-8
```

Pakette zamanın üst baytı görevi taşır: üst 2 bit görev, sonraki bit koni tanıma (`recognize`), alt 5 bit tur sayısı. `VCU3` durum alanında bit 5 görevin bittiğini, bit 8-13 atılan turu gösterir.

## Görevler ve çekirdekler

Firmware iki çekirdeği üç FreeRTOS göreviyle kullanır (`Tasks.h`). FreeRTOS, ESP32'nin Arduino paketinde hazır gelir. Bütün yığınlar ve kuyruk sabit bellektedir.

| Görev | Çekirdek | Öncelik | İş |
|---|---|---|---|
| `link` | 0 | 3 | USB'den gelen baytları okur, tamamlanan taramayı kuyruğa koyar |
| `drive` | 1 | 2 | Taramadan komutu hesaplar ve yanıtı gönderir |
| `map` | 0 | 1 | Yeni yarış çizgisini kalan zamanda hesaplar |

Kuyruk tek yerliktir ve yeni tarama eskisinin yerine geçer. `map` görevi haritanın kopyasıyla çalışır, `drive` hazır çizgiye tarama başında geçer. İkinci çizgi, hızlı turun ilk 25 taramasından sonra planlanır, çünkü araç zeminin tutunmasını ilk virajlarda öğrenir.

Bilgisayardaki testler tek iş parçacığıyla çalışır ve her taramadan sonra 8 dilim plan yapar. `SLICES` ortam değişkeni bunu değiştirir, böylece planın geç veya erken bitmesi denenebilir.

### Sürekli yenilenen yarış çizgisi

`map` görevi hızlı turlarda durmadan yeni bir çizgi arar. Her plan, son konilerle ve son tutunma tahminiyle başlar ve en az eğimli çizgiyi değil, **tur süresi en kısa olan çizgiyi** bulmaya çalışır: çizginin bir parçasını biraz kaydırır, hız profilini yeniden hesaplar, tur kısalıyorsa kalır. Plan başına 400 deneme yapar ve bir sonraki plan kaldığı yerden devam eder. Hızla değişen eğim ayrıca ceza alır, çünkü gerçek lastik ve direksiyon onu geç izler.

Plan, düşen tutunmaya hemen uyar, yükselene turda bir kez. Tahmin, lastikler tuttukça yavaşça yükselir. Onu sürekli izleyen bir plan aracı kaydırır.

### Zemin haritası

Kart tutunmayı tek sayı olarak değil, pistin 32 bölümü için ayrı ayrı tutar (`Grip.h`). Bir bölümün değeri yalnızca araç oradayken değişir: kayınca düşer, sınırda tutununca yavaşça yükselir. Böylece kaygan bir viraj bir sonraki turda hatırlanır ve kuru yerleri yavaşlatmaz. Hiç sınıra gelinmemiş bölümler, bilinenlerin ortalamasını kullanır.

Sayfadaki "Islak bölgeler" pistin rastgele yerlerinde tutunmayı %70-80'e düşürür. Karta bu bilgi verilmez. Testte `--wet N` aynı işi yapar:

```bash
node tests/team.cjs ./vcu --car standard --wet 3 --tracks 1-20 --laps 5
```

### Öngörülü kontrol (MPC)

Takım aracında hızlı turların direksiyonunu `Mpc.h` seçer. Standart araç gecikmesiz döndüğü için modelden kazanmaz ve eski kontrolü kullanır. Aracın modelini 1 saniye (20 adım) ileri sarar ve çizgiye en yakın kalan direksiyon dizisini hesaplar. Direksiyon ve lastik gecikmesi, arka aksın kayması ve tutunma sınırı modelin içindedir. Yalnızca ilk adım uygulanır, sonraki tarama yeniden hesaplar. Model çizgiden taşacağını görürse hız önceden düşer. Arka aksın kaymasını ve dönüş miktarını araç sürerken ölçüp düzeltir.

Çizgi araması kukalara yakınlığı da maliyete katar, hız profili de S virajında yön değiştirmenin zaman aldığını bilir.

## İdeal turla kıyaslama

`tests/ideal.cjs`, simülatör fiziğinin izin verdiği en hızlı turu bilgisayarda arar ve sürülen en hızlı turla karşılaştırır. Pisti, konileri ve tutunmayı baştan bilir, karta hiçbir şey göndermez. Hatasız bir sürücü ve anında tepki varsaydığı için sonuç biraz iyimserdir: gerçek konumu gecikmesiz bilen basit bir kontrolcü standart araçta bu süreye en çok %3-6 yaklaşabildi.

```bash
node tests/team.cjs ./vcu --car standard --tracks 2801-2816 --laps 5 --ideal on
```

Standart araç, kuru zemin, zorluk başına 16 pist:

| Zorluk | En hızlı tur | İdeal | Fark | Kukalara bırakılan pay | Çizgi | Viraj hızı | Fren | Çıkış |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Kolay | 10,08 s | 9,71 s | %3,8 | 0,10 s | 0,14 s | 0,02 s | 0,13 s | -0,03 s |
| Orta | 11,53 s | 10,77 s | %7,1 | 0,32 s | 0,12 s | 0,05 s | 0,22 s | 0,05 s |
| Zor | 15,17 s | 13,38 s | %13,3 | 0,99 s | -0,02 s | 0,13 s | 0,43 s | 0,26 s |

Kukalara bırakılan pay, ideal çizginin kukalardan fazladan 0,55 m uzak durmasının bedelidir (`--room`). Kalan sütunlar sürülen çizginin bu çizgiye göre kaybını ve aracın kendi çizgisinde tutunmayı nerede tam kullanmadığını gösterir. Sıfırın biraz altındaki değerler hesabın hata payıdır.

## Yapay zekâ ile koni tanıma

Pistin çevresindeki insan, lastik, bariyer, ot, direk ve kutular da LiDAR'a yankı verir. Kart, taramadaki her nokta kümesini küçük bir sinir ağına sorar: 12 girdi, 16 ve 8 nöronluk iki katman, tek çıktı. Toplam 353 ağırlık vardır ve hesap 8 bit tam sayılarla yapılır. Karar tek taramayla verilmez, aynı kümenin kanıtı taramalar boyunca toplanır. Koni sayılmayan kümeler haritaya ve koridora girmez, ama konum kestirimi onları izlemeyi sürdürür.

Paketin `recognize` biti açıkken yanıt `VCU4` olur (72 bayt). `VCU3`'e 64 bitlik bir maske ekler: bit k, taramadaki k numaralı kümenin koni sayıldığını gösterir. Sayfanın LiDAR görünümü bunu yeşil ve kırmızıyla çizer.

Ağı yeniden eğitmek için (PyTorch gerekir, veri simülatörden gelir):

```bash
g++ -std=c++11 -O2 training/features.cpp -o features
node training/scans.cjs 20000 1600 40 | ./features > train.bin
node training/scans.cjs 40000 300 40 | ./features > test.bin
python training/train.py test.bin train.bin
```

Eğitim `ConeWeights.h` dosyasını yazar. Aşağıdaki ilk iki satır ağın karttaki kodla aynı sonucu verdiğini, diğerleri ağlı ve ağsız sürüşü denetler:

```bash
g++ -std=c++11 tests/cone_net.cpp -o cone_net
./cone_net
node tests/team.cjs ./vcu --car standard --objects 60 --tracks 901-930 --laps 3
node tests/team.cjs ./vcu --car standard --objects 60 --net off --tracks 901-930 --laps 3
```

## Simülasyon sınırları

- `track.js` kapalı bir kübik B-spline üretir. Viraj yarıçapını ve uzak pist bölümleri arasındaki mesafeyi kontrol eder. Pist geometrisi simülatörün dünya modelidir.
- `physics.js` 120 Hz sabit adımlı kinematik bisiklet modeliyle aracın hareketini hesaplar. Self-Drive'daki örnek elektrikli araç profili kullanılır. Sürücü dahil kütle 300 kg, güç 80 kW, dingil mesafesi 1,65 m, azami çekiş kuvveti 3300 N ve lastik sürtünme katsayısı 1,45'tir. Yanal ve boyuna kuvvetler aynı tutunma sınırını paylaşır.
- `app.js` ESP32'nin gaz, fren ve direksiyon komutlarını uygular. `render.js` ve `cockpit.js` dünyayı ve aracı çizer. `scenery.js` her piste özgü gökyüzü, dağ ve ağaçları üretir. Manzara yalnızca görüntüdür, LiDAR ölçümlerine ve karta girmez. Ağaçlar bu yüzden sensör menzilinin dışındadır. Bağlantı kesilirse veya son geçerli komutun dayandığı tarama 200 ms'den eskiyse simülatör frene basar.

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

[Driver.h](firmware/LidarReceiver/Driver.h) ardışık ölçümleri kümeler ve koni merkezlerini tahmin eder. [Odometry.h](firmware/LidarReceiver/Odometry.h) önceki komutları [araç modelinde](firmware/LidarReceiver/Vehicle.h) ileri sarar, iki iterasyonlu ağırlıklı 2D Procrustes ICP tarama eşleştirmesiyle hız ve 2B poz tahminini düzeltir, ayrıca sol/sağ sınır etiketlerini taramalar arasında korur.

[Corridor.h](firmware/LidarReceiver/Corridor.h) ilk turda (keşif turu) koni çiftlerini sol/sağ tutarlılığı, genişlik ve yön sürekliliği üzerinden sıralar. Sürtünme çemberi ve downforce bütçesiyle güvenli viraj giriş hızlarını geriye doğru hesaplar.

Tek bir hatalı tarama uzun ve tutarlı bir koridorun yerini alamaz. Sürücü son koridoru araçla birlikte taşır ve yeni sonuç kısaysa ya da belirgin biçimde sapıyorsa en fazla 0,5 saniye eskisini kullanır.

[TrackMap.h](firmware/LidarReceiver/TrackMap.h) keşif turu boyunca konileri mesafe ağırlıklı global haritada biriktirir ve başlangıç bölgesine dönüldüğünde **loop closure** ile biriken poz sapmasını pist boyunca düzeltir. Koniler 3,2 m arayla tekrarlandığı için düzlükte tarama bir koni aralığı kaymış haritaya da uyar. Bu yüzden kaymış hipotezler de puanlanır ve harita yalnızca en iyisi diğerlerinden açıkça ayrıldığında kapanır. 

Harita kapandıktan sonra da iyileşir. Yalnızca haritaya iyi oturan taramalar konileri yerinden oynatır. Hata, taramanın kendi en iyi oturmasına göre ölçülür, bu yüzden bütün konilerde ortak olan bir poz hatası haritayı sürükleyemez. Bir koni kapanıştaki yerinden en fazla 0,6 m uzaklaşabilir. Haritada olmayan bir koni ancak iki ayrı geçişte görülürse eklenir. Yarış çizgisi ve hız profili turda bir kez, taramalara bölünerek yeniden hesaplanır ve yaklaşık bir saniyede yumuşakça devreye girer. Kapanıştan sonraki ilk çizgi de birkaç taramaya bölünür. Araç o sırada keşif sürüşüne devam eder. Tek taramada hesaplandığında kartta 61–80 ms sürüyordu. Şimdi kartta ölçülen en uzun hesap 21 ms, seri iletişimle birlikte en uzun yanıt 40 ms.

Her tarama, pist boyunca bir koni aralığı ileri ve geri kaymış pozlarla da karşılaştırılır. Kanıt birikirse önce poz düzeltilir. İkinci bir kayma, haritanın genel uyumsuzluğu veya tur boyunca biriken uyumsuzluk haritayı bıraktırır ve araç yeniden keşfe başlar.

Kapanan harita üzerinde koni duvarlarına mesafe bırakan **minimum eğrilikli yarış çizgisi** ve elektrik motoru güç eğrisi, sürüklenme, downforce ile sürtünme çemberini kullanan kapalı çevrim hız profili hesaplanır. Profil başlangıçta yanal tutunmanın %95,5'ini, frende %94'ünü kullanır.

[Grip.h](firmware/LidarReceiver/Grip.h) tutunmayı iki katmanda öğrenir. Komut edilen dönüş ile ölçülen dönüş arasındaki kalıcı fark lastiğin kaydığını gösterir ve sürtünme tahminini birkaç taramada düşürür. Ayrıca pistin 32 bölümünün her birinde 0,85–1,04 arası bir katsayı tutulur. Payı olan bölüm turda %1 artar. Yanal hata, yön hatası, fazla hız veya kayma sınırı aşan bölüm %5 düşer, önceki iki bölüm de ceza alır ve bölüm bir daha sorun çıkaran düzeye yükselmez. Oturum sıfırlanınca veya harita bırakılınca öğrenilenler silinir.

İki ayrı kontrolcü vardır. Keşif turunda Pure Pursuit ve 0,7 saniye ileriye dönük maliyet değerlendirmesi 15 direksiyon/hız adayından birini seçer. Harita kilitlendikten sonra yarış çizgisinin eğriliği ve ivmesi ileri besleme olarak uygulanır, yanal hata ve yön hatası geri beslemeyle düzeltilir. Fren gerektiğinde direksiyon, sürtünme çemberinde frene pay bırakacak kadar sınırlanır. İki modda da komut, tarama anına göre değil, bağlantı gecikmesi (`linkLatency`, 35 ms) kadar ileri sarılmış araç durumuna göre hesaplanır. Uygun koridor bulunamazsa araç frenler.

Sürüş kodu Arduino `loop` görevinde çalışır. Bu görevin varsayılan yığını 8 KB'tır. Harita boyutundaki geçici dizileri yerel değişken yapma, `TrackMap` içindeki `scratch` alanlarını kullan.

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
| 18–19 | uint16 | Alt 15 bit algılanan küme sayısı, üst bit (`0x8000`) global SLAM harita kilidi |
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

Test varsayılan olarak gecikmesizdir. Sırasıyla pist sayısı, tur sayısı ve 1/120 saniyelik adımlarla komut gecikmesi verilebilir. Aşağıdaki örnek 42 ms gecikmeyle 5 pistte üçer tur atar.

```sh
node tests/drive.cjs ./vcu 5 3 5
```

Toplu simülatör `track.js`, `physics.js` ve `lidar.js` dosyalarının C++ karşılığıdır ve yüzlerce pisti paralel koşturur. `match.cjs`, tur sürelerinin `drive.cjs` ile aynı olduğunu denetler. JavaScript dosyalarından biri değişirse `batch.cpp` de değişmelidir.

```sh
g++ -std=c++11 -O2 -static tests/batch.cpp -o batch
node tests/match.cjs ./vcu ./batch 5 3
./batch --tracks 1-300 --laps 8 --delay 25-42 --loss 1
```

Diğer seçenekler: `--grip` (yalnızca simülatörün lastik sürtünmesi), `--level`, `--shift` ve `--shift-after` (poz kayması), `--misclose` (yanlış kapanan harita), `--ghosts` (hayalet koniler), `--csv`, `--trace`. Paket kaybı taramalar ve yanıtlar arasında eşit bölünür. Harita hatası satırları gerçek konileri yalnızca testte kullanır. `-DFIRMWARE` ile başka bir firmware sürümü ölçülebilir, 9ab575a ve öncesi için `-DOLD_MAP`, 64aacbe ve öncesi için `-DOLD_PLAN` de gerekir. Önceki ve şimdiki sonuçlar [tests/results](tests/results) klasöründedir.

Harita hatası testi pozu bir koni kaydırır, haritayı bilerek yanlış kapatır ve hayalet koniler ekler. Öğrenme testi sınırları, cezayı ve sıfırlamayı denetler.

```sh
node tests/faults.cjs ./batch
g++ -std=c++11 tests/grip.cpp -o grip
./grip
```

Çizim testi, elle çizilmiş gibi titrek ve keskin çizgilerden pist üretip firmware'i bu pistlerde sürer.

```sh
node tests/drawn.cjs ./vcu 30 3
```

Yığın testi, firmware'deki hiçbir fonksiyonun 2 KB'tan fazla yerel bellek kullanmadığını denetler. PC'deki yığın çok daha büyük olduğu için sürüş testi bu hatayı yakalayamaz.

```sh
node tests/stack.cjs
```
