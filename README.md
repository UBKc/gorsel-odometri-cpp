# C++ ile Görsel Odometri

*RGB-D visual odometry in C++17: ORB features and PnP RANSAC from OpenCV, plus my own Gauss-Newton pose refinement and sliding-window bundle adjustment (Schur complement) written with Eigen, without Ceres or g2o. On four TUM RGB-D test sequences the windowed version reaches 0.028 to 0.247 m ATE RMSE with no loop closure, at a median of 20.2 ms per frame on a laptop CPU. It fails when people walk in front of the camera, and I report that too.*

Bir robot ya da drone nerede olduğunu her zaman GPS'ten öğrenemiyor; kapalı alanda elindeki tek bilgi çoğu zaman kamerası. Bu projede renk ve derinlik kamerasının görüntülerinden kameranın izlediği yolu hesaplayan küçük bir C++17 programı yazdım. Köşe bulma ve ilk konum için OpenCV kullandım. Konumu iyileştiren Gauss-Newton çözümünü ve son anahtar kareleri birlikte düzelten pencere düzeltmesini (bundle adjustment) ise Ceres ya da g2o gibi hazır bir kütüphane kullanmadan, Eigen ile kendim yazdım, çünkü asıl öğrenmek istediğim kısım oydu.

```
odometri rgbd_dataset_freiburg1_desk --cikti yol.txt
```

Çıktı, her kare için bir satır: `zaman tx ty tz qx qy qz qw` (TUM biçimi).

![yollar](sonuclar/yollar.png)

## Nasıl çalışıyor

1. **Köşeler:** her karede 1.500 ORB köşesi bulunuyor, mercek bozulması gideriliyor, köşenin derinliği okunuyor.
2. **Eşleştirme ve ilk konum:** köşeler önceki kareyle eşleştiriliyor. Eşleşen köşelerin haritadaki 3B yeri bilindiği için OpenCV'nin `solvePnPRansac` fonksiyonu kameranın konumunu kabaca buluyor.
3. **Konum iyileştirme:** konum, noktaların resme izdüşümü ile ölçülen köşeler arasındaki fark en az olana kadar Gauss-Newton ile düzeltiliyor. Sonra bütün harita resme izdüşürülüp kaçan eşleşmeler ekleniyor ve aynı işlem bir kez daha yapılıyor.
4. **Anahtar kare:** kamera 15 cm ilerleyince, 15 derece dönünce ya da eşleşme 100'ün altına inince o kare anahtar kare oluyor ve yeni noktalar haritaya giriyor.
5. **Pencere düzeltmesi:** son 10 anahtar karenin konumu ve gördükleri noktalar birlikte düzeltiliyor. Noktalar Schur tümleyeni ile denklemden çıkarıldığı için binlerce bilinmeyen yerine en fazla 54 bilinmeyenli bir denklem çözülüyor.

Her ölçümün üç kalıntısı var: piksel x, piksel y ve ters derinlik. Derinliği 1/z olarak kullandım, çünkü Kinect'in hatası uzaklığın karesiyle büyüyor; 1/z'de hata uzaklığa pek bağlı kalmıyor. Yanlış eşleşmeleri Huber ağırlığı bastırıyor.

Karşılaştırmak için aynı kodun üç sürümü var (`--surum`):

- **kare:** her kare bir öncekine göre bulunuyor.
- **anahtar:** kareler son anahtar kareye göre bulunuyor, pencere düzeltmesi yok.
- **pencere:** anahtar kare ve pencere düzeltmesi birlikte. Varsayılan sürüm bu.

Döngü kapatma (loop closure) yok: kamera daha önce geçtiği yere dönünce bunu fark etmiyor, biriken hata kalıyor.

## Veri

[TUM RGB-D](https://cvg.cit.tum.de/data/datasets/rgbd-dataset) (CC BY 4.0; Sturm ve ark., *A Benchmark for the Evaluation of RGB-D SLAM Systems*, IROS 2012). Kinect ile çekilmiş 640x480 renk ve derinlik görüntüleri ile hareket yakalama sistemiyle ölçülmüş gerçek yolu içeriyor.

| Kullanım | Diziler |
|---|---|
| Ayar | fr1/xyz, fr1/desk2 |
| Test | fr1/desk, fr1/room, fr2/desk, fr3/long_office_household (aşağıda fr3/office) |
| Zor durum testi | fr3/walking_xyz (kameranın önünde yürüyen iki insan) |

- Bütün eşikleri sadece ayar dizilerinde seçtim, sonra kilitledim. Test dizilerini ondan sonra çalıştırdım ve sonuca bakıp ayar değiştirmedim.
- **fr1/desk tam bağımsız bir test değil:** ayar için kullandığım fr1/desk2 ile aynı masaları gösteriyor. Asıl bağımsız testler başka oda ve kamerayla çekilmiş fr2 ve fr3 dizileri.
- Renk ve derinlik ayrı zamanlarda çekiliyor. Her renk karesine en fazla 0,02 saniye uzaktaki en yakın derinliği veriyorum.
- Veri setinin sayfası, derinlik hazır hizalandığı için 525 piksellik ortak ROS değerlerini öneriyor. Ayar dizilerinde her kameranın kendi kalibrasyonu daha iyi çıktı (fr1/xyz'de RPE 0,016'ya karşı ROS ile 0,024 m/s), onu kullandım. ROS değerleri `--kamera ros` ile seçilebiliyor.

`ornekler/` klasöründe fr1/xyz dizisinden, üçer kare atlayarak aldığım 20 kare var.

## Sonuçlar

- **ATE:** hesaplanan yol gerçek yolun üstüne döndürülüp kaydırılarak oturtuluyor, kalan farkın karesel ortalaması (RMSE) alınıyor. Ölçek düzeltmesi yapmıyorum, çünkü derinlik zaten metre cinsinden.
- **RPE:** 1 saniye arayla iki kare arasındaki hareketin hatası, yani saniyede biriken kayma.

Her diziyi 5 farklı RANSAC tohumuyla çalıştırdım. Tablolarda ortanca var; beş koşu farklı çıktıysa parantez içinde en az ve en çok değer yazıyor. fr2/desk'te gerçek yol 2.965 karenin 2.260'ı için var, hata sadece o karelerde hesaplanıyor.

### ATE (metre)

| Dizi | Kare sayısı | kare | anahtar | pencere |
|---|---|---|---|---|
| fr1/desk | 596 | 0,073 | 0,061 | **0,028** |
| fr1/room | 1362 | 0,355 | 0,369 | **0,247** |
| fr2/desk | 2965 | 0,451 | 0,088 | **0,083** |
| fr3/office | 2488 | 0,449 | 0,161 | **0,057** |

### RPE (m/s / derece/s)

| Dizi | kare | anahtar | pencere |
|---|---|---|---|
| fr1/desk | 0,047 / 2,82 | 0,032 / 2,13 | **0,024** / 1,49 |
| fr1/room | 0,063 / 2,70 | 0,059 / 2,46 | **0,056** / 1,96 |
| fr2/desk | 0,029 / 1,22 | **0,013** / 0,51 | 0,014 / 0,50 |
| fr3/office | 0,022 / 0,84 | 0,012 / 0,52 | **0,009** / 0,47 |

Takip bu dört dizide sadece fr1/desk'te, **anahtar** sürümünde 1 karede koptu.

### Yayınlanmış sonuçlarla karşılaştırma

[Kerl ve ark. 2013](https://cvg.cit.tum.de/_media/spezial/bib/kerl13iros.pdf) Tablo II, döngü kapatmasız sütunlar. RPE, m/s:

| Dizi | Kerl, kareden kareye | benim, kare | Kerl, anahtar kareli | benim, anahtar | benim, pencere |
|---|---|---|---|---|---|
| fr1/desk | 0,036 | 0,047 | 0,030 | 0,032 | 0,024 |
| fr1/room | 0,058 | 0,063 | 0,048 | 0,059 | 0,056 |

Kerl ve ark. köşe eşleştirmiyor, bütün pikselleri kullanıyor. Makale RPE'nin aralığını açıkça yazmıyor; birimi m/s olduğu için veri setinin kendi aracındaki 1 saniyelik aralığı kullandıklarını varsaydım.

[ORB-SLAM2](https://arxiv.org/pdf/1610.06475) Tablo III, ATE, metre. Bu adil bir yarış değil, sadece üst sınır: ORB-SLAM2 döngü kapatıyor ve bütün haritayı düzeltiyor, benimki ikisini de yapmıyor.

| Dizi | ORB-SLAM2 | benim, pencere | ölçek düzeltilseydi |
|---|---|---|---|
| fr1/desk | 0,016 | 0,028 | 0,028 |
| fr1/room | 0,047 | 0,247 | 0,246 |
| fr2/desk | 0,009 | 0,083 | 0,024 |
| fr3/office | 0,010 | 0,057 | 0,055 |

Son sütun ana sonuç değil, hatanın kaynağını gösteriyor. fr2/desk'te hatanın çoğu ölçekten geliyor: hesapladığım yol gerçeğinden yaklaşık %4 uzun. ORB-SLAM2 makalesi de fr2 dizilerinin derinliğinde %4'lük bir sapma olduğunu yazıyor ve kendi sonucunda bunu düzeltmiş. Ben düzeltmedim.

### Zor durum: yürüyen insanlar

| fr3/walking_xyz | kare | anahtar | pencere |
|---|---|---|---|
| ATE (m) | 1,12 (1,11-1,13) | 0,44 (0,38-0,45) | 0,49 (0,47-1,20) |
| RPE (m/s) | 0,33 | 0,18 | 0,24 (0,24-0,45) |
| Takibin koptuğu kare (827 karede) | 114 (105-115) | 114 (105-115) | 4 (4-44) |

Program bu dizide işe yaramıyor. Sahnenin durduğunu varsayıyor; görüntünün büyük kısmını yürüyen insanlar kaplayınca kameranın değil insanların hareketini takip edebiliyor.

### Hız

fr1/desk, Ryzen 7 6800H, işlemcide. Diskten okuma hariç, ilk 30 kare ısınma; üç turun ortancası (`olcum/hiz_olc.py`):

| Sürüm | Ortanca | Karelerin %95'i bundan hızlı |
|---|---|---|
| kare | 13,0 ms | 14,4 ms |
| anahtar | 12,9 ms | 14,2 ms |
| pencere | 20,2 ms | 34,3 ms |

Kamera saniyede 30 kare veriyor, yani kare başına 33 ms süre var. Pencere sürümü ortancada yetişiyor, ama pencere düzeltmesi sadece anahtar kare eklenince çalıştığı için o karelerde süre 33 ms'yi aşabiliyor.

### Hesabı nasıl kontrol ettim

ATE ve RPE'yi kendi betiğimle hesaplayıp [evo](https://github.com/MichaelGrupp/evo) ile karşılaştırdım (7 dizi, 3 sürüm). ATE bütün satırlarda altı basamağa kadar aynı. evo'da saniye birimi olmadığı için RPE'yi iki tarafta da 30 kare arayla hesapladım: metre değerleri aynı, derecedeki fark 0,00001'den küçük (`sonuclar/evo_karsilastirma.csv`).

## Çıkardığım sonuçlar

- **Konumu neye göre bulduğum çok fark ettiriyor.** Üç sürümde köşeler ve çözüm aynı. fr3/office'te sadece referansı önceki kareden anahtar kareye almak ATE'yi 0,45 metreden 0,16 metreye, pencere düzeltmesi de 0,06 metreye indirdi. Ama bu her dizide böyle değil: fr1/room'da anahtar kare tek başına ATE'yi düşürmedi.
- **Pencere düzeltmesi her yerde aynı ölçüde işe yaramadı.** fr2/desk'te anahtar kareye göre neredeyse hiçbir şey kazandırmadı, RPE biraz kötüleşti (0,013 → 0,014). Sebebini kesin bilmiyorum; tahminim, derinlikteki ölçek sapmasının piksel ölçümleriyle çelişmesi.
- **Tek bir kötü an bütün sonucu belirleyebiliyor.** fr1/room'da hatanın en büyük parçası 6,6. saniyede: kamera beyaz tavana ve panjurlu pencerelere bakarken yol 5 karede 31 cm sıçrıyor. Tahminim, tekrar eden panjur çizgilerinin ve düz tavanın yanlış eşleşme vermesi. Döngü kapatma olmadığı için bu hata sona kadar kalıyor.
- **Beş tohum gerçek belirsizliği göstermiyor.** Yürüyen insanlar dışında tohum, tablolardaki basamaklarda hiçbir sayıyı değiştirmedi. Ama tek bir ayarı biraz değiştirmek fr1/desk2'de ATE'yi 0,039 ile 0,065 arasında oynattı (`sonuclar/ayar_denemeleri.csv`). Yani birkaç milimetrelik ya da bir santimetrelik farklara anlam yüklememek gerekiyor.
- **Yol tam anlamıyla canlı değil.** Dosya dizi bitince yazılıyor ve anahtar kareler pencereden çıkana kadar düzelmeye devam ediyor. Bir robot o anki konumu isteseydi bir miktar daha hatalı değer alırdı, bunu ölçmedim.

## Yaptığım hatalar

- **RANSAC'ın seçtiği eşleşmelerle yetinmiştim.** Gauss-Newton'a sadece onları veriyordum. fr1/xyz'yi üç tohumla çalıştırınca ATE 0,012 ile 0,028 metre arasında değişti; tek tohumla baksaydım fark etmeyecektim. RANSAC'ı sadece ilk konum için kullanıp bütün eşleşmeleri Gauss-Newton'a verince (yanlışları Huber bastırıyor) tohumun etkisi kayboldu.
- **Kareleri sadece son anahtar kareyle eşleştiriyordum.** Hızlı harekette görüntü bulanıklaşınca eşleşme bulunamıyor, fr1/desk2'de takip 10 kare kopuyordu. Önce bir önceki kareyle eşleştirip noktaları yine haritadan alınca kopma sıfıra indi, çünkü iki komşu kare benzer şekilde bulanık.

## Dosyalar

| Dosya | Ne işe yarıyor |
|---|---|
| `src/ana.cpp` | komut satırı |
| `src/veri.cpp` | dizi listelerini okuma, zaman eşleştirme, kamera kalibrasyonu, yolu yazma |
| `src/takip.cpp` | köşeler, eşleştirme, anahtar kareler ve harita |
| `src/optimizasyon.cpp` | SO3/SE3, türevler, Gauss-Newton ve pencere düzeltmesi |
| `test/testler.cpp` | türev, SE3, konum bulma, pencere düzeltmesi ve veri okuma testleri |
| `olcum/degerlendir.py` | ATE ve RPE hesabı |
| `olcum/calistir.py` | bütün dizileri üç sürüm ve beş tohumla çalıştırıyor |
| `olcum/ayar_dene.py` | ayarları teker teker değiştirip ayar dizilerinde deniyor |
| `olcum/evo_kontrol.py` | hesabımı evo ile karşılaştırıyor |
| `olcum/hiz_olc.py`, `olcum/grafik.py` | süre ölçümü ve yol grafikleri |
| `ornekler/` | 20 karelik örnek dizi |
| `sonuclar/` | bütün koşuların sonuçları |
| `.github/workflows/derle.yml` | Windows ve Ubuntu'da derleme, testler ve örnek diziyle çalıştırma |

## Çalıştırma

Eigen 5.0.1'i CMake kendisi indiriyor. OpenCV 5.1.0'ı bir kere kurmak gerekiyor.

**Windows:** Visual Studio 2022'de "C++ ile masaüstü geliştirme" paketi kurulu olmalı. Başlat menüsünden "Developer PowerShell for VS 2022"yi açıp repo klasöründe:

```powershell
curl.exe -L -o opencv.exe https://github.com/opencv/opencv/releases/download/5.1.0/opencv-5.1.0-windows.exe
Start-Process -Wait .\opencv.exe -ArgumentList "-okutuphane", "-y"
cmake -S . -B build "-DOpenCV_DIR:PATH=kutuphane/opencv/build"
cmake --build build --config Release
ctest --test-dir build -C Release
.\build\Release\odometri.exe ornekler\freiburg1_xyz_20kare --cikti yol.txt
```

**Ubuntu 24.04:** `g++`, `cmake` ve `ninja-build` kurulu olmalı. OpenCV'nin sadece gereken modüllerini kaynaktan derliyorum:

```bash
curl -L https://github.com/opencv/opencv/archive/refs/tags/5.1.0.tar.gz | tar xz
cmake -S opencv-5.1.0 -B opencv-build -G Ninja -DCMAKE_BUILD_TYPE=Release -DBUILD_LIST=core,imgproc,imgcodecs,features,geometry \
  -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_opencv_apps=OFF -DCMAKE_INSTALL_PREFIX=$PWD/kutuphane/opencv
cmake --build opencv-build --target install
cmake -S . -B build -DOpenCV_DIR:PATH=kutuphane/opencv/lib/cmake/opencv5
cmake --build build
ctest --test-dir build
./build/odometri ornekler/freiburg1_xyz_20kare --cikti yol.txt
```

Kullanım:

```
odometri dizi/                        yolu yol.txt dosyasına yazar
odometri dizi/ --cikti baska.txt
odometri dizi/ --surum anahtar        kare, anahtar ya da pencere (varsayılan)
odometri dizi/ --kamera fr1           fr1, fr2, fr3 ya da ros; varsayılan klasör adından bulunur
odometri dizi/ --tohum 3              RANSAC'ın rastgele sayı tohumu
odometri dizi/ --ayar pencere=15      takip ayarını değiştirir, birden çok kez yazılabilir
```

Ölçümleri tekrarlamak için dizileri [indirme sayfasından](https://cvg.cit.tum.de/data/datasets/rgbd-dataset/download) alıp bir klasöre açmak gerekiyor (aşağıda `veri/`; 7 dizi, indirme 5,8 GB):

```
pip install -r olcum/requirements.txt
python olcum/degerlendir.py yol.txt ornekler/freiburg1_xyz_20kare/groundtruth.txt
python olcum/calistir.py veri --kume ayar --tohum 3
python olcum/ayar_dene.py veri
python olcum/calistir.py veri
python olcum/hiz_olc.py veri
python olcum/grafik.py veri
pip install evo==1.38.3
python olcum/evo_kontrol.py veri
```

## Lisans

MIT. `ornekler/` klasöründeki görüntüler TUM RGB-D veri setinden ve CC BY 4.0 lisanslı; 20 kareyi seçip listeleri kısalttım, görüntüleri değiştirmedim. OpenCV Apache-2.0, Eigen MPL-2.0 lisanslı; ikisi de repoda yok, derlerken indiriliyor. evo (GPL-3.0) sadece hesabımı kontrol etmek için dışarıdan çalıştırdığım bir araç.
