# ur10_dl_circle: UR10 ile derin öğrenmeyle çember tarama

UR10 robot kolunun ucundaki L parçasının ucu (`l_tip`), merkezi (x, y, z), yarıçapı r ve eğimi θ verilen
bir çemberi dolaşır. Eklem açıları **MoveIt ile değil, eğitilmiş bir sinir ağıyla (öğrenilmiş ters
kinematik)** bulunur ve doğrudan `scaled_joint_trajectory_controller`'a gönderilir. MoveIt yalnızca
karşılaştırma için referans olarak kullanılır.

BLM6191 Robotlar, Ödev 2.

---

## İçindekiler
1. [Gereksinimler ve kurulum](#1-gereksinimler-ve-kurulum)
2. [Çalıştırma](#2-çalıştırma)
3. [Paket yapısı](#3-paket-yapısı)
4. [Yöntem](#4-yöntem)
5. [Sonuçlar](#5-sonuçlar)
6. [Sınırlamalar](#6-sınırlamalar)
7. [Ağı yeniden eğitmek](#7-ağı-yeniden-eğitmek)

---

## 1. Gereksinimler ve kurulum

- Ubuntu 24.04, ROS 2 Jazzy, Gazebo (Harmonic)
- ROS paketleri: `ur_simulation_gz`, `ur_description`, `ros_gz_sim`, `xacro`, `tf2_ros_py`, `control_msgs`
- Yalnızca MoveIt kıyası için: `ur10_cpp` paketi (ders paketi), `ur_moveit_config`, `ur_robot_driver`
- Yalnızca ağı yeniden eğitmek için: Python 3 + PyTorch (bkz. [bölüm 7](#7-ağı-yeniden-eğitmek))

Robotu çalıştırmak için PyTorch **gerekmez**: eğitilmiş ağın ağırlıkları C++ koduna gömülüdür.

```bash
cd ~/robotlar_ws
rosdep install --from-paths src --ignore-src -y
colcon build --packages-select ur10_dl_circle
source install/setup.bash
```

## 2. Çalıştırma

İki terminal kullanılır.

**1. terminal: simülasyon** (Gazebo + UR10 + L parçası + controller'lar; çember, RViz ve MoveIt yok)
```bash
ros2 launch ur10_dl_circle sim.launch.py
```

**2. terminal: çember** (Gazebo'ya yeşil çemberi çizer, robotu ağ ile dolaştırır ve ölçer)
```bash
ros2 launch ur10_dl_circle dl_circle.launch.py center_x:=0.6 center_y:=0.3 center_z:=0.6 radius:=0.35 tilt_deg:=45
```

| Argüman | Varsayılan | Anlamı |
|---|---|---|
| `center_x`, `center_y`, `center_z` | 0.6, 0.0, 0.5 | Çember merkezi, `world` çerçevesinde (m) |
| `radius` | 0.25 | Yarıçap (m) |
| `tilt_deg` | 45 | Çember düzleminin world X ekseni etrafındaki eğimi (°); 0 yatay, 90 dik |
| `measure` | true | Ucun çembere uzaklığını ölç ve `result/` klasörüne yaz |

Robot önce 4 s'de çemberin başlangıç noktasına (φ = 0, yani merkez + r·x̂) gider, sonra 72 noktalık turu
7.2 s'de tamamlar. Her çalıştırmada Gazebo'daki eski çember silinip yenisi çizilir. Bir sonraki çemberi
robot durduktan sonra başlatın.

**MoveIt ile kıyas** (ders paketindeki referans node `sphere_trajectory`; MoveIt'li simülasyon gerekir):
```bash
ros2 launch ur10_cpp ur10_gazebo_moveit.launch.py gazebo_rim:=false
ros2 launch ur10_dl_circle moveit_circle.launch.py center_x:=0.6 center_y:=0.3 center_z:=0.6 radius:=0.35 tilt_deg:=45
```

**Tablo ve grafikleri üretmek:**
```bash
python3 src/ur10_dl_circle/scripts/plot_results.py      # result/ klasöründen okur, oraya yazar
```

## 3. Paket yapısı

```
ur10_dl_circle/
├── src/ur10_node.cpp                     çember → ağ → JointTrajectory (C++)
├── dl_ik/                                ağın eğitimi (PyTorch), bkz. bölüm 7
├── include/ur10_dl_circle/ik_weights.hpp eğitilmiş ağın ağırlıkları (otomatik üretildi)
├── scripts/measure_circle.py             ölçüm node'u: /tf'ten l_tip ↔ hedef çember
├── scripts/plot_results.py               sonuç tablosu ve grafikler
├── result/                               ölçümler (CSV), tablo ve grafikler
├── launch/sim.launch.py                  Gazebo simülasyonu
├── launch/dl_circle.launch.py            çember çiz + ur10_node + ölçüm
├── launch/moveit_circle.launch.py        aynı çember, MoveIt referansıyla + ölçüm
├── launch/sphere_rim_model.launch.py     Gazebo'ya görsel çember modeli (ders paketinden)
└── urdf/ur10_l_attachment.urdf.xacro     UR10 + L parçası (ders paketinden)
```

**Topic'ler**

| | Topic | Mesaj |
|---|---|---|
| `ur10_node` okur | `/joint_states` | `sensor_msgs/msg/JointState` |
| `ur10_node` yazar | `/scaled_joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` |
| `ur10_node` yazar | `/sphere_trajectory/markers` | `visualization_msgs/msg/MarkerArray` (RViz için hedef çember) |
| `measure_circle.py` okur | `/tf` (`world → l_tip`), `/scaled_joint_trajectory_controller/controller_state` | |

## 4. Yöntem

### 4.1 Problem
6 eksenli kolda, ucun bir konumu **ve yönelimi** için genelde 8'e kadar farklı eklem çözümü vardır.
Uç çember boyunca teğet yönelimle ilerler: L parçasının y ekseni merkezden dışarı, z ekseni çember
düzleminin normalinin tersine bakar. Ağın görevi, bu 6 serbestlik dereceli hedef pozdan 6 eklem açısını
bulmaktır.

### 4.2 Veri: ileri kinematikten (FK)
Veri MoveIt'ten değil, robotun ileri kinematiğinden üretildi. Rastgele eklem açıları seçilip FK ile ucun
pozu hesaplanır ve (poz, açılar) çifti kaydedilir. FK, URDF'teki eklem dönüşümlerinin
(`T = Trans(xyz) · Rz Ry Rx · Rz(q)`) zincirleme çarpımıdır ve PDF'teki Tablo 2 ile doğrulanmıştır.

Ağın tek bir çözüm öğrenmesi için veri tek bir **duruş tipine** sınırlandı:
- dirsek "yukarı": q3 ∈ [0.15, π − 0.15]
- bilek dönmemiş: q5 ∈ [−π + 0.15, −0.15]
- omuz ileri bakıyor: bileğin, omzun baktığı yöndeki yatay uzaklığı u < −0.15 m (omuz tekilliğinden de uzak)
- zemin: dirsek, bilekler ve uç z > 0.05 m

3 000 000 rastgele duruştan bu filtrelerden geçen **587 889 örnek** kullanıldı.

### 4.3 Ağ
- **Girdi (9):** uç konumu (x, y, z) + döndürme matrisinin ilk iki sütunu (6D yönelim gösterimi; kuaterniyon
  ve Euler açılarının süreksizliklerinden kaçınır). Girdi, eğitim verisinin ortalaması ve standart
  sapmasıyla normalize edilir.
- **Gövde:** çok katmanlı algılayıcı (MLP), 4 gizli katman × 512 nöron, SiLU aktivasyonu; ~799 bin parametre.
- **Çıktı (12):** her eklem için sin ve cos; açı `atan2(sin, cos)` ile bulunur (±180° sıçramasını önler).

### 4.4 Eğitim
- Kayıp = açı kaybı (sin/cos MSE) + 10 × **FK kaybı**. FK kaybı, tahmin edilen açılarla ucun gittiği pozun
  hedeften farkıdır; FK PyTorch'ta türevlenebilir yazıldığı için doğrudan eğitime katılır. Eklemleri uçtaki
  etkilerine göre tartar ve "uç doğru yerde" hedefini doğrudan küçültür. İlk 5 epoch yalnızca açı kaybı.
- Adam (lr 1e-3, kosinüs azalma), batch 4096, 100 epoch, %5 doğrulama; RTX 5070'te ~2 dakika.
- **Doğrulama:** uç konum hatası ortalama **6.1 mm**, örneklerin %95'i **12.2 mm**'nin altında; yönelim
  hatası ortalama 0.51°.

### 4.5 Ağın C++'ta çalıştırılması
`export_cpp.py`, eğitilmiş ağırlıkları `include/ur10_dl_circle/ik_weights.hpp` dosyasına sabit diziler
olarak yazar. `ur10_node` aynı hesabı düz döngülerle yapar: normalize → 4 × (W·x + b, SiLU) → çıkış → atan2.
C++ çıktısı PyTorch'la karşılaştırıldı: en büyük fark 7·10⁻⁷ rad. Robot tarafında PyTorch'a veya GPU'ya gerek
yoktur; bir tur (73 nokta) birkaç milisaniyede hesaplanır.

### 4.6 Yörüngenin oluşturulması (`ur10_node`)
1. `/joint_states`'ten mevcut açılar okunur (isimle eşlenerek; topic'teki sıra alfabetiktir).
2. Çember 72 eşit parçaya bölünür, her noktanın hedef pozu ağa verilir.
3. Her açı, bir önceki noktanın açısına en yakın 2π katına kaydırılır (robot boşuna tam tur atmasın).
4. **Eklem limitine sığdırma:** teğet yönelim yüzünden wrist_3 her turda ~360° döner. Art arda turlarda bu
   birikip ±360° limitine dayanıyordu. Bu yüzden her eklemin tur boyunca kapladığı aralık, ortası 0'a en
   yakın olacak şekilde 360°'nin katı kadar kaydırılır (duruş değişmez, yalnızca bilek "geri sarılır").
5. Eklem hız limitleri kontrol edilir; aşılıyorsa yörünge gönderilmez.
6. Tek bir `JointTrajectory` olarak gönderilir: ilk nokta 4 s'de, sonrakiler 0.1 s arayla.

### 4.7 Ölçüm (`measure_circle.py`)
Robot hareket ederken `/tf`'ten `world → l_tip` saniyede 50 kez okunur. Uç çemberin başlangıç noktasına
vardığı andan hareket bitene kadarki her ölçüm için:
- **çembere uzaklık** (ana ölçüt), **düzlemden sapma** ve **yarıçaptan sapma**
- turun tamamlanıp tamamlanmadığı (çemberin bütün 5°'lik dilimlerinden geçildi mi)
- controller'ın raporladığı en büyük eklem takip hatası

Ölçüm, robotu hangi node'un hareket ettirdiğinden bağımsızdır; ağ ve MoveIt aynı ölçütle ölçülür.

## 5. Sonuçlar

Yedi farklı çember, Gazebo'da hem bu paketteki ağla (`dl_circle.launch.py`) hem de ders paketindeki
MoveIt referansıyla (`moveit_circle.launch.py`) çalıştırıldı. Değerler, tur boyunca `/tf`'ten okunan `l_tip`
konumunun hedef çembere uzaklığıdır (bkz. 4.7). Yedi çemberin hepsi iki yöntemle de tamamlandı.

| # | Merkez (x, y, z) m | r (m) | Eğim | Ağ: ort. / en büyük (mm) | MoveIt: ort. / en büyük (mm) |
|---|---|---|---|---|---|
| C1 | (0.6, 0.0, 0.5) | 0.25 | 45° | 3.56 / 8.05 | 0.16 / 0.28 |
| C2 | (0.6, 0.3, 0.6) | 0.35 | 45° | 3.38 / 7.50 | 0.25 / 0.49 |
| C3 | (0.6, 0.6, 0.6) | 0.35 | 45° | 3.88 / 7.44 | 0.24 / 0.44 |
| C4 | (0.6, 0.0, 0.5) | 0.25 | 0° | 2.45 / 6.88 | 0.16 / 0.29 |
| C5 | (0.7, 0.2, 0.4) | 0.30 | 30° | 4.61 / 10.18 | 0.21 / 3.19 |
| C6 | (0.5, −0.3, 0.7) | 0.20 | 90° | 3.85 / 9.80 | 0.11 / 0.19 |
| C7 | (0.6, −0.2, 0.5) | 0.30 | 60° | 3.17 / 8.39 | 0.20 / 0.36 |

Düzlemden ve yarıçaptan sapma ile eklem takip hatası dahil tam tablo: [`result/sonuclar.md`](result/sonuclar.md).
Ham ölçümler: `result/olcumler.csv` (her çalıştırma bir satır) ve `result/<yöntem>_<çember>_iz.csv`
(turdaki her ölçüm noktası).

![Uç ile hedef çember arasındaki uzaklık](result/ozet.png)

Her çember için ucun yolu ve tur boyunca hata: `result/cember_1.png` … `result/cember_7.png`. Örnek:

![C2: ödevdeki çember](result/cember_2.png)

**Değerlendirme**

- Ağ, test edilen bütün çemberlerde ucu çembere ortalama **2.5–4.6 mm**, en kötü noktada **≤ 10.2 mm**
  yakınlıkta tutmaktadır. Bu, eğitimdeki doğrulama hatasıyla (ortalama 6.1 mm, %95'i 12.2 mm altında)
  uyumludur; yani ağ çemberlerde genel başarımından daha kötü değildir.
- Hata tur boyunca düzgün dağılmaz, birkaç noktada tepe yapar (bkz. `cember_*.png` sağ grafik). Tepeler
  ağın yaklaşık hatasından gelir; Gazebo'daki takip hatası küçüktür (eklemlerde ≤ 1.6°).
- MoveIt referansı sayısal IK ile 1 mm'nin altında kalır (C5'teki 3.2 mm'lik tek tepe dışında). Ağ MoveIt'ten
  yaklaşık 15–20 kat daha az hassastır, ama her noktayı iterasyonsuz, tek bir ileri geçişle
  hesaplar.
- Denemelerde ağ yörüngesi eklem hız limitlerinin en fazla %30–57'sini kullandı ve ardışık turlar arasında wrist_3
  limitine dayanmadı (4.6'daki kaydırma).

## 6. Sınırlamalar

- **Çalışma alanı:** ağ yalnızca eğitim verisinin kapsadığı bölgede güvenilirdir. PDF'teki x = 0 merkezli
  çember (0.0, 0.3, 0.6), robotun tam üstünden ve arkasından geçtiği için ağın görmediği bölgeye (omuz
  tekilliği yakını) düşer: bazı noktalarda hata 50 cm'ye çıkar ve eklemlerde ani sıçramalar oluşur.
  `ur10_node` bu yörüngeyi hız limiti aşıldığı için göndermez. Aynı çemberi MoveIt de çarpışmasız
  planlayamamaktadır (en fazla %60'ı). Bu nedenle sonuçlarda x = 0.6 kullanılmıştır.
- **Doğruluk:** uç hatası birkaç milimetredir; MoveIt'in sayısal ters kinematiği (KDL) ise 1 mm'nin altında
  kalır. Ağın hatası, eğitim verisinin ve ağ boyutunun bir sonucudur.
- **Çarpışma kontrolü yoktur:** ağın açıları kendi kendine veya zemine çarpma açısından denetlenmez
  (yalnızca eklem hız limitleri kontrol edilir).
- **Tek duruş tipi:** ağ, verinin sınırlandığı tek bir dirsek/bilek/omuz konfigürasyonunu bilir.

## 7. Ağı yeniden eğitmek

Eğitim kodu paketin içindeki `dl_ik/` klasöründedir (PyTorch; ROS'a bağlı değildir, colcon tarafından
derlenmez). Eğitilmiş model `dl_ik/model.pt` olarak pakettedir; veri seti (`dl_ik/data/`) ve sanal ortam
(`dl_ik/.venv/`) depoya konmaz, aşağıdaki komutlarla yeniden oluşturulur.

| Dosya | Görev |
|---|---|
| `fk.py` | Türevlenebilir ileri kinematik (PyTorch), Tablo 2 testi |
| `generate_data.py` | Rastgele açılar → FK → filtreler → `data/dataset.pt` |
| `model.py` | Ağ tanımı (MLP) |
| `train.py` | Eğitim → `model.pt`, `train_log.csv` |
| `test_circle.py` | Gazebo'suz test: çember noktaları → ağ → FK → hata |
| `export_cpp.py` | `model.pt` → `include/ur10_dl_circle/ik_weights.hpp` |

```bash
cd src/ur10_dl_circle/dl_ik
python3 -m venv --system-site-packages .venv && source .venv/bin/activate
pip install torch --index-url https://download.pytorch.org/whl/cu128   # RTX 50xx için cu128
python fk.py              # FK testi (Tablo 2)
python generate_data.py   # veri seti (birkaç saniye)
python train.py           # eğitim (GPU'da ~2 dakika)
python test_circle.py     # Gazebo'suz çember testi
python export_cpp.py      # ağırlıkları C++'a yaz
cd ../../.. && colcon build --packages-select ur10_dl_circle   # yeniden derle
```
