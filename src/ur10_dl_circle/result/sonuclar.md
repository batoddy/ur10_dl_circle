# Farklı çemberlerde test sonuçları

Uzaklık: Gazebo'da tur boyunca /tf'ten okunan l_tip konumunun hedef çembere uzaklığı.

| # | Merkez (x, y, z) m | r (m) | Eğim | Yöntem | Durum | Ort. uzaklık (mm) | En büyük (mm) | Düzlemden en büyük (mm) | Yarıçaptan en büyük (mm) | Eklem takip hatası (°) |
|---|---|---|---|---|---|---|---|---|---|---|
| C1 | (0.6, 0, 0.5) | 0.25 | 45° | Derin öğrenme ağı | tamamlandı | 3.56 | 8.05 | 6.00 | 5.93 | 1.10 |
| C1 | (0.6, 0, 0.5) | 0.25 | 45° | MoveIt (referans) | tamamlandı | 0.16 | 0.28 | 0.13 | 0.28 | 0.67 |
| C2 | (0.6, 0.3, 0.6) | 0.35 | 45° | Derin öğrenme ağı | tamamlandı | 3.38 | 7.50 | 3.91 | 6.97 | 1.42 |
| C2 | (0.6, 0.3, 0.6) | 0.35 | 45° | MoveIt (referans) | tamamlandı | 0.25 | 0.49 | 0.08 | 0.49 | 0.67 |
| C3 | (0.6, 0.6, 0.6) | 0.35 | 45° | Derin öğrenme ağı | tamamlandı | 3.88 | 7.44 | 6.07 | 7.38 | 1.28 |
| C3 | (0.6, 0.6, 0.6) | 0.35 | 45° | MoveIt (referans) | tamamlandı | 0.24 | 0.44 | 0.05 | 0.44 | 0.69 |
| C4 | (0.6, 0, 0.5) | 0.25 | 0° | Derin öğrenme ağı | tamamlandı | 2.45 | 6.88 | 4.91 | 4.98 | 1.16 |
| C4 | (0.6, 0, 0.5) | 0.25 | 0° | MoveIt (referans) | tamamlandı | 0.16 | 0.29 | 0.04 | 0.29 | 0.67 |
| C5 | (0.7, 0.2, 0.4) | 0.3 | 30° | Derin öğrenme ağı | tamamlandı | 4.61 | 10.18 | 7.99 | 8.51 | 1.17 |
| C5 | (0.7, 0.2, 0.4) | 0.3 | 30° | MoveIt (referans) | tamamlandı | 0.21 | 3.19 | 0.25 | 3.18 | 0.66 |
| C6 | (0.5, -0.3, 0.7) | 0.2 | 90° | Derin öğrenme ağı | tamamlandı | 3.85 | 9.80 | 6.21 | 9.79 | 1.52 |
| C6 | (0.5, -0.3, 0.7) | 0.2 | 90° | MoveIt (referans) | tamamlandı | 0.11 | 0.19 | 0.10 | 0.19 | 0.67 |
| C7 | (0.6, -0.2, 0.5) | 0.3 | 60° | Derin öğrenme ağı | tamamlandı | 3.17 | 8.39 | 8.17 | 7.57 | 1.56 |
| C7 | (0.6, -0.2, 0.5) | 0.3 | 60° | MoveIt (referans) | tamamlandı | 0.20 | 0.36 | 0.13 | 0.36 | 10.58 |
