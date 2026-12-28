# robot_kol_description

4 eksenli robot kol ve kremayerli tutucu (Fusion modeli, 2026-12-25).

| Dosya | Ne |
|---|---|
| `urdf/robot_kol.urdf` | 4 eksen + 2 hareketli çene |
| `urdf/robot_kol_sabit_tutucu.urdf` | 4 eksen, çeneler 30 mm açık ve sabit |
| `urdf/robot_kol.urdf.xacro` | kaynak; `tutucu:=hareketli\|sabit`, `acik:=0..0.028` (çene başına m), `mesh_yolu:=...` |
| `config/initial_positions.yaml` | bekleme (idle) duruşu: üst kol dik, ön kol yatay, tutucu aşağı |
| `meshes/visual`, `meshes/collision` | görünüm (renk başına STL) ve çarpışma (dışbükey parçalar, OBJ) |

URDF ve mesh klasörleri birlikte taşınmalı. Birim m, kg, rad. Sıfır duruşu: kol yatay ve +x yönünde açık, masa z = 0.

| Eklem | Hareket | Sınır | Tork | Hız |
|---|---|---|---|---|
| joint_1 | taban | ±170° | 11,3 Nm | 30°/s |
| joint_2 | omuz, + yukarı | 0…110° | 48 Nm | 20°/s |
| joint_3 | dirsek, + yukarı | −120…145° | 35,2 Nm | 30°/s |
| joint_4 | bilek, + yukarı | ±90° | 3,1 Nm | 60°/s (varsayım) |
| cene_1/2_eklem | çene | 0…28 mm | 25 N | 50 mm/s (varsayım) |

- J1–J3 torku motorun tutma torku × redüksiyon; kayıpsız üst sınır. Gerçekte omuz kayışı daha önce sınırlar.
- J3 alt sınırı J2'ye bağlıdır (J2 = 0 iken J3 ≥ 0); URDF bunu ifade edemez. Tablo: `Baski/Asama4_Gripper/Baski_Ayarlari.md`.
- `cene_2_eklem` `cene_1_eklem`'i taklit eder (mimic). PyBullet mimic'i uygulamaz; ikisine aynı değer verilmeli.
- Kütleler hacim × yoğunluk (PETG %65 dolu). NEMA 17 (0,35 kg) ve NEMA 24 (1,40 kg) kütleleri tahmin. Kablo ve elektronik yok.
- xacro çıktısını elle URDF yaparken `xacro robot_kol.urdf.xacro > cikti.urdf` kullanın; tek satırlık XML PyBullet'te açılmaz.
- Pinyon ve kasnaklar görseldir, dönmez.
- Yeniden üretim: `Hesaplar/urdf_uret.py`.
