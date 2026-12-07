# ROS 2 Autonomous Explorer (`otonom_gezgin_py`)

https://github.com/user-attachments/assets/12653973-c7a1-42e1-876f-bac0e97f6734

**ROS 2 Humble** ve **Gazebo Classic 11** simülasyon ortamında **TurtleBot3 Burger** platformu üzerinde geliştirilmiş; harici bir harita veya önceden tanımlanmış rota olmadan bilinmeyen kapalı ortamlarda çarpmadan gezinti ve otonom alan keşfi gerçekleştiren modüler bir ROS 2 (`ament_python`) paketidir.

---

## Proje Özeti ve Temel Özellikler

Kapalı ve çok bölmeli ortamlarda çalışan otonom mobil robotların karşılaştığı en temel problemlerden biri yerel minimumlara (köşelere veya dar koridor döngülerine) sıkışmadan alanın tamamını tarayabilmektir. Bu proje, salt reaktif engel kaçınma yöntemlerinin kısıtlarını aşmak amacıyla geliştirilmiştir:

* **360° LiDAR Sektör Analizi (`/scan`):** Ham lazer mesafe ölçümleri gürültü ve sonsuz (`inf`) değerlerden arındırılarak ön, ön-sağ ve sağ tarama konilerine ayrılır.
* **Odometri Tabanlı Yol ve Mesafe Takibi (`/odom`):** Robotun anlık $(x, y)$ konum değişimlerinden Öklid mesafesi hesaplanarak toplam kat edilen yol ve duvar takip süresi ölçülür.
* **Hibrit Sonlu Durum Makinesi (FSM):** **Sağ El Kuralı ile Duvar Takibi** ve **Köprüleme (Bridge Exploration)** stratejilerini birleştirerek robotun dış duvar döngüsüne hapsolmadan iç koridorlara ve odalara geçiş yapmasını sağlar.
* **Parametrik ve Modüler Mimari:** Hız ve güvenlik eşikleri kaynak koddan ayrılarak `config/parametreler.yaml` dosyasına taşınmış; simülasyon dünyası ve kontrol düğümü tek bir `launch` dosyası altında birleştirilmiştir.

---

## Sistem Mimarisi ve ROS 2 Haberleşme Yapısı

Sistem, sensör verilerini işleyip diferansiyel sürüş kontrol komutları üreten kapalı devre bir kontrol mimarisi üzerinde çalışır:

| ROS 2 Kanalı (Topic) | Mesaj Tipi | Yön | Görevi |
| :--- | :--- | :--- | :--- |
| `/scan` | `sensor_msgs/msg/LaserScan` | Abone (`Subscriber`) | 360° lazer tarama dizisinden engel ve duvar mesafelerini okur. |
| `/odom` | `nav_msgs/msg/Odometry` | Abone (`Subscriber`) | Anlık konum bilgisini alarak toplam yolu ve duvar takip mesafesini hesaplar. |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Yayıncı (`Publisher`) | Hesaplanan doğrusal (`linear.x`) ve açısal (`angular.z`) hız komutlarını robot sürücüsüne iletir. |

---

## Navigasyon ve Keşif Algoritması

`engel_kacici` düğümü, çevresel algı verilerine göre üç farklı durum arasında dinamik geçiş yapan bir **Sonlu Durum Makinesi (FSM)** çalıştırır:

### 1. LiDAR Tarama Sektörleri
360 derecelik lazer tarama verisi üç kritik bölgeye ayrılır:
* **Ön Sektör (`335° – 25°`):** Doğrudan çarpışma riskini ve iç köşe dönüşlerini denetler.
* **Ön-Sağ Sektör (`295° – 335°`):** Duvara yaklaşma eğilimini ve dış köşe dönüşlerini erken algılar.
* **Sağ Sektör (`250° – 290°`):** Duvarla olan yanal tampon mesafeyi ölçer.

### 2. Durum Geçişleri ve Kontrol Matematiği
1. **`DUVAR_ARA` (Başlangıç ve Açık Alan Geçişi):**
   * Ön sektördeki minimum mesafe `guvenli_mesafe` (`0.45 m`) eşiğinin üzerinde olduğu sürece robot doğrusal hızla ilerleyerek en yakın yapısal sınıra ulaşır.
2. **`DUVAR_TAKIP` (Sağ El Kuralı + Oransal Kontrol):**
   * Sağ ve ön-sağ sektörlerden elde edilen minimum mesafe ($d_{\text{ref}}$) kullanılarak hedef duvar mesafesi ($d_{\text{hedef}} = 0.42\text{ m}$) ile anlık hata hesaplanır:
     $$e = d_{\text{hedef}} - \min(d_{\text{sağ}}, d_{\text{ön-sağ}})$$
   * Açısal düzeltme hızı, ani salınımları önlemek amacıyla $[-0.55, +0.55]\text{ rad/s}$ aralığında sınırlandırılmış oransal kontrolcü ($K_p = 1.4$) ile üretilir:
     $$\omega_z = \text{clamp}(K_p \cdot e,\ -0.55,\ 0.55)$$
   * Ön sektörde engel algılandığında robot doğrusal hızını sıfırlayarak sola doğru yerinde dönüş yapar ve iç köşeleri çarpmadan döner.
3. **`KOPRU` (Bölgeler Arası Keşif Geçişi):**
   * Robotun yalnızca dış çevre duvarı boyunca sürekli tur atmasını engellemek için odometri üzerinden her **`10.0 m`** duvar takibinin ardından `KOPRU` durumu tetiklenir. Robot mevcut duvardan sola doğru açılarak arenanın iç bölmelerine ve diğer koridorlarına geçiş yapar.

---

## Yapılandırma Parametreleri (`config/parametreler.yaml`)

Düğüm parametreleri derleme gerektirmeden YAML dosyası üzerinden güncellenebilir:

| Parametre | Varsayılan Değer | Birim | Açıklama |
| :--- | :---: | :---: | :--- |
| `ileri_hiz` | `0.22` | $\text{m/s}$ | Düz ilerleme ve duvar takibi sırasındaki temel doğrusal hız |
| `donus_hizi` | `0.90` | $\text{rad/s}$ | Köşe dönüşleri ve köprüleme manevralarındaki açısal hız |
| `guvenli_mesafe` | `0.45` | $\text{m}$ | Ön sektörde engel algılama ve kaçış tetikleme eşiği |

---

## Paket Dizini Yapısı

```text
otonom_gezgin_py/
├── config/
│   └── parametreler.yaml          # Düğüm hız ve mesafe parametreleri
├── images/
│   ├── gazebo.png                 # Gazebo Classic simülasyon sahnesi ve LiDAR ışınları
│   ├── terminal.png               # Durum makinesi ve odometri telemetri çıktıları
│   ├── nodegraph.png              # ROS 2 aktif düğüm topolojisi
│   ├── nodetopicgraph.png         # Düğüm ve topic veri akış grafiği
│   └── rvizlidar.png              # RViz2 LaserScan nokta bulutu görselleştirmesi
├── launch/
│   └── otonom_gezgin.launch.py    # Gazebo dünyası ve kontrol düğümünü başlatan launch dosyası
├── otonom_gezgin_py/
│   ├── __init__.py
│   └── engel_kacici.py            # Ana FSM, LiDAR işleme ve otonom sürüş düğümü
├── package.xml                    # Paket bağımlılıkları ve metadata
└── setup.py                       # Kurulum ve entry_points tanımları
```

---

## Kurulum ve Çalıştırma

### Gereksinimler
* Ubuntu 22.04 LTS
* ROS 2 Humble Hawksbill
* Gazebo Classic 11 ve `turtlebot3_gazebo` paketleri

### Derleme ve Başlatma
```bash
# 1. Çalışma alanına gidin ve paketi derleyin
cd ~/ros2_ws
colcon build --packages-select otonom_gezgin_py --symlink-install

# 2. Ortam değişkenlerini yükleyin
source install/setup.bash
export TURTLEBOT3_MODEL=burger

# 3. Simülasyon ortamını ve otonom düğümü tek komutla başlatın
ros2 launch otonom_gezgin_py otonom_gezgin.launch.py
```

---

## Simülasyon ve Doğrulama Çıktıları

| Gazebo Simülasyon Ortamı | Terminal Durum ve Odometri Logları |
| :---: | :---: |
| ![Gazebo Simülasyon](images/gazebo.png) | ![Terminal Log](images/terminal.png) |

| ROS 2 Düğüm ve Topic Mimarisi (`rqt_graph`) | RViz2 LiDAR Algı Görünümü |
| :---: | :---: |
| ![Node Topic Graph](images/nodetopicgraph.png) | ![RViz2 LiDAR](images/rvizlidar.png) |

| ROS 2 Aktif Düğüm Topolojisi |
| :---: |
| ![Node Graph](images/nodegraph.png) |
