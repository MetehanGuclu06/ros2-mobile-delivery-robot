# Kurye: ROS 2 ile Otonom Paket Toplama, Simülasyondan Gerçek Robota

ROS 2 (Python / `rclpy`) ile geliştirilmiş otonom bir **kurye** sistemi. Harita üzerinde belirli aralıklarla rastgele noktalarda "paketler" belirir. Kurye bu paketleri kendi başına seçer, üzerlerine sürer ve toplar. Simülasyon ortamı olarak **turtlesim** kullanılır: kurye `turtle1`, her paket ise haritaya eklenen ayrı bir kaplumbağadır.

Sistem sadece simülasyonda kalmıyor. Kontrol node'unun ürettiği `cmd_vel` komutları **micro-ROS** üzerinden bir **ESP32**'ye gider ve gerçek bir mobil robotu (**Berrybot**) sürer. Yani aynı ROS 2 grafiği hem sanal kaplumbağayı hem de fiziksel robotu aynı anda hareket ettirir.

Projenin amacı, ROS 2'nin temel haberleşme mekanizmalarının (topic, service, özel arayüzler, parametreler, launch) gerçek bir görev etrafında nasıl bir araya geldiğini ve bir ROS 2 sisteminin gömülü bir donanıma nasıl bağlandığını göstermek.

## Neler yapıyor?

- Paket üretir, yani haritaya periyodik olarak rastgele konumlu yeni bir paket ekler.
- Bekleyen paketlerin listesini tüm sisteme yayınlar.
- Kurye bu listeden hedef seçer (varsayılan olarak en yakın paketi).
- Oransal (P) kontrolle hedefe yönelir ve hedefe doğru sürer.
- Hedefe yeterince yaklaşınca paketi servis çağrısıyla toplar. Toplanan paket haritadan ve listeden silinir.
- Bütün bunlar tek bir launch dosyasıyla, parametreleri YAML'dan okunarak ayağa kalkar.

## Sistem mimarisi

```mermaid
flowchart LR
    subgraph PC ["Bilgisayar (ROS 2)"]
        PU["paket_uretici"]
        KK["kurye_kontrol"]
        TS["turtlesim_node<br/>(turtle1 = kurye)"]
        AG["micro-ROS agent"]
    end

    subgraph ROBOT ["Berrybot (gerçek robot)"]
        ESP["ESP32<br/>micro-ROS node"]
        RP["RP2040<br/>motor sürücü"]
    end

    PU -- "/spawn, /kill (service)" --> TS
    PU -- "bekleyen_paketler<br/>(PaketDizisi)" --> KK
    KK -- "paket_al (service)" --> PU
    TS -- "/turtle1/pose (Pose)" --> KK
    KK -- "/turtle1/cmd_vel (Twist)" --> TS
    KK -- "/turtle1/cmd_vel (Twist)" --> AG
    AG <-- "micro-ROS (Wi-Fi)" --> ESP
    ESP -- "UART" --> RP
```

Sistem; simülatör, benim yazdığım iki ROS 2 node'u ve gerçek robot tarafından oluşur.

### Node'lar

| Node | Görevi |
|---|---|
| **`paket_uretici`** | "Dünyanın" sahibi. Timer ile belirli aralıklarla rastgele (x, y, θ) değerli paket üretir, turtlesim'in `/spawn` servisiyle haritaya ekler, bekleyen paketlerin listesini tutar ve yayınlar. `paket_al` servisini sunar. İstek gelince paketi `/kill` ile haritadan siler ve listeyi günceller. |
| **`kurye_kontrol`** | Robotun "beyni". Pozisyonu ve paket listesini dinler, hedef seçer, hız komutu üretir. Hedefe varınca `paket_al` servisini çağırır. |
| **`turtlesim_node`** | Hazır simülatör. Kurye robotunun fiziğini ve görselleştirmesini sağlar. |
| **ESP32 node'u (micro-ROS)** | Gerçek robot üzerinde çalışan ROS 2 node'u. `/turtle1/cmd_vel` topic'ine abone olur ve gelen hız komutunu robota iletir. Ayrıntılar aşağıda. |

### Topic'ler ve servisler

| İsim | Tür | Yön | Açıklama |
|---|---|---|---|
| `bekleyen_paketler` | topic, `kurye_interfaces/PaketDizisi` | `paket_uretici` → `kurye_kontrol` | Haritadaki toplanmamış paketlerin güncel listesi. Liste her değiştiğinde yayınlanır. |
| `/turtle1/pose` | topic, `turtlesim/Pose` | turtlesim → `kurye_kontrol` | Kuryenin anlık konumu ve yönü (geri besleme). |
| `/turtle1/cmd_vel` | topic, `geometry_msgs/Twist` | `kurye_kontrol` → turtlesim | Kuryeye giden lineer ve açısal hız komutu. |
| `paket_al` | service, `kurye_interfaces/PaketAl` | `kurye_kontrol` → `paket_uretici` | "Şu isimli paketi topladım" isteği. Yanıt olarak başarılı ya da başarısız döner. |
| `/spawn`, `/kill` | service, `turtlesim` | `paket_uretici` → turtlesim | Haritaya paket ekleme ve haritadan silme. |

Durum bilgisi (paket listesi) topic ile akar, bir olayın gerçekleşmesi (paket toplama) ise service ile yapılır. Bu ayrım bilinçli: veri akışı için publish/subscribe, tek seferlik istek-cevap için service.

## Paket yapısı (workspace)

```
src/
├── kurye_interfaces/   # Özel mesaj ve servis tanımları (ament_cmake)
│   ├── msg/Paket.msg          → ad, x, y, theta
│   ├── msg/PaketDizisi.msg    → Paket[] paketler
│   └── srv/PaketAl.srv        → istek: ad  |  yanıt: basarili
│
├── paket_toplama/      # İki node'un kodu (ament_python)
│   └── paket_toplama/
│       ├── paket_uretici.py
│       └── kurye_kontrol.py
│
└── kurye_bringup/      # Sistemi ayağa kaldıran paket (ament_cmake)
    ├── launch/paket_toplama.launch.xml
    └── config/paket_toplama.yaml
```

ESP32 firmware'i `src/` dışında, depo kökündeki `firmware/` klasöründe durur ve ROS 2 workspace'inin parçası değildir (`colcon` onu derlemez).

Arayüzler, mantık ve başlatma ayrı paketlerde tutuluyor. Bu ROS 2 projelerinde yaygın bir düzen. Arayüz paketini başka projeler de kullanabilir, `kurye_bringup` ise kodu değiştirmeden farklı konfigürasyonlarla çalıştırılabilir.

## Gerçek robot entegrasyonu (Berrybot + ESP32 + micro-ROS)

Simülasyonda çalışan kontrolü fiziksel bir robota taşıdım. Kontrol node'u tek bir satır değişmeden aynı `/turtle1/cmd_vel` topic'ine yayın yapar. Turtlesim ve gerçek robot bu topic'i aynı anda dinler, bu yüzden robot kaplumbağanın hareketini birebir **taklit eder**.

**Donanım**

- **Berrybot:** RP2040 tabanlı mobil robot kiti. Motor sürme işini RP2040 yapar.
- **ESP32:** Robota eklediğim ROS 2 köprüsü. Üzerinde **micro-ROS** çalışır ve **UART** ile RP2040'a bağlıdır.

**Veri akışı**

1. `kurye_kontrol` hız komutunu (`geometry_msgs/Twist`) üretir ve `/turtle1/cmd_vel` üzerinde yayınlar.
2. Bilgisayarda çalışan **micro-ROS agent**, ESP32 ile ROS 2 ağı arasındaki köprüdür. Haberleşme **Wi-Fi** üzerinden olur.
3. ESP32'deki micro-ROS node'u bu topic'e abone olur ve komutu alır.
4. ESP32, `linear.x` ve `angular.z` değerlerini robotun anlayacağı hıza çevirip **UART** ile RP2040'a gönderir. RP2040 de tekerlekleri sürer.

**Tasarım kararları**

- **Birim dönüşümü:** Turtlesim kendi birimiyle (birim/s) çalışır, gerçek robot ise m/s ile. Bu yüzden hız sınırları (`lineer_maks`, `acisal_maks`) robotun fiziksel limitinden türetilir ve ESP32 tarafındaki ölçek sabitleriyle aynı tutulur.
- **Ağ yükü:** Kontrol döngüsü başta 100 Hz'ti. micro-ROS'u Wi-Fi üzerinden boğmamak için **20 Hz**'e düşürdüm.
- **Robota özel sınırlar:** Gerçek robotun dönüş hızı ve ivmesi simülasyondaki kaplumbağadan çok daha sınırlı. Kontrolcüdeki hız kırpma (saturation) bu yüzden zorunlu hale geldi.

**Bu kısımda benim katkım**

Robotun mekanik tasarımı ve temel firmware altyapısı için hazır kaynaklardan (Berrybot'un kendi kodu ve micro-ROS örnekleri) yararlandım. Kendi yaptığım iş şunlar: tüm ROS 2 sistem tasarımı ve kontrol yazılımı, ESP32'nin `cmd_vel` abonesi olarak uyarlanması, UART ile komut iletimi, hız birimlerinin ve sınırlarının robota göre kalibrasyonu ve parçaların uçtan uca entegrasyonu.

## Kontrol algoritması

`kurye_kontrol`, 20 Hz'lik bir kontrol döngüsü çalıştırır:

1. **Hedef seçimi:** Daha önce toplama isteği gönderilmiş paketler dışarıda bırakılır. Kalanlar arasından `en_yakini_once` parametresine göre ya en yakın paket (öklid mesafesi) ya da listedeki ilk paket seçilir.
2. **Yönelme:** Hedefin açısı `atan2(dy, dx)` ile bulunur ve robotun mevcut yönüyle farkı [-π, π] aralığına sarılır. Böylece robot her zaman kısa yönden döner.
3. **P kontrol:** Lineer hız mesafeyle, açısal hız açı farkıyla orantılıdır (kazanç ile çarpılır). İkisi de `lineer_maks` ve `acisal_maks` değerlerinde sınırlanır.
4. **Toplama:** Mesafe 0.5 birimin altına inince robot durur ve `paket_al` servisi çağrılır.

### Asenkron servis çağrısı ve yarış durumu

Servis çağrıları `call_async` ve callback ile yapılır. Böylece kontrol döngüsü servis cevabını beklerken kilitlenmez. Bunun getirdiği bir sorun var: toplama isteği gitti ama paket listeden henüz düşmedi. Bu aralıkta robot aynı paketi tekrar hedef seçebilir. Bunu önlemek için gönderilen isteklerin adları bir küme (`alinan_adlar_`) içinde tutulur. Paket listeden gerçekten silinince kümeden çıkarılır ve "toplandı" logu basılır. İstek reddedilirse paket yeniden aday olur.

## Parametreler

Davranış koddan değil dışarıdan ayarlanır (`config/paket_toplama.yaml`, ya da node başına `declare_parameter` varsayılanları):

| Node | Parametre | Anlamı |
|---|---|---|
| `paket_uretici` | `paket_on_eki` | Paket adlarının öneki (`kargo_1`, `kargo_2` …) |
| `paket_uretici` | `uretim_frekansi` | Paket üretim hızı (Hz) |
| `kurye_kontrol` | `en_yakini_once` | En yakın paketi mi, ilk paketi mi hedef alsın |
| `kurye_kontrol` | `lineer_maks`, `acisal_maks` | Hız sınırları |
| `kurye_kontrol` | `lineer_kazanc`, `acisal_kazanc` | P kontrol kazançları |

## Kullanılan teknolojiler ve kavramlar

- **ROS 2** (rclpy), **Python**, **colcon**, **turtlesim**
- **micro-ROS** (ESP32), micro-ROS agent, Wi-Fi taşıma katmanı
- **ESP32 / RP2040**, UART haberleşmesi, gömülü sistem ile ROS 2 entegrasyonu
- Publisher / Subscriber, Service Server / Client
- Özel `.msg` ve `.srv` arayüzleri (`rosidl`)
- Timer tabanlı kontrol döngüsü, asenkron servis çağrıları (`call_async` + callback)
- ROS 2 parametreleri ve YAML konfigürasyonu
- XML launch dosyası ile çoklu node başlatma
- Çok paketli workspace tasarımı (`ament_python` + `ament_cmake`)

## Çalıştırma

```bash
colcon build && source install/setup.bash
ros2 launch kurye_bringup paket_toplama.launch.xml
```

Turtlesim penceresi açılır, birkaç saniye içinde paketler belirmeye başlar ve kurye onları toplamaya gider. Gerçek robot için ayrıca micro-ROS agent çalıştırılır ve ESP32 aynı ağa bağlanır. Robot, kaplumbağanın hareketini taklit etmeye başlar.
