# Multi-Robot Task Allocation System (MRTA)

CoppeliaSim simülasyon ortamında çalışan, Python tabanlı çoklu robot görev atama ve otonom navigasyon sistemi.

![CoppeliaSim Simulation Environment](images/simulation_environment.png)

## Proje Hakkında

Bu proje, **Çoklu Robot Sistemlerinde (MRS)** görev atama problemine çözüm sunan bir simülasyon uygulamasıdır. Birden fazla **Pioneer P3DX** mobil robotun, merkezi bir görev yöneticisi tarafından koordine edilmesini, **A\* algoritması** ile yol planlaması yapmasını ve **LIDAR** sensörleri ile dinamik engellerden kaçınmasını sağlar.

### Temel Özellikler

- **Merkezi Görev Atama:** Greedy (En Yakın Robot) yaklaşımı ile görevlerin robotlara otomatik dağıtımı
- **A\* Yol Planlama:** Grid tabanlı harita üzerinde en kısa yol hesaplama
- **LIDAR ile Engel Algılama:** 180° görüş açısında gerçek zamanlı engel tespiti
- **Dinamik Yeniden Planlama:** Yol üzerinde yeni engel tespit edildiğinde otomatik rota değişikliği
- **PyQt5 GUI:** Gerçek zamanlı harita görselleştirme, görev oluşturma ve sistem izleme arayüzü
- **Çoklu Görev Tipleri:** GOTO, PATROL, DELIVER ve RETURN görev desteği
- **Ölçeklenebilir Mimari:** Dinamik robot ekleme, modüler yapı

## Ekran Görüntüleri

### PyQt5 Kullanıcı Arayüzü

Arayüz; ana harita, yerel harita (LIDAR görünümü), görev atama paneli ve görev listesinden oluşur.

![GUI Başlangıç Durumu](images/gui_initial.png)

### Görev Yürütme ve LIDAR Görselleştirmesi

Robotlar görevlerini yürütürken ana haritada engeller ve planlanan yollar, yerel haritada LIDAR tarama alanı görünür.

![Görev Yürütme](images/gui_task_execution.png)

### Çoklu Görev Dağıtımı

Birden fazla görev oluşturulup robotlara dağıtıldığında her robotun kendi yol planlamasını yaptığı görülür.

![Çoklu Görev](images/gui_multi_task.png)

### CoppeliaSim Simülasyon Ortamı

Pioneer P3DX robotları ve duvar engelleri ile oluşturulan simülasyon sahnesi.

![Simülasyon Çalışıyor](images/simulation_running.png)

## Sistem Mimarisi

```
┌─────────────────────────────────────────────────────┐
│                  PyQt5 GUI (MapVisualizer)           │
│         Ana Harita · Yerel Harita · Görev Paneli    │
└──────────────────────┬──────────────────────────────┘
                       │
┌──────────────────────▼──────────────────────────────┐
│              Ana Denetleyici (main.py)               │
│            Simülasyon döngüsü · Koordinasyon         │
└──────────────────────┬──────────────────────────────┘
                       │
┌──────────────────────▼──────────────────────────────┐
│            Görev Yöneticisi (TaskManager)             │
│     Görev havuzu · Robot-görev eşleştirme (Greedy)   │
└──────────────────────┬──────────────────────────────┘
                       │
┌──────────────────────▼──────────────────────────────┐
│               Robot Temsilcisi (Robot)                │
│     Sensör okuma · Hareket kontrolü · Görev yürütme  │
│                  ┌──────────┐                        │
│                  │ A* Planner│                        │
│                  └──────────┘                        │
└──────────────────────┬──────────────────────────────┘
                       │ ZMQ Remote API
┌──────────────────────▼──────────────────────────────┐
│                    CoppeliaSim                       │
│        Fizik motoru · Robot modelleri · LIDAR         │
└─────────────────────────────────────────────────────┘
```

### UML Sınıf Diyagramı

![Sınıf Diyagramı](images/class_diagram.png)

### UML Kullanım Senaryosu Diyagramı

![Use Case Diyagramı](images/usecase_diagram.png)

## Kurulum

### Gereksinimler

- **Python** 3.8+
- **CoppeliaSim** Edu v4.5+ ([İndir](https://www.coppeliarobotics.com))
- **Ubuntu** 24.04 LTS (veya uyumlu Linux dağıtımı)

### Adımlar

1. **Depoyu klonlayın:**

```bash
git clone https://github.com/<kullanici-adi>/MultiTaskAllocationSwarmRobot.git
cd MultiTaskAllocationSwarmRobot
```

2. **Python bağımlılıklarını kurun:**

```bash
pip install -r requirements.txt
```

3. **CoppeliaSim'i kurun:**
   - [coppeliarobotics.com](https://www.coppeliarobotics.com) adresinden Edu sürümünü indirin
   - Arşivi açın ve `coppeliaSim.sh` ile başlatın

4. **Simülasyon sahnesini açın:**
   - CoppeliaSim'de `File > Open scene` ile `CoppeliaSimScene/MultiTaskAllocationScene.ttt` dosyasını açın
   - Bu sahne, 5 adet Pioneer P3DX robotu ve duvar engelleri içeren hazır bir örnek ortamdır
   - Kendi sahnenizi oluşturabilir veya robot sayısını değiştirebilirsiniz; sistem sahnedeki robotları otomatik olarak algılar

5. **Uygulamayı çalıştırın:**

```bash
python main.py
```

## Kullanım

1. Uygulama başlatıldığında PyQt5 GUI penceresi açılır
2. **"Simülasyonu Başlat"** butonuna tıklayın
3. Sağ panelden görev tipi seçin (GOTO, DELIVER, RETURN, PATROL)
4. Ana haritaya tıklayarak veya koordinat girerek hedef belirleyin
5. **"Görev Oluştur"** butonuna tıklayın
6. Robotlar otomatik olarak görevlere atanır ve navigasyona başlar

### Görev Tipleri

| Görev Tipi | Açıklama |
|------------|----------|
| **GOTO** | Belirtilen (x, y) koordinatına git |
| **DELIVER** | A noktasından B noktasına teslimat yap |
| **RETURN** | Hedefe git ve başlangıç noktasına geri dön |
| **PATROL** | Belirlenen noktalar arasında devriye gez |

## Proje Yapısı

```
MultiTaskAllocationSwarmRobot/
├── main.py                 # Ana program - simülasyon döngüsü ve koordinasyon
├── robot.py                # Robot sınıfı - navigasyon, LIDAR, görev yürütme
├── task.py                 # Task sınıfı - görev modeli ve yaşam döngüsü
├── task_manager.py         # TaskManager - görev atama (Greedy) ve yönetim
├── planner.py              # AStarPlanner - A* yol planlama algoritması
├── map_visualizer.py       # PyQt5 GUI - harita görselleştirme arayüzü
├── constants.py            # Sabitler ve yapılandırma parametreleri
├── utils.py                # Yardımcı fonksiyonlar (statik engel tarama)
├── requirements.txt        # Python bağımlılıkları
├── CoppeliaSimScene/
│   └── MultiTaskAllocationScene.ttt  # Örnek CoppeliaSim sahnesi (5 robotlu)
└── images/                 # Ekran görüntüleri ve diyagramlar
```

## Teknik Detaylar

### Algoritmalar

- **Görev Atama:** Greedy (En Yakın Robot) - ST-SR-IA taksonomisinde
- **Yol Planlama:** A* algoritması (Öklid mesafesi heuristik)
- **Engel Algılama:** 2D LIDAR, 180° FOV, 2m menzil
- **Yeniden Planlama:** Engel tespit edildiğinde A* yeniden çalıştırılır

### Harita Parametreleri

| Parametre | Değer |
|-----------|-------|
| Grid Boyutu | 75 x 75 hücre |
| Hücre Boyutu | 0.2m x 0.2m |
| Fiziksel Alan | 15m x 15m |
| Robot Modeli | Pioneer P3DX (Diferansiyel sürüş) |

## Teknolojiler

- **Python 3** - Ana programlama dili
- **CoppeliaSim** - Robotik simülasyon platformu
- **ZMQ Remote API** - CoppeliaSim-Python iletişimi
- **PyQt5** - Grafiksel kullanıcı arayüzü
- **A\* Algorithm** - Yol planlama
- **PlantUML** - UML diyagram oluşturma
