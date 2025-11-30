"""
Sabitler ve Enum Tanımlamaları
Constants and Enum Definitions

Bu dosya çoklu robot görev yönetim sisteminin tüm sabit parametrelerini içerir.
Her parametrenin detaylı açıklaması ve önerilen değer aralıkları belirtilmiştir.
"""

from enum import Enum


# ========================
# ENUM TANIMLARI
# ========================

class TaskStatus(Enum):
    """
    Görev durumları - Bir görevin yaşam döngüsündeki aşamalar
    
    Yaşam döngüsü: PENDING -> ASSIGNED -> IN_PROGRESS -> (COMPLETED veya FAILED)
    """
    PENDING = "pending"           # Görev oluşturuldu, henüz robota atanmadı
    ASSIGNED = "assigned"         # Görev bir robota atandı, henüz başlamadı
    IN_PROGRESS = "in_progress"   # Robot görevi aktif olarak işliyor
    COMPLETED = "completed"       # Görev başarıyla tamamlandı
    FAILED = "failed"             # Görev başarısız oldu (hedefe ulaşılamadı, timeout vb.)


class RobotStatus(Enum):
    """
    Robot durumları - Robotun mevcut çalışma durumu
    
    Durum geçişleri: IDLE <-> MOVING, ERROR her zaman olabilir
    """
    IDLE = "idle"                 # Robot boşta, yeni görev bekliyor
    MOVING = "moving"             # Robot hareket ediyor, görev işliyor
    BUSY = "busy"                 # Robot meşgul (gelecekteki özel işlemler için - şu an kullanılmıyor)
    ERROR = "error"               # Robot hata durumunda (bağlantı koptu, sensör hatası vb.)


class TaskType(Enum):
    """
    Görev tipleri - Robotun yapabileceği görev çeşitleri
    
    Not: Şu anda sadece GOTO aktif olarak kullanılıyor
    Diğerleri gelecek geliştirmeler için placeholder
    """
    GOTO = "goto"                 # Belirli bir (x, y) koordinatına git
    PATROL = "patrol"             # Belirli waypoint'ler arasında devriye gez (gelecek özellik)
    DELIVER = "deliver"           # Bir objeyi A noktasından B noktasına taşı (gelecek özellik)
    EXPLORE = "explore"           # Bilinmeyen alanı keşfet ve haritala (gelecek özellik)


# ========================
# GRID VE HAREKET PARAMETRELERİ
# ========================

# Grid parametreleri
# -----------------
# GRID_RESOLUTION: Grid haritasındaki her bir hücrenin boyutu (metre cinsinden)
#   - Daha küçük değer = daha yüksek çözünürlük = daha hassas planlama ama daha yavaş
#   - Daha büyük değer = daha düşük çözünürlük = daha hızlı ama daha az hassas
#   - Önerilen: 0.1 - 0.3 arası (robot boyutunun 1/3'ü ile 1/2'si arası)
GRID_RESOLUTION = 0.2

# GRID_SIZE_X/Y: Grid haritasının boyutu (hücre sayısı cinsinden)
#   - Toplam harita boyutu = GRID_SIZE * GRID_RESOLUTION
#   - 75 x 0.2 = 15 metre genişliğinde/yüksekliğinde harita
#   - Daha büyük değer = daha geniş alan kapsama ama daha fazla bellek kullanımı
#   - CoppeliaSim'deki çalışma alanınıza göre ayarlayın
GRID_SIZE_X = 75            # -7.5m'den +7.5m'ye (15m / 0.2)
GRID_SIZE_Y = 75            # -7.5m'den +7.5m'ye (15m / 0.2)

# GRID_OFFSET_X/Y: Grid haritasının dünya koordinat sistemindeki başlangıç noktası
#   - Grid'in sol alt köşesinin dünya koordinatları
#   - -7.5 ile başlayıp +7.5'a gidiyor = merkezi (0,0)'da 15m x 15m alan
#   - CoppeliaSim'de robot başlangıç pozisyonuna göre ayarlayın
GRID_OFFSET_X = -7.5
GRID_OFFSET_Y = -7.5

# ADD_BOUNDARY_WALLS: Grid sınırlarına otomatik duvar eklensin mi?
#   - True: Grid'in kenarlarına duvar eklenir, robot sınırları aşamaz
#   - False: Sınırlar açık, robot grid dışına çıkabilir (tavsiye edilmez)
#   - Gerçek ortamda duvarlar varsa True, açık alanda False yapılabilir
ADD_BOUNDARY_WALLS = True

# WALL_THICKNESS: Sınır duvarlarının kalınlığı (grid hücre sayısı)
#   - 1 = tek hücre kalınlığında duvar (minimum)
#   - 2-3 = daha kalın duvar (robotun sınıra çarpmasını önler)
#   - Daha kalın duvar daha güvenli ama kullanılabilir alanı azaltır
WALL_THICKNESS = 1

# Engel algılama
# --------------
# SAFETY_DISTANCE: Statik harita taramasında engellere eklenecek güvenlik mesafesi (metre)
#   - Engel etrafında bu kadar genişletilir (buffer zone)
#   - Robot boyutunun yarısından biraz fazla olmalı
#   - Daha büyük değer = daha güvenli ama dar geçitlerden geçemez
#   - Pioneer P3DX için 0.3-0.5 arası önerilir
SAFETY_DISTANCE = 0.3

# LIDAR Sensör parametreleri
# -------------------------
# LIDAR_HORIZONTAL_ANGLE: LIDAR'ın tarama yapacağı açı (derece cinsinden)
#   - 90 = robot önünde 90° açıyla tarama (±45°)
#   - 180 = yarım daire tarama (robot önü tamamen)
#   - Önerilen: 90-180 arası (robot ön tarafı için yeterli)
LIDAR_HORIZONTAL_ANGLE = 180

# LIDAR_SCANNING_DENSITY: Tarama yoğunluğu (nokta/derece oranı)
#   - 1 = her 1 derece için 1 nokta (~90 nokta 90° için)
#   - 2 = her 0.5 derece için 1 nokta (daha yoğun, daha yavaş)
#   - 0.5 = her 2 derece için 1 nokta (daha seyrek, daha hızlı)
#   - Yüksek yoğunluk = daha hassas engel tespiti ama performans düşer
#   - Önerilen: 1 (dengeli performans)
LIDAR_SCANNING_DENSITY = 1

# LIDAR_SAMPLE_RATE: Örnekleme oranı (her N noktadan birini al)
#   - 1 = her noktayı al (en hassas ama en yavaş)
#   - 4 = her 4 noktadan birini al (4x daha hızlı)
#   - 8 = her 8 noktadan birini al (8x daha hızlı)
#   - Performans optimizasyonu için kullanılır
#   - LIDAR çok yavaşsa bu değeri artırın
#   - Önerilen: 3-5 arası (hız/hassasiyet dengesi)
LIDAR_SAMPLE_RATE = 4

# LIDAR_MAX_RANGE: LIDAR'ın maksimum algılama menzili (metre)
#   - Bu mesafeden uzak okumaları yoksay
#   - Çok uzak engeller anlık yol planlaması için önemli değil
#   - Daha kısa menzil = daha hızlı işleme
#   - Pioneer P3DX için 2-3 metre yeterli (yakın çevre farkındalığı)
#   - Önerilen: 2.0-3.0 metre
LIDAR_MAX_RANGE = 2.0

# LIDAR_MIN_DISTANCE: Minimum LIDAR okuma mesafesi (metre)
#   - Bu mesafeden daha yakın okumaları yoksay
#   - Robot'un kendi gövdesini veya zemini görmesini önler
#   - Çok küçük = robot kendini engel görür
#   - Çok büyük = çok yakın engelleri kaçırır
#   - Önerilen: 0.08-0.15 metre (robot yarıçapının biraz altı)
LIDAR_MIN_DISTANCE = 0.10

# LIDAR_OBSTACLE_RADIUS: LIDAR ile tespit edilen engelin grid'de kapladığı yarıçap (metre)
#   - Tespit edilen her nokta için bu yarıçapta hücreler engel olarak işaretlenir
#   - Daha küçük = daha hassas ama dar engeller kaçabilir
#   - Daha büyük = daha güvenli ama hatalı alarm artabilir
#   - 0.15 = sadece 1 grid hücresi işaretler (GRID_RESOLUTION=0.2 için)
#   - Önerilen: GRID_RESOLUTION'un yarısı ile eşit arası
LIDAR_OBSTACLE_RADIUS = 0.3

# OBSTACLE_REMOVAL_ANGLE: Robotun engelleri kaldırırken kullanacağı açı (derece)
#   - LIDAR'ın tarama açısından farklı olabilir
#   - Sadece bu açı içindeki engeller kaldırılır
#   - Daha küçük = daha dar alan kontrol edilir (daha hızlı)
#   - Daha büyük = daha geniş alan kontrol edilir (daha yavaş)
#   - Önerilen: LIDAR_HORIZONTAL_ANGLE ile aynı veya daha küçük
OBSTACLE_REMOVAL_ANGLE = 90

# SENSOR_SAFETY_DISTANCE: Sensör tabanlı güvenlik mesafesi (metre)
#   - Robot bu mesafeden daha yakın engel tespit ederse yavaşlar/durur
#   - Çarpışma önleme için kritik parametre
#   - Daha büyük = daha erken yavaşlama (güvenli ama yavaş)
#   - Daha küçük = daha geç yavaşlama (hızlı ama riskli)
#   - Robot hızına ve ivmelenme kabiliyetine göre ayarlayın
#   - Önerilen: 0.25-0.4 metre (frenleme için yeterli mesafe)
SENSOR_SAFETY_DISTANCE = 0.3

# Reaktif kontrol
# ---------------
# BLOCKED_GOAL_WAIT_TIME: Hedef bloke olduğunda bekleme süresi (saniye)
#   - Hedef noktaya ulaşılamıyorsa (dinamik engel kapattıysa) robot bekler
#   - Bekleme süresince engel kalkabilir (örn: başka robot geçiyor)
#   - Süre dolunca en yakın ulaşılabilir noktaya gider
#   - Çok kısa = sabırsız robot, çok uzun = verimsiz bekleme
#   - Önerilen: 3-8 saniye (çok robotlu sistemler için)
BLOCKED_GOAL_WAIT_TIME = 5.0

# REPLAN_INTERVAL: Yeniden yol planlama minimum zaman aralığı (saniye)
#   - Robot yol tıkalıysa bu sıklıkla yeniden planlama yapar
#   - Çok sık = sürekli yeniden planlama (CPU yoğun)
#   - Çok seyrek = engellerden kaçınmada yavaş tepki
#   - Dinamik ortamlarda daha sık olmalı
#   - Önerilen: 0.3-1.0 saniye arası
REPLAN_INTERVAL = 0.5

# STUCK_THRESHOLD_TIME: Sıkışma tespiti için geçmesi gereken süre (saniye)
#   - Robot bu süre boyunca hareket edemezse "sıkışmış" sayılır
#   - Sıkışma tespit edilirse alternatif çözüm aranır
#   - Çok kısa = normal durma sıkışma sanılabilir
#   - Çok uzun = gerçek sıkışmalar geç fark edilir
#   - Önerilen: 5-15 saniye
STUCK_THRESHOLD_TIME = 10.0

# Hareket kontrol
# ---------------
# BASE_SPEED: Robotun normal ilerleme hızı (radyan/saniye)
#   - CoppeliaSim'de motor hızı bu değerde ayarlanır
#   - Daha yüksek = daha hızlı hareket (ama kontrol zorlaşır)
#   - Daha düşük = daha yavaş ama daha hassas kontrol
#   - Robot modelinin motor kapasitesine göre ayarlayın
#   - Pioneer P3DX için önerilen: 0.5-1.5 rad/s
BASE_SPEED = 0.6

# TURN_SPEED_FACTOR: Dönüş hassasiyeti çarpanı
#   - Açı farkı ile çarpılarak dönüş hızı hesaplanır
#   - Yüksek değer = keskin/hızlı dönüşler (salınım yapabilir)
#   - Düşük değer = yumuşak/yavaş dönüşler (hedefe geç varır)
#   - PID kontrolörün P (proportional) kazancı gibi çalışır
#   - Önerilen: 0.8-2.0 arası (robotun dönüş dinamiğine göre)
TURN_SPEED_FACTOR = 0.5

# MAX_TURN_SPEED: Maksimum dönüş hızı (radyan/saniye)
#   - Robotun dönüş hızı bu değeri aşamaz (salınım önleme)
#   - Çok yüksek = keskin dönüşler, salınım riski
#   - Çok düşük = çok yavaş dönüşler
#   - Önerilen: 1.0-2.0 rad/s (yumuşak dönüşler için)
MAX_TURN_SPEED = 1.2

# MIN_ANGLE_FOR_FULL_SPEED: Tam hız için minimum açı toleransı (radyan)
#   - Açı farkı bu değerden küçükse robot tam hızla ilerler
#   - Büyük açı farklarında ileri hız azaltılır (dönüş öncelikli)
#   - Önerilen: 0.1-0.3 radyan (yaklaşık 6-17 derece)
MIN_ANGLE_FOR_FULL_SPEED = 0.15

# MAX_SPEED: Motorlara gönderilebilecek maksimum hız (radyan/saniye)
#   - Güvenlik limiti - motorlar bu hızı aşamaz
#   - CoppeliaSim motor modeline göre ayarlanmalı
#   - Çok yüksek = robot kontrolden çıkabilir
#   - Çok düşük = robot yeterince hızlanamaz
#   - Pioneer P3DX için önerilen: 3.0-8.0 rad/s
MAX_SPEED = 3.0

# SLOW_SPEED: Engel yakınındayken kullanılacak düşük hız (radyan/saniye)
#   - Robot SENSOR_SAFETY_DISTANCE içinde engel görürse bu hıza düşer
#   - Güvenli yaklaşma ve çarpışma önleme için kritik
#   - BASE_SPEED'in %30-60'ı olmalı
#   - Çok düşük = çok yavaş ilerleme, çok yüksek = çarpışma riski
#   - Önerilen: BASE_SPEED * 0.5
SLOW_SPEED = 0.5

# WAYPOINT_THRESHOLD: Waypoint'e "ulaşıldı" sayılması için mesafe eşiği (metre)
#   - Robot waypoint'e bu kadar yaklaşınca bir sonraki waypoint'e geçer
#   - Çok küçük = robot tam üzerinden geçmek için zaman kaybeder
#   - Çok büyük = robot waypoint'leri kısa kesebilir (yoldan sapma)
#   - GRID_RESOLUTION'un 1-2 katı olmalı
#   - Önerilen: 0.2-0.5 metre
WAYPOINT_THRESHOLD = 0.3

# GOAL_THRESHOLD: Hedefe "ulaşıldı" sayılması için mesafe eşiği (metre)
#   - Robot hedefe bu kadar yaklaşınca görev tamamlanır
#   - WAYPOINT_THRESHOLD'dan daha küçük olmalı (hedef daha hassas)
#   - Çok küçük = robot tam merkeze gitmek için çok zaman harcar
#   - Çok büyük = robotun hedeften uzakta durması
#   - Önerilen: 0.15-0.3 metre (uygulamaya göre)
GOAL_THRESHOLD = 0.2

# Simülasyon
# ----------
# MAX_ITERATIONS: Simülasyonun maksimum adım sayısı (güvenlik limiti)
#   - Bu sayıya ulaşınca simülasyon otomatik durur
#   - Sonsuz döngü veya takılmayı önler
#   - time.sleep(0.01) ile birlikte: 5000 adım ≈ 50 saniye
#   - Görevlerin tamamlanma süresine göre ayarlayın
#   - Test için: 1000-2000, gerçek görevler için: 5000-10000
#   - Önerilen: 5000-10000 adım
MAX_ITERATIONS = 5000

# DEBUG_INTERVAL: Debug/durum mesajlarının yazdırılma sıklığı (adım sayısı)
#   - Her N adımda bir robot pozisyonu ve durumu yazdırılır
#   - Çok sık = ekran çıktısı çok fazla (okunması zor)
#   - Çok seyrek = robot durumu takip edilemez
#   - Terminal karmaşıklığını azaltmak için ayarlayın
#   - Önerilen: 50-200 adım (simülasyon hızına göre)
DEBUG_INTERVAL = 100

# MAP_UPDATE_INTERVAL: GUI harita penceresinin güncelleme sıklığı (adım sayısı)
#   - Her N adımda bir GUI'de harita görüntüsü yenilenir
#   - Çok sık = performans düşer (GUI render pahalı)
#   - Çok seyrek = harita güncel görünmez
#   - PyQt5 event loop işleme zamanı da gerekir
#   - Önerilen: 5-20 adım (görsel akıcılık için)
MAP_UPDATE_INTERVAL = 3  # Her adımda GUI güncelle (daha akıcı görüntü)

# GUI Pencere ayarları
# -------------------
# GUI_WINDOW_WIDTH: GUI harita penceresinin genişliği (piksel)
#   - None = otomatik boyut (grid boyutuna göre hesaplanır)
#   - Manuel değer = sabit pencere boyutu
#   - Ekran çözünürlüğünüze göre ayarlayın
#   - Önerilen: 800-1400 piksel arası
GUI_WINDOW_WIDTH = 600

# GUI_WINDOW_HEIGHT: GUI harita penceresinin yüksekliği (piksel)
#   - None = otomatik boyut (grid boyutuna göre hesaplanır)
#   - Manuel değer = sabit pencere boyutu
#   - Önerilen: 700-1000 piksel arası
GUI_WINDOW_HEIGHT = 700

# GUI_WINDOW_POS_X: GUI penceresinin ekrandaki X pozisyonu (piksel)
#   - 0 = ekranın en sol tarafı
#   - Negatif değerler desteklenmez
#   - Multi-monitor kurulumda ekran genişliğinden büyük olabilir
#   - Önerilen: 0 (sol tarafa yasla) veya None (sistem otomatik)
GUI_WINDOW_POS_X = 0

# GUI_WINDOW_POS_Y: GUI penceresinin ekrandaki Y pozisyonu (piksel)
#   - 0 = ekranın en üst tarafı
#   - 50 = başlık çubuğu için boşluk bırak
#   - Önerilen: 30-100 arası
GUI_WINDOW_POS_Y = 50

# Debug Modu
# ----------
# DEBUG_MODE: Debug modu aktif mi?
#   - True: Her iterasyonda simülasyon duraklatılır ve özet gösterilir
#   - False: Normal mod, simülasyon sürekli çalışır
#   - Engel ekleme/kaldırma işlemlerini detaylı incelemek için kullanılır
#   - Önerilen: Sorun giderme için True, normal kullanım için False
DEBUG_MODE = False

# DEBUG_PAUSE_ON_ITERATION: Debug modunda her iterasyonda duraklat
#   - True: Her iterasyonda simülasyon otomatik duraklatılır
#   - False: Sadece özet gösterilir, simülasyon devam eder
#   - Önerilen: True (detaylı inceleme için)
DEBUG_PAUSE_ON_ITERATION = True

