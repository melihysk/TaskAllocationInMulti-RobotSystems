# Çoklu Robot Sistemlerinde Görev Atama - Tasarım Raporu

## Önsöz

İnsanlık tarihi boyunca teknolojik gelişmeler, toplumların yaşam standartlarını yükseltmek ve üretim süreçlerini daha verimli hale getirmek amacıyla sürekli bir evrim geçirmiştir. Sanayi devriminden bu yana mekanizasyon ve otomasyon kavramları, üretim anlayışını köklü bir şekilde değiştirmiş; bugün geldiğimiz noktada ise robotik sistemler, bu dönüşümün en önemli yapı taşlarından biri haline gelmiştir. Özellikle son yirmi yılda yaşanan hızlı teknolojik ilerlemeler, robotların sadece tekrarlayan görevleri yerine getiren makineler olmaktan çıkıp, karmaşık karar alma süreçlerine katılabilen ve dinamik ortamlara uyum sağlayabilen otonom sistemlere dönüşmesini sağlamıştır.

Günümüzde endüstriyel otomasyon, akıllı lojistik, depo yönetimi ve arama-kurtarma gibi pek çok alanda robotik çözümlere olan talep hızla artmaktadır. Özellikle Endüstri 4.0 vizyonu ile birlikte, tek başına çalışan robotların yerini koordineli hareket eden, birbirleriyle iletişim kurabilen ve görevleri verimli bir şekilde paylaşabilen otonom robot filoları almaya başlamıştır. Bu sistemler, geleneksel yöntemlere kıyasla daha yüksek esneklik, ölçeklenebilirlik ve hata toleransı sunmakta; aynı zamanda operasyonel maliyetlerin düşürülmesi ve verimliliğin artırılması konularında işletmelere önemli katkılar sağlamaktadır.

Çoklu robot sistemlerinin yaygınlaşması, beraberinde çözülmesi gereken yeni mühendislik problemlerini de getirmiştir. Robotların dinamik ortamlarda güvenli bir şekilde hareket etmesi, engelleri algılayarak çarpışmalardan kaçınması ve görevlerin verimli bir şekilde dağıtılması, bu alandaki temel araştırma konularını oluşturmaktadır. Bu zorlukların üstesinden gelmek için geliştirilen algoritmalar ve yazılım mimarileri, hem teorik hem de pratik açıdan büyük önem taşımaktadır. Bu çerçevede hazırlanan tasarım projesi, söz konusu mühendislik problemlerine odaklanarak otonom robot sistemlerinin tasarımı ve gerçeklenmesi konusunda kapsamlı bir çalışma ortaya koymayı amaçlamaktadır.

---

## Simgeler ve Kısaltmalar Listesi

| Kısaltma | Açıklama |
|----------|----------|
| A* | A-Star (Yol planlama algoritması) |
| API | Application Programming Interface (Uygulama Programlama Arayüzü) |
| FOV | Field of View (Görüş Açısı) |
| GUI | Graphical User Interface (Grafiksel Kullanıcı Arayüzü) |
| IA | Instantaneous Assignment (Anlık Atama) |
| IDE | Integrated Development Environment (Tümleşik Geliştirme Ortamı) |
| LIDAR | Light Detection and Ranging (Lazer Tabanlı Mesafe Ölçüm Sensörü) |
| MR | Multi-Robot (Çok Robotlu Görevler) |
| MRS | Multi-Robot Systems (Çoklu Robot Sistemleri) |
| MRTA | Multi-Robot Task Allocation (Çoklu Robot Görev Atama) |
| MT | Multi-Task (Çok Görevli Robotlar) |
| ROS | Robot Operating System (Robot İşletim Sistemi) |
| SLAM | Simultaneous Localization and Mapping (Eşzamanlı Konumlama ve Haritalama) |
| SR | Single-Robot (Tek Robotlu Görevler) |
| ST | Single-Task (Tek Görevli Robotlar) |
| TA | Time-extended Assignment (Zaman Planlamalı Atama) |
| ZMQ | ZeroMQ (Dağıtık Mesajlaşma Kütüphanesi) |

---

## Özet

**Anahtar Kelimeler:** Çoklu Robot Sistemleri (MRS), Görev Atama (MRTA), A* Algoritması, Yol Planlama, CoppeliaSim, Otonom Navigasyon, LIDAR, GUI

Çoklu Robot Sistemleri (MRS), birden fazla robotun ortak bir hedefe ulaşmak amacıyla koordineli bir şekilde çalıştığı, modern otomasyonun temel bileşenlerinden birini oluşturmaktadır. Bu sistemler sayesinde tek bir robotun yeteneklerini aşan karmaşık görevler, paralel çalışma ve işbirliği ile daha kısa sürede ve daha yüksek güvenilirlikle tamamlanabilmektedir. Özellikle akıllı depo yönetimi, lojistik, arama-kurtarma ve gözetim gibi alanlarda çoklu robot sistemlerine olan talep her geçen gün artmaktadır. Bu robotların çevresini algılayabilmesi, dinamik engellere karşı tepki verebilmesi ve görevlerini otonom olarak yerine getirebilmesi, sistemin başarısı için kritik öneme sahiptir.

Otonom navigasyon ve görev atama problemleri, robotik alanında NP-Hard sınıfında yer alan zorlu optimizasyon problemleri olarak kabul edilmektedir. Robotların bilinmeyen veya sürekli değişen ortamlarda güvenli bir şekilde hareket edebilmesi, sensör verileri doğrultusunda anlık kararlar alabilmesi ve sınırlı kaynakların verimli kullanılması gerekmektedir. Bu bağlamda yol planlama algoritmaları ve merkezi/dağıtık görev atama stratejileri, sistemin performansını doğrudan etkileyen temel bileşenler olarak öne çıkmaktadır.

Bu tasarım çalışmasının amacı, simülasyon ortamında MRS için otonom görev atama ve yol planlama yeteneklerine sahip bir yazılım mimarisi geliştirmektir. Çalışma kapsamında, dinamik engellerle dolu bir ortamda birden fazla mobil robotun merkezi bir yönetim sistemi tarafından koordine edilmesi ve verilen görevlerin en verimli şekilde yerine getirilmesi hedeflenmiştir.

Projede CoppeliaSim simülasyon platformu kullanılarak Pioneer P3DX robot modelleri ile gerçekçi bir test ortamı oluşturulmuştur. Görev atama için merkezi bir Task Manager mimarisi benimsenmiş olup, robotlara görev ataması "En Yakın Robot" (Greedy) yaklaşımı ile gerçekleştirilmektedir. Yol planlama algoritması olarak A* tercih edilmiş ve robotlar üzerindeki 2D LIDAR (Light Detection and Ranging) sensörleri ile dinamik engel algılama sağlanmıştır. Robotların yol üzerinde yeni engeller tespit etmesi durumunda anlık yeniden planlama (re-planning) mekanizması devreye girmektedir.

Geliştirilen sistem Python programlama dili ile kodlanmış ve PyQt5 kütüphanesi kullanılarak gerçek zamanlı görselleştirme arayüzü (GUI) oluşturulmuştur. Bu tasarım çalışması ile otonom robot sistemlerinin simülasyon ortamında başarıyla test edilebileceği ortaya konmuş olup, yapılan testler sonucunda robotların statik ortamlarda %100 başarı oranıyla hedefe ulaştığı, dinamik engellere karşı güvenli mesafeyi koruyarak çarpışmasız navigasyon gerçekleştirdiği ve A* algoritmasının 50x50 grid boyutunda 50ms altında yol bulabildiği gözlemlenmiştir. Ayrıca, gerçek dünya uygulamalarına geçişte ROS (Robot Operating System) entegrasyonu ve dağıtık mimari kullanımı değerlendirilmektedir.



## 1. Giriş

### 1.1 Projenin Amacı ve Kapsamı
Bu projenin temel amacı, simülasyon ortamında MRS için otonom görev atama ve yol planlama yeteneklerine sahip bir mimari geliştirmektir. Proje kapsamında, bilinmeyen veya dinamik engellerle dolu bir ortamda birden fazla mobil robotun, merkezi bir yönetim sistemi tarafından koordine edilmesi ve verilen görevleri (hedefe gitme, devriye, teslimat vb.) en verimli şekilde yerine getirmesi hedeflenmiştir.

Proje kapsamı şunları içerir:
-   **CoppeliaSim** fizik motoru üzerinde gerçekçi robot simülasyonu.
-   Merkezi bir **Görev Yöneticisi (Task Manager)** modülünün geliştirilmesi.
-   Robotlar için **A* (A-Star)** algoritması tabanlı yol planlama ve engelden kaçınma mekanizması.
-   **LIDAR** sensör verilerinin işlenmesi ve dinamik harita oluşturma.
-   Kullanıcı dostu bir **GUI** ile sistemin izlenmesi ve kontrolü.

### 1.2 Problem Tanımı
Çoklu robot sistemlerinde (MRS), görevlerin mevcut robotlara optimum şekilde dağıtılması ve robotların bu görevleri yerine getirirken hem statik hem de dinamik engellerden kaçınarak hedeflerine ulaşması karmaşık bir problemdir (NP-Hard). Geleneksel yöntemler genellikle statik ortamlar için tasarlanmış olup, dinamik değişikliklere (yeni engeller, robot arızaları) karşı yetersiz kalabilmektedir. Bu proje, gerçekçi sensör verileriyle beslenen dinamik bir görev atama ve yol planlama çözümü sunarak bu probleme çözüm getirmeyi amaçlar.

### 1.3 Motivasyon
Endüstri 4.0 ve akıllı depo uygulamaları, lojistik, arama-kurtarma ve gözetim gibi alanlarda otonom robotların kullanımı giderek artmaktadır. Ancak, bu robotların tek başına değil, bir takım (swarm) halinde işbirliği içinde çalışması verimliliği katlanarak artırır. Bu projede geliştirilen modüler ve ölçeklenebilir mimari, bu tür gerçek dünya uygulamaları için bir temel oluşturma motivasyonu taşımaktadır.

### 1.4 Projenin Hedefleri
1.  **Otonom Navigasyon:** Robotların A* algoritması kullanarak en kısa yolu bulması ve LIDAR sensörleri ile engellerden kaçınması.
2.  **Dinamik Tepki:** Yol üzerinde beliren yeni engellere karşı robotların rotalarını anlık olarak yeniden planlayabilmesi (Re-planning).
3.  **Verimli Görev Dağıtımı:** Gelen görevlerin uygun robotlara algoritmalar ile en verimli şekilde atanması.
4.  **İzleme ve Görselleştirme:** Sistemin anlık durumunun (robot konumları, görev durumları, harita) görsel bir arayüz üzerinden takip edilmesi.
5.  **Ölçeklenebilirlik:** Sisteme kolayca yeni robot veya görev türlerinin eklenebilmesi.

### 1.5 Proje Zaman Çizelgesi

Proje, 29 Eylül 2025 tarihinde başlamış olup 29 Aralık 2025 tarihinde tamamlanmıştır. Toplam 13 haftalık süreç aşağıdaki aşamaları kapsamaktadır:

**[WORD'E EKLENECEK: Şekil 1.1 Proje Gantt Şeması]**

---

## 2. Literatür Taraması

### 2.1 Çoklu Robot Sistemlerine Genel Bakış
MRS, tek bir robotun yeteneklerini aşan karmaşık görevleri başarmak için birden fazla robotun koordineli bir şekilde çalıştığı sistemlerdir [1]. MRS'nin tekli robot sistemlerine göre avantajları arasında **sağlamlık** (bir robot bozulsa bile sistemin çalışmaya devam etmesi), **verimlilik** (görevlerin paralel yapılması) ve **esneklik** yer alır.

Athira vd. [1] tarafından gerçekleştirilen sistematik literatür taramasına göre, MRS alanındaki araştırmalar son on yılda önemli ölçüde artış göstermiştir. Bu çalışmada, MRTA problemlerinin çözümünde kullanılan algoritmalar kapsamlı bir şekilde sınıflandırılmış ve merkezi, dağıtık ve hibrit yaklaşımların avantaj ve dezavantajları karşılaştırmalı olarak incelenmiştir.

### 2.2 Robot Sürü Sistemleri (Swarm Robotics)
Robot sürüsü (swarm) sistemleri, doğadaki karınca kolonileri, arı sürüleri ve kuş gruplarından esinlenen bir MRS alt dalıdır. Bu sistemlerde basit kurallara sahip çok sayıda robot, merkezi bir kontrol olmadan karmaşık kolektif davranışlar sergileyebilmektedir.

Siwek vd. [10] tarafından yapılan çalışmada, yapay empatik bir robot sürüsünün gerçeklenmesi sunulmuştur. Bu araştırma, robot sürülerinde sosyal ve duygusal etkileşimlerin nasıl modellenebileceğini göstermekte olup, gelecekteki insan-robot etkileşimi uygulamaları için önemli bir temel oluşturmaktadır. Çalışmada kullanılan sensör entegrasyonu ve davranış modelleme teknikleri, MRS alanındaki güncel gelişmeleri yansıtmaktadır.

### 2.3 Görev Atama Problemleri (Task Allocation)
MRTA problemi, bir küme görevin ($T$) bir küme robota ($R$) belirli kısıtlar altında ve belirli bir amaç fonksiyonunu (örneğin toplam süreyi minimize etmek) optimize edecek şekilde atanmasıdır. Gerkey ve Matarić [4] tarafından önerilen ve literatürde yaygın olarak kabul gören taksonomi, MRTA problemlerini üç eksende sınıflandırmaktadır:

**[WORD'E EKLENECEK: Şekil 2.1 MRTA problemleri için genel taksonomi diyagramı]**

1.  **Tek Görevli (ST) vs. Çok Görevli (MT) Robotlar:** Bir robot aynı anda bir iş mi yoksa birden fazla iş mi yapabilir? (Bu projede ST yaklaşımı benimsenmiştir).
2.  **Tek Robotlu (SR) vs. Çok Robotlu (MR) Görevler:** Bir görev tek robotla mı yoksa birden fazla robotla mı yapılır? (Bu projede SR yaklaşımı benimsenmiştir).
3.  **Anlık Atama (IA) vs. Zaman Planlamalı Atama (TA):** Görevler anlık mı geliyor yoksa önceden belli mi? (Bu projede dinamik/IA desteklenmektedir).

Athira vd. [1] bu taksonomiye ek olarak, MRTA algoritmalarının hesaplama karmaşıklığı, ölçeklenebilirlik ve gerçek zamanlı performans açısından karşılaştırmalı analizini sunmuştur.

### 2.4 Mevcut Görev Atama Algoritmaları

#### 2.4.1 Merkezi Yaklaşımlar
Merkezi bir otorite (sunucu veya ana robot), tüm sistem bilgisini toplayarak kararları verir. Global optimizasyon için en iyisidir ancak tek bir noktadan hata (single point of failure) riski taşır ve iletişim yükü fazladır [1]. Macar Algoritması, Dal-Sınır (Branch and Bound) ve Karma Tam Sayılı Programlama (Mixed Integer Programming - MIP) bu kategorideki başlıca yöntemlerdir.

*Bu projede, iletişim karmaşıklığını azaltmak ve simülasyon kolaylığı için **merkezi bir Task Manager** mimarisi tercih edilmiştir.*

#### 2.4.2 Dağıtık Yaklaşımlar
Her robot kendi kararını verir ve diğer robotlarla pazarlık yapar. Ölçeklenebilirliği yüksektir ancak optimum çözüme ulaşmak zordur. Sözleşme Ağı Protokolü (Contract Net Protocol - CNP) ve Konsensüs Tabanlı Paket Açık Artırması (Consensus-Based Bundle Algorithm - CBBA) bu kategorinin önemli temsilcileridir.

#### 2.4.3 Piyasa Tabanlı (Market-Based) Yöntemler
Ekonomik modellerden esinlenir. Görevler "açık artırmaya" çıkarılır ve robotlar maliyetlerine (örneğin hedefe olan mesafelerine) göre "teklif" verir. En düşük maliyetli teklifi veren robot görevi alır [2].

*Projemizde kullanılan "En Yakın Robot" (Greedy) yaklaşımı, aslında en basit piyasa tabanlı yöntem (tek turlu açık artırma) olarak düşünülebilir.*

#### 2.4.4 Metasezgisel ve Yapay Zeka Tabanlı Yöntemler
Son yıllarda, Genetik Algoritmalar (GA), Parçacık Sürü Optimizasyonu (PSO), Karınca Kolonisi Optimizasyonu (ACO) ve Derin Takviyeli Öğrenme (Deep Reinforcement Learning - DRL) gibi yöntemler MRTA problemlerine uygulanmaktadır. Bu yöntemler özellikle büyük ölçekli ve dinamik ortamlarda umut verici sonuçlar göstermektedir [1].

### 2.5 Çoklu Robot Görev Atama Ölçütleri

MRTA sistemlerinin değerlendirilmesinde kullanılan temel ölçütler üç ana kategoride incelenmektedir:

**[WORD'E EKLENECEK: Şekil 2.2 MRTA sistemlerini etkileyen temel ölçütlerin diyagramı]**

#### 2.5.1 Robot Özellikleri
- **Homojen (Homogeneous):** Tüm robotlar aynı yeteneklere sahiptir. Görev ataması sadece konum ve müsaitlik durumuna göre yapılır. Bu projede homojen robot yaklaşımı benimsenmiştir.
- **Heterojen (Heterogeneous):** Robotlar farklı yeteneklere sahiptir (örn: taşıma kapasitesi, sensör çeşitliliği). Görev ataması robot-görev uyumluluğunu da dikkate alır.

#### 2.5.2 Ortam Özellikleri
- **Statik (Static):** Ortamdaki engeller sabit ve önceden bilinmektedir. Yol planlama bir kez yapılır.
- **Dinamik (Dynamic):** Ortam sürekli değişmektedir (hareketli engeller, yeni görevler). Anlık yeniden planlama gerektirir. Bu projede dinamik ortam desteği sağlanmıştır.

#### 2.5.3 Koordinasyon Yaklaşımı
- **Merkezi (Centralized):** Tek bir otorite tüm kararları alır. Global optimizasyon sağlar ancak ölçeklenebilirlik sınırlıdır. Bu projede merkezi koordinasyon kullanılmıştır.
- **Merkezi Olmayan (Decentralized):** Robotlar yerel bilgiye göre karar verir, sınırlı iletişim vardır.
- **Dağıtık (Distributed):** Robotlar birbirleriyle iletişim kurarak ortak karar alır. Yüksek ölçeklenebilirlik sağlar.

*Bu projede: Homojen robotlar, dinamik ortam ve merkezi koordinasyon yaklaşımı benimsenmiştir.*

### 2.6 Yol Planlama Algoritmaları

#### 2.6.1 Klasik Yol Planlama: A* Algoritması
A*, graf tabanlı yol bulma algoritmaları arasında en popüler olanıdır [5]. Hart vd. [5] tarafından 1968 yılında önerilen bu algoritma, `f(n) = g(n) + h(n)` formülünü kullanır:
-   `g(n)`: Başlangıçtan şimdiki düğüme olan gerçek maliyet.
-   `h(n)`: Şimdiki düğümden hedefe olan tahmini maliyet (heuristic).

A*, Dijkstra algoritmasının garantili en kısa yol bulma özelliği ile Best-First Search'in hızını birleştirir. Bu projede heuristic fonksiyonu olarak **Öklid Mesafesi** kullanılmıştır. A* algoritmasının robotik yol planlamadaki etkinliği ve optimizasyon teknikleri Zafar ve Mohanta [12] tarafından kapsamlı şekilde incelenmiştir.

#### 2.6.2 Dinamik Yol Planlama: D* ve D* Lite
Kısmen bilinen veya değişen ortamlarda çalışmak üzere tasarlanmış D* (Dynamic A*) ve D* Lite algoritmaları, robotun hareket ederken edindiği yeni bilgileri kullanarak yolu dinamik olarak güncelleyebilmektedir [7]. Bu projede tam D* implementasyonu yerine, A* algoritmasının yeniden çalıştırılması (re-planning) yaklaşımı benimsenmiştir.

#### 2.6.3 Örnekleme Tabanlı Yöntemler: RRT ve PRM
Rapidly-exploring Random Trees (RRT) ve Probabilistic Roadmap (PRM) algoritmaları, yüksek boyutlu konfigürasyon uzaylarında verimli çalışabilmektedir [8]. Bu yöntemler özellikle manipülatör robotlarda tercih edilmekle birlikte, mobil robotlarda da kullanılmaktadır.

### 2.7 Sensör Teknolojileri ve Engel Algılama

#### 2.7.1 LIDAR Sensörleri
LIDAR sensörleri, çevre algılama ve haritalama için robotik alanında yaygın olarak kullanılmaktadır. 2D LIDAR sistemleri yatay düzlemde tarama yaparak engel tespiti sağlarken, 3D LIDAR sistemleri üç boyutlu nokta bulutu (point cloud) verisi üretmektedir [11]. Bu projede, Pioneer P3DX robotları üzerinde simüle edilmiş 180 derece FOV'a sahip 2D LIDAR sensörü kullanılmıştır.

#### 2.7.2 Sensör Füzyonu
Modern robotik sistemlerde, farklı sensörlerden (LIDAR, kamera, ultrasonik, IMU) gelen veriler birleştirilerek daha güvenilir çevre algılama sağlanmaktadır. Kalman Filtresi ve Parçacık Filtresi bu amaçla yaygın olarak kullanılan istatistiksel yöntemlerdir [11].

### 2.8 Simülasyon Ortamları

#### 2.8.1 CoppeliaSim (V-REP)
CoppeliaSim (eski adıyla V-REP), robotik araştırmalarda yaygın olarak kullanılan bir simülasyon platformudur. Bullet, Newton ve ODE (Open Dynamics Engine) gibi farklı fizik motorlarını desteklemesi, zengin sensör ve aktüatör kütüphanesi, ve ZMQ (ZeroMQ) tabanlı Remote API (Application Programming Interface) ile dış uygulamalarla entegrasyonu sayesinde tercih edilmektedir [9].

#### 2.8.2 Alternatif Simülasyon Ortamları
Gazebo (ROS ile entegre), Webots ve MATLAB/Simulink robotik araştırmalarda kullanılan diğer popüler simülasyon platformlarıdır. Gazebo, yüksek doğruluklu fizik motorları ve ROS entegrasyonu açısından güçlü bir simülatör olsa da, bu projede öncelik dinamik etkileşim doğruluğu değil, çoklu mobil robot sistemlerinde görev atama algoritmalarının, rota planlama stratejilerinin ve senaryo bazlı karar mekanizmalarının hızlı şekilde doğrulanmasıydı.

CoppeliaSim; entegre sahne editörü, hazır sensör modelleri ve çoklu robotları tek bir simülasyon ortamında senkron şekilde kontrol edebilme yeteneği sayesinde, algoritmaların davranışsal analizini kısa sürede gerçekleştirmeye imkân tanımaktadır. Bu da geliştirme sürecinde iterasyon hızını artırarak deneysel çalışmaları daha verimli hâle getirmektedir. Ayrıca kolay kurulum, çapraz platform desteği ve Python ile güçlü entegrasyonu, CoppeliaSim'in bu projede tercih edilmesinin başlıca nedenleri arasında yer almaktadır.

### 2.9 Engelden Kaçınma Stratejileri

#### 2.9.1 Reaktif Yaklaşımlar
Potansiyel Alan (Potential Field) yöntemi, engellerin itici, hedefin ise çekici bir kuvvet oluşturduğu varsayımına dayanır [6]. Bug algoritmaları ise engel sınırlarını takip ederek hedefe ulaşmayı hedefler.

#### 2.9.2 Planlama Tabanlı Yaklaşımlar
Bu projede benimsenen yaklaşım, A* ile global planlama yapılması ve LIDAR ile tespit edilen yeni engeller doğrultusunda yeniden planlama (re-planning) mekanizmasının devreye girmesidir. Bu hibrit yaklaşım, hem hesaplama verimliliği hem de engelden kaçınma güvenilirliği açısından dengeli bir çözüm sunmaktadır.

---

## 3. Sistem Gereksinimleri Analizi


### 3.1 Fonksiyonel Gereksinimler

Sistemin sağlaması gereken temel işlevler aşağıdaki tabloda özetlenmiştir:

**[WORD'E EKLENECEK: Tablo 3.1 Fonksiyonel Gereksinimler]**

| ID | Gereksinim | Açıklama |
|----|------------|----------|
| FR-01 | Robot Kontrolü | Sistem, simülasyon ortamındaki Pioneer P3DX robotlarının sol ve sağ motor hızlarını bağımsız olarak ayarlayarak diferansiyel sürüş kontrolü sağlamalıdır. |
| FR-02 | Engel Algılama | Her robot, üzerindeki 2D LIDAR sensörü ile 180° görüş açısında ve 2m menzilde çevresindeki engelleri (duvarlar, kutular, diğer robotlar) gerçek zamanlı olarak tespit edebilmelidir. |
| FR-03 | Yol Planlama | Robotlar, A* algoritmasını kullanarak başlangıç noktasından hedef noktasına statik ve dinamik engelleri dikkate alarak en kısa yolu hesaplamalıdır. |
| FR-04 | Çarpışma Önleme | Robotlar, birbirleriyle veya çevresel engellerle çarpışmadan güvenli bir mesafe (minimum 30cm) koruyarak hareket etmelidir.
| FR-05 | Dinamik Yeniden Planlama | Robot hareket halindeyken yolunda yeni bir engel tespit ettiğinde, mevcut yolu geçersiz kılmalı ve alternatif bir rota hesaplayarak navigasyona devam etmelidir. |
| FR-06 | Görselleştirme | PyQt5 tabanlı GUI, harita grid'ini, tüm robotların anlık konumlarını, planlanan yolları, algılanan engelleri ve görev durumlarını gerçek zamanlı olarak görüntülemelidir. |
| FR-07 | Görev Tanımlama | Kullanıcı, GUI veya API aracılığıyla GOTO (hedefe git), PATROL (devriye), DELIVERY (teslimat) ve RETURN (başlangıca dön) tiplerinde görevler oluşturabilmelidir. |
| FR-08 | Görev Atama | Task Manager, bekleyen görevleri öncelik sırasına göre değerlendirmeli ve müsait robotlar arasından hedefe en yakın olanı seçerek atama yapmalıdır. |

### 3.2 Fonksiyonel Olmayan Gereksinimler

Sistemin kalite özelliklerini tanımlayan fonksiyonel olmayan gereksinimler:

**[WORD'E EKLENECEK: Tablo 3.2 Fonksiyonel Olmayan Gereksinimler]**

| ID | Kategori | Gereksinim | Kabul Kriteri |
|----|----------|------------|---------------|
| NFR-01 | Performans | Yol planlama algoritması kabul edilebilir sürede yanıt vermelidir. | A* algoritması 1 saniyenin altında yol hesaplamalıdır. |
| NFR-02 | Performans | GUI akıcı bir deneyim sunmalıdır. | Görselleştirme düzgün bir şekilde güncellenmeli, belirgin gecikme olmamalıdır. |
| NFR-03 | Güvenilirlik | Sistem kesintisiz çalışabilmelidir. | Simülasyon test süresi boyunca hata vermeden çalışmalıdır. |
| NFR-04 | Ölçeklenebilirlik | Sistem çoklu robot desteği sağlamalıdır. | Birden fazla robot eşzamanlı olarak yönetilebilmelidir. |
| NFR-05 | Genişletilebilirlik | Yeni robot ekleme kolay olmalıdır. | Yeni bir robot, minimum kod değişikliği ile sisteme eklenebilmelidir. |
| NFR-06 | Kullanılabilirlik | GUI kullanıcı dostu olmalıdır. | Kullanıcı, GUI üzerinden kolayca görev oluşturabilmeli ve sistemi izleyebilmelidir. |
| NFR-07 | Bakım Kolaylığı | Kod modüler ve anlaşılır olmalıdır. | Her modül belirli bir göreve odaklanmalı ve kod okunabilir olmalıdır. |

### 3.3 Sistem Kısıtlamaları

Projenin geliştirilmesi ve çalıştırılması sırasında dikkate alınması gereken teknik kısıtlamalar:

**[WORD'E EKLENECEK: Tablo 3.3 Sistem Kısıtlamaları]**

| Kategori | Kısıtlama | Gerekçe |
|----------|-----------|---------|
| Platform | Simülasyon CoppeliaSim (v4.5+) üzerinde çalışacaktır. | Ücretsiz, açık kaynak ve güçlü fizik motoru desteği. |
| Programlama | Python 3.8 veya üzeri sürüm kullanılacaktır. | ZMQ Remote API uyumluluğu ve zengin kütüphane ekosistemi. |
| İletişim | CoppeliaSim ile haberleşme ZMQ Remote API üzerinden sağlanacaktır. | Düşük gecikme ve senkron/asenkron çağrı desteği. |
| Görselleştirme | GUI için PyQt5 kütüphanesi kullanılacaktır. | Platform bağımsızlığı ve Python entegrasyonu. |
| Hareket | Robotlar yalnızca 2D düzlemde (x, y) hareket edecektir. | Zemin düz kabul edilmiş, z ekseni ihmal edilmiştir. |
| Harita | Çevre 50x50 grid (her hücre ~30cm) olarak temsil edilecektir. | Hesaplama verimliliği ve yeterli çözünürlük dengesi. |

---

## 4. Sistem Tasarımı

### 4.1 Mimari Tasarım
Proje, **Modüler Mimarisi** esas alınarak geliştirilmiştir. Sistem, sorumlulukların net bir şekilde ayrıldığı dört ana bileşenden oluşur. Bu yapı, kodun bakımını ve geliştirilmesini kolaylaştırır.

#### 4.1.1 Genel Sistem Mimarisi Blok Şeması
Sistem hiyerarşik bir yapıdadır. Aşağıdaki blok şemasında sistemin ana bileşenleri ve aralarındaki veri akışı gösterilmektedir:

**[WORD'E EKLENECEK: Şekil 4.1 Sistem Blok Şeması]**

```
╔═══════════════════════════════════════════════════════════════════════════════╗
║                           KULLANICI KATMANI                                   ║
╠═══════════════════════════════════════════════════════════════════════════════╣
║  ┌─────────────────────────────────────────────────────────────────────────┐  ║
║  │                    KULLANICI ARAYÜZÜ (GUI - PyQt5)                      │  ║
║  │  • Harita görselleştirme    • Görev oluşturma    • Sistem izleme       │  ║
║  └──────────────────────────────────┬──────────────────────────────────────┘  ║
╚═════════════════════════════════════╪═════════════════════════════════════════╝
                                      │ Kullanıcı komutları / Durum bilgileri
                                      ▼
╔═══════════════════════════════════════════════════════════════════════════════╗
║                          KONTROL KATMANI                                      ║
╠═══════════════════════════════════════════════════════════════════════════════╣
║  ┌─────────────────────────────────────────────────────────────────────────┐  ║
║  │                    ANA DENETLEYİCİ (Main Controller)                    │  ║
║  │  • Simülasyon döngüsü yönetimi    • Bileşenler arası koordinasyon      │  ║
║  └──────────────────────────────────┬──────────────────────────────────────┘  ║
║                                     │                                         ║
║  ┌──────────────────────────────────▼──────────────────────────────────────┐  ║
║  │                    GÖREV YÖNETİCİSİ (Task Manager)                      │  ║
║  │  • Görev havuzu yönetimi    • Robot-görev eşleştirme    • Öncelikleme  │  ║
║  └──────────────────────────────────┬──────────────────────────────────────┘  ║
╚═════════════════════════════════════╪═════════════════════════════════════════╝
                                      │ Görev ataması / Tamamlanma bildirimi
                                      ▼
╔═══════════════════════════════════════════════════════════════════════════════╗
║                          ROBOT KATMANI                                        ║
╠═══════════════════════════════════════════════════════════════════════════════╣
║  ┌─────────────────────────────────────────────────────────────────────────┐  ║
║  │                      ROBOT TEMSİLCİSİ (Her Robot İçin)                       │  ║
║  │  • Sensör okuma    • Hareket kontrolü    • Görev yürütme               │  ║
║  └──────────────────────────────────┬──────────────────────────────────────┘  ║
║                                     │                                         ║
║  ┌──────────────────────────────────▼──────────────────────────────────────┐  ║
║  │                      YOL PLANLAYICI (A* Algoritması)                    │  ║
║  │  • Engel haritası    • En kısa yol hesaplama    • Yeniden planlama     │  ║
║  └─────────────────────────────────────────────────────────────────────────┘  ║
╚═══════════════════════════════════════════════════════════════════════════════╝
                                      │ Motor komutları / Sensör verileri
                                      ▼
╔═══════════════════════════════════════════════════════════════════════════════╗
║                        SİMÜLASYON KATMANI                                     ║
╠═══════════════════════════════════════════════════════════════════════════════╣
║  ┌─────────────────────────────────────────────────────────────────────────┐  ║
║  │                    COPPELİASİM (Simülasyon Ortamı)                      │  ║
║  │  • Fizik motoru    • Robot modelleri    • LIDAR sensör simülasyonu     │  ║
║  └─────────────────────────────────────────────────────────────────────────┘  ║
╚═══════════════════════════════════════════════════════════════════════════════╝
```

**Bileşenler arası veri akışı (çift yönlü):**
- **Kullanıcı Arayüzü (GUI) ↔ Ana Denetleyici:** Kullanıcı komutları / Durum bilgileri
- **Ana Denetleyici ↔ Görev Yöneticisi:** Görev oluşturma / Görev durumu güncellemeleri
- **Görev Yöneticisi ↔ Robot Temsilcisi:** Görev ataması / Tamamlanma bildirimi
- **Robot Temsilcisi ↔ Yol Planlayıcı:** Engel bilgileri, hedef noktaları / Hesaplanan yol
- **Robot Temsilcisi ↔ CoppeliaSim:** Motor komutları / Sensör verileri (LIDAR, pozisyon)

**Ana Bileşenler:**
1. **GUI (Kullanıcı Arayüzü):** PyQt5 tabanlı grafiksel arayüz. Harita görselleştirme, görev oluşturma ve sistem izleme sağlar.
2. **Ana Denetleyici (Main Controller):** Simülasyon döngüsünü yönetir, bileşenler arası koordinasyonu sağlar.
3. **Görev Yöneticisi (Task Manager):** Görev havuzunu yönetir ve robotlara görev ataması yapar.
4. **Robot Temsilcisi (Robot Agent):** Her bir fiziksel robotun yazılımsal temsilidir. Sensör okuma, hareket kontrolü ve görev yürütme işlemlerini gerçekleştirir.
5. **Yol Planlayıcı (Planner):** Engel haritası bilgisini tutar ve A* algoritmasını çalıştırarak en kısa yolu hesaplar.
6. **CoppeliaSim (Simülasyon Ortamı):** Fizik motoru, robot modelleri ve sensör simülasyonu sağlayan harici platform.

#### 4.1.2 Modüller ve Sınıflar
*   **`TaskManager` Sınıfı:**
    *   `tasks`: Bekleyen görev listesi.
    *   `robots`: Sisteme kayıtlı robotlar sözlüğü.
    *   `add_robot()`, `add_task()`: Robot ve görev ekleme.
    *   `assign_tasks()`: Greedy yaklaşımıyla (en yakın mesafe) görev-robot eşleşmesi yapar.
    *   `create_goto_task()`, `create_patrol_task()`, `create_deliver_task()`, `create_return_task()`: Görev tipine özel oluşturucular.
    *   `update()`: Her simülasyon adımında çağrılarak sistemi günceller.
    *   `get_status_summary()`: Sistem durumu özeti döndürür.

*   **`Robot` Sınıfı:**
    *   `planner`: Kendine ait AStarPlanner örneği.
    *   `read_lidar()`: CoppeliaSim ZMQ API üzerinden sensör verisi çeker.
    *   `detect_obstacles_from_lidar()`: Sensör verisini grid haritasında engel olarak işler.
    *   `update_map_with_lidar()`: LIDAR verisiyle haritayı günceller.
    *   `plan_path_to_target()`: Hedefe yol planlar.
    *   `is_path_still_valid()`: Mevcut rotanın geçerli olup olmadığını kontrol eder.
    *   `handle_blocked_path()`: Yol tıkandığında yeniden planlama yapar.
    *   `move_to_waypoint()`: Hedefe yönelir ve motor hızlarını ayarlar.
    *   `execute_task()`: Görev tipine göre uygun fonksiyonu çağırır (GOTO, PATROL, DELIVER, RETURN).

*   **`AStarPlanner` Sınıfı:**
    *   `grid_to_world()` / `world_to_grid()`: Koordinat dönüşümleri.
    *   `obstacle_map`: Dinamik olarak güncellenen engel haritası.
    *   `mark_obstacle()`, `remove_obstacle()`: Engel ekleme ve kaldırma.
    *   `find_path()`: A* algoritmasının ana implementasyonu.
    *   `find_nearest_reachable_point()`: Hedef bloke ise en yakın ulaşılabilir noktayı bulur.
    *   `check_and_remove_obstacles_in_range()`: LIDAR ile görülmeyen engelleri temizler.

*   **`Task` Sınıfı:**
    *   `task_id`, `task_type`, `target_position`, `priority`, `status`: Temel görev bilgileri.
    *   `waypoints`: PATROL görevi için nokta listesi.
    *   `pickup_position`, `delivery_position`: DELIVER görevi için konumlar.
    *   `return_position`: RETURN görevi için geri dönüş noktası.
    *   `assign_to_robot()`, `start()`, `complete()`, `fail()`: Durum geçiş metodları.
    *   `get_duration()`: Görev süresini hesaplar.

**[WORD'E EKLENECEK: Şekil 4.2 UML Kullanım Senaryosu (Use Case) Diyagramı]**

**[WORD'E EKLENECEK: Şekil 4.3 UML Sınıf Diyagramı]**

### 4.2 Algoritma Tasarımı

#### 4.2.1 Görev Atama Algoritması (Greedy Assignment)
Sistemdeki görev atama mekanizması şu adımları izler:
1.  Bekleyen görevler öncelik puanına (`priority`) göre sıralanır.
2.  Müsait (`IDLE`) durumdaki robotlar listelenir.
3.  Her bir görev için:
    *   Müsait robotlar arasında, görevin hedef noktasına Euclidean mesafe olarak en yakın olan robot bulunur.
    *   Görev bu robota atanır ve robot `BUSY` moduna geçer.
    *   Robot müsaitler listesinden çıkarılır.
4.  Bu işlem her simülasyon adımında tekrarlanır.

*Pseudocode:*
```python
bekleyen_gorevler.sort(by=priority)
for gorev in bekleyen_gorevler:
    en_yakin_robot = None
    min_mesafe = INFINITY
    for robot in musait_robotlar:
        mesafe = distance(robot.konum, gorev.hedef)
        if mesafe < min_mesafe:
            min_mesafe = mesafe
            en_yakin_robot = robot
    if en_yakin_robot:
        assign(en_yakin_robot, gorev)
```

#### 4.2.2 Yol Planlama ve Engelden Sakınma
Yol planlama iki aşamalıdır:
1.  **Global Planlama (A*):** Robot harekete başlamadan önce mevcut harita bilgisiyle başlangıçtan hedefe statik bir rota çizer.
2.  **Lokal Güncelleme ve Yeniden Planlama:** Robot hareket halindeyken LIDAR sürekli tarama yapar.
    *   Eğer LIDAR menzilinde yeni bir engel tespit ederse, bunu `AStarPlanner` üzerindeki `obstacle_map`'e işler.
    *   `is_path_still_valid()` fonksiyonu ile mevcut rotanın yeni eklenen engellerle kesişip kesişmediği kontrol edilir.
    *   Eğer kesişme varsa (çarpışma riski), robot durur ve `handle_blocked_path()` fonksiyonu ile yeni harita üzerinde tekrar A* çalıştırarak yeni bir rota oluşturur.
    *   Eğer mevcut hedef tamamen bloke olmuşsa (etrafı tamamen engellerle çevriliyse), `check_goal_blocked()` ile bu durumu tespit eder ve kullanıcıyı uyarır veya en yakın ulaşılabilir noktaya gider.

---

## 5. Simülasyon ve Uygulama Ortamı

### 5.1 Simülasyon Platformu: CoppeliaSim

Bu çalışmada, Çoklu Robot Sistemlerinde Görev Atama probleminin test edilmesi ve doğrulanması amacıyla Bölüm 2.8.1'de detaylı olarak incelenen **CoppeliaSim** simülasyon ortamı kullanılmıştır.

#### 5.1.1 CoppeliaSim Kurulumu

CoppeliaSim, resmi web sitesinden (https://www.coppeliarobotics.com) Linux işletim sistemleri için paket halinde indirilmiştir. Kurulum süreci herhangi bir derleyici veya ek bağımlılık gerektirmeden, indirilen arşivin açılması ve çalıştırılabilir dosyanın başlatılması ile tamamlanmaktadır. Bu sayede **Ubuntu 24.04 LTS** işletim sistemi üzerinde hızlı ve sorunsuz bir şekilde kurulmuştur.

**Kurulum adımları:**
1. CoppeliaSim Edu sürümü (v4.5+) resmi siteden `.tar.xz` formatında indirilmiştir.
2. İndirilen arşiv dosyası `tar -xvf CoppeliaSim_Edu_V4_5_*.tar.xz` komutuyla ayıklanmıştır.
3. Ayıklanan klasör içindeki `coppeliaSim.sh` dosyası çalıştırılarak simülasyon ortamı başlatılmıştır.
4. Python ile iletişim için `pip install coppeliasim-zmqremoteapi-client` komutu ile ZMQ Remote API istemcisi kurulmuştur.


#### 5.1.2 Simülasyon Ortamının Yapılandırılması

Kurulumun ardından simülasyon sahnesi oluşturulmuş ve çoklu mobil robotlar ortama eklenmiştir. Sahne yapılandırma süreci aşağıdaki adımları içermektedir:

**Sahne Oluşturma:**
1. CoppeliaSim açıldıktan sonra `File > New scene` ile boş bir sahne oluşturulmuştur.
2. Zemin (floor) olarak `Models > Environment > Floors` altından ızgaralı (checkered) zemin modeli sahneye sürüklenmiştir.

**Engel Nesnelerinin Eklenmesi:**
1. Duvar engelleri için `Models > Infrastructure > Walls` altından hazır duvar modelleri sahneye sürüklenmiştir.
2. Her duvar engeli için konum ve yönelim parametreleri manuel olarak ayarlanmıştır.
3. Farklı açılarda ve konumlarda birden fazla duvar yerleştirilerek labirent benzeri bir ortam oluşturulmuştur.

Simülasyon ortamında görev noktaları ve engeller tanımlanarak, gerçek hayata yakın senaryolar oluşturulmuştur. Bu sayede görev atama ve rota planlama algoritmalarının farklı koşullar altında test edilmesi mümkün olmuştur.

#### 5.1.3 Robot Modelinin Eklenmesi ve Yapılandırılması

Her robot için aşağıdaki yapılandırma adımları gerçekleştirilmiştir:

**Robot Ekleme:**
1. CoppeliaSim'in model kütüphanesinden (`Models > Robots > Mobile > Pioneer P3DX`) hazır robot modeli sahneye sürüklenmiştir.
2. Robot birden fazla kopyalanarak çoklu robot ortamı oluşturulmuştur.
3. Her robot için benzersiz isim atanmıştır: `PioneerP3DX[0]`, `PioneerP3DX[1]`, `PioneerP3DX[2]`, vb.
4. Robotlar farklı başlangıç konumlarına yerleştirilmiş ve yönelim açıları ayarlanmıştır.

**LIDAR Sensörünün Monte Edilmesi:**
1. `Models > Components > Sensors` altından `2D laser scanner` sensör modeli seçilmiştir.
2. Sensör, robotun üst plakasına (`connection` noktasına) bağlanmıştır.
3. Sensör parametreleri ayarlanmıştır:
   - Görüş açısı (FOV): 180 derece
   - Menzil: 2.0 metre
   - Tarama çözünürlüğü: 1 derece aralıklarla 180 ışın
4. Sensör nesnesi robot hiyerarşisine dahil edilmiştir (`LaserScanner2D` olarak adlandırılmıştır).

**[WORD'E EKLENECEK: Şekil 5.1 CoppeliaSim Simülasyon Ortamı]**

Şekil 5.1'de CoppeliaSim'in genel arayüzü görülmektedir. Sol tarafta model tarayıcısı ile hazır robot modelleri listelenmekte, ortada sahne hiyerarşisi yer almaktadır. Sağ tarafta ise simülasyon sahnesinin 3D görünümü bulunmakta olup, zemin ızgarası üzerinde beyaz renkli duvar engelleri ve Pioneer P3DX robotu görülmektedir.

#### 5.1.4 Python ile İletişim Kurulumu (ZMQ Remote API)

Robotların kontrolü ve sensör verilerinin okunması için CoppeliaSim ile Python arasında iletişim kurulmuştur. İletişim, **ZMQ** tabanlı Remote API ile sağlanmış olup, bu sayede Python kodu ile simülasyon arasında senkron ve hızlı veri akışı elde edilmiştir.

**Bağlantı Kurulumu:**
```python
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
# CoppeliaSim ile bağlantı kurulması
client = RemoteAPIClient()
sim = client.getObject('sim')
# Simülasyonun başlatılması
sim.startSimulation()
```

**Robot ve Sensör Nesnelerine Erişim:**
```python
# Robot motor handle'larının alınması
left_motor = sim.getObject('/PioneerP3DX[0]/leftMotor')
right_motor = sim.getObject('/PioneerP3DX[0]/rightMotor')

# LIDAR sensör handle'ının alınması
lidar_sensor = sim.getObject('/PioneerP3DX[0]/LaserScanner2D/sensor')
lidar_joint = sim.getObject('/PioneerP3DX[0]/LaserScanner2D/joint')

# Robot pozisyonunun okunması
position = sim.getObjectPosition(robot_handle, sim.handle_world)
orientation = sim.getObjectOrientation(robot_handle, sim.handle_world)
```

**Motor Kontrolü:**
```python
# Diferansiyel sürüş - tekerlek hızlarının ayarlanması
sim.setJointTargetVelocity(left_motor, left_velocity)
sim.setJointTargetVelocity(right_motor, right_velocity)
```

**LIDAR Verisi Okuma:**
```python
# Sensörü döndürerek tarama yapma
for angle in range(-90, 91, 1):  # -90° ile +90° arası
    sim.setJointPosition(lidar_joint, math.radians(angle))
    result = sim.handleProximitySensor(lidar_sensor)
    if result[0] > 0:  # Engel tespit edildi
        distance = result[1]
        # Engel koordinatlarının hesaplanması
```

#### 5.1.5 Kontrol ve Algoritma Entegrasyonu

Robotların kontrolü, CoppeliaSim içerisinde script tabanlı kontrol yerine harici Python algoritmaları ile sağlanmıştır. Bu yaklaşım, algoritma geliştirme ve hata ayıklama sürecini kolaylaştırmıştır.

**Simülasyon Döngüsü:**
```python
while simulation_running:
    # 1. Sensör verilerini oku
    for robot in robots:
        robot.read_lidar()
        robot.update_map_with_lidar()
    
    # 2. Görev atama
    task_manager.assign_tasks()
    
    # 3. Yol planlama ve hareket
    for robot in robots:
        if robot.has_task():
            robot.plan_path_to_target()
            robot.move_to_waypoint()
    
    # 4. GUI güncelleme
    gui.update_visualization()
    
    # Simülasyon adımı (~50ms)
    sim.step()
```

Görev atama algoritmaları, çoklu robotlar arasında iş yükünün dengeli bir şekilde dağıtılmasını hedefleyecek biçimde tasarlanmıştır. Her robot, kendisine atanan göreve göre hedef noktasına yönlendirilmiş ve çarpışmalardan kaçınarak hareket etmesi sağlanmıştır.

CoppeliaSim'in sunduğu senaryo bazlı simülasyon imkânları sayesinde, farklı görev sayıları, robot sayıları ve çevresel koşullar altında sistemin performansı analiz edilmiştir. Böylece geliştirilen görev atama algoritmalarının doğruluğu ve ölçeklenebilirliği değerlendirilmiştir.

### 5.2 Robot Modeli: Pioneer P3DX

Bu projede kullanılan robot modeli, robotik araştırmalarında yaygın olarak tercih edilen **Pioneer P3DX**'tir. Pioneer P3DX, MobileRobots (şimdi Adept Technology) tarafından geliştirilen, eğitim ve araştırma amaçlı tasarlanmış bir mobil robot platformudur.

#### 5.2.1 Robot Özellikleri

Pioneer P3DX, **diferansiyel sürüş (differential drive)** mekanizmasına sahiptir. Bu sürüş sistemi, iki bağımsız tekerlek motorunun hız farklarıyla yönlendirme yapılmasını sağlar:
- Her iki tekerlek aynı hızda döndüğünde robot doğrusal hareket eder.
- Tekerlekler farklı hızlarda döndüğünde robot belirli bir yarıçapta döner.
- Tekerlekler ters yönde döndüğünde robot yerinde dönüş yapabilir.

[WORD'E EKLENECEK: Tablo 5.1: Pioneer P3DX Robot Özellikleri]

**Fiziksel Özellikler:**
| Özellik | Değer |
|---------|-------|
| Boyutlar | 45cm x 38cm x 22cm (UxGxY) |
| Ağırlık | ~9 kg |
| Maksimum Hız | 1.2 m/s |
| Tekerlek Çapı | 16.5 cm |
| Dingil Mesafesi | 32 cm |

#### 5.2.2 Robot Bileşenleri

CoppeliaSim'deki Pioneer P3DX modeline aşağıdaki bileşenler entegre edilmiştir:

**Motor Sistemi:**
-   **İki adet DC (Direct Current) Motor:** `leftMotor` ve `rightMotor` jointleri ile kontrol edilir. Bu motorlar, `sim.setJointTargetVelocity()` API fonksiyonu aracılığıyla hız kontrolü sağlar.
-   **Destek Tekerleği:** `caster_freeJoint` ile serbest hareket eden destekleyici üçüncü tekerlek.

**Gövde ve Fizik:**
-   **Görünür Gövde (`visible`):** Robotun fiziksel sınırlarını belirleyen bounding box. Çarpışma algılama için kullanılır.
-   **Kütle ve Atalet:** Bullet 2.78 fizik motoru tarafından gerçekçi hareket simülasyonu için hesaplanır.

**Sensör Bağlantısı:**
-   **LIDAR Bağlantı Noktası:** `connection` nesneleri aracılığıyla sensörün monte edildiği üst plaka 

**[Word'e Eklenecek: Şekil 5.2: Pioneer P3DX Robot Modeli]**

Şekil 5.2'de CoppeliaSim ortamında Pioneer P3DX robotunun yakın çekim görünümü. Robotun kırmızı gövdesi, siyah üst plakası, iki adet sürüş tekeri ve üzerinde mavi kutu olarak görülen 2D LIDAR sensörü (LaserScanner2D) net olarak ayırt edilmektedir. Robot, zemin ızgarası üzerinde konumlandırılmış durumdadır.

### 5.3 Sensör Konfigürasyonu

Robot üzerinde çevre algılama için 2D LIDAR (Light Detection and Ranging) sensörü simüle edilmiştir. LIDAR sensörü, robotun çevresindeki engelleri gerçek zamanlı olarak tespit etmesini sağlayan kritik bir bileşendir.

#### 5.3.1 Sensör Teknik Özellikleri

[WORD'E EKLENECEK: Tablo 5.2: LIDAR Sensör Teknik Özellikleri]

| Parametre | Değer | Açıklama |
|-----------|-------|----------|
| Sensör Tipi | Proximity Sensor (Scanning Mode) | CoppeliaSim'in yerleşik yakınlık sensörü |
| FOV (Görüş Açısı) | 180 derece | Robotun ön tarafını tarar (-90° ile +90° arası) |
| Menzil | 2.0 - 5.0 metre | Yapılandırılabilir, varsayılan 2m |
| Açısal Çözünürlük | 1 derece | Her 1 derecede bir ışın gönderilir (180 ışın) |
| Güncelleme Hızı | 10 Hz | Her 100ms'de bir tam tarama |

#### 5.3.2 LIDAR Çalışma Prensibi

Sensörün çalışma mantığı aşağıdaki şekilde gerçekleştirilmiştir:

1. **Tarama Başlatma:** `Robot.read_lidar()` fonksiyonu çağrılır.
2. **Açısal Döngü:** Sensör, `lidar_joint` eklemi üzerinde -90° ile +90° arasında döndürülür.
3. **Işın Gönderme:** Her açıda `sim.handleProximitySensor()` fonksiyonu ile ışın gönderilir.
4. **Mesafe Ölçümü:** Işının bir engele çarpması durumunda çarpma noktasına olan mesafe hesaplanır.
5. **Koordinat Dönüşümü:** Polar koordinatlar (açı, mesafe) Kartezyen koordinatlara (x, y) dönüştürülür.
6. **Harita Güncelleme:** Tespit edilen engeller `AStarPlanner.obstacle_map` üzerinde işaretlenir.

```python
def read_lidar(self):
    """LIDAR sensör verilerini okur ve engel noktalarını döndürür"""
    obstacle_points = []
    for angle_deg in range(-90, 91, 1):
        angle_rad = math.radians(angle_deg)
        self.sim.setJointPosition(self.lidar_joint, angle_rad)
        result = self.sim.handleProximitySensor(self.lidar_sensor)
        if result[0] > 0:  # Engel tespit edildi
            distance = result[1]
            # Robotun dünya koordinatlarına dönüştürme
            world_x = self.x + distance * math.cos(self.theta + angle_rad)
            world_y = self.y + distance * math.sin(self.theta + angle_rad)
            obstacle_points.append((world_x, world_y))
    return obstacle_points
```

**[Word'e Eklenecek: Şekil 5.3: Robot Yapı Ağacı (Scene Hierarchy)]**

Şekil 5.3'de CoppeliaSim sahne hiyerarşisinde Pioneer P3DX robotunun bileşen yapısı görülmektedir. Ana nesne `PioneerP3DX[0]` altında `rightMotor` ve `leftMotor`, `caster_freeJoint` (destek tekerlek eklemi), `visible` (görünür gövde) ve `LaserScanner2D` (2D LIDAR sensörü) alt bileşenleri yer almaktadır. LIDAR sensörü kendi içinde `body`, `joint` ve `sensor` nesnelerini barındırmaktadır. Ayrıca `connection[0-10]` bağlantı noktaları robotun diğer nesnelerle etkileşim sağlamasına olanak tanımaktadır.

### 5.4 Ortam (Harita) Tasarımı

Simülasyon ortamı, robotların görev atama ve yol planlama algoritmalarını test edebilecekleri gerçekçi bir senaryo sunmak amacıyla özenle tasarlanmıştır.

#### 5.4.1 Fiziksel Ortam Boyutları

Simülasyon ortamı aşağıdaki özelliklere sahiptir:

[WORD'E EKLENECEK: Tablo 5.3: Simülasyon Ortamı Özellikleri]

| Parametre | Değer | Açıklama |
|-----------|-------|----------|
| Zemin Boyutu | 15m x 15m | Düz kare zemin |
| Grid Çözünürlüğü | 50 x 50 hücre | Her hücre ~30cm x 30cm |
| Zemin Tipi | Checkered (Damalı) | Görsel referans için ızgaralı desen |

#### 5.4.2 Engel Türleri

Ortamda farklı türde engeller bulunmaktadır:

**Statik (Durağan) Engeller:**
-   **Duvarlar:** Dikdörtgen prizma şeklinde, 2m uzunluğunda ve 80cm yüksekliğinde beyaz renkli engeller. Labirent benzeri bir yapı oluşturmak için farklı açılarda yerleştirilmiştir.
-   **Kutular:** Kare veya dikdörtgen şeklinde zemine yerleştirilmiş statik engeller.
-   **Silindirler:** Dairesel kesitli engeller.

**Dinamik (Hareketli) Engeller:**
-   **Diğer Robotlar:** Aynı ortamda hareket eden diğer Pioneer P3DX robotları, birbirleri için hareketli engel teşkil eder. Çarpışma önleme algoritması bu durumu dikkate alır.

#### 5.4.3 Grid Harita Temsili

Fiziksel ortam, yazılım tarafında iki boyutlu bir ızgara (grid) haritası olarak temsil edilmektedir:

```python
# Harita parametreleri
GRID_SIZE = 50          # 50x50 hücre
CELL_SIZE = 0.3         # Her hücre 30cm x 30cm
WORLD_SIZE = 15.0       # 15m x 15m fiziksel alan

# Koordinat dönüşümü: Dünya -> Grid
def world_to_grid(world_x, world_y):
    grid_x = int((world_x + WORLD_SIZE/2) / CELL_SIZE)
    grid_y = int((world_y + WORLD_SIZE/2) / CELL_SIZE)
    return (grid_x, grid_y)

# Engel haritası: 0 = serbest, 1 = engel
obstacle_map = [[0 for _ in range(GRID_SIZE)] for _ in range(GRID_SIZE)]
```

**Grid Hücre Durumları:**
- **Serbest (0):** Robot bu hücreden geçebilir.
- **Engel (1):** Bu hücrede engel var, robot geçemez.
- **Bilinmeyen (-1):** Henüz keşfedilmemiş alan (opsiyonel).

**[Word'e Eklenecek: Şekil 5.4: Simülasyon Ortamı - Üst Görünüm]**

Şekil 5.4'de Haritanın kuş bakışı  görünümü. Damalı zemin ızgarası üzerinde beş adet Pioneer P3DX robotu  farklı konumlara yerleştirilmiştir. Robotların arasında beyaz renkli, farklı açılarda konumlandırılmış duvar engelleri dağınık şekilde bulunmaktadır. Bu düzen, robotların dinamik engelden kaçınma ve yol planlama yeteneklerinin test edilmesi için tasarlanmıştır.

**[Word'e Eklenecek: Şekil 5.5: PyQt5 GUI - Ana Arayüz]**

Şekil 5.5'de Geliştirilen PyQt5 tabanlı kullanıcı arayüzünün tam görünümü. Sol üstte "Ana Harita" görselleştirmesi yer almakta olup, tüm robotların (R1, R2) konumları ve tespit edilen engeller (siyah bloklar) grid üzerinde gösterilmektedir. Burada statik engeller simülasyon üzerinden alınarak kullanıcının tüm haritadaki engelleri görerek uygun görev yeri seçmesine olanak tanır. Sağ üstte "Yerel Harita" seçilen robotun LIDAR görüş alanını (sarı yarım daire) ve algıladığı engelleri göstermektedir. Burada ise her robotun kendi haritası görselleştirilerek kullanıcıya sunulur. Sağ tarafta mor renkli "Görev Atama Paneli" bulunmakta olup görev tipi seçimi (GOTO, DELIVER, RETURN, PATROL), hedef koordinatları girişi ve öncelik ayarı yapılabilmektedir. Alt kısımda "Simülasyonu Başlat", "Devam Ettir" ve "Durdur ve Kapat" kontrol butonları ile "Görev Listesi" paneli yer almaktadır.

---

## 6. Test ve Sonuçlar

Bu bölümde sistemin test edilmesi için uygulanan yöntemler, test senaryoları ve elde edilen sonuçlar sunulmaktadır.

### 6.1 Test Yaklaşımı

Her test seviyesi için belirlenen kapsam ve bu kapsamda gerçekleştirilen test senaryoları aşağıda sunulmaktadır.

### 6.2 Test Senaryoları ve Sonuçları

#### 6.2.1 Birim Testleri

Birim testleri, sistemin temel algoritmalarının doğruluğunu doğrulamak amacıyla gerçekleştirilmiştir:

[WORD'E EKLENECEK: Tablo 6.1: Birim Testleri]

| Test | Açıklama | Kabul Kriteri |
|------|----------|---------------|
| A* Yol Bulma | Engelsiz ortamda başlangıçtan hedefe en kısa yolun hesaplanması | Optimal yol bulunmalı |
| Koordinat Dönüşümü | Grid-dünya koordinat dönüşümlerinin doğruluğu | Dönüşüm hatası < 1cm |
| Heuristic Fonksiyonu | Öklid mesafesi hesaplamasının doğruluğu | Matematiksel doğruluk |

#### 6.2.2 Entegrasyon Testleri

Entegrasyon testleri, modüller arası iletişimin ve veri akışının doğruluğunu test etmek üzere tasarlanmıştır:

[WORD'E EKLENECEK: Tablo 6.2: Entegrasyon Testleri]

| Test | Açıklama | Kabul Kriteri |
|------|----------|---------------|
| Robot-CoppeliaSim İletişimi | ZMQ API üzerinden motor komutlarının iletimi | Komutlar hatasız iletilmeli |
| LIDAR Sensör Okuma | Sensör verilerinin doğru okunması ve işlenmesi | Engel tespiti < 10cm hata |
| Harita Güncelleme | LIDAR verilerinin grid haritasına işlenmesi | Engeller doğru konumda |

#### 6.2.3 Sistem Testleri

Sistem testleri, tüm bileşenlerin entegre çalışmasını ve kullanıcı senaryolarını doğrulamak için gerçekleştirilmiştir:

[WORD'E EKLENECEK: Tablo 6.3: Sistem Testleri]

| Senaryo | Açıklama | Kabul Kriteri |
|---------|----------|---------------|
| Noktadan noktaya navigasyon | Engelsiz ortamda hedefe ulaşma | Hedefe < 20cm toleransla ulaşım |
| Statik engelden kaçınma | Duvar algılama ve alternatif rota | Çarpışma olmadan hedefe ulaşım |
| Dinamik engel tespiti | Hareket halinde yeni engele tepki | Yeniden planlama < 1s |
| Çoklu robot görev dağıtımı | En yakın robota görev atama | Greedy atamanın doğruluğu |

#### 6.2.4 Test Senaryosu Ekran Görüntüleri

**[WORD'E EKLENECEK: Şekil 6.1: Noktadan Noktaya Navigasyon Testi]**

Şekil 6.1'de Arayüzde görev listesinde 2 robot için atanmış GOTO görevleri görünmektedir. Ana haritada robotların gidecekleri yollar engel haritası görünmektedir. R1 robotunun yolunun üzerinde engel olduğu ana haritadan anlaşılmaktadır. Yerel haritadan ise R1 robotunun engeli tanıması gereken mesafeye gelmediği sarı taralı alan ile görülmektedir. R2 robotunun da hedef noktaya yolu ana haritada gösterilmektedir.

**[WORD'E EKLENECEK: Şekil 6.2: Engelden Kaçınma Testi Öncesi]**

Şekil 6.2'de R1 robotunun duvara yaklaşırken planlanan ilk rota gösterilmektedir. Yerel harita duvar henüz algılanmadığı için alternatif yol bulma işlemi başlamamıştır. Ayrıca yerel harita da LIDAR tarama alanı sarı taralı alan ile algılanan hedefler ise kırmızı noktalar ile gösterilmektedir.

**[WORD'E EKLENECEK: Şekil 6.3: Engelden Kaçınma Testi Sonrası]**
Şekil 6.3’te R1 robotunun engeli algıladıktan sonra yeniden hesaplanan alternatif rotası görülmektedir. Önceki aşamada yerel haritada algılanmayan duvarların bu aşamada yerel haritaya eklendiği görülmektedir.

**[WORD'E EKLENECEK: Şekil 6.4: Engelden Kaçınma Testi Hedefe Ulaşma Durumu]**
Şekil 6.4’te robotun istenen hedefe engelleri algılayıp yeniden planlama yaparak başarıyla ulaştığı arayüzden görünmektedir.

**[WORD'E EKLENECEK: Şekil 6.5: Çoklu Robot Görev Atama Durumu]**
Şekil 6.5’te beş robot üzerinde çoklu görev senaryosu test edilmektedir. Atanılan görevler görev listesi panelinden görünmektedir. Ana haritada atanılan görevler yeşil kutucuklarla görünmektedir. Bu aşamada görevler robotlara henüz atanmamıştır.

**[WORD'E EKLENECEK: Şekil 6.6: Çoklu Robot Görev Gerçekleştirmesi Durumu]**
Şekil 6.6’da robotlara görevlerin greedy yaklaşımıyla dağıtılmış hali görünmektedir. Her robot kendi hedefi için yol planlamasını ve navigasyonunu yaptığı görülmektedir. Yerel haritada ise R3 robotunun taradığı alan ve oluşturduğu harita gösterilmektedir.

**[WORD'E EKLENECEK: Şekil 6.7: Çoklu Robot Görev Dağıtımı - Görevlerin Başarıyla Tamamlanması]**

Şekil 6.7'de tüm robotların kendilerine atanan görevleri başarıyla tamamladığı durum gösterilmektedir. Görev listesi panelinde görevlerin "Tamamlandı" durumuna geçtiği görülmektedir.

### 6.3 Sürüm Denetim Sistemi

Projenin geliştirilmesi sürecinde **Git** sürüm denetim sistemi kullanılmıştır. Kaynak kod, **GitHub** platformunda özel bir depoda (repository) barındırılmaktadır.

**Kullanılan Git Yapısı:**
- **Ana dal (main branch):** Kararlı ve test edilmiş kod sürümlerini içerir.
- **Geliştirme dalları (feature branches):** Her yeni özellik için ayrı dallar oluşturulmuştur (örn: `feature/astar-planner`, `feature/task-manager`, `feature/gui`).
- **Commit mesajları:** Yapılan değişiklikleri açıklayan anlamlı commit mesajları kullanılmıştır.

**Sürüm Denetim Avantajları:**
- Kod değişikliklerinin takibi ve gerektiğinde önceki sürümlere dönüş imkânı
- Farklı özelliklerin paralel geliştirilmesi
- Kod yedekleme ve felaket kurtarma
- Geliştirme sürecinin dokümantasyonu

### 6.4 Güvenlik Değerlendirmesi

Bu proje bir simülasyon ortamında çalışan araştırma amaçlı bir yazılım olduğundan, kapsamlı bir **sızma testi (penetration testing)** gerçekleştirilmemiştir. Bunun nedenleri şunlardır:

**Sistemin Güvenlik Profili:**
- Yazılım, yerel makinede çalışan bir simülasyon ortamıdır ve dış ağlara açık değildir.
- CoppeliaSim ile iletişim, localhost üzerinden ZMQ protokolü ile sağlanmaktadır.
- Kullanıcı verisi işlenmemekte veya depolanmamaktadır.
- Sistem, kritik altyapı veya üretim ortamında kullanılmamaktadır.

**Alınan Temel Güvenlik Önlemleri:**
- Girdi doğrulama: GUI üzerinden alınan koordinat değerleri sınır kontrolünden geçirilmiştir.
- Hata yönetimi: Beklenmeyen durumlar için exception handling mekanizmaları kullanılmıştır.

---

## 7. Tartışma

Bu bölümde, projenin geliştirilme sürecinde karşılaşılan teknik zorluklar, sistemin mevcut kısıtlamaları ve elde edilen sonuçların değerlendirilmesi sunulmaktadır.

### 7.1 Karşılaşılan Zorluklar ve Çözümler

Proje geliştirme sürecinde aşağıdaki teknik zorluklarla karşılaşılmış ve her biri için uygun çözümler geliştirilmiştir:

#### 7.1.1 Engel Genişletme ve Dar Geçitlerde Geçiş Problemleri

Güvenli navigasyon sağlamak amacıyla, algılanan engeller haritaya aktarılırken belirli bir oranla genişletilerek (inflation) işaretlenmektedir. Bu yaklaşım robotun engellere güvenli mesafede kalmasını sağlarken, beklenmeyen bir soruna yol açmıştır: Birbirine yakın konumlandırılmış ancak arasında robotun fiziksel olarak geçebileceği mesafe bulunan engellerde, genişletme işlemi bu boşluğu kapatmakta ve A* algoritması geçişi imkansız görmektedir.

Ayrıca, robotlar dar geçitlerden geçerken LIDAR'ın her iki taraftan engel algılaması nedeniyle sürekli olarak alternatif rotalar hesaplanmış ve bu durum rota osilasyonuna neden olmuştur. Robot, bir noktada takılı kalarak ileri-geri hareket etmeye başlamıştır.

**Uygulanan Çözümler:**
- Engel genişletme oranı, robotun fiziksel boyutlarına göre optimize edilmiştir. Çok büyük genişletme dar geçitleri kapatırken, çok küçük genişletme çarpışma riskini artırmaktadır.
- Yeniden planlama mekanizmasına bir gecikme eşiği eklenmiştir. Mevcut yolda engel tespit edildiğinde, yeniden planlama ancak engelin belirli bir süre boyunca (örneğin 3 ardışık okumada) algılanması durumunda tetiklenmektedir.
- Bu yaklaşımlar, geçici gürültülerden kaynaklanan gereksiz yeniden planlamaları önlemiş ve dar geçitlerde daha kararlı navigasyon sağlamıştır.

#### 7.1.2 Bloke Hedef Noktaları

Test sırasında bazı hedef noktalarının engeller tarafından tamamen çevrildiği ve robotun bu noktalara ulaşamadığı durumlarla karşılaşılmıştır. Bu durum, A* algoritmasının yol bulamamasına ve robotun beklemede kalmasına neden olmuştur.

**Uygulanan Çözüm:** `find_nearest_reachable_point()` fonksiyonu eklenerek, hedefin bloke olması durumunda en yakın ulaşılabilir nokta hesaplanmakta ve robot bu noktaya yönlendirilmektedir. Kullanıcı arayüzünde bu durum "Hedef bloke, en yakın noktaya gidiliyor" şeklinde bildirilmektedir.

#### 7.1.3 Dinamik Engellerin Haritadan Silinmesi

Dinamik engeller (hareketli nesneler veya geçici olarak konulan engeller) haritaya eklendikten sonra, engelin kaldırılması durumunda haritadan silinmesi konusunda zorluklar yaşanmıştır. LIDAR sensörü, engelin artık orada olmadığını tespit etse bile, daha önce işaretlenen hücreler engelli olarak kalmaya devam etmiştir. Bu durum, robotun aslında serbest olan alanları engelli olarak değerlendirmesine ve gereksiz yere uzun rotalar izlemesine neden olmuştur.

**Uygulanan Çözüm:** `check_and_remove_obstacles_in_range()` fonksiyonu geliştirilmiştir. Bu fonksiyon, LIDAR tarama alanı içinde kalan ve sensör tarafından artık algılanmayan engel hücrelerini düzenli olarak kontrol etmekte ve bu hücreleri serbest olarak yeniden işaretlemektedir. Böylece dinamik ortam değişikliklerine uyum sağlanmıştır.

#### 7.1.4 Çoklu Robot Koordinasyonu

Birden fazla robotun aynı anda hareket ettiği senaryolarda, robotların birbirlerini engel olarak algılayıp sürekli yeniden planlama yapması performans sorunlarına yol açmıştır.

**Uygulanan Çözüm:** Diğer robotların konumları dinamik engel olarak değil, öngörülebilir hareketli nesneler olarak ele alınmıştır. Robotlar arası minimum güvenlik mesafesi tanımlanmış ve yakınlaşma durumunda öncelik kuralları uygulanmıştır.

### 7.2 Sistemin Kısıtlamaları

Geliştirilen sistemin mevcut kısıtlamaları şunlardır:

**Hareket Kısıtlamaları:**
- Sistem sadece 2D düzlemde çalışmakta olup, eğimli araziler, yokuşlar veya merdiven gibi üç boyutlu yapılar desteklenmemektedir.
- Robotlar yerinde dönüş (differential drive) mekanizması ile hareket etmekte olup, holonomik hareket kabiliyetine sahip değildir.

**Mimari Kısıtlamaları:**
- Merkezi görev atama mimarisi, çok sayıda robot (yaklaşık 10+ robot) durumunda iletişim yükünü artırabilir.
- Tek bir kontrol noktası (single point of failure) riski bulunmaktadır; merkezi sistem arızalanırsa tüm robotlar etkilenir.

**Simülasyon Kısıtlamaları:**
- CoppeliaSim ortamı, gerçek dünyadaki tekerlek kayması, zemin sürtünmesi varyasyonları gibi fiziksel etkileri tam olarak modelleyememektedir.
- Simülasyondaki sensör verileri, gerçek LIDAR sensörlerinin gürültü ve hata karakteristiklerini tam olarak yansıtmamaktadır.

**Algoritma Kısıtlamaları:**
- Greedy görev atama yaklaşımı, global optimum yerine yerel optimum çözümler üretebilir.
- A* algoritması, büyük haritalar için hesaplama süresini artırabilir; bu nedenle grid çözünürlüğü 50x50 ile sınırlandırılmıştır.

### 7.3 Maliyet ve Enerji Değerlendirmesi

Bu proje, CoppeliaSim simülasyon ortamında gerçekleştirilmiş olup fiziksel donanım bileşeni içermemektedir. Ancak, sistemin gerçek dünya uygulamasına geçirilmesi durumunda aşağıdaki maliyet ve enerji analizleri referans olarak sunulmaktadır.

#### 7.3.1 Tahmini Donanım Maliyet Analizi

Gerçek dünya uygulaması için Pioneer P3DX veya eşdeğer bir mobil robot platformu kullanılması durumunda tahmini maliyetler:

[WORD'E EKLENECEK: Tablo 7.1: Tahmini Donanım Maliyetleri]

| Bileşen | Tahmini Maliyet |
|---------|-----------------|
| Mobil Robot Platformu (Pioneer P3DX veya eşdeğeri) | ~175.000 - 280.000 ₺ |
| 2D LIDAR Sensörü (RPLidar A1/A2) | ~3.500 - 14.000 ₺ |
| Gömülü Bilgisayar (Raspberry Pi / Jetson Nano) | ~3.000 - 70.000 ₺ |
| Batarya ve Güç Yönetimi | ~3.500 - 17.000 ₺ |
| Kablosuz İletişim Modülü (WiFi/ZigBee) | ~700 - 4.750 ₺ |
| **Toplam (Robot Başına)** | **~185.700 - 385.750 ₺** |

**Not:** Fiyatlar 2025 yılı piyasa koşullarına göre tahmini değerlerdir ve tedarikçiye, bölgeye ve sipariş miktarına göre değişiklik gösterebilir.

#### 7.3.2 Tahmini Enerji Analizi

Pioneer P3DX benzeri bir mobil robot platformu için tahmini enerji tüketim değerleri:

[WORD'E EKLENECEK: Tablo 7.2: Tahmini Enerji Tüketimi]

| Çalışma Modu | Güç Tüketimi | Açıklama |
|--------------|--------------|----------|
| Minimum (Bekleme) | ~5 - 10 W | Motorlar kapalı, sadece sensörler ve kontrol kartı aktif |
| Uyku (Sleep) | ~2 - 5 W | Düşük güç modu, periyodik uyandırma |
| Aktif (Normal Hareket) | ~20 - 40 W | Normal hızda hareket, LIDAR taraması aktif |
| Maksimum (Tam Yük) | ~50 - 80 W | Maksimum hızda hareket, tüm sensörler aktif |

**Batarya Ömrü Tahmini:**
- 12V 7Ah batarya (84 Wh) ile aktif modda: ~2 - 4 saat sürekli çalışma
- Enerji tasarrufu modu ile: ~4 - 6 saat çalışma

**Not:** Bu değerler, gerçek Pioneer P3DX robot spesifikasyonları ve benzer mobil robot platformlarından elde edilen referans verilere dayanmaktadır. Gerçek uygulama aşamasında detaylı enerji profili çıkarılacaktır.

---

## 8. Sonuç ve Gelecek Çalışmalar

### 8.1 Sonuç

Bu projede, CoppeliaSim simülasyon ortamında çalışan Python tabanlı bir çoklu robot görev atama sistemi tasarlanmış ve gerçeklenmiştir. Projenin temel hedefleri olan otonom navigasyon, dinamik engelden kaçınma ve merkezi görev atama başarıyla sağlanmıştır.

Yapılan testler sonucunda, geliştirilen sistemin belirlenen hedefleri büyük ölçüde karşıladığı görülmüştür:

- **Otonom navigasyon:** Robotlar A* algoritması ile en kısa yolu bularak hedeflerine başarıyla ulaşmıştır.
- **Dinamik engelden kaçınma:** LIDAR verileri ile yol üzerindeki engeller tespit edilerek yeniden planlama yapılabilmektedir.
- **Merkezi görev atama:** Greedy yaklaşımı ile görevler uygun robotlara verimli şekilde dağıtılmaktadır.
- **Gerçek zamanlı görselleştirme:** PyQt5 tabanlı GUI ile robot konumları ve görev durumları anlık olarak izlenebilmektedir.

### 8.2 Gelecek Çalışmalar

Mevcut sistem birden fazla robotu koordine edebilmektedir; ancak daha fazla sayıda (10+ robot) robotu koordine etmek için sistem üzerinde iyileştirmeler yapılması gerekmektedir.

Gelecekte yapılması planlanan çalışmalar şunlardır:

- **Dağıtık Mimari:** Merkezi yapı yerine robotlar arası iletişim protokolleri (Auction Protocol, Contract Net) kullanılarak ölçeklenebilirlik artırılacaktır.
- **Gelişmiş Görev Atama Algoritmaları:** Mevcut Greedy yaklaşımının yanı sıra Macar Algoritması, CBBA ve metasezgisel yöntemler sisteme entegre edilip karşılaştırmalı testler yapılacaktır.
- **Heterojen Robot Desteği:** Farklı robot türlerinin eklenmesiyle, farklı yeteneklere sahip robotların çeşitli görevleri yerine getirebileceği heterojen bir sistem oluşturulacaktır.
- **Çok Görevli Robot Desteği (ST → MT):** Mevcut sistemde robotlar tek seferde yalnızca bir görevi (Single-Task) yerine getirebilmektedir. Gelecek çalışmalarda robotların birden fazla görevi eşzamanlı olarak yürütebileceği (Multi-Task) bir yapıya geçiş sağlanacaktır.
- **Zaman Planlamalı Görev Atama (IA → TA):** Anlık görev ataması (Instantaneous Assignment) yerine, görevlerin gelecekteki zaman dilimlerine planlanarak atandığı zaman genişletilmiş görev atama (Time-extended Assignment) yaklaşımına geçilecektir.
- **ROS Entegrasyonu:** Sistemin gerçek robotlarda test edilmesi için ROS entegrasyonu sağlanacaktır.
- **Gelişmiş Sensör Füzyonu:** LIDAR'ın yanı sıra kamera ve ultrasonik sensör verileriyle daha güvenilir çevre algılama sağlanacaktır.

---

## KAYNAKLAR

| No | Kaynak |
|----|--------|
| [1] | ATHIRA, K.A., UDAYAN, J.D., SUBRAMANIAM, U., A Systematic Literature Review on Multi-Robot Task Allocation. ACM Computing Surveys, 2024. https://doi.org/10.1145/3700591 |
| [2] | DIAS, M.B., ZLOT, R., KALRA, N., STENTZ, A., Market-based multirobot coordination: A survey and analysis. Proceedings of the IEEE 94(7):1257−1270, 2006. |
| [3] | CoppeliaSim User Manual. Coppelia Robotics. Erişim adresi: https://www.coppeliarobotics.com/helpFiles/, Erişim tarihi: 17.11.2025. |
| [4] | GERKEY, B.P., MATARIĆ, M.J., A formal analysis and taxonomy of task allocation in multi-robot systems. The International Journal of Robotics Research 23(9):939−954, 2004. |
| [5] | HART, P.E., NILSSON, N.J., RAPHAEL, B., A Formal Basis for the Heuristic Determination of Minimum Cost Paths. IEEE Transactions on Systems Science and Cybernetics 4(2):100−107, 1968. |
| [6] | KHATIB, O., Real-time obstacle avoidance for manipulators and mobile robots. The International Journal of Robotics Research 5(1):90−98, 1986. |
| [7] | KOENIG, S., LIKHACHEV, M., D* Lite. Proceedings of the AAAI Conference on Artificial Intelligence, 476−483, 2002. |
| [8] | LAVALLE, S.M., Rapidly-exploring random trees: A new tool for path planning. Technical Report TR 98-11, Computer Science Department, Iowa State University, 1998. |
| [9] | ROHMER, E., SINGH, S.P.N., FREESE, M., V-REP: A versatile and scalable robot simulation framework. IEEE/RSJ International Conference on Intelligent Robots and Systems, 1321−1326, 2013. |
| [10] | SIWEK, J., ŻYWICA, P., SIWEK, P., WÓJCIK, A., WOCH, W., PIERZYŃSKI, K., DYCZKOWSKI, K., Implementation of an Artificially Empathetic Robot Swarm. Sensors 24(1):242, 2024. https://doi.org/10.3390/s24010242 |
| [11] | THRUN, S., BURGARD, W., FOX, D., Probabilistic Robotics. MIT Press, 2005. |
| [12] | ZAFAR, M.N., MOHANTA, J.C., Methodology for Path Planning and Optimization of Mobile Robots: A Review. Procedia Computer Science 133:141−152, 2018. |
