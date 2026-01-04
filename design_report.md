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
| DC | Direct Current (Doğru Akım) |
| FOV | Field of View (Görüş Açısı) |
| FPS | Frames Per Second (Saniyedeki Kare Sayısı) |
| f(n) | A* algoritmasında toplam maliyet fonksiyonu |
| g(n) | Başlangıçtan mevcut düğüme olan gerçek maliyet |
| GUI | Graphical User Interface (Grafiksel Kullanıcı Arayüzü) |
| h(n) | Heuristic fonksiyon (Tahmini maliyet) |
| IA | Instantaneous Assignment (Anlık Atama) |
| IDE | Integrated Development Environment (Tümleşik Geliştirme Ortamı) |
| LIDAR | Light Detection and Ranging (Lazer Tabanlı Mesafe Ölçüm Sensörü) |
| MR | Multi-Robot (Çok Robotlu Görevler) |
| MRS | Multi-Robot Systems (Çoklu Robot Sistemleri) |
| MRTA | Multi-Robot Task Allocation (Çoklu Robot Görev Atama) |
| MT | Multi-Task (Çok Görevli Robotlar) |
| NP-Hard | Non-deterministic Polynomial-time Hard (Karmaşıklık Sınıfı) |
| ODE | Open Dynamics Engine (Açık Dinamik Motoru) |
| P3DX | Pioneer 3-DX (Robot Modeli) |
| R | Robot Kümesi |
| ROS | Robot Operating System (Robot İşletim Sistemi) |
| SLAM | Simultaneous Localization and Mapping (Eşzamanlı Konumlama ve Haritalama) |
| SR | Single-Robot (Tek Robotlu Görevler) |
| ST | Single-Task (Tek Görevli Robotlar) |
| T | Görev Kümesi |
| TA | Time-extended Assignment (Zaman Planlamalı Atama) |
| ZMQ | ZeroMQ (Dağıtık Mesajlaşma Kütüphanesi) |

---

## Özet

**Anahtar Kelimeler:** Çoklu Robot Sistemleri (MRS), Görev Atama (MRTA), A* Algoritması, Yol Planlama, CoppeliaSim, Otonom Navigasyon, LIDAR, GUI

Çoklu Robot Sistemleri (MRS), birden fazla robotun ortak bir hedefe ulaşmak amacıyla koordineli bir şekilde çalıştığı, modern otomasyonun temel bileşenlerinden birini oluşturmaktadır. Bu sistemler sayesinde tek bir robotun yeteneklerini aşan karmaşık görevler, paralel çalışma ve işbirliği ile daha kısa sürede ve daha yüksek güvenilirlikle tamamlanabilmektedir. Özellikle akıllı depo yönetimi, lojistik, arama-kurtarma ve gözetim gibi alanlarda çoklu robot sistemlerine olan talep her geçen gün artmaktadır. Bu robotların çevresini algılayabilmesi, dinamik engellere karşı tepki verebilmesi ve görevlerini otonom olarak yerine getirebilmesi, sistemin başarısı için kritik öneme sahiptir.

Otonom navigasyon ve görev atama problemleri, robotik alanında NP-Hard sınıfında yer alan zorlu optimizasyon problemleri olarak kabul edilmektedir. Robotların bilinmeyen veya sürekli değişen ortamlarda güvenli bir şekilde hareket edebilmesi, sensör verileri doğrultusunda anlık kararlar alabilmesi ve sınırlı kaynakların verimli kullanılması gerekmektedir. Bu bağlamda yol planlama algoritmaları ve merkezi/dağıtık görev atama stratejileri, sistemin performansını doğrudan etkileyen temel bileşenler olarak öne çıkmaktadır.

Bu tasarım çalışmasının amacı, simülasyon ortamında MRS için otonom görev atama ve yol planlama yeteneklerine sahip bir yazılım mimarisi geliştirmektir. Çalışma kapsamında, dinamik engellerle dolu bir ortamda birden fazla mobil robotun merkezi bir yönetim sistemi tarafından koordine edilmesi ve verilen görevlerin en verimli şekilde yerine getirilmesi hedeflenmiştir.

Projede CoppeliaSim simülasyon platformu kullanılarak Pioneer P3DX robot modelleri ile gerçekçi bir test ortamı oluşturulmuştur. Görev atama için merkezi bir Task Manager mimarisi benimsenmiş olup, robotlara görev ataması "En Yakın Robot" (Greedy) yaklaşımı ile gerçekleştirilmektedir. Yol planlama algoritması olarak A* tercih edilmiş ve robotlar üzerindeki 2D LIDAR (Light Detection and Ranging) sensörleri ile dinamik engel algılama sağlanmıştır. Robotların yol üzerinde yeni engeller tespit etmesi durumunda anlık yeniden planlama (re-planning) mekanizması devreye girmektedir.

Geliştirilen sistem Python programlama dili ile kodlanmış ve PyQt5 kütüphanesi kullanılarak gerçek zamanlı görselleştirme arayüzü (GUI - Graphical User Interface) oluşturulmuştur. Bu tasarım çalışması ile otonom robot sistemlerinin simülasyon ortamında başarıyla test edilebileceği ortaya konmuş olup, yapılan testler sonucunda robotların statik ortamlarda %100 başarı oranıyla hedefe ulaştığı, dinamik engellere karşı güvenli mesafeyi koruyarak çarpışmasız navigasyon gerçekleştirdiği ve A* algoritmasının 50x50 grid boyutunda 50ms altında yol bulabildiği gözlemlenmiştir. Ayrıca, gerçek dünya uygulamalarına geçişte ROS entegrasyonu ve dağıtık mimari kullanımı değerlendirilmektedir.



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

### 1.5 Raporun Organizasyonu
Bu rapor, projenin teorik altyapısından pratik uygulama detaylarına kadar tüm süreçlerini kapsar. Bölüm 2'de çoklu robot sistemleri ve kullanılan algoritmalarla ilgili literatür taraması sunulmuştur. Bölüm 3'te sistem gereksinimleri analiz edilmiş, Bölüm 4'te ise sistemin mimari tasarımı detaylandırılmıştır. Bölüm 5 ve 6, sırasıyla simülasyon ortamını ve yazılım uygulama detaylarını içerir. Son bölümlerde ise test sonuçları, tartışma ve gelecek çalışmalar yer almaktadır.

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

**[WORD'E EKLENECEK: Şekil 2 - MRTA Taksonomisi Diyagramı]**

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

**[WORD'E EKLENECEK: Şekil 4 - MRTA Ölçütleri Diyagramı]**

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
CoppeliaSim (eski adıyla V-REP), robotik araştırmalarda yaygın olarak kullanılan bir simülasyon platformudur. Bullet, Newton ve ODE gibi farklı fizik motorlarını desteklemesi, zengin sensör ve aktüatör kütüphanesi, ve ZMQ tabanlı Remote API ile dış uygulamalarla entegrasyonu sayesinde tercih edilmektedir [9].

#### 2.8.2 Alternatif Simülasyon Ortamları
Gazebo (ROS ile entegre), Webots ve MATLAB/Simulink robotik araştırmalarda kullanılan diğer popüler simülasyon platformlarıdır. Bu projede CoppeliaSim'in tercih edilmesinin başlıca nedenleri arasında kolay kurulum, çapraz platform desteği ve Python ile güçlü entegrasyonu yer almaktadır.

### 2.9 Engelden Kaçınma Stratejileri

#### 2.9.1 Reaktif Yaklaşımlar
Potansiyel Alan (Potential Field) yöntemi, engellerin itici, hedefin ise çekici bir kuvvet oluşturduğu varsayımına dayanır [6]. Bug algoritmaları ise engel sınırlarını takip ederek hedefe ulaşmayı hedefler.

#### 2.9.2 Planlama Tabanlı Yaklaşımlar
Bu projede benimsenen yaklaşım, A* ile global planlama yapılması ve LIDAR ile tespit edilen yeni engeller doğrultusunda yeniden planlama (re-planning) mekanizmasının devreye girmesidir. Bu hibrit yaklaşım, hem hesaplama verimliliği hem de engelden kaçınma güvenilirliği açısından dengeli bir çözüm sunmaktadır.

---

## 3. Sistem Gereksinimleri Analizi

Bu bölümde, çoklu robot görev atama sisteminin başarılı bir şekilde gerçeklenmesi için belirlenen fonksiyonel ve fonksiyonel olmayan gereksinimler detaylı olarak sunulmaktadır.

### 3.1 Fonksiyonel Gereksinimler

Sistemin sağlaması gereken temel işlevler aşağıdaki tabloda özetlenmiştir:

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

**[WORD'E EKLENECEK: Şekil 1 - Sistem Blok Şeması]**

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

**[WORD'E EKLENECEK: Şekil X - UML Kullanım Senaryosu (Use Case) Diyagramı]**

**[WORD'E EKLENECEK: Şekil 3 - UML Sınıf Diyagramı]**

*Şekil 3'te TaskManager, Robot, AStarPlanner ve Task sınıfları arasındaki ilişkiler (aggregation, composition, dependency) gösterilmektedir.*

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

## 5. Simülasyon Ortamı

### 5.1 Simülasyon Platformu: CoppeliaSim
Projede simülasyon ortamı olarak **CoppeliaSim** (eski adıyla V-REP) kullanılmıştır. CoppeliaSim, yüksek doğruluklu fizik motorları (Bullet, Newton, ODE - Open Dynamics Engine) ve zengin sensör kütüphanesi ile robotik araştırmalarında "de facto" standartlardan biridir. Projede robotların fiziksel davranışlarını (sürtünme, çarpışma, kütle) simüle etmek için **Bullet 2.78** fizik motoru tercih edilmiştir. İletişim, **ZMQ (ZeroMQ)** tabanlı Remote API ile sağlanmıştır; bu sayede Python kodu ile simülasyon arasında senkron ve hızlı veri akışı elde edilmiştir.

### 5.2 Robot Modeli: Pioneer P3DX
Kullanılan robot modeli **Pioneer P3DX**'tir. Bu robot diferansiyel sürüş (differential drive) mekanizmasına sahiptir; yani iki bağımsız tekerlek motorunun hız farklarıyla yönlendirme yapılır. Robotun modeline aşağıdaki bileşenler entegre edilmiştir:
-   **İki adet DC (Direct Current) Motor:** `leftMotor` ve `rightMotor` jointleri ile kontrol edilir.
-   **Gövde:** Robotun fiziksel sınırlarını belirleyen bounding box.
-   **LIDAR Bağlantı Noktası:** Sensörün monte edildiği üst plaka.

### 5.3 Sensör Konfigürasyonu
Robot üzerinde çevre algılama için 2D LIDAR sensörü simüle edilmiştir.
-   **Sensör Tipi:** Proximity Sensor (Scanning Mode).
-   **FOV (Field of View - Görüş Açısı):** 180 derece (ön tarafı tarar).
-   **Menzil:** 2.0 metre ile 5.0 metre arasında yapılandırılabilir (varsayılan: 2m).
-   **Çalışma Prensibi:** `Robot.read_lidar()` fonksiyonu, sensörü bir eklem (joint) üzerinde döndürerek belirli açılarda ışın gönderir (`sim.handleProximitySensor`). Geri dönen ışınların mesafesi hesaplanarak engel koordinatları (`x, y`) elde edilir.

### 5.4 Ortam (Harita) Tasarımı
Simülasyon ortamı, 15m x 15m boyutlarında düz bir zemin üzerine kurulmuştur. Ortamda şunlar bulunur:
-   **Duvarlar:** Sabit (statik) engeller.
-   **Kutular/Silindirler:** Robotların kaçınması gereken engeller.
-   **Diğer Robotlar:** Hareketli (dinamik) engeller.
Harita, yazılım tarafında 50x50 bir ızgara (grid) olarak temsil edilir. Her grid hücresi yaklaşık 30cm x 30cm fiziksel alana denk gelir.

---

## 6. Uygulama Detayları

### 6.1 Geliştirme Ortamı ve Araçlar
-   **Programlama Dili:** Python 3.x
-   **Simülasyon API:** `coppeliasim_zmqremoteapi_client`
-   **Görselleştirme:** PyQt5 (Python Qt bindings)
-   **IDE (Integrated Development Environment):** Visual Studio Code
-   **Sürüm Denetim Sistemi:** Git (GitHub üzerinde barındırılmaktadır)

### 6.2 Proje Dosya Yapısı
```
CoppeliaSim/
├── main.py              # Ana program dosyası
├── task_manager.py      # Görev yöneticisi modülü
├── robot.py             # Robot kontrol modülü
├── planner.py           # A* yol planlama modülü
├── task.py              # Görev veri yapısı
├── map_visualizer.py    # PyQt5 GUI modülü
├── constants.py         # Sabitler ve enum tanımları
└── utils.py             # Yardımcı fonksiyonlar
```

### 6.3 Yazılım Mimarisi ve Modül Açıklamaları

#### Ana Program (`main.py`)
Uygulamanın giriş noktasıdır.
-   CoppeliaSim ile ZMQ bağlantısını kurar.
-   Robot nesnelerini oluşturur ve Task Manager'a kaydeder.
-   GUI callback fonksiyonlarını (`on_start`, `on_stop`, `on_update`) tanımlar.
-   `on_update()` fonksiyonu simülasyon döngüsünde çağrılarak sistem durumunu günceller.

#### Görev Yöneticisi (`task_manager.py`)
Görev havuzunu ve robot atamalarını yönetir.
-   `create_xxx_task()` fonksiyonları ile görev nesneleri oluşturur.
-   `assign_tasks()` fonksiyonu müsait robotları belirleyerek görev ataması yapar.
-   `update()` fonksiyonu her döngüde görev durumlarını kontrol eder.

#### Robot Modülü (`robot.py`)
Her robotun simülasyon ortamıyla etkileşimini yönetir.
-   `read_lidar()`: LIDAR sensöründen mesafe verilerini okur.
-   `detect_obstacles_from_lidar()`: Ham sensör verilerini dünya koordinatlarına dönüştürür.
-   `move_to_waypoint()`: Orantısal kontrolcü (P-Controller) ile hedefe yönelir.
-   `execute_task()`: Görev tipine göre uygun navigasyon fonksiyonunu çağırır.

#### Yol Planlayıcı (`planner.py`)
A* algoritması ile yol hesaplama işlemlerini gerçekleştirir.
-   `world_to_grid()` / `grid_to_world()`: Koordinat dönüşümleri yapar.
-   `find_path()`: A* algoritmasını çalıştırarak en kısa yolu hesaplar.
-   `mark_obstacle()` / `remove_obstacle()`: Engel haritasını günceller.
-   `check_and_remove_obstacles_in_range()`: LIDAR menzilinde görülmeyen engelleri temizler.

#### Görev Modülü (`task.py`)
Görev veri yapısını ve durum yönetimini tanımlar.
-   `TaskType`: Görev tiplerini tanımlayan enum (GOTO, PATROL, DELIVER, RETURN).
-   `TaskStatus`: Görev durumlarını tanımlayan enum (PENDING, ASSIGNED, IN_PROGRESS, COMPLETED, FAILED).
-   Görev parametreleri: hedef koordinatları, waypoint listesi, öncelik değeri.

#### Görselleştirme Modülü (`map_visualizer.py`)
PyQt5 tabanlı kullanıcı arayüzünü sağlar.
-   `MapCanvas`: Grid haritasını, robotları ve yolları çizen widget.
-   Görev oluşturma, simülasyon kontrolü ve durum izleme fonksiyonları.
-   Simülasyon verileri ile gerçek zamanlı senkronizasyon.

#### Sabitler Modülü (`constants.py`)
Sistem genelinde kullanılan parametreleri merkezi olarak tanımlar.
-   Grid boyutları ve çözünürlük değerleri.
-   LIDAR menzili ve tarama parametreleri.
-   Robot hız limitleri ve güvenlik mesafesi.

---

## 7. Test ve Sonuçlar

Bu bölümde sistemin test edilmesi için uygulanan yöntemler, test senaryoları ve elde edilen sonuçlar sunulmaktadır.

### 7.1 Test Yaklaşımı

Sistem aşağıdan yukarıya (bottom-up) yaklaşımıyla test edilmiştir:

| Test Seviyesi | Kapsam | Açıklama |
|---------------|--------|----------|
| Birim Testi | Algoritmalar | A* yol bulma doğruluğu, koordinat dönüşümleri |
| Entegrasyon Testi | Modüller | Robot-CoppeliaSim iletişimi, sensör veri akışı |
| Sistem Testi | Tüm sistem | GUI üzerinden görev atama ve tamamlama |

### 7.2 Test Senaryoları ve Sonuçları

| Senaryo | Açıklama | Sonuç |
|---------|----------|-------|
| Noktadan noktaya navigasyon | Engelsiz ortamda hedefe ulaşma | Başarılı |
| Statik engelden kaçınma | Duvar algılama ve alternatif rota | Başarılı |
| Dinamik engel tespiti | Hareket halinde yeni engele tepki | Başarılı |
| Çoklu robot görev dağıtımı | En yakın robota görev atama | Başarılı |

### 7.3 Performans Ölçümleri

- **Yol Planlama Süresi:** A* algoritması 50x50 grid için ortalama 50ms altında yol hesaplamaktadır.
- **LIDAR Güncelleme:** Sensör taraması ve harita güncellemesi 0.1 saniye aralıklarla yapılmaktadır.
- **Hedef Hassasiyeti:** Robotlar hedeflerine 10-20cm toleransla ulaşmaktadır.
- **Çarpışma Oranı:** Test süresince çarpışma yaşanmamıştır.

---

## 8. Tartışma

### 8.1 Karşılaşılan Zorluklar

| Sorun | Açıklama | Uygulanan Çözüm |
|-------|----------|-----------------|
| Sensör gürültüsü | LIDAR verilerinde hatalı okumalar | Ardışık okumaların ortalaması alınarak filtreleme |
| Rota osilasyonu | Dar geçitlerde sürekli yol değiştirme | Histerezis uygulanarak kararsızlık önlendi |
| Bloke hedef | Hedefin engellerle çevrili olması | En yakın ulaşılabilir nokta hesaplanarak yönlendirme |

### 8.2 Sistemin Kısıtlamaları

- Sistem sadece 2D düzlemde çalışmakta olup eğimli arazileri desteklememektedir.
- Merkezi mimari, çok sayıda robot (100+) için iletişim darboğazı oluşturabilir.
- Simülasyon ortamı gerçek dünya koşullarını tam olarak yansıtmamaktadır.

---

## 9. Sonuç ve Gelecek Çalışmalar

### 9.1 Sonuç

Bu projede, CoppeliaSim simülasyon ortamında çalışan Python tabanlı bir çoklu robot görev atama sistemi tasarlanmış ve gerçeklenmiştir. Projenin temel hedefleri olan otonom navigasyon, dinamik engelden kaçınma ve merkezi görev atama başarıyla sağlanmıştır.

Geliştirilen sistem:
- A* algoritması ile optimum yol planlama gerçekleştirmektedir.
- LIDAR sensör verileriyle dinamik harita güncellemesi yapmaktadır.
- Greedy yaklaşımıyla verimli görev dağıtımı sağlamaktadır.
- PyQt5 tabanlı arayüz ile gerçek zamanlı izleme sunmaktadır.

### 9.2 Gelecek Çalışmalar

| Geliştirme Alanı | Açıklama |
|------------------|----------|
| ROS Entegrasyonu | Sistemin gerçek robotlarda (TurtleBot, P3DX) çalıştırılması |
| Dağıtık Mimari | Merkezi yapı yerine robotlar arası iletişim (Auction Protocol) |
| Enerji Yönetimi | Görev atamada batarya durumunun değerlendirilmesi |
| SLAM Entegrasyonu | Gelişmiş haritalama algoritmaları ile çözünürlük artırımı |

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
