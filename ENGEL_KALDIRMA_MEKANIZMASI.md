# Engel Kaldırma Mekanizması - Detaylı Analiz

## Genel Bakış

Sistem, dinamik engel yönetimi için LIDAR sensör verilerini kullanarak haritayı sürekli günceller. Mekanizma iki ana işlemden oluşur:
1. **Engel Ekleme**: LIDAR ile tespit edilen yeni engeller haritaya eklenir
2. **Engel Kaldırma**: LIDAR'ın görüş açısı içinde olup da tespit edilmeyen engeller kaldırılır

## Detaylı İşleyiş

### 1. `update_map_with_lidar()` Fonksiyonu (robot.py)

Bu fonksiyon her simülasyon adımında çağrılır ve şu sırayla işlem yapar:

```
1. LIDAR taraması yap → obstacles listesi
2. ÖNCE: Mevcut engelleri kontrol et ve kaldır
   └─ check_and_remove_obstacles_in_range() çağrılır
3. SONRA: Yeni engelleri ekle
   └─ Her obstacle için add_dynamic_obstacle() çağrılır
```

**Önemli Not**: İşlem sırası kritiktir! Önce kaldırma, sonra ekleme yapılır.

### 2. `check_and_remove_obstacles_in_range()` Fonksiyonu (planner.py)

Bu fonksiyon, LIDAR menzilindeki engelleri kontrol eder ve tespit edilmeyenleri kaldırır.

#### Adım Adım İşleyiş:

1. **Menzil Hesaplama**:
   ```python
   cells_in_range = int(max_range / self.resolution) + 1
   ```
   - `max_range`: LIDAR maksimum menzili (varsayılan: 2.0 metre)
   - `resolution`: Grid çözünürlüğü (varsayılan: 0.2 metre)
   - Sonuç: ~10-11 hücre yarıçapında bir alan

2. **Her Grid Hücresini Kontrol Et**:
   - Robot merkezinden `cells_in_range` yarıçapındaki tüm hücreler taranır
   - Her hücre için 4 kontrol yapılır:

   **a) Grid Sınırları Kontrolü**:
   ```python
   if not (0 <= grid_x < self.grid_size_x and 0 <= grid_y < self.grid_size_y):
       continue
   ```

   **b) Engel Var mı Kontrolü**:
   ```python
   if not self.obstacle_map[(grid_x, grid_y)]:
       continue  # Engel yoksa atla
   ```

   **c) LIDAR Menzili İçinde mi?**:
   ```python
   distance_to_robot = sqrt((world_x - robot_x)² + (world_y - robot_y)²)
   if distance_to_robot > max_range:
       continue  # Menzil dışında
   ```

   **d) LIDAR Görüş Açısı İçinde mi?**:
   ```python
   angle_to_cell = atan2(world_y - robot_y, world_x - robot_x)
   angle_diff = angle_to_cell - robot_orientation
   # Normalize: -π ile π arasına getir
   if abs(angle_diff) > half_angle:
       continue  # Görüş açısı dışında
   ```

3. **LIDAR Noktası Kontrolü**:
   ```python
   has_nearby_lidar_point = False
   for lidar_x, lidar_y in lidar_2d_points:
       distance_to_lidar = sqrt((world_x - lidar_x)² + (world_y - lidar_y)²)
       if distance_to_lidar <= threshold:  # threshold = 0.3m (LIDAR_OBSTACLE_RADIUS)
           has_nearby_lidar_point = True
           break
   ```

4. **Engel Kaldırma Kararı**:
   ```python
   if not has_nearby_lidar_point:
       self.remove_obstacle(grid_x, grid_y, source="LIDAR_cleanup")
   ```

### 3. `remove_obstacle()` Fonksiyonu (planner.py)

Engel kaldırma işlemi şu adımları içerir:

1. **Engel Durumunu Güncelle**:
   ```python
   self.obstacle_map[(grid_x, grid_y)] = False
   ```
   - Hücre artık engel değil, geçiş yapılabilir

2. **Görselleştirme İçin Kaydet**:
   ```python
   self.removed_cells.add((grid_x, grid_y))
   ```
   - Mor renkte gösterilmek için `removed_cells` set'ine eklenir

3. **Debug İstatistiklerini Güncelle**:
   - `obstacles_removed` sayacı artırılır
   - `last_removed` bilgisi güncellenir
   - `history` listesine eklenir

### 4. `mark_obstacle()` Fonksiyonu (planner.py)

Engel ekleme işlemi:

1. **Engel Olarak İşaretle**:
   ```python
   self.obstacle_map[(grid_x, grid_y)] = True
   ```

2. **Kaldırılanlar Listesinden Çıkar**:
   ```python
   self.removed_cells.discard((grid_x, grid_y))
   ```
   - Eğer bu hücre daha önce kaldırılmışsa, mor renkten çıkarılır

## Sorun Analizi

### Mevcut Sorun: Mor Hücreler Hala Engel Görünüyor

**Neden Oluyor?**

1. **Görselleştirme Sorunu**:
   - `removed_cells` set'i sadece görselleştirme için kullanılıyor
   - Ancak `obstacle_map`'te hücre `False` olarak işaretlenmiş
   - GUI'de çizim sırası yanlış olabilir

2. **Çizim Önceliği Sorunu** (map_visualizer.py):
   ```python
   # Mevcut öncelik sırası:
   if grid_coord == self.start_grid:          # Robot (kırmızı)
   elif grid_coord == self.alt_goal_grid:     # Alternatif hedef (turuncu)
   elif grid_coord == self.goal_grid:         # Hedef (yeşil)
   elif grid_coord in self.path_grids:        # Yol (mavi)
   elif grid_coord in self.removed_cells:      # Kaldırılan (mor) ← BURADA
   elif self.obstacle_map.get(grid_coord):    # Engel (siyah)
   ```
   
   **Sorun**: Eğer bir hücre hem `removed_cells` içinde hem de `obstacle_map`'te `True` ise, mor renkte gösterilir ama aslında hala engel!

3. **Mantık Hatası**:
   - `remove_obstacle()` çağrıldığında `obstacle_map[(x,y)] = False` yapılıyor
   - Ancak sonraki iterasyonda aynı hücre tekrar engel olarak eklenebilir
   - Bu durumda `removed_cells`'den çıkarılması gerekiyor (zaten yapılıyor)
   - AMA eğer hücre hala `removed_cells` içindeyse ve `obstacle_map`'te `True` ise, bu tutarsızlık!

### Olası Senaryolar

**Senaryo 1: Engel Tekrar Eklendi Ama `removed_cells`'den Çıkarılmadı**
- LIDAR bir engel tespit eder → `mark_obstacle()` çağrılır
- `removed_cells.discard()` çağrılır (doğru)
- Ancak eğer `discard()` çalışmazsa veya başka bir yerde engel eklenirse, tutarsızlık oluşur

**Senaryo 2: Engel Kaldırıldı Ama Sonra Başka Bir Kaynaktan Tekrar Eklendi**
- Statik engel taraması veya başka bir kaynak engel ekler
- `removed_cells` kontrolü yapılmaz
- Sonuç: Hücre hem `removed_cells` içinde hem de `obstacle_map`'te `True`

**Senaryo 3: Çizim Sırası Hatası**
- GUI çiziminde öncelik sırası yanlış
- `removed_cells` kontrolü `obstacle_map` kontrolünden önce yapılıyor
- Eğer hücre her ikisinde de varsa, mor renkte gösterilir

## Parametreler ve Eşikler

### Kritik Parametreler:

1. **`threshold` (LIDAR_OBSTACLE_RADIUS = 0.3m)**:
   - LIDAR noktası ile grid hücresi arasındaki maksimum mesafe
   - Bu değer çok küçükse: Engeller sık sık kaldırılır (yanlış pozitif)
   - Bu değer çok büyükse: Gerçek engeller kaldırılmaz (yanlış negatif)

2. **`max_range` (LIDAR_MAX_RANGE = 2.0m)**:
   - LIDAR'ın maksimum algılama menzili
   - Bu menzil dışındaki engeller kontrol edilmez

3. **`lidar_horizontal_angle` (LIDAR_HORIZONTAL_ANGLE = 180°)**:
   - LIDAR'ın görüş açısı
   - Sadece bu açı içindeki engeller kontrol edilir

4. **`resolution` (GRID_RESOLUTION = 0.2m)**:
   - Grid hücre boyutu
   - Daha küçük = daha hassas ama daha yavaş

## Önerilen Çözümler

### Çözüm 1: Tutarlılık Kontrolü Ekle

`print_map()` veya `update_map()` fonksiyonunda:
```python
# removed_cells içindeki hücrelerin obstacle_map'te False olduğundan emin ol
for cell in list(self.removed_cells):
    if self.obstacle_map.get(cell, False):
        # Tutarsızlık! removed_cells'den çıkar
        self.removed_cells.discard(cell)
```

### Çözüm 2: Çizim Önceliğini Düzelt

GUI çiziminde:
```python
# Önce obstacle_map kontrolü, sonra removed_cells
if self.obstacle_map.get(grid_coord, False):
    # Engel var → siyah
elif grid_coord in self.removed_cells:
    # Engel yok ama kaldırılmış → mor
```

### Çözüm 3: `mark_obstacle()` Güçlendir

Engel eklerken mutlaka `removed_cells`'den çıkar:
```python
def mark_obstacle(...):
    # ... engel ekleme kodu ...
    # Mutlaka removed_cells'den çıkar
    self.removed_cells.discard((grid_x, grid_y))
```

### Çözüm 4: `remove_obstacle()` Güvenli Hale Getir

Kaldırma işleminde ek kontrol:
```python
def remove_obstacle(...):
    if self.obstacle_map[(grid_x, grid_y)]:  # Sadece gerçekten engel varsa
        self.obstacle_map[(grid_x, grid_y)] = False
        self.removed_cells.add((grid_x, grid_y))
    # Eğer zaten False ise, removed_cells'e ekleme (çift ekleme önleme)
```

## Sonuç

Mevcut sorun, `removed_cells` set'inin `obstacle_map` ile senkronize olmamasından kaynaklanıyor. 

## Uygulanan Çözümler

### ✅ Çözüm 1: `mark_obstacle()` Fonksiyonuna `removed_cells.discard()` Eklendi

Engel eklenirken, eğer hücre daha önce kaldırılmışsa (`removed_cells` içindeyse), artık `removed_cells` set'inden çıkarılıyor:

```python
# mark_obstacle() içinde:
self.obstacle_map[(grid_x, grid_y)] = True
self.removed_cells.discard((grid_x, grid_y))  # ← EKLENDİ
```

### ✅ Çözüm 2: Çizim Önceliği Düzeltildi

GUI çiziminde öncelik sırası değiştirildi. Artık önce `obstacle_map` kontrolü yapılıyor, sonra `removed_cells`:

```python
# ÖNCE: Engel var mı kontrol et (siyah)
elif self.obstacle_map.get(grid_coord, False):
    # Engel var - siyah renk
    painter.setBrush(QBrush(self.color_obstacle))

# SONRA: Kaldırılan engel var mı kontrol et (mor)
elif grid_coord in self.removed_cells:
    # Kaldırılan engel - mor renk (sadece obstacle_map'te False ise)
    painter.setBrush(QBrush(self.color_removed))
```

Bu sayede eğer bir hücre hem `removed_cells` içinde hem de `obstacle_map`'te `True` ise, **siyah** (engel) olarak gösterilir, mor değil.

### ✅ Çözüm 3: Tutarlılık Kontrolü Eklendi

`print_map()` fonksiyonunda, her harita güncellemesinde tutarlılık kontrolü yapılıyor:

```python
# Tutarlılık kontrolü: removed_cells içindeki hücrelerin obstacle_map'te False olduğundan emin ol
inconsistent_cells = []
for cell in self.removed_cells:
    if self.obstacle_map.get(cell, False):
        inconsistent_cells.append(cell)

# Tutarsız hücreleri removed_cells'den çıkar
if len(inconsistent_cells) > 0:
    for cell in inconsistent_cells:
        self.removed_cells.discard(cell)
    print(f"⚠ Tutarlılık düzeltmesi: {len(inconsistent_cells)} hücre removed_cells'den çıkarıldı")
```

Bu kontrol sayesinde:
- Eğer bir hücre hem `removed_cells` içinde hem de `obstacle_map`'te `True` ise
- Otomatik olarak `removed_cells`'den çıkarılıyor
- Terminalde uyarı mesajı gösteriliyor

## Beklenen Sonuç

Artık:
1. ✅ Mor hücreler sadece gerçekten kaldırılmış engelleri gösterir
2. ✅ Eğer bir engel tekrar eklenirse, mor renkten çıkar ve siyah (engel) olur
3. ✅ Tutarsızlıklar otomatik olarak düzeltilir
4. ✅ Çizim önceliği doğru: Önce engel kontrolü, sonra kaldırılan kontrolü

