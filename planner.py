"""
A* Yol Planlama Modülü
A* Path Planning Module
"""

import math
import heapq
from collections import defaultdict
from typing import List, Tuple, Optional

# Constants
try:
    from constants import OBSTACLE_REMOVAL_ANGLE
except ImportError:
    OBSTACLE_REMOVAL_ANGLE = 180  # Default value

# GUI görselleştirme
try:
    from map_visualizer import update_map_display
    GUI_AVAILABLE = True
except ImportError:
    GUI_AVAILABLE = False
    print("⚠ PyQt5 bulunamadı, harita görselleştirme devre dışı")


class AStarPlanner:
    """A* algoritması ile yol planlama"""
    
    def __init__(self, grid_size_x: int, grid_size_y: int, resolution: float, 
                 offset_x: float, offset_y: float):
        self.grid_size_x = grid_size_x
        self.grid_size_y = grid_size_y
        self.resolution = resolution
        self.offset_x = offset_x
        self.offset_y = offset_y
        self.obstacle_map = defaultdict(bool)
        
        # Kaldırılan hücreleri takip et (mor renkte göstermek için)
        # Sadece son eklenen mor noktalar görünsün - öncekiler görünmesin
        self.removed_cells = set()  # {(grid_x, grid_y), ...} - sadece son batch
        
        # Debug istatistikleri
        self.debug_stats = {
            'obstacles_added': 0,
            'obstacles_removed': 0,
            'last_added': None,
            'last_removed': None,
            'history': []  # Son işlemler geçmişi
        }
        
    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        """Dünya koordinatlarını grid koordinatlarına çevir"""
        grid_x = int((x - self.offset_x) / self.resolution)
        grid_y = int((y - self.offset_y) / self.resolution)
        return grid_x, grid_y
    
    def grid_to_world(self, grid_x: int, grid_y: int) -> Tuple[float, float]:
        """Grid koordinatlarını dünya koordinatlarına çevir"""
        x = grid_x * self.resolution + self.offset_x + self.resolution / 2
        y = grid_y * self.resolution + self.offset_y + self.resolution / 2
        return x, y
    
    def is_valid(self, grid_x: int, grid_y: int) -> bool:
        """Grid koordinatı geçerli mi kontrol et"""
        if grid_x < 0 or grid_x >= self.grid_size_x:
            return False
        if grid_y < 0 or grid_y >= self.grid_size_y:
            return False
        return not self.obstacle_map[(grid_x, grid_y)]
    
    def mark_obstacle(self, x: float, y: float, radius: float = 1, source: str = "unknown"):
        """Engel olarak işaretle (dünya koordinatlarında)"""
        grid_x, grid_y = self.world_to_grid(x, y)
        cells_marked = 0
        
        # Radius çok küçükse (sensör engelleri için) sadece merkez hücreyi işaretle
        if radius < self.resolution / 2:
            if 0 <= grid_x < self.grid_size_x and 0 <= grid_y < self.grid_size_y:
                if not self.obstacle_map[(grid_x, grid_y)]:  # Sadece yeni eklenenleri say
                    self.obstacle_map[(grid_x, grid_y)] = True
                    cells_marked = 1
        else:
            # Büyük engeller için radius kadar genişlet
            cells = int(radius / self.resolution) + 1
            for dx in range(-cells, cells + 1):
                for dy in range(-cells, cells + 1):
                    gx, gy = grid_x + dx, grid_y + dy
                    if 0 <= gx < self.grid_size_x and 0 <= gy < self.grid_size_y:
                        if not self.obstacle_map[(gx, gy)]:  # Sadece yeni eklenenleri say
                            self.obstacle_map[(gx, gy)] = True
                            cells_marked += 1
        
        # Debug bilgisi güncelle
        if cells_marked > 0:
            from datetime import datetime
            self.debug_stats['obstacles_added'] += cells_marked
            self.debug_stats['last_added'] = {
                'x': x, 'y': y,
                'grid_x': grid_x, 'grid_y': grid_y,
                'radius': radius,
                'cells_marked': cells_marked,
                'source': source,
                'time': datetime.now().strftime("%H:%M:%S.%f")[:-3]
            }
            self.debug_stats['history'].append({
                'action': 'add',
                'time': datetime.now().strftime("%H:%M:%S.%f")[:-3],
                'info': f"({x:.2f}, {y:.2f}) - {cells_marked} hücre - {source}"
            })
            # Geçmişi sınırla (son 20 işlem)
            if len(self.debug_stats['history']) > 20:
                self.debug_stats['history'].pop(0)
    
    def add_boundary_walls(self, thickness: int = 2):
        """Grid sınırlarına duvar ekle"""
        for x in range(self.grid_size_x):
            for t in range(thickness):
                self.obstacle_map[(x, t)] = True
                self.obstacle_map[(x, self.grid_size_y - 1 - t)] = True
        
        for y in range(self.grid_size_y):
            for t in range(thickness):
                self.obstacle_map[(t, y)] = True
                self.obstacle_map[(self.grid_size_x - 1 - t, y)] = True
    
    def add_dynamic_obstacle(self, x: float, y: float, radius: float = 0.3):
        """Dinamik olarak engel ekle (sensörlerden gelen veriler için)"""
        self.mark_obstacle(x, y, radius, source="LIDAR")
    
    def remove_obstacle(self, grid_x: int, grid_y: int, source: str = "unknown"):
        """Grid hücresindeki engeli kaldır"""
        if 0 <= grid_x < self.grid_size_x and 0 <= grid_y < self.grid_size_y:
            if self.obstacle_map[(grid_x, grid_y)]:  # Sadece gerçekten engel varsa say
                self.obstacle_map[(grid_x, grid_y)] = False
                
                # Kaldırılan hücreyi set'e ekle (mor renkte göstermek için)
                self.removed_cells.add((grid_x, grid_y))
                
                # Debug bilgisi güncelle
                from datetime import datetime
                world_x, world_y = self.grid_to_world(grid_x, grid_y)
                self.debug_stats['obstacles_removed'] += 1
                self.debug_stats['last_removed'] = {
                    'x': world_x, 'y': world_y,
                    'grid_x': grid_x, 'grid_y': grid_y,
                    'source': source,
                    'time': datetime.now().strftime("%H:%M:%S.%f")[:-3]
                }
                self.debug_stats['history'].append({
                    'action': 'remove',
                    'time': datetime.now().strftime("%H:%M:%S.%f")[:-3],
                    'info': f"({world_x:.2f}, {world_y:.2f}) - Grid({grid_x}, {grid_y}) - {source}"
                })
                # Geçmişi sınırla (son 20 işlem)
                if len(self.debug_stats['history']) > 20:
                    self.debug_stats['history'].pop(0)
    
    def check_and_remove_obstacles_in_range(self, robot_x: float, robot_y: float, 
                                            robot_orientation: float,
                                            lidar_points: List[Tuple[float, float]], 
                                            max_range: float, 
                                            lidar_horizontal_angle: float,
                                            obstacle_radius: float = 0.3) -> int:
        """
        LIDAR menzilindeki engelleri kontrol et ve LIDAR ile tespit edilmeyenleri sil
        YAKLAŞIM 2: Her engel hücresini en yakın LIDAR noktasıyla eşleştir
        Mesafe obstacle_radius içindeyse engel korunur, değilse kaldırılır
        
        Args:
            robot_x, robot_y: Robot pozisyonu (dünya koordinatları)
            robot_orientation: Robot yönü (radyan, z ekseni etrafında)
            lidar_points: LIDAR ile tespit edilen noktalar [(x, y, z), ...]
            max_range: LIDAR maksimum menzili (metre)
            lidar_horizontal_angle: LIDAR görüş açısı (derece) - kullanılmıyor, OBSTACLE_REMOVAL_ANGLE kullanılıyor
            obstacle_radius: Engel yarıçapı (metre) - LIDAR_OBSTACLE_RADIUS ile aynı olmalı
        
        Returns:
            Silinen engel sayısı
        """
        # Sadece son eklenen mor noktalar görünsün - öncekileri temizle
        self.removed_cells.clear()

        obstacle_radius *= 3
        
        removed_count = 0
        
        # LIDAR menzilindeki tüm grid hücrelerini bul
        # Robot merkezinden max_range yarıçapında bir daire içindeki hücreler
        cells_in_range = int(max_range / self.resolution) + 1
        
        robot_grid_x, robot_grid_y = self.world_to_grid(robot_x, robot_y)
        
        # LIDAR noktalarını 2D'ye çevir (sadece x, y)
        lidar_2d_points = [(p[0], p[1]) for p in lidar_points]
        
        # Engel kaldırma açısını radyana çevir (sabit değer kullan)
        removal_angle_rad = math.radians(OBSTACLE_REMOVAL_ANGLE)
        half_angle = removal_angle_rad / 2
        
        # Robot merkezinden max_range içindeki tüm grid hücrelerini kontrol et
        for dx in range(-cells_in_range, cells_in_range + 1):
            for dy in range(-cells_in_range, cells_in_range + 1):
                grid_x = robot_grid_x + dx
                grid_y = robot_grid_y + dy
                
                # Grid sınırları içinde mi?
                if not (0 <= grid_x < self.grid_size_x and 0 <= grid_y < self.grid_size_y):
                    continue
                
                # Bu hücrede engel var mı?
                if not self.obstacle_map[(grid_x, grid_y)]:
                    continue
                
                # Bu hücrenin dünya koordinatlarını al
                world_x, world_y = self.grid_to_world(grid_x, grid_y)
                
                # Robot ile bu hücre arasındaki mesafe
                distance_to_robot = math.sqrt((world_x - robot_x)**2 + (world_y - robot_y)**2)
                
                # LIDAR menzili içinde mi?
                if distance_to_robot > max_range:
                    continue
                
                # Bu hücre robotun LIDAR görüş açısı içinde mi?
                # Robot yönünden hücreye olan açıyı hesapla
                angle_to_cell = math.atan2(world_y - robot_y, world_x - robot_x)
                angle_diff = angle_to_cell - robot_orientation
                
                # Açı farkını -π ile π arasına normalize et
                while angle_diff > math.pi:
                    angle_diff -= 2 * math.pi
                while angle_diff < -math.pi:
                    angle_diff += 2 * math.pi
                
                # LIDAR görüş açısı dışında mı?
                if abs(angle_diff) > half_angle:
                    continue  # Bu hücre LIDAR'ın görüş açısı dışında, kontrol etme
                
                # YAKLAŞIM 2: Bu hücreyi en yakın LIDAR noktasıyla eşleştir
                # ÖNEMLİ: Hücre merkezinden değil, hücrenin LIDAR noktasına en yakın noktasından mesafe hesapla
                # Çünkü engel eklerken hücrenin herhangi bir kısmı radius içindeyse işaretleniyor
                
                # Hücrenin sınırlarını hesapla (dünya koordinatlarında)
                cell_half_size = self.resolution / 2
                cell_min_x = world_x - cell_half_size
                cell_max_x = world_x + cell_half_size
                cell_min_y = world_y - cell_half_size
                cell_max_y = world_y + cell_half_size
                
                # En yakın LIDAR noktasını bul ve hücreye olan minimum mesafeyi hesapla
                min_distance_to_lidar = float('inf')
                for lidar_x, lidar_y in lidar_2d_points:
                    # Hücrenin LIDAR noktasına en yakın noktasını bul
                    # (hücre içindeyse 0, değilse hücre sınırına olan mesafe)
                    closest_x = max(cell_min_x, min(lidar_x, cell_max_x))
                    closest_y = max(cell_min_y, min(lidar_y, cell_max_y))
                    
                    # LIDAR noktasından hücreye en yakın noktaya mesafe
                    distance_to_lidar = math.sqrt((lidar_x - closest_x)**2 + (lidar_y - closest_y)**2)
                    
                    if distance_to_lidar < min_distance_to_lidar:
                        min_distance_to_lidar = distance_to_lidar
                
                # Eğer en yakın LIDAR noktası obstacle_radius dışındaysa, engeli sil
                # (Engel eklerken obstacle_radius içindeki hücreler işaretleniyor,
                #  kaldırırken de aynı radius içinde LIDAR noktası yoksa kaldırılmalı)
                # NOT: Hücrenin en yakın noktasından mesafe hesaplandığı için, 
                #      eğer hücrenin herhangi bir kısmı radius içindeyse korunur
                if min_distance_to_lidar > obstacle_radius:
                    self.remove_obstacle(grid_x, grid_y, source="LIDAR_cleanup")
                    removed_count += 1
        
        return removed_count
    
    def find_nearest_reachable_point(self, start_x: float, start_y: float, 
                                     goal_x: float, goal_y: float) -> Optional[Tuple[float, float]]:
        """Hedefe en yakın ulaşılabilir noktayı bul"""
        start_grid = self.world_to_grid(start_x, start_y)
        goal_grid = self.world_to_grid(goal_x, goal_y)
        
        if not self.is_valid(*start_grid):
            return None
        
        # Hedef geçerliyse direkt hedefi döndür
        if self.is_valid(*goal_grid):
            return (goal_x, goal_y)
        
        # Hedeften başlayarak dışa doğru spiral şekilde ara
        best_point = None
        best_distance = float('inf')
        search_radius = 20  # Grid hücresi cinsinden arama yarıçapı
        
        for radius in range(1, search_radius):
            for dx in range(-radius, radius + 1):
                for dy in range(-radius, radius + 1):
                    # Sadece daire çevresi üzerinde ara
                    if abs(dx) != radius and abs(dy) != radius:
                        continue
                    
                    check_x = goal_grid[0] + dx
                    check_y = goal_grid[1] + dy
                    
                    if self.is_valid(check_x, check_y):
                        # Başlangıçtan bu noktaya yol var mı kontrol et
                        world_x, world_y = self.grid_to_world(check_x, check_y)
                        test_path = self.find_path(start_x, start_y, world_x, world_y)
                        
                        if test_path:
                            dist_to_goal = math.sqrt((check_x - goal_grid[0])**2 + 
                                                    (check_y - goal_grid[1])**2)
                            if dist_to_goal < best_distance:
                                best_distance = dist_to_goal
                                best_point = (world_x, world_y)
            
            # En yakın nokta bulundu
            if best_point:
                return best_point
        
        return None
    
    def print_map(self, start_x: float = None, start_y: float = None,
                  goal_x: float = None, goal_y: float = None,
                  path: List[Tuple[float, float]] = None,
                  robot_id: str = "Robot",
                  alt_goal_x: float = None, alt_goal_y: float = None,
                  iteration: int = 0, lidar_points: List = None,
                  robot_orientation: float = None, lidar_scanning_angle: float = None,
                  lidar_max_range: float = None):
        """
        Haritayı GUI penceresinde göster (PyQt5)
        
        Args:
            start_x, start_y: Başlangıç pozisyonu (robot)
            goal_x, goal_y: Hedef pozisyon
            path: Planlanan yol (waypoint listesi)
            robot_id: Robot ID'si (başlık için)
            alt_goal_x, alt_goal_y: Alternatif hedef pozisyon (turuncu)
            iteration: İterasyon sayısı (debug için)
        """
        # Grid koordinatlarına çevir
        start_grid = None
        goal_grid = None
        alt_goal_grid = None
        path_grids = set()
        
        if start_x is not None and start_y is not None:
            start_grid = self.world_to_grid(start_x, start_y)
        
        if goal_x is not None and goal_y is not None:
            goal_grid = self.world_to_grid(goal_x, goal_y)
        
        if alt_goal_x is not None and alt_goal_y is not None:
            alt_goal_grid = self.world_to_grid(alt_goal_x, alt_goal_y)
        
        if path:
            for px, py in path:
                path_grids.add(self.world_to_grid(px, py))
        
        # Durum metni oluştur
        obstacle_count = sum(1 for v in self.obstacle_map.values() if v)
        status_parts = []
        
        if start_grid:
            wx, wy = self.grid_to_world(*start_grid)
            status_parts.append(f"Robot: ({wx:.2f}, {wy:.2f})")
        
        if goal_grid:
            wx, wy = self.grid_to_world(*goal_grid)
            status_parts.append(f"Hedef: ({wx:.2f}, {wy:.2f})")
        
        if alt_goal_grid:
            wx, wy = self.grid_to_world(*alt_goal_grid)
            status_parts.append(f"Alt.Hedef: ({wx:.2f}, {wy:.2f})")
        
        if path:
            status_parts.append(f"Yol: {len(path)} wp")
        
        status_parts.append(f"Engel: {obstacle_count}")
        status_text = " | ".join(status_parts)
        
        # Debug bilgilerini hazırla
        debug_info = {
            'obstacles_added': self.debug_stats['obstacles_added'],
            'obstacles_removed': self.debug_stats['obstacles_removed'],
            'last_added': self.debug_stats['last_added'],
            'last_removed': self.debug_stats['last_removed'],
            'total_obstacles': sum(1 for v in self.obstacle_map.values() if v),
            'history': self.debug_stats['history'],
            'iteration': iteration if iteration > 0 else self.debug_stats.get('iteration', 0)
        }
        
        # removed_cells'i None yerine boş set yap (hata önleme)
        removed_cells_to_send = self.removed_cells if self.removed_cells else set()
        
        # Lidar verilerini hazırla
        lidar_2d_points = None
        if lidar_points:
            # Lidar noktalarını 2D'ye çevir (sadece x, y)
            lidar_2d_points = [(p[0], p[1]) if len(p) >= 2 else p for p in lidar_points]
        
        robot_position = None
        if start_x is not None and start_y is not None:
            robot_position = (start_x, start_y)
        
        # Lidar tarama açısı ve menzil için constants'tan al
        try:
            from constants import LIDAR_HORIZONTAL_ANGLE, LIDAR_MAX_RANGE
        except ImportError:
            LIDAR_HORIZONTAL_ANGLE = 180
            LIDAR_MAX_RANGE = 2.0
        
        lidar_angle = lidar_scanning_angle if lidar_scanning_angle is not None else LIDAR_HORIZONTAL_ANGLE
        lidar_range = lidar_max_range if lidar_max_range is not None else LIDAR_MAX_RANGE
        
        # GUI'ye gönder (kaldırılan hücreleri ve lidar verilerini de gönder)
        if GUI_AVAILABLE:
            try:
                update_map_display(
                    self.obstacle_map,
                    start_grid,
                    goal_grid,
                    path_grids,
                    robot_id,
                    status_text,
                    alt_goal_grid,
                    debug_info,
                    removed_cells=removed_cells_to_send,
                    lidar_points=lidar_2d_points,
                    robot_position=robot_position,
                    robot_orientation=robot_orientation,
                    lidar_scanning_angle=lidar_angle,
                    lidar_max_range=lidar_range
                )
            except Exception as e:
                print(f"⚠ GUI güncelleme hatası: {e}")
                import traceback
                traceback.print_exc()
        else:
            # GUI yoksa konsola basit bilgi yaz
            print(f"🗺️ {robot_id}: {status_text}")
    
    def heuristic(self, a: Tuple[int, int], b: Tuple[int, int]) -> float:
        """A* heuristic - Euclidean mesafe"""
        return math.sqrt((a[0] - b[0])**2 + (a[1] - b[1])**2)
    
    def get_neighbors(self, node: Tuple[int, int]) -> List[Tuple[Tuple[int, int], float]]:
        """Komşu düğümleri al (8 yönlü hareket)"""
        x, y = node
        neighbors = []
        directions = [
            (0, 1), (1, 0), (0, -1), (-1, 0),      # Düz yönler
            (1, 1), (1, -1), (-1, 1), (-1, -1)     # Çapraz yönler
        ]
        for dx, dy in directions:
            nx, ny = x + dx, y + dy
            if self.is_valid(nx, ny):
                cost = 1.414 if abs(dx) + abs(dy) == 2 else 1.0
                neighbors.append(((nx, ny), cost))
        return neighbors
    
    def find_path(self, start_x: float, start_y: float, 
                  goal_x: float, goal_y: float) -> Optional[List[Tuple[float, float]]]:
        """A* algoritması ile yol bul"""
        start = self.world_to_grid(start_x, start_y)
        goal = self.world_to_grid(goal_x, goal_y)
        
        if not self.is_valid(*start):
            print("⚠ Başlangıç noktası geçersiz!")
            return None
        
        if not self.is_valid(*goal):
            print("⚠ Hedef nokta geçersiz (engel var)!")
            return None
        
        open_set = []
        heapq.heappush(open_set, (0, start))
        came_from = {}
        g_score = defaultdict(lambda: float('inf'))
        g_score[start] = 0
        f_score = defaultdict(lambda: float('inf'))
        f_score[start] = self.heuristic(start, goal)
        explored_nodes = 0
        
        while open_set:
            current = heapq.heappop(open_set)[1]
            explored_nodes += 1
            
            if current == goal:
                path = [(goal_x, goal_y)]
                
                while current in came_from:
                    x, y = self.grid_to_world(*current)
                    path.append((x, y))
                    current = came_from[current]
                
                path.reverse()
                path.insert(0, (start_x, start_y))
                
                return path
            
            for neighbor, cost in self.get_neighbors(current):
                tentative_g = g_score[current] + cost
                
                if tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f_score[neighbor] = tentative_g + self.heuristic(neighbor, goal)
                    heapq.heappush(open_set, (f_score[neighbor], neighbor))
        
        return None

