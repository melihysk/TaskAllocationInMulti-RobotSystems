"""
A* Yol Planlama Modülü
A* Path Planning Module
"""

import math
import heapq
from collections import defaultdict
from typing import List, Tuple, Optional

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
    
    def mark_obstacle(self, x: float, y: float, radius: float = 1):
        """Engel olarak işaretle (dünya koordinatlarında)"""
        grid_x, grid_y = self.world_to_grid(x, y)
        
        # Radius çok küçükse (sensör engelleri için) sadece merkez hücreyi işaretle
        if radius < self.resolution / 2:
            if 0 <= grid_x < self.grid_size_x and 0 <= grid_y < self.grid_size_y:
                self.obstacle_map[(grid_x, grid_y)] = True
        else:
            # Büyük engeller için radius kadar genişlet
            cells = int(radius / self.resolution) + 1
            for dx in range(-cells, cells + 1):
                for dy in range(-cells, cells + 1):
                    gx, gy = grid_x + dx, grid_y + dy
                    if 0 <= gx < self.grid_size_x and 0 <= gy < self.grid_size_y:
                        self.obstacle_map[(gx, gy)] = True
    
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
        self.mark_obstacle(x, y, radius)
    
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
                  alt_goal_x: float = None, alt_goal_y: float = None):
        """
        Haritayı GUI penceresinde göster (PyQt5)
        
        Args:
            start_x, start_y: Başlangıç pozisyonu (robot)
            goal_x, goal_y: Hedef pozisyon
            path: Planlanan yol (waypoint listesi)
            robot_id: Robot ID'si (başlık için)
            alt_goal_x, alt_goal_y: Alternatif hedef pozisyon (turuncu)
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
        
        # GUI'ye gönder
        if GUI_AVAILABLE:
            try:
                update_map_display(
                    self.obstacle_map,
                    start_grid,
                    goal_grid,
                    path_grids,
                    robot_id,
                    status_text,
                    alt_goal_grid
                )
            except Exception as e:
                print(f"⚠ GUI güncelleme hatası: {e}")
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

