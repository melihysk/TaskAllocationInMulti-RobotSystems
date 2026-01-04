"""
Harita Görselleştirme Modülü - PyQt5 GUI
Map Visualization Module - PyQt5 GUI
"""

import sys
import math
from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                             QHBoxLayout, QLabel, QPushButton, QTextEdit, QSplitter,
                             QGroupBox, QLineEdit, QComboBox, QSpinBox, QRadioButton,
                             QButtonGroup, QMessageBox, QListWidget, QListWidgetItem,
                             QFrame, QScrollArea, QSizePolicy)
from PyQt5.QtGui import QPainter, QColor, QPen, QBrush, QFont, QPolygonF, QMouseEvent
from PyQt5.QtCore import Qt, QRectF, QTimer, QPointF, pyqtSignal
from typing import List, Tuple, Optional, Dict, Callable
import threading
from datetime import datetime

# Grid parametrelerini al
try:
    from constants import GRID_RESOLUTION, GRID_OFFSET_X, GRID_OFFSET_Y, LIDAR_HORIZONTAL_ANGLE, LIDAR_MAX_RANGE, DEBUG_MODE
except ImportError:
    GRID_RESOLUTION = 0.2
    GRID_OFFSET_X = -7.5
    GRID_OFFSET_Y = -7.5
    LIDAR_HORIZONTAL_ANGLE = 180
    LIDAR_MAX_RANGE = 2.0
    DEBUG_MODE = False


class MapCanvas(QWidget):
    """Harita çizim widget'ı"""
    
    def __init__(self, grid_size_x: int, grid_size_y: int):
        super().__init__()
        self.grid_size_x = grid_size_x
        self.grid_size_y = grid_size_y
        
        # Harita verileri
        self.obstacle_map = {}
        self.removed_cells = set()  # Kaldırılan hücreler (mor renkte gösterilecek)
        self.start_grid = None
        self.goal_grid = None
        self.alt_goal_grid = None
        self.path_grids = set()
        self.robot_id = "Robot"
        self.status_text = ""
        
        # Görev hedefleri (yeşil renkle gösterilecek)
        self.task_goals = set()  # {(grid_x, grid_y), ...}
        
        # Çoklu robot verileri
        # Her robot için: {robot_id: {'position': (x, y), 'grid': (gx, gy), 'path': set(), 
        #                             'color': (r, g, b), 'orientation': float, 'lidar_points': []}}
        self.robots_data = {}
        
        # Lidar verileri (eski tek robot desteği için - geriye uyumluluk)
        self.lidar_points = []  # [(x, y), ...] - dünya koordinatları
        self.robot_position = None  # (x, y) - dünya koordinatları
        self.robot_orientation = 0.0  # radyan
        self.lidar_scanning_angle = 180.0  # derece
        self.lidar_max_range = 2.0  # metre
        
        # Debug bilgileri
        self.debug_info = {
            'obstacles_added': 0,
            'obstacles_removed': 0,
            'last_added': None,
            'last_removed': None,
            'total_obstacles': 0,
            'iteration': 0
        }
        
        # Görsel ayarlar - dinamik olarak hesaplanacak
        self.cell_size = 8  # Başlangıç değeri
        
        # Grid parametreleri (koordinat dönüşümü için)
        self.grid_resolution = GRID_RESOLUTION
        self.grid_offset_x = GRID_OFFSET_X
        self.grid_offset_y = GRID_OFFSET_Y
        
        # Minimum boyut ayarla (çok küçülmesin)
        self.setMinimumSize(200, 200)
        
        # Size policy - pencere boyutuyla birlikte genişle
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        
        # Mouse tracking için
        self.setMouseTracking(True)  # Mouse hareketini izle
        
        # Mouse click callback (koordinat seçimi için)
        self.click_callback = None
        
        # Hover edilen grid hücresi (grid koordinatları)
        self.hovered_grid = None  # (grid_x, grid_y)
        self.hovered_world_coords = None  # (world_x, world_y)
        
        # Renkler
        self.color_empty = QColor(240, 240, 240)      # Açık gri - boş alan
        self.color_obstacle = QColor(60, 60, 60)      # Koyu gri - engel
        self.color_removed = QColor(128, 0, 128)      # Mor - kaldırılan engel
        self.color_path = QColor(100, 200, 255)       # Açık mavi - yol
        self.color_robot = QColor(255, 100, 100)      # Kırmızı - robot (varsayılan)
        self.color_goal = QColor(100, 255, 100)       # Yeşil - hedef
        self.color_alt_goal = QColor(255, 165, 0)     # Turuncu - alternatif hedef
        self.color_grid = QColor(200, 200, 200)       # Grid çizgileri
        self.color_lidar_point = QColor(0, 50, 150)   # Koyu mavi - lidar noktaları
        self.color_lidar_area = QColor(255, 255, 200) # Açık sarı - lidar tarama alanı
        self.color_hover = QColor(255, 255, 0, 150)   # Sarı yarı saydam - hover edilen hücre
        
    def update_map(self, obstacle_map: Dict, start_grid: Tuple = None, 
                   goal_grid: Tuple = None, path_grids: set = None,
                   robot_id: str = "Robot", status_text: str = "",
                   alt_goal_grid: Tuple = None, debug_info: Dict = None,
                   removed_cells: set = None, lidar_points: List = None,
                   robot_position: Tuple = None, robot_orientation: float = None,
                   lidar_scanning_angle: float = None, lidar_max_range: float = None,
                   task_goals: set = None):
        """Harita verilerini güncelle"""
        self.obstacle_map = obstacle_map
        self.removed_cells = removed_cells if removed_cells else set()
        self.start_grid = start_grid
        self.goal_grid = goal_grid
        self.alt_goal_grid = alt_goal_grid
        self.path_grids = path_grids if path_grids else set()
        self.robot_id = robot_id
        self.status_text = status_text
        if task_goals is not None:
            self.task_goals = task_goals
        
        # Lidar verilerini güncelle
        if lidar_points is not None:
            self.lidar_points = lidar_points
        if robot_position is not None:
            self.robot_position = robot_position
        if robot_orientation is not None:
            self.robot_orientation = robot_orientation
        if lidar_scanning_angle is not None:
            self.lidar_scanning_angle = lidar_scanning_angle
        if lidar_max_range is not None:
            self.lidar_max_range = lidar_max_range
        
        # Debug bilgilerini güncelle
        if debug_info:
            self.debug_info.update(debug_info)
            self.debug_info['total_obstacles'] = sum(1 for v in obstacle_map.values() if v)
        
        self.update()  # Yeniden çiz
    
    def update_robot_data(self, robot_id: str, position: Tuple[float, float], 
                          grid_pos: Tuple[int, int], path_grids: set,
                          color: Tuple[int, int, int], orientation: float = 0.0,
                          lidar_points: List = None):
        """
        Tek bir robotun verilerini güncelle (çoklu robot desteği için)
        
        Args:
            robot_id: Robot ID'si
            position: Robot dünya koordinatları (x, y)
            grid_pos: Robot grid koordinatları (gx, gy)
            path_grids: Robot yol noktaları set{(x, y), ...}
            color: Robot rengi (R, G, B) tuple
            orientation: Robot yönü (radyan)
            lidar_points: LIDAR noktaları [(x, y, z), ...]
        """
        self.robots_data[robot_id] = {
            'position': position,
            'grid': grid_pos,
            'path': path_grids if path_grids else set(),
            'color': color,
            'orientation': orientation,
            'lidar_points': lidar_points if lidar_points else []
        }
    
    def clear_robots_data(self):
        """Tüm robot verilerini temizle"""
        self.robots_data = {}
    
    def world_to_screen(self, world_x: float, world_y: float, offset_x: float, offset_y: float, cell_size: float) -> Tuple[float, float]:
        """Dünya koordinatlarını ekran koordinatlarına çevir"""
        # Grid koordinatlarına çevir
        grid_x = (world_x - self.grid_offset_x) / self.grid_resolution
        grid_y = (world_y - self.grid_offset_y) / self.grid_resolution
        
        # Ekran koordinatlarına çevir (Y ekseni ters)
        screen_x = offset_x + grid_x * cell_size
        screen_y = offset_y + (self.grid_size_y - 1 - grid_y) * cell_size
        
        return screen_x, screen_y
    
    def grid_to_world(self, grid_x: int, grid_y: int) -> Tuple[float, float]:
        """Grid koordinatlarını dünya koordinatlarına çevir (hücre merkezi)"""
        world_x = grid_x * self.grid_resolution + self.grid_offset_x + self.grid_resolution / 2
        world_y = grid_y * self.grid_resolution + self.grid_offset_y + self.grid_resolution / 2
        return world_x, world_y
    
    def world_to_grid(self, world_x: float, world_y: float) -> Tuple[int, int]:
        """Dünya koordinatlarını grid koordinatlarına çevir"""
        grid_x = int((world_x - self.grid_offset_x) / self.grid_resolution)
        grid_y = int((world_y - self.grid_offset_y) / self.grid_resolution)
        return grid_x, grid_y
    
    def screen_to_world(self, screen_x: float, screen_y: float) -> Optional[Tuple[float, float]]:
        """Ekran koordinatlarını dünya koordinatlarına çevir"""
        # Harita başlangıç pozisyonu (paintEvent ile aynı)
        offset_x = 50
        offset_y = 70
        
        # Widget boyutuna göre cell_size'ı hesapla (paintEvent ile aynı)
        available_width = self.width() - offset_x - 50
        available_height = self.height() - offset_y - 100
        cell_size_x = available_width / self.grid_size_x
        cell_size_y = available_height / self.grid_size_y
        cell_size = min(cell_size_x, cell_size_y, 20)
        if cell_size < 1:
            cell_size = 1
        
        # Harita alanında mı kontrol et
        map_width = self.grid_size_x * cell_size
        map_height = self.grid_size_y * cell_size
        
        if (screen_x < offset_x or screen_x > offset_x + map_width or
            screen_y < offset_y or screen_y > offset_y + map_height):
            return None  # Harita dışında
        
        # Ekran koordinatlarını grid koordinatlarına çevir
        grid_x = (screen_x - offset_x) / cell_size
        grid_y = self.grid_size_y - 1 - (screen_y - offset_y) / cell_size
        
        # Grid koordinatlarını dünya koordinatlarına çevir
        world_x = grid_x * self.grid_resolution + self.grid_offset_x
        world_y = grid_y * self.grid_resolution + self.grid_offset_y
        
        return world_x, world_y
    
    def set_click_callback(self, callback: Callable[[float, float], None]):
        """Mouse click callback'ini ayarla"""
        self.click_callback = callback
    
    def screen_to_grid(self, screen_x: float, screen_y: float) -> Optional[Tuple[int, int]]:
        """Ekran koordinatlarını grid koordinatlarına çevir"""
        # Harita başlangıç pozisyonu (paintEvent ile aynı)
        offset_x = 50
        offset_y = 70
        
        # Widget boyutuna göre cell_size'ı hesapla (paintEvent ile aynı)
        available_width = self.width() - offset_x - 50
        available_height = self.height() - offset_y - 100
        cell_size_x = available_width / self.grid_size_x
        cell_size_y = available_height / self.grid_size_y
        cell_size = min(cell_size_x, cell_size_y, 20)
        if cell_size < 1:
            cell_size = 1
        
        # Harita alanında mı kontrol et
        map_width = self.grid_size_x * cell_size
        map_height = self.grid_size_y * cell_size
        
        if (screen_x < offset_x or screen_x > offset_x + map_width or
            screen_y < offset_y or screen_y > offset_y + map_height):
            return None  # Harita dışında
        
        # Ekran koordinatlarını grid koordinatlarına çevir
        grid_x = int((screen_x - offset_x) / cell_size)
        grid_y = int(self.grid_size_y - 1 - (screen_y - offset_y) / cell_size)
        
        # Grid sınırları içinde mi kontrol et
        if grid_x < 0 or grid_x >= self.grid_size_x or grid_y < 0 or grid_y >= self.grid_size_y:
            return None
        
        return grid_x, grid_y
    
    def mouseMoveEvent(self, event: QMouseEvent):
        """Mouse hareket olayı - hover efekti için"""
        grid_coords = self.screen_to_grid(event.x(), event.y())
        
        if grid_coords != self.hovered_grid:
            self.hovered_grid = grid_coords
            
            # Dünya koordinatlarını hesapla (hücre merkezi)
            if grid_coords:
                self.hovered_world_coords = self.grid_to_world(grid_coords[0], grid_coords[1])
            else:
                self.hovered_world_coords = None
            
            self.update()  # Yeniden çiz
    
    def leaveEvent(self, event):
        """Widget'tan çıkıldığında hover efekti kaldır"""
        if self.hovered_grid is not None:
            self.hovered_grid = None
            self.hovered_world_coords = None
            self.update()  # Yeniden çiz
    
    def mousePressEvent(self, event: QMouseEvent):
        """Mouse tıklama olayı"""
        if event.button() == Qt.LeftButton and self.click_callback:
            # Hover edilen hücreyi kullan veya tıklanan yeri kullan
            if self.hovered_world_coords:
                self.click_callback(self.hovered_world_coords[0], self.hovered_world_coords[1])
            else:
                world_coords = self.screen_to_world(event.x(), event.y())
                if world_coords:
                    self.click_callback(world_coords[0], world_coords[1])
    
    def is_cell_in_lidar_area(self, grid_x: int, grid_y: int) -> bool:
        """Grid hücresinin lidar tarama alanı içinde olup olmadığını kontrol et"""
        if not self.robot_position or self.robot_orientation is None:
            return False
        
        robot_x, robot_y = self.robot_position
        robot_orient = self.robot_orientation
        
        # Hücre merkezini dünya koordinatlarına çevir
        cell_world_x, cell_world_y = self.grid_to_world(grid_x, grid_y)
        
        # Robottan hücreye olan mesafe ve açı
        dx = cell_world_x - robot_x
        dy = cell_world_y - robot_y
        distance = math.sqrt(dx*dx + dy*dy)
        
        # Lidar menzili kontrolü
        max_range = self.lidar_max_range if self.lidar_max_range else LIDAR_MAX_RANGE
        if distance > max_range:
            return False
        
        # Açı kontrolü
        angle_to_cell = math.atan2(dy, dx)
        angle_diff = angle_to_cell - robot_orient
        
        # Açı farkını [-pi, pi] aralığına normalize et
        while angle_diff > math.pi:
            angle_diff -= 2 * math.pi
        while angle_diff < -math.pi:
            angle_diff += 2 * math.pi
        
        # Lidar tarama açısını kontrol et
        scanning_angle_deg = self.lidar_scanning_angle if self.lidar_scanning_angle else LIDAR_HORIZONTAL_ANGLE
        half_angle_rad = math.radians(scanning_angle_deg / 2)
        
        return abs(angle_diff) <= half_angle_rad
    
    def paintEvent(self, event):
        """Haritayı çiz"""
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        
        # Başlık - Çoklu robot varsa farklı göster
        painter.setPen(QPen(Qt.black, 2))
        painter.setFont(QFont('Arial', 12, QFont.Bold))
        if self.robots_data:
            robot_count = len(self.robots_data)
            painter.drawText(10, 25, f"🗺️ Harita Görüntüleme - {robot_count} Robot Aktif")
        else:
            painter.drawText(10, 25, f"🗺️ Harita Görüntüleme - {self.robot_id}")
        
        # Durum metni
        if self.status_text:
            painter.setFont(QFont('Arial', 10))
            painter.drawText(10, 45, self.status_text)
        
        # Harita başlangıç pozisyonu
        offset_x = 50
        offset_y = 70
        
        # Pencere boyutuna göre cell_size'ı hesapla
        available_width = self.width() - offset_x - 50
        available_height = self.height() - offset_y - 100
        
        cell_size_x = available_width / self.grid_size_x
        cell_size_y = available_height / self.grid_size_y
        self.cell_size = min(cell_size_x, cell_size_y, 20)  # Maksimum 20 piksel
        
        if self.cell_size < 1:
            self.cell_size = 1  # Minimum 1 piksel
        
        # Tüm robotların yol noktalarını ve pozisyonlarını topla
        all_robot_grids = {}  # {(x, y): (robot_id, color)}
        all_path_grids = {}   # {(x, y): (robot_id, color)}
        
        for robot_id, data in self.robots_data.items():
            color = data.get('color', (255, 100, 100))
            grid_pos = data.get('grid')
            path_grids = data.get('path', set())
            
            # Robot pozisyonu
            if grid_pos:
                all_robot_grids[grid_pos] = (robot_id, color)
            
            # Robot yolu
            for path_grid in path_grids:
                if path_grid not in all_robot_grids:  # Robot üzerinde değilse
                    all_path_grids[path_grid] = (robot_id, color)
        
        # 1. Grid hücreleri çiz (önce grid çizilir)
        for y in range(self.grid_size_y):
            for x in range(self.grid_size_x):
                grid_coord = (x, y)
                
                # Hücre pozisyonu (Y ekseni ters - yukarıdan aşağıya)
                display_y = self.grid_size_y - 1 - y
                rect_x = offset_x + x * self.cell_size
                rect_y = offset_y + display_y * self.cell_size
                rect = QRectF(rect_x, rect_y, self.cell_size, self.cell_size)
                
                # Öncelik sırası: Çoklu Robot > Tek Robot > Alternatif Hedef > Hedef > Görev Hedefleri > Yol > Kaldırılan Engel > Engel > Boş
                
                # Çoklu robot kontrolü
                if grid_coord in all_robot_grids:
                    robot_id, color = all_robot_grids[grid_coord]
                    painter.setBrush(QBrush(QColor(color[0], color[1], color[2])))
                    # Daha koyu kenar rengi
                    darker_color = QColor(max(0, color[0]-50), max(0, color[1]-50), max(0, color[2]-50))
                    painter.setPen(QPen(darker_color, 2))
                elif grid_coord == self.start_grid:
                    painter.setBrush(QBrush(self.color_robot))
                    painter.setPen(QPen(Qt.darkRed, 1))
                elif grid_coord == self.alt_goal_grid:
                    painter.setBrush(QBrush(self.color_alt_goal))
                    painter.setPen(QPen(QColor(200, 100, 0), 2))
                elif grid_coord == self.goal_grid:
                    painter.setBrush(QBrush(self.color_goal))
                    painter.setPen(QPen(Qt.darkGreen, 1))
                elif grid_coord in self.task_goals:
                    # Görev hedefleri - yeşil renkle
                    painter.setBrush(QBrush(self.color_goal))
                    painter.setPen(QPen(Qt.darkGreen, 1))
                elif grid_coord in all_path_grids:
                    # Çoklu robot yolu - robotun rengiyle (daha açık ton)
                    robot_id, color = all_path_grids[grid_coord]
                    # Açık ton oluştur
                    light_color = QColor(
                        min(255, color[0] + 80),
                        min(255, color[1] + 80),
                        min(255, color[2] + 80),
                        180  # Yarı saydam
                    )
                    painter.setBrush(QBrush(light_color))
                    painter.setPen(QPen(QColor(color[0], color[1], color[2]), 0.5))
                elif grid_coord in self.path_grids:
                    painter.setBrush(QBrush(self.color_path))
                    painter.setPen(QPen(Qt.blue, 0.5))
                elif grid_coord in self.removed_cells:
                    # Kaldırılan engel - mor renk
                    painter.setBrush(QBrush(self.color_removed))
                    painter.setPen(QPen(QColor(100, 0, 100), 0.5))
                elif self.obstacle_map.get(grid_coord, False):
                    painter.setBrush(QBrush(self.color_obstacle))
                    painter.setPen(QPen(Qt.black, 0.5))
                else:
                    # Boş hücre - lidar tarama alanı içinde mi kontrol et
                    if self.is_cell_in_lidar_area(x, y):
                        # Lidar tarama alanı içinde - açık sarı renk
                        painter.setBrush(QBrush(self.color_lidar_area))
                        painter.setPen(QPen(self.color_grid, 0.3))
                    else:
                        # Normal boş hücre
                        painter.setBrush(QBrush(self.color_empty))
                        painter.setPen(QPen(self.color_grid, 0.3))
                
                painter.drawRect(rect)
                
                # Hover efekti - en üstte çizilir
                if self.hovered_grid == grid_coord:
                    painter.setBrush(QBrush(self.color_hover))
                    painter.setPen(QPen(QColor(255, 200, 0), 2))
                    painter.drawRect(rect)
        
        # 2. Çoklu robot LIDAR noktalarını çiz
        lidar_point_size = max(1, self.cell_size * 0.4)
        
        for robot_id, data in self.robots_data.items():
            lidar_points = data.get('lidar_points', [])
            color = data.get('color', (0, 50, 150))
            
            if lidar_points:
                # LIDAR noktaları robotun renginin koyu tonu
                lidar_color = QColor(
                    max(0, color[0] - 100),
                    max(0, color[1] - 100),
                    max(0, color[2] - 100)
                )
                painter.setBrush(QBrush(lidar_color))
                painter.setPen(QPen(lidar_color, 1))
                
                for lidar_point in lidar_points:
                    if len(lidar_point) >= 2:
                        world_x = lidar_point[0]
                        world_y = lidar_point[1]
                        
                        screen_x, screen_y = self.world_to_screen(world_x, world_y, offset_x, offset_y, self.cell_size)
                        
                        point_rect = QRectF(
                            screen_x - lidar_point_size / 2,
                            screen_y - lidar_point_size / 2,
                            lidar_point_size,
                            lidar_point_size
                        )
                        painter.drawEllipse(point_rect)
        
        # Eski tek robot LIDAR noktaları (geriye uyumluluk)
        if self.lidar_points and not self.robots_data:
            painter.setBrush(QBrush(self.color_lidar_point))
            painter.setPen(QPen(self.color_lidar_point, 1))
            
            for lidar_point in self.lidar_points:
                if len(lidar_point) >= 2:
                    world_x = lidar_point[0]
                    world_y = lidar_point[1]
                    
                    screen_x, screen_y = self.world_to_screen(world_x, world_y, offset_x, offset_y, self.cell_size)
                    
                    point_rect = QRectF(
                        screen_x - lidar_point_size / 2,
                        screen_y - lidar_point_size / 2,
                        lidar_point_size,
                        lidar_point_size
                    )
                    painter.drawEllipse(point_rect)
        
        # Çerçeve
        painter.setPen(QPen(Qt.black, 2))
        painter.setBrush(Qt.NoBrush)
        border_rect = QRectF(
            offset_x, offset_y,
            self.grid_size_x * self.cell_size,
            self.grid_size_y * self.cell_size
        )
        painter.drawRect(border_rect)
        
        # Legend (Gösterge) - float değerleri int'e çevir
        legend_y = int(offset_y + self.grid_size_y * self.cell_size + 20)
        painter.setFont(QFont('Arial', 9))
        
        # Çoklu robot varsa dinamik legend
        legend_x = int(offset_x)
        if self.robots_data:
            for robot_id, data in self.robots_data.items():
                color = data.get('color', (255, 100, 100))
                painter.setBrush(QBrush(QColor(color[0], color[1], color[2])))
                painter.setPen(QPen(Qt.black, 1))
                painter.drawRect(legend_x, legend_y, 15, 15)
                painter.drawText(legend_x + 20, legend_y + 12, robot_id)
                legend_x += 70
        else:
            # Tek robot (eski davranış)
            painter.setBrush(QBrush(self.color_robot))
            painter.setPen(QPen(Qt.black, 1))
            painter.drawRect(legend_x, legend_y, 15, 15)
            painter.drawText(legend_x + 20, legend_y + 12, "Robot")
            legend_x += 70
        
        # Hedef
        painter.setBrush(QBrush(self.color_goal))
        painter.drawRect(legend_x, legend_y, 15, 15)
        painter.drawText(legend_x + 20, legend_y + 12, "Hedef")
        legend_x += 70
        
        # Engel
        painter.setBrush(QBrush(self.color_obstacle))
        painter.drawRect(legend_x, legend_y, 15, 15)
        painter.drawText(legend_x + 20, legend_y + 12, "Engel")
        legend_x += 70
        
        # İstatistikler
        stats_y = legend_y + 30
        painter.setPen(QPen(Qt.black, 1))
        
        obstacle_count = sum(1 for v in self.obstacle_map.values() if v)
        painter.drawText(int(offset_x), stats_y, f"Toplam Engel: {obstacle_count} hücre")
        
        # Robot sayısı
        if self.robots_data:
            painter.drawText(int(offset_x + 200), stats_y, f"Aktif Robot: {len(self.robots_data)}")


class MainMapCanvas(MapCanvas):
    """
    Ana Harita - Basitleştirilmiş tüm robot görünümü
    Sadece robot pozisyonları, hedefler ve pathler gösterilir.
    Engeller, lidar taramaları ve diğer detaylar GÖSTERİLMEZ.
    """
    
    def __init__(self, grid_size_x: int, grid_size_y: int):
        super().__init__(grid_size_x, grid_size_y)
        self.setMinimumSize(150, 150)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
    
    def paintEvent(self, event):
        """Ana Harita - Basitleştirilmiş çizim"""
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        
        # Başlık
        painter.setPen(QPen(Qt.black, 2))
        painter.setFont(QFont('Arial', 11, QFont.Bold))
        if self.robots_data:
            robot_count = len(self.robots_data)
            painter.drawText(10, 22, f"Ana Harita - {robot_count} Robot")
        else:
            painter.drawText(10, 22, "Ana Harita")
        
        # Harita başlangıç pozisyonu
        offset_x = 30
        offset_y = 45
        
        # Pencere boyutuna göre cell_size'ı hesapla
        available_width = self.width() - offset_x - 30
        available_height = self.height() - offset_y - 70
        
        cell_size_x = available_width / self.grid_size_x
        cell_size_y = available_height / self.grid_size_y
        self.cell_size = min(cell_size_x, cell_size_y)  # Pencere boyutuyla orantılı
        
        if self.cell_size < 1:
            self.cell_size = 1
        
        # Tüm robotların yol noktalarını ve pozisyonlarını topla
        all_robot_grids = {}
        all_path_grids = {}
        
        for robot_id, data in self.robots_data.items():
            color = data.get('color', (255, 100, 100))
            grid_pos = data.get('grid')
            path_grids = data.get('path', set())
            
            if grid_pos:
                all_robot_grids[grid_pos] = (robot_id, color)
            
            for path_grid in path_grids:
                if path_grid not in all_robot_grids:
                    all_path_grids[path_grid] = (robot_id, color)
        
        # Grid hücreleri çiz - SADECE robotlar, hedefler ve pathler
        for y in range(self.grid_size_y):
            for x in range(self.grid_size_x):
                grid_coord = (x, y)
                
                display_y = self.grid_size_y - 1 - y
                rect_x = offset_x + x * self.cell_size
                rect_y = offset_y + display_y * self.cell_size
                rect = QRectF(rect_x, rect_y, self.cell_size, self.cell_size)
                
                # Öncelik: Robot > Hedef > Yol > Statik Engel > Boş
                if grid_coord in all_robot_grids:
                    robot_id, color = all_robot_grids[grid_coord]
                    painter.setBrush(QBrush(QColor(color[0], color[1], color[2])))
                    darker_color = QColor(max(0, color[0]-50), max(0, color[1]-50), max(0, color[2]-50))
                    painter.setPen(QPen(darker_color, 2))
                elif grid_coord in self.task_goals:
                    painter.setBrush(QBrush(self.color_goal))
                    painter.setPen(QPen(Qt.darkGreen, 1))
                elif grid_coord in all_path_grids:
                    robot_id, color = all_path_grids[grid_coord]
                    light_color = QColor(
                        min(255, color[0] + 80),
                        min(255, color[1] + 80),
                        min(255, color[2] + 80),
                        180
                    )
                    painter.setBrush(QBrush(light_color))
                    painter.setPen(QPen(QColor(color[0], color[1], color[2]), 0.5))
                elif self.obstacle_map.get(grid_coord, False):
                    # Statik engeller gösterilir
                    painter.setBrush(QBrush(self.color_obstacle))
                    painter.setPen(QPen(Qt.black, 0.5))
                else:
                    # Boş hücre
                    painter.setBrush(QBrush(self.color_empty))
                    painter.setPen(QPen(self.color_grid, 0.3))
                
                painter.drawRect(rect)
                
                # Hover efekti
                if self.hovered_grid == grid_coord:
                    painter.setBrush(QBrush(self.color_hover))
                    painter.setPen(QPen(QColor(255, 200, 0), 2))
                    painter.drawRect(rect)
        
        # Çerçeve
        painter.setPen(QPen(Qt.black, 2))
        painter.setBrush(Qt.NoBrush)
        border_rect = QRectF(
            offset_x, offset_y,
            self.grid_size_x * self.cell_size,
            self.grid_size_y * self.cell_size
        )
        painter.drawRect(border_rect)
        
        # Legend
        legend_y = int(offset_y + self.grid_size_y * self.cell_size + 15)
        painter.setFont(QFont('Arial', 8))
        legend_x = int(offset_x)
        
        for robot_id, data in self.robots_data.items():
            color = data.get('color', (255, 100, 100))
            painter.setBrush(QBrush(QColor(color[0], color[1], color[2])))
            painter.setPen(QPen(Qt.black, 1))
            painter.drawRect(legend_x, legend_y, 12, 12)
            painter.drawText(legend_x + 16, legend_y + 10, robot_id)
            legend_x += 50
        
        # Hedef
        painter.setBrush(QBrush(self.color_goal))
        painter.drawRect(legend_x, legend_y, 12, 12)
        painter.drawText(legend_x + 16, legend_y + 10, "Hedef")
        legend_x += 55
        
        # Engel
        painter.setBrush(QBrush(self.color_obstacle))
        painter.drawRect(legend_x, legend_y, 12, 12)
        painter.drawText(legend_x + 16, legend_y + 10, "Engel")


class LocalMapCanvas(MapCanvas):
    """
    Local Harita - Seçilen robotun detaylı görünümü
    Engeller, lidar taramaları ve tüm detaylar gösterilir.
    """
    
    def __init__(self, grid_size_x: int, grid_size_y: int):
        super().__init__(grid_size_x, grid_size_y)
        self.selected_robot_id = None
        self.setMinimumSize(150, 150)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        # Her robotun kendi engel haritası
        self.robot_obstacle_maps = {}  # {robot_id: obstacle_map}
    
    def mousePressEvent(self, event):
        """Local Harita'da tıklama devre dışı"""
        # Haritadan seç özelliği burada çalışmayacak
        pass
    
    def mouseMoveEvent(self, event):
        """Local Harita'da hover efekti devre dışı"""
        # Sarı seçim kutucuğu gösterilmeyecek
        pass
    
    def leaveEvent(self, event):
        """Local Harita'da leave event devre dışı"""
        pass
    
    def update_robot_obstacle_map(self, robot_id: str, obstacle_map: dict):
        """Belirli bir robotun engel haritasını güncelle"""
        self.robot_obstacle_maps[robot_id] = obstacle_map.copy()
    
    def set_selected_robot(self, robot_id: str):
        """Gösterilecek robotu seç"""
        self.selected_robot_id = robot_id
        # Seçilen robotun engel haritasını aktif harita olarak ayarla
        if robot_id in self.robot_obstacle_maps:
            self.obstacle_map = self.robot_obstacle_maps[robot_id]
        else:
            self.obstacle_map = {}
        self.update()
    
    def get_selected_robot_data(self):
        """Seçilen robotun verilerini al"""
        if self.selected_robot_id and self.selected_robot_id in self.robots_data:
            return self.robots_data[self.selected_robot_id]
        elif self.robots_data:
            # Seçili robot yoksa ilkini kullan
            first_robot = list(self.robots_data.keys())[0]
            self.selected_robot_id = first_robot
            return self.robots_data[first_robot]
        return None
    
    def paintEvent(self, event):
        """Local Harita - Detaylı çizim (tek robot)"""
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        
        # Seçili robot verisi
        robot_data = self.get_selected_robot_data()
        robot_name = self.selected_robot_id if self.selected_robot_id else "Seçilmedi"
        
        # Başlık
        painter.setPen(QPen(Qt.black, 2))
        painter.setFont(QFont('Arial', 11, QFont.Bold))
        painter.drawText(10, 22, f"Yerel Harita - {robot_name}")
        
        # Harita başlangıç pozisyonu
        offset_x = 30
        offset_y = 45
        
        # Pencere boyutuna göre cell_size'ı hesapla
        available_width = self.width() - offset_x - 30
        available_height = self.height() - offset_y - 70
        
        cell_size_x = available_width / self.grid_size_x
        cell_size_y = available_height / self.grid_size_y
        self.cell_size = min(cell_size_x, cell_size_y)  # Pencere boyutuyla orantılı
        
        if self.cell_size < 1:
            self.cell_size = 1
        
        # Seçilen robotun verileri
        robot_grid = None
        robot_color = (255, 100, 100)
        robot_path = set()
        robot_orientation = 0.0
        robot_position = None
        robot_lidar_points = []
        
        if robot_data:
            robot_grid = robot_data.get('grid')
            robot_color = robot_data.get('color', (255, 100, 100))
            robot_path = robot_data.get('path', set())
            robot_orientation = robot_data.get('orientation', 0.0)
            robot_position = robot_data.get('position')
            robot_lidar_points = robot_data.get('lidar_points', [])
        
        # Grid hücreleri çiz - TÜM DETAYLAR
        for y in range(self.grid_size_y):
            for x in range(self.grid_size_x):
                grid_coord = (x, y)
                
                display_y = self.grid_size_y - 1 - y
                rect_x = offset_x + x * self.cell_size
                rect_y = offset_y + display_y * self.cell_size
                rect = QRectF(rect_x, rect_y, self.cell_size, self.cell_size)
                
                # Öncelik: Robot > Hedef > Yol > Engel > Lidar Alanı > Boş
                if grid_coord == robot_grid:
                    painter.setBrush(QBrush(QColor(robot_color[0], robot_color[1], robot_color[2])))
                    darker_color = QColor(max(0, robot_color[0]-50), max(0, robot_color[1]-50), max(0, robot_color[2]-50))
                    painter.setPen(QPen(darker_color, 2))
                elif grid_coord in self.task_goals:
                    painter.setBrush(QBrush(self.color_goal))
                    painter.setPen(QPen(Qt.darkGreen, 1))
                elif grid_coord in robot_path:
                    light_color = QColor(
                        min(255, robot_color[0] + 80),
                        min(255, robot_color[1] + 80),
                        min(255, robot_color[2] + 80),
                        180
                    )
                    painter.setBrush(QBrush(light_color))
                    painter.setPen(QPen(QColor(robot_color[0], robot_color[1], robot_color[2]), 0.5))
                elif self.obstacle_map.get(grid_coord, False):
                    painter.setBrush(QBrush(self.color_obstacle))
                    painter.setPen(QPen(Qt.black, 0.5))
                elif grid_coord in self.removed_cells:
                    painter.setBrush(QBrush(self.color_removed))
                    painter.setPen(QPen(QColor(100, 0, 100), 0.5))
                else:
                    # Lidar tarama alanı kontrolü (seçili robot için)
                    if robot_position and self._is_in_lidar_area(x, y, robot_position, robot_orientation):
                        painter.setBrush(QBrush(self.color_lidar_area))
                        painter.setPen(QPen(self.color_grid, 0.3))
                    else:
                        painter.setBrush(QBrush(self.color_empty))
                        painter.setPen(QPen(self.color_grid, 0.3))
                
                painter.drawRect(rect)
                
                # Hover efekti
                if self.hovered_grid == grid_coord:
                    painter.setBrush(QBrush(self.color_hover))
                    painter.setPen(QPen(QColor(255, 200, 0), 2))
                    painter.drawRect(rect)
        
        # LIDAR noktalarını çiz
        if robot_lidar_points:
            lidar_point_size = max(1, self.cell_size * 0.4)
            lidar_color = QColor(
                max(0, robot_color[0] - 100),
                max(0, robot_color[1] - 100),
                max(0, robot_color[2] - 100)
            )
            painter.setBrush(QBrush(lidar_color))
            painter.setPen(QPen(lidar_color, 1))
            
            for lidar_point in robot_lidar_points:
                if len(lidar_point) >= 2:
                    world_x = lidar_point[0]
                    world_y = lidar_point[1]
                    
                    screen_x, screen_y = self.world_to_screen(world_x, world_y, offset_x, offset_y, self.cell_size)
                    
                    point_rect = QRectF(
                        screen_x - lidar_point_size / 2,
                        screen_y - lidar_point_size / 2,
                        lidar_point_size,
                        lidar_point_size
                    )
                    painter.drawEllipse(point_rect)
        
        # Çerçeve
        painter.setPen(QPen(Qt.black, 2))
        painter.setBrush(Qt.NoBrush)
        border_rect = QRectF(
            offset_x, offset_y,
            self.grid_size_x * self.cell_size,
            self.grid_size_y * self.cell_size
        )
        painter.drawRect(border_rect)
        
        # Legend ve istatistikler
        legend_y = int(offset_y + self.grid_size_y * self.cell_size + 15)
        painter.setFont(QFont('Arial', 8))
        legend_x = int(offset_x)
        
        # Robot
        if robot_data:
            painter.setBrush(QBrush(QColor(robot_color[0], robot_color[1], robot_color[2])))
            painter.setPen(QPen(Qt.black, 1))
            painter.drawRect(legend_x, legend_y, 12, 12)
            painter.drawText(legend_x + 16, legend_y + 10, robot_name)
            legend_x += 50
        
        # Hedef
        painter.setBrush(QBrush(self.color_goal))
        painter.drawRect(legend_x, legend_y, 12, 12)
        painter.drawText(legend_x + 16, legend_y + 10, "Hedef")
        legend_x += 55
        
        # Engel
        painter.setBrush(QBrush(self.color_obstacle))
        painter.drawRect(legend_x, legend_y, 12, 12)
        painter.drawText(legend_x + 16, legend_y + 10, "Engel")
    
    def _is_in_lidar_area(self, grid_x: int, grid_y: int, robot_pos: tuple, robot_orient: float) -> bool:
        """Grid hücresinin lidar tarama alanı içinde olup olmadığını kontrol et"""
        if not robot_pos:
            return False
        
        robot_x, robot_y = robot_pos
        
        # Hücre merkezini dünya koordinatlarına çevir
        cell_world_x, cell_world_y = self.grid_to_world(grid_x, grid_y)
        
        # Robottan hücreye olan mesafe ve açı
        dx = cell_world_x - robot_x
        dy = cell_world_y - robot_y
        distance = math.sqrt(dx*dx + dy*dy)
        
        # Lidar menzili kontrolü
        max_range = self.lidar_max_range if self.lidar_max_range else LIDAR_MAX_RANGE
        if distance > max_range:
            return False
        
        # Açı kontrolü
        angle_to_cell = math.atan2(dy, dx)
        angle_diff = angle_to_cell - robot_orient
        
        while angle_diff > math.pi:
            angle_diff -= 2 * math.pi
        while angle_diff < -math.pi:
            angle_diff += 2 * math.pi
        
        scanning_angle_deg = self.lidar_scanning_angle if self.lidar_scanning_angle else LIDAR_HORIZONTAL_ANGLE
        half_angle_rad = math.radians(scanning_angle_deg / 2)
        
        return abs(angle_diff) <= half_angle_rad


class MapVisualizer(QMainWindow):
    """Ana harita görselleştirme penceresi"""
    
    _instance = None
    _lock = threading.Lock()
    
    def __init__(self, grid_size_x: int, grid_size_y: int, 
                 initial_width: int = None, initial_height: int = None,
                 position_x: int = 0, position_y: int = 50):
        super().__init__()
        
        self.grid_size_x = grid_size_x
        self.grid_size_y = grid_size_y
        
        # Simülasyon durumu
        self.is_running = False
        self.is_paused = False
        self.simulation_timer = None
        
        # Callback fonksiyonları
        self.start_callback = None
        self.pause_callback = None
        self.stop_callback = None
        self.update_callback = None
        self.create_task_callback = None  # Görev oluşturma callback'i
        self.get_tasks_callback = None  # Görevleri almak için callback
        self.delete_task_callback = None  # Görev silme callback'i
        
        self.setWindowTitle("CoppeliaSim - Çoklu Robot Görev Paylaşım Sistemi")
        
        # Ana widget
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        
        # Ana layout
        main_layout = QVBoxLayout()
        central_widget.setLayout(main_layout)
        
        # Splitter: Haritalar ve Görev Paneli yan yana
        splitter = QSplitter(Qt.Horizontal)
        main_layout.addWidget(splitter, 1)  # Stretch=1: Haritalar pencere ile birlikte büyüsün
        
        # ===== İKİLİ HARİTA CONTAINER =====
        maps_container = QWidget()
        maps_layout = QHBoxLayout()
        maps_layout.setSpacing(10)
        maps_container.setLayout(maps_layout)
        
        # ----- ANA HARİTA (Sol) -----
        main_map_widget = QWidget()
        main_map_widget.setMinimumWidth(250)  # Minimum genişlik
        main_map_layout = QVBoxLayout()
        main_map_layout.setContentsMargins(0, 0, 0, 0)
        main_map_widget.setLayout(main_map_layout)
        
        # Ana Harita Canvas
        self.main_canvas = MainMapCanvas(grid_size_x, grid_size_y)
        main_map_layout.addWidget(self.main_canvas, 1)  # Stretch ile genişle
        
        maps_layout.addWidget(main_map_widget, 1)  # Eşit stretch faktörü
        
        # ----- LOCAL HARİTA (Sağ) -----
        local_map_widget = QWidget()
        local_map_widget.setMinimumWidth(250)  # Minimum genişlik
        local_map_layout = QVBoxLayout()
        local_map_layout.setContentsMargins(0, 0, 0, 0)
        local_map_widget.setLayout(local_map_layout)
        
        # Local Harita Canvas
        self.local_canvas = LocalMapCanvas(grid_size_x, grid_size_y)
        local_map_layout.addWidget(self.local_canvas, 1)  # Stretch ile genişle
        
        maps_layout.addWidget(local_map_widget, 1)  # Eşit stretch faktörü
        
        # Eski canvas referansı için uyumluluk - bağımsız canvas (Local Harita'yı etkilememek için)
        # Bu canvas görünmez ama eski kodun çağrılarını yakalar
        self._legacy_canvas = MapCanvas(grid_size_x, grid_size_y)
        self.canvas = self._legacy_canvas
        
        splitter.addWidget(maps_container)
        
        # Görev Atama Paneli (her zaman görünür)
        task_panel = self._create_task_panel()
        splitter.addWidget(task_panel)
        
        # Debug paneli (sadece DEBUG_MODE = True ise göster)
        self.debug_panel = None
        self.debug_text = None
        if DEBUG_MODE:
            debug_panel = QWidget()
            debug_layout = QVBoxLayout()
            debug_panel.setLayout(debug_layout)
            debug_panel.setMaximumWidth(350)
            debug_panel.setMinimumWidth(300)
            
            # Debug başlık
            debug_title = QLabel("🔍 Debug Paneli - Engel İşlemleri")
            debug_title.setFont(QFont('Arial', 12, QFont.Bold))
            debug_title.setStyleSheet("background-color: #2196F3; color: white; padding: 5px; border-radius: 3px;")
            debug_layout.addWidget(debug_title)
            
            # Debug text area
            self.debug_text = QTextEdit()
            self.debug_text.setReadOnly(True)
            self.debug_text.setFont(QFont('Courier', 9))
            self.debug_text.setStyleSheet("""
                QTextEdit {
                    background-color: #f5f5f5;
                    border: 1px solid #ccc;
                    border-radius: 3px;
                }
            """)
            debug_layout.addWidget(self.debug_text)
            
            splitter.addWidget(debug_panel)
            self.debug_panel = debug_panel
            splitter.setSizes([900, 350, 300])  # Haritalar, Görev, Debug
        else:
            # DEBUG_MODE kapalıysa haritalar ve görev paneli
            splitter.setSizes([900, 350])  # Haritalar, Görev Paneli
        
        # Butonlar için horizontal layout
        button_layout = QHBoxLayout()
        
        # Başlatma butonu
        self.start_button = QPushButton("Simulasyonu Baslat")
        self.start_button.setFixedHeight(40)
        self.start_button.setStyleSheet("""
            QPushButton {
                background-color: #4CAF50;
                color: white;
                font-size: 14px;
                font-weight: bold;
                border: none;
                border-radius: 5px;
            }
            QPushButton:hover {
                background-color: #45a049;
            }
            QPushButton:disabled {
                background-color: #cccccc;
                color: #666666;
            }
        """)
        self.start_button.clicked.connect(self.on_start_clicked)
        button_layout.addWidget(self.start_button)
        
        # Duraklat/Devam butonu
        self.pause_button = QPushButton("Duraklat")
        self.pause_button.setFixedHeight(40)
        self.pause_button.setStyleSheet("""
            QPushButton {
                background-color: #FF9800;
                color: white;
                font-size: 14px;
                font-weight: bold;
                border: none;
                border-radius: 5px;
            }
            QPushButton:hover {
                background-color: #e68900;
            }
            QPushButton:disabled {
                background-color: #cccccc;
                color: #666666;
            }
        """)
        self.pause_button.clicked.connect(self.on_pause_clicked)
        self.pause_button.setEnabled(False)
        button_layout.addWidget(self.pause_button)
        
        # Kapatma butonu
        self.stop_button = QPushButton("Durdur ve Kapat")
        self.stop_button.setFixedHeight(40)
        self.stop_button.setStyleSheet("""
            QPushButton {
                background-color: #f44336;
                color: white;
                font-size: 14px;
                font-weight: bold;
                border: none;
                border-radius: 5px;
            }
            QPushButton:hover {
                background-color: #da190b;
            }
            QPushButton:disabled {
                background-color: #cccccc;
                color: #666666;
            }
        """)
        self.stop_button.clicked.connect(self.on_stop_clicked)
        self.stop_button.setEnabled(False)
        button_layout.addWidget(self.stop_button)
        
        main_layout.addLayout(button_layout)
        
        # Görev listesi paneli (haritanın altında) - Menü tarzında
        task_list_group = QGroupBox("Görev Listesi")
        task_list_group.setStyleSheet("""
            QGroupBox {
                font-size: 12px;
                font-weight: bold;
                border: 2px solid #9C27B0;
                border-radius: 8px;
                margin-top: 10px;
                padding-top: 10px;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 10px;
                padding: 0 5px;
                color: #9C27B0;
            }
        """)
        task_list_layout = QVBoxLayout()
        
        # Scroll area for task cards
        self.task_scroll_area = QScrollArea()
        self.task_scroll_area.setWidgetResizable(True)
        self.task_scroll_area.setMinimumHeight(80)  # Minimum yükseklik
        self.task_scroll_area.setStyleSheet("""
            QScrollArea {
                background-color: #f8f9fa;
                border: none;
                border-radius: 5px;
            }
            QScrollBar:vertical {
                border: none;
                background: #f0f0f0;
                width: 10px;
                border-radius: 5px;
            }
            QScrollBar::handle:vertical {
                background: #9C27B0;
                border-radius: 5px;
                min-height: 20px;
            }
            QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {
                height: 0px;
            }
        """)
        
        # Task cards container
        self.task_cards_container = QWidget()
        self.task_cards_layout = QVBoxLayout()
        self.task_cards_layout.setSpacing(8)
        self.task_cards_layout.setContentsMargins(5, 5, 5, 5)
        self.task_cards_container.setLayout(self.task_cards_layout)
        self.task_scroll_area.setWidget(self.task_cards_container)
        
        # Empty message label
        self.empty_task_label = QLabel("🔍 Henüz görev yok. Görev atama panelinden görev oluşturabilirsiniz.")
        self.empty_task_label.setStyleSheet("""
            QLabel {
                color: #666;
                font-size: 11px;
                padding: 20px;
            }
        """)
        self.empty_task_label.setAlignment(Qt.AlignCenter)
        self.task_cards_layout.addWidget(self.empty_task_label)
        
        task_list_layout.addWidget(self.task_scroll_area)
        task_list_group.setLayout(task_list_layout)
        task_list_group.setMinimumHeight(100)  # Minimum yükseklik
        task_list_group.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        main_layout.addWidget(task_list_group, 1)  # Stretch=1: Pencere ile birlikte büyüsün
        
        # Başlangıç pencere boyutu (ikili harita için daha geniş)
        if initial_width is None:
            if DEBUG_MODE:
                initial_width = min(1500, grid_size_x * 12 + 550)  # İkili harita + Debug paneli
            else:
                initial_width = min(1300, grid_size_x * 12 + 350)  # İkili harita için
        if initial_height is None:
            initial_height = min(900, grid_size_y * 8 + 250)  # Butonlar için ekstra yükseklik
        
        self.resize(initial_width, initial_height)
        
        # Pencereyi belirtilen konuma yerleştir
        self.move(position_x, position_y)
        
    @classmethod
    def get_instance(cls, grid_size_x: int = 75, grid_size_y: int = 75,
                    initial_width: int = None, initial_height: int = None,
                    position_x: int = 0, position_y: int = 50):
        """Singleton pattern - tek bir pencere instance'ı"""
        if cls._instance is None:
            with cls._lock:
                if cls._instance is None:
                    cls._instance = cls(grid_size_x, grid_size_y, 
                                      initial_width, initial_height,
                                      position_x, position_y)
        return cls._instance
    
    def _on_robot_selected(self, robot_id: str):
        """Robot seçildiğinde çağrılır"""
        if robot_id:
            self.local_canvas.set_selected_robot(robot_id)
    
    def update_robot_selector(self, robot_ids: list):
        """Robot seçici dropdown'ı güncelle - sadece liste değiştiğinde"""
        current_items = [self.robot_selector.itemText(i) for i in range(self.robot_selector.count())]
        
        # Liste değişmediyse hiçbir şey yapma
        if current_items == robot_ids:
            return
        
        current_selection = self.robot_selector.currentText()
        
        # Mevcut itemları temizle
        self.robot_selector.blockSignals(True)
        self.robot_selector.clear()
        
        # Yeni robotları ekle
        for robot_id in robot_ids:
            self.robot_selector.addItem(robot_id)
        
        # Önceki seçimi koru (mümkünse)
        if current_selection in robot_ids:
            self.robot_selector.setCurrentText(current_selection)
        elif robot_ids:
            self.robot_selector.setCurrentIndex(0)
        
        self.robot_selector.blockSignals(False)
    
    def get_selected_robot(self) -> str:
        """Seçili robot ID'sini döndür"""
        return self.robot_selector.currentText()
    
    def _create_task_panel(self) -> QWidget:
        """Görev atama paneli oluştur"""
        task_panel = QWidget()
        task_panel.setMaximumWidth(400)
        task_panel.setMinimumWidth(300)
        task_layout = QVBoxLayout()
        task_panel.setLayout(task_layout)
        
        # Başlık
        task_title = QLabel("Görev Atama Paneli")
        task_title.setFont(QFont('Arial', 12, QFont.Bold))
        task_title.setStyleSheet("background-color: #9C27B0; color: white; padding: 5px; border-radius: 3px;")
        task_layout.addWidget(task_title)
        
        # Görev tipi seçimi
        task_type_group = QGroupBox("Görev Tipi")
        task_type_layout = QVBoxLayout()
        self.task_type_group = QButtonGroup()
        
        self.task_goto_radio = QRadioButton("GOTO - Seçilen noktaya git")
        self.task_deliver_radio = QRadioButton("DELIVER - A'dan B'ye taşı")
        self.task_return_radio = QRadioButton("RETURN - Git ve geri dön")
        self.task_patrol_radio = QRadioButton("PATROL - Noktalar arasında dolan")
        
        self.task_type_group.addButton(self.task_goto_radio, 0)
        self.task_type_group.addButton(self.task_deliver_radio, 1)
        self.task_type_group.addButton(self.task_return_radio, 2)
        self.task_type_group.addButton(self.task_patrol_radio, 3)
        
        self.task_goto_radio.setChecked(True)  # Varsayılan
        
        task_type_layout.addWidget(self.task_goto_radio)
        task_type_layout.addWidget(self.task_deliver_radio)
        task_type_layout.addWidget(self.task_return_radio)
        task_type_layout.addWidget(self.task_patrol_radio)
        task_type_group.setLayout(task_type_layout)
        task_layout.addWidget(task_type_group)
        
        # GOTO / RETURN koordinatları
        goto_group = QGroupBox("Hedef Koordinatı")
        goto_layout = QVBoxLayout()
        goto_h1 = QHBoxLayout()
        goto_h1.addWidget(QLabel("X:"))
        self.goto_x_input = QLineEdit()
        self.goto_x_input.setPlaceholderText("Haritaya tıklayın veya girin")
        goto_h1.addWidget(self.goto_x_input)
        goto_h2 = QHBoxLayout()
        goto_h2.addWidget(QLabel("Y:"))
        self.goto_y_input = QLineEdit()
        self.goto_y_input.setPlaceholderText("Haritaya tıklayın veya girin")
        goto_h2.addWidget(self.goto_y_input)
        goto_layout.addLayout(goto_h1)
        goto_layout.addLayout(goto_h2)
        goto_group.setLayout(goto_layout)
        task_layout.addWidget(goto_group)
        self.goto_group = goto_group
        
        # DELIVER koordinatları
        deliver_group = QGroupBox("DELIVER Koordinatları")
        deliver_layout = QVBoxLayout()
        deliver_h1 = QHBoxLayout()
        deliver_h1.addWidget(QLabel("Pickup X:"))
        self.deliver_pickup_x = QLineEdit()
        self.deliver_pickup_x.setPlaceholderText("Alış X")
        deliver_h1.addWidget(self.deliver_pickup_x)
        deliver_h2 = QHBoxLayout()
        deliver_h2.addWidget(QLabel("Pickup Y:"))
        self.deliver_pickup_y = QLineEdit()
        self.deliver_pickup_y.setPlaceholderText("Alış Y")
        deliver_h2.addWidget(self.deliver_pickup_y)
        deliver_h3 = QHBoxLayout()
        deliver_h3.addWidget(QLabel("Delivery X:"))
        self.deliver_delivery_x = QLineEdit()
        self.deliver_delivery_x.setPlaceholderText("Teslim X")
        deliver_h3.addWidget(self.deliver_delivery_x)
        deliver_h4 = QHBoxLayout()
        deliver_h4.addWidget(QLabel("Delivery Y:"))
        self.deliver_delivery_y = QLineEdit()
        self.deliver_delivery_y.setPlaceholderText("Teslim Y")
        deliver_h4.addWidget(self.deliver_delivery_y)
        deliver_layout.addLayout(deliver_h1)
        deliver_layout.addLayout(deliver_h2)
        deliver_layout.addLayout(deliver_h3)
        deliver_layout.addLayout(deliver_h4)
        deliver_group.setLayout(deliver_layout)
        task_layout.addWidget(deliver_group)
        self.deliver_group = deliver_group
        deliver_group.setVisible(False)
        
        # PATROL waypoint'leri
        patrol_group = QGroupBox("PATROL Waypoint'leri")
        patrol_layout = QVBoxLayout()
        self.patrol_waypoints_list = QTextEdit()
        self.patrol_waypoints_list.setPlaceholderText("Her satıra bir waypoint (x, y)\nÖrnek:\n-5.0, -3.0\n-5.0, 3.0\n5.0, 3.0\n5.0, -3.0")
        self.patrol_waypoints_list.setMaximumHeight(150)
        patrol_layout.addWidget(self.patrol_waypoints_list)
        patrol_group.setLayout(patrol_layout)
        task_layout.addWidget(patrol_group)
        self.patrol_group = patrol_group
        patrol_group.setVisible(False)
        
        # Görev tipine göre panel göster/gizle
        def on_task_type_changed():
            task_type = self.task_type_group.checkedId()
            self.goto_group.setVisible(task_type in [0, 2])  # GOTO veya RETURN
            self.deliver_group.setVisible(task_type == 1)  # DELIVER
            self.patrol_group.setVisible(task_type == 3)  # PATROL
        
        self.task_type_group.buttonClicked.connect(on_task_type_changed)
        
        # Öncelik
        priority_group = QGroupBox("Öncelik")
        priority_layout = QVBoxLayout()
        priority_h = QHBoxLayout()
        priority_h.addWidget(QLabel("Öncelik:"))
        self.priority_input = QSpinBox()
        self.priority_input.setMinimum(0)
        self.priority_input.setMaximum(10)
        self.priority_input.setValue(0)
        priority_h.addWidget(self.priority_input)
        priority_layout.addLayout(priority_h)
        priority_group.setLayout(priority_layout)
        task_layout.addWidget(priority_group)
        
        # Mouse ile koordinat seçimi butonu
        select_coord_btn = QPushButton("Haritadan Seç")
        select_coord_btn.setStyleSheet("""
            QPushButton {
                background-color: #2196F3;
                color: white;
                font-size: 12px;
                padding: 5px;
                border-radius: 3px;
            }
            QPushButton:hover {
                background-color: #0b7dda;
            }
        """)
        select_coord_btn.clicked.connect(self._enable_coordinate_selection)
        task_layout.addWidget(select_coord_btn)
        self.select_coord_btn = select_coord_btn
        
        # Koordinat seçimi modu
        self.coordinate_selection_mode = False
        self.coordinate_selection_target = None  # 'goto', 'pickup', 'delivery', 'patrol'
        
        # Görev oluştur butonu
        create_task_btn = QPushButton("Görev Oluştur")
        create_task_btn.setStyleSheet("""
            QPushButton {
                background-color: #4CAF50;
                color: white;
                font-size: 14px;
                font-weight: bold;
                padding: 10px;
                border-radius: 5px;
            }
            QPushButton:hover {
                background-color: #45a049;
            }
        """)
        create_task_btn.clicked.connect(self._create_task)
        task_layout.addWidget(create_task_btn)
        
        # Yerel Harita Robot Seçimi
        robot_selector_group = QGroupBox("Yerel Harita Robotu")
        robot_selector_group.setStyleSheet("""
            QGroupBox {
                font-size: 11px;
                font-weight: bold;
                border: 2px solid #673AB7;
                border-radius: 5px;
                margin-top: 8px;
                padding-top: 5px;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 8px;
                padding: 0 3px;
                color: #673AB7;
            }
        """)
        robot_selector_layout = QHBoxLayout()
        robot_selector_layout.setContentsMargins(5, 5, 5, 5)
        self.robot_selector = QComboBox()
        self.robot_selector.setMinimumWidth(120)
        self.robot_selector.setStyleSheet("""
            QComboBox {
                background-color: #f5f5f5;
                border: 2px solid #673AB7;
                border-radius: 5px;
                padding: 5px 10px;
                font-size: 11px;
                font-weight: bold;
            }
            QComboBox:hover {
                border-color: #9C27B0;
            }
            QComboBox::drop-down {
                border: none;
                width: 20px;
            }
            QComboBox::down-arrow {
                image: none;
                border-left: 5px solid transparent;
                border-right: 5px solid transparent;
                border-top: 6px solid #673AB7;
                margin-right: 5px;
            }
        """)
        self.robot_selector.currentTextChanged.connect(self._on_robot_selected)
        robot_selector_layout.addWidget(self.robot_selector)
        robot_selector_group.setLayout(robot_selector_layout)
        task_layout.addWidget(robot_selector_group)
        
        task_layout.addStretch()
        
        return task_panel
    
    def _enable_coordinate_selection(self):
        """Koordinat seçimi modunu etkinleştir"""
        task_type = self.task_type_group.checkedId()
        self.coordinate_selection_mode = True
        self.select_coord_btn.setText("Seçim Modu Aktif - Haritaya Tıklayın")
        self.select_coord_btn.setStyleSheet("""
            QPushButton {
                background-color: #FF9800;
                color: white;
                font-size: 12px;
                padding: 5px;
                border-radius: 3px;
            }
        """)
        
        # Görev tipine göre hedef belirle
        if task_type == 0:  # GOTO
            self.coordinate_selection_target = 'goto'
        elif task_type == 1:  # DELIVER
            # Pickup veya delivery hangisi boşsa onu seç
            if not self.deliver_pickup_x.text():
                self.coordinate_selection_target = 'pickup'
            elif not self.deliver_delivery_x.text():
                self.coordinate_selection_target = 'delivery'
            else:
                self.coordinate_selection_target = 'pickup'  # Varsayılan pickup
        elif task_type == 2:  # RETURN
            self.coordinate_selection_target = 'goto'
        elif task_type == 3:  # PATROL
            self.coordinate_selection_target = 'patrol'
    
    def _on_map_click(self, x: float, y: float):
        """Haritaya tıklandığında çağrılır"""
        if not self.coordinate_selection_mode:
            return
        
        # Koordinatları ilgili alana yaz
        if self.coordinate_selection_target == 'goto':
            self.goto_x_input.setText(f"{x:.2f}")
            self.goto_y_input.setText(f"{y:.2f}")
        elif self.coordinate_selection_target == 'pickup':
            self.deliver_pickup_x.setText(f"{x:.2f}")
            self.deliver_pickup_y.setText(f"{y:.2f}")
            # Pickup dolduruldu, bir sonraki delivery olacak
            self.coordinate_selection_target = 'delivery'
        elif self.coordinate_selection_target == 'delivery':
            self.deliver_delivery_x.setText(f"{x:.2f}")
            self.deliver_delivery_y.setText(f"{y:.2f}")
        elif self.coordinate_selection_target == 'patrol':
            # Waypoint listesine ekle
            current_text = self.patrol_waypoints_list.toPlainText()
            if current_text and not current_text.endswith('\n'):
                current_text += '\n'
            current_text += f"{x:.2f}, {y:.2f}"
            self.patrol_waypoints_list.setPlainText(current_text)
        
        # Seçim modunu kapat
        self.coordinate_selection_mode = False
        self.select_coord_btn.setText("Haritadan Seç")
        self.select_coord_btn.setStyleSheet("""
            QPushButton {
                background-color: #2196F3;
                color: white;
                font-size: 12px;
                padding: 5px;
                border-radius: 3px;
            }
            QPushButton:hover {
                background-color: #0b7dda;
            }
        """)
    
    def _create_task(self):
        """Görev oluştur"""
        if not self.create_task_callback:
            QMessageBox.warning(self, "Hata", "Görev oluşturma callback'i ayarlanmamış!")
            return
        
        task_type = self.task_type_group.checkedId()
        priority = self.priority_input.value()
        
        try:
            if task_type == 0:  # GOTO
                x = float(self.goto_x_input.text())
                y = float(self.goto_y_input.text())
                self.create_task_callback('goto', {'x': x, 'y': y, 'priority': priority})
                
            elif task_type == 1:  # DELIVER
                pickup_x = float(self.deliver_pickup_x.text())
                pickup_y = float(self.deliver_pickup_y.text())
                delivery_x = float(self.deliver_delivery_x.text())
                delivery_y = float(self.deliver_delivery_y.text())
                self.create_task_callback('deliver', {
                    'pickup_x': pickup_x, 'pickup_y': pickup_y,
                    'delivery_x': delivery_x, 'delivery_y': delivery_y,
                    'priority': priority
                })
                
            elif task_type == 2:  # RETURN
                x = float(self.goto_x_input.text())
                y = float(self.goto_y_input.text())
                self.create_task_callback('return', {'x': x, 'y': y, 'priority': priority})
                
            elif task_type == 3:  # PATROL
                waypoints_text = self.patrol_waypoints_list.toPlainText()
                waypoints = []
                for line in waypoints_text.strip().split('\n'):
                    line = line.strip()
                    if line and ',' in line:
                        parts = line.split(',')
                        if len(parts) == 2:
                            try:
                                wx = float(parts[0].strip())
                                wy = float(parts[1].strip())
                                waypoints.append((wx, wy))
                            except ValueError:
                                pass
                
                if len(waypoints) < 2:
                    QMessageBox.warning(self, "Hata", "PATROL görevi için en az 2 waypoint gereklidir!")
                    return
                
                self.create_task_callback('patrol', {'waypoints': waypoints, 'priority': priority})
            
            QMessageBox.information(self, "Başarılı", "Görev başarıyla oluşturuldu!")
            
        except ValueError as e:
            QMessageBox.warning(self, "Hata", f"Geçersiz koordinat değeri: {e}")
        except Exception as e:
            QMessageBox.critical(self, "Hata", f"Görev oluşturulurken hata: {e}")
    
    def set_callbacks(self, start_callback: Callable = None, 
                     pause_callback: Callable = None,
                     stop_callback: Callable = None,
                     update_callback: Callable = None,
                     create_task_callback: Callable = None,
                     get_tasks_callback: Callable = None,
                     delete_task_callback: Callable = None):
        """Simülasyon kontrol callback'lerini ayarla"""
        self.start_callback = start_callback
        self.pause_callback = pause_callback
        self.stop_callback = stop_callback
        self.update_callback = update_callback
        self.create_task_callback = create_task_callback
        self.get_tasks_callback = get_tasks_callback
        self.delete_task_callback = delete_task_callback
        
        # Harita click callback'ini Ana Harita'ya bağla (koordinat seçimi için)
        if create_task_callback:
            self.main_canvas.set_click_callback(self._on_map_click)
    
    def update_task_list(self, tasks: list = None):
        """Görev listesini güncelle - Kart tarzında menü"""
        if tasks is None:
            if self.get_tasks_callback:
                tasks = self.get_tasks_callback()
            else:
                return
        
        # Mevcut kartları temizle
        while self.task_cards_layout.count() > 0:
            item = self.task_cards_layout.takeAt(0)
            widget = item.widget()
            if widget:
                widget.deleteLater()
        
        if not tasks:
            # Görev yoksa mesaj göster
            empty_label = QLabel("Henüz görev yok. Görev atama panelinden görev oluşturabilirsiniz.")
            empty_label.setStyleSheet("""
                QLabel {
                    color: #666;
                    font-size: 11px;
                    padding: 20px;
                }
            """)
            empty_label.setAlignment(Qt.AlignCenter)
            self.task_cards_layout.addWidget(empty_label)
            return
        
        # Her görev için kart oluştur
        for task in tasks:
            card = self._create_task_card(task)
            self.task_cards_layout.addWidget(card)
        
        # Boşluk ekle
        self.task_cards_layout.addStretch()
    
    def _create_task_card(self, task):
        """Tek bir görev kartı oluştur - TEK SATIR formatında"""
        # Durum renkleri ve ikonları
        status_config = {
            "pending": {"color": "#FF9800", "icon": "⏳", "text": "Bekliyor", "bg": "#fff3e0"},
            "in_progress": {"color": "#2196F3", "icon": "▶️", "text": "İşleniyor", "bg": "#e3f2fd"},
            "assigned": {"color": "#9C27B0", "icon": "📋", "text": "Atandı", "bg": "#f3e5f5"},
            "completed": {"color": "#4CAF50", "icon": "✅", "text": "Tamamlandı", "bg": "#e8f5e9"},
            "failed": {"color": "#f44336", "icon": "❌", "text": "Hata", "bg": "#ffebee"}
        }
        
        status = task.status.value
        config = status_config.get(status, {"color": "#666", "icon": "❓", "text": status, "bg": "#f5f5f5"})
        
        # Görev tipi ikonları
        task_type_icons = {
            "goto": "📍",
            "deliver": "📦",
            "return": "🔄",
            "patrol": "🚶"
        }
        task_icon = task_type_icons.get(task.task_type.value, "📋")
        
        # Ana kart frame - yatay tek satır
        card = QFrame()
        card.setFrameStyle(QFrame.StyledPanel)
        card.setFixedHeight(36)  # Sabit yükseklik
        card.setStyleSheet(f"""
            QFrame {{
                background-color: {config['bg']};
                border: 1px solid {config['color']};
                border-radius: 4px;
                padding: 2px;
            }}
        """)
        
        card_layout = QHBoxLayout()
        card_layout.setContentsMargins(6, 2, 6, 2)
        card_layout.setSpacing(8)
        card.setLayout(card_layout)
        
        # Tek satırda tüm bilgiler
        # Format: [ID] TİP | Hedef | Durum | Öncelik
        target_text = f"({task.target_position[0]:.1f}, {task.target_position[1]:.1f})"
        info_text = f"{task_icon} [{task.task_id}] {task.task_type.value.upper()} | {target_text} | {config['icon']} {config['text']} | P{task.priority}"
        
        info_label = QLabel(info_text)
        info_label.setStyleSheet(f"""
            QLabel {{
                font-size: 11px;
                color: #333;
            }}
        """)
        card_layout.addWidget(info_label, stretch=1)
        
        # Silme butonu - küçük
        delete_btn = QPushButton("✕")
        delete_btn.setFixedSize(22, 22)
        delete_btn.setToolTip(f"Görev {task.task_id} sil")
        delete_btn.setStyleSheet("""
            QPushButton {
                background-color: #f44336;
                color: white;
                border: none;
                border-radius: 11px;
                font-size: 12px;
                font-weight: bold;
            }
            QPushButton:hover {
                background-color: #d32f2f;
            }
        """)
        
        # Silme işlemi için callback
        task_id = task.task_id
        delete_btn.clicked.connect(lambda checked, tid=task_id: self._delete_task(tid))
        card_layout.addWidget(delete_btn)
        
        return card
    
    def _delete_task(self, task_id: str):
        """Görevi sil"""
        if not self.delete_task_callback:
            QMessageBox.warning(self, "Hata", "Görev silme callback'i ayarlanmamış!")
            return
        
        # Onay iste
        reply = QMessageBox.question(
            self, 
            "Görev Sil", 
            f"Görev '{task_id}' silinsin mi?",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No
        )
        
        if reply == QMessageBox.Yes:
            if self.delete_task_callback(task_id):
                self.update_task_list()
                self.update_task_goals_on_map()
                QMessageBox.information(self, "Başarılı", f"Görev '{task_id}' silindi.")
            else:
                QMessageBox.warning(self, "Hata", f"Görev '{task_id}' silinemedi!")
    
    def update_task_goals_on_map(self):
        """Haritada görev hedeflerini güncelle - sadece aktif görevler (pending ve in_progress)"""
        if not self.get_tasks_callback:
            return
        
        tasks = self.get_tasks_callback()
        task_goals = set()
        
        for task in tasks:
            # Sadece aktif görevleri göster (pending ve in_progress)
            if task.status.value not in ["pending", "in_progress"]:
                continue
            
            if task.task_type.value == "goto":
                grid_x, grid_y = self.canvas.world_to_grid(task.target_position[0], task.target_position[1])
                task_goals.add((grid_x, grid_y))
            elif task.task_type.value == "deliver":
                # Pickup ve delivery pozisyonları - sadece henüz tamamlanmamışsa
                if not task.has_picked_up:
                    # Pickup aşaması
                    pickup_grid = self.canvas.world_to_grid(task.pickup_position[0], task.pickup_position[1])
                    task_goals.add(pickup_grid)
                else:
                    # Delivery aşaması
                    delivery_grid = self.canvas.world_to_grid(task.delivery_position[0], task.delivery_position[1])
                    task_goals.add(delivery_grid)
            elif task.task_type.value == "return":
                # Hedef pozisyonu - sadece henüz hedefe ulaşılmamışsa
                if not task.has_reached_destination:
                    dest_grid = self.canvas.world_to_grid(task.target_position[0], task.target_position[1])
                    task_goals.add(dest_grid)
            elif task.task_type.value == "patrol":
                # Tüm waypoint'ler (PATROL sürekli döngüde)
                for waypoint in task.waypoints:
                    wp_grid = self.canvas.world_to_grid(waypoint[0], waypoint[1])
                    task_goals.add(wp_grid)
        
        # Haritaları güncelle - sadece Ana Harita'da hedefler gösterilsin
        self.main_canvas.task_goals = task_goals
        self.main_canvas.update()
        # Local Harita'da hedefler gösterilmez (sadece seçili robotun verileri)
        self.local_canvas.task_goals = set()
        self.local_canvas.update()
        # Geriye uyumluluk
        self.canvas.task_goals = task_goals
    
    def on_start_clicked(self):
        """Başlatma butonu tıklandığında"""
        if not self.is_running:
            self.is_running = True
            self.is_paused = False
            
            # Buton durumlarını güncelle
            self.start_button.setEnabled(False)
            self.pause_button.setEnabled(True)
            self.stop_button.setEnabled(True)
            
            # Başlatma callback'ini çağır
            if self.start_callback:
                self.start_callback()
            
            # Simülasyon döngüsünü başlat
            if self.update_callback:
                self.simulation_timer = QTimer()
                self.simulation_timer.timeout.connect(self.simulation_step)
                self.simulation_timer.start(20)  # 20ms = 50Hz
    
    def on_pause_clicked(self):
        """Duraklat/Devam butonu tıklandığında"""
        if self.is_running:
            self.is_paused = not self.is_paused
            
            if self.is_paused:
                self.pause_button.setText("Devam Ettir")
                self.pause_button.setStyleSheet("""
                    QPushButton {
                        background-color: #2196F3;
                        color: white;
                        font-size: 14px;
                        font-weight: bold;
                        border: none;
                        border-radius: 5px;
                    }
                    QPushButton:hover {
                        background-color: #0b7dda;
                    }
                """)
                if self.simulation_timer:
                    self.simulation_timer.stop()
            else:
                self.pause_button.setText("Duraklat")
                self.pause_button.setStyleSheet("""
                    QPushButton {
                        background-color: #FF9800;
                        color: white;
                        font-size: 14px;
                        font-weight: bold;
                        border: none;
                        border-radius: 5px;
                    }
                    QPushButton:hover {
                        background-color: #e68900;
                    }
                """)
                if self.simulation_timer:
                    self.simulation_timer.start(20)
            
            # Pause callback'ini çağır
            if self.pause_callback:
                self.pause_callback(self.is_paused)
    
    def on_stop_clicked(self):
        """Durdur ve Kapat butonu tıklandığında"""
        if self.is_running:
            self.is_running = False
            self.is_paused = False
            
            # Timer'ı durdur
            if self.simulation_timer:
                self.simulation_timer.stop()
                self.simulation_timer = None
            
            # Stop callback'ini çağır
            if self.stop_callback:
                self.stop_callback()
            
            # Pencereyi kapat
            self.close()
    
    def simulation_step(self):
        """Simülasyon adımı (timer callback)"""
        if self.is_running and not self.is_paused:
            if self.update_callback:
                # False dönerse simülasyon tamamlandı
                should_continue = self.update_callback()
                if not should_continue:
                    self.on_stop_clicked()
    
    def update_map(self, obstacle_map: Dict, start_grid: Tuple = None,
                   goal_grid: Tuple = None, path_grids: set = None,
                   robot_id: str = "Robot", status_text: str = "",
                   alt_goal_grid: Tuple = None, debug_info: Dict = None,
                   removed_cells: set = None, lidar_points: List = None,
                   robot_position: Tuple = None, robot_orientation: float = None,
                   lidar_scanning_angle: float = None, lidar_max_range: float = None,
                   task_goals: set = None):
        """Haritayı güncelle"""
        try:
            # Görev hedeflerini güncelle
            if task_goals is None:
                self.update_task_goals_on_map()
                task_goals = self.canvas.task_goals
            
            self.canvas.update_map(obstacle_map, start_grid, goal_grid, 
                                  path_grids, robot_id, status_text, alt_goal_grid, debug_info, removed_cells,
                                  lidar_points, robot_position, robot_orientation, lidar_scanning_angle, lidar_max_range,
                                  task_goals=task_goals)
            
            # Debug bilgilerini göster (sadece DEBUG_MODE aktifse)
            if debug_info and DEBUG_MODE and self.debug_text:
                self.update_debug_panel(debug_info)
        except Exception as e:
            print(f"⚠ GUI canvas güncelleme hatası: {e}")
            import traceback
            traceback.print_exc()
    
    def update_debug_panel(self, debug_info: Dict):
        """Debug panelini güncelle"""
        text = "═══════════════════════════════════════\n"
        text += "📊 ENGEL İŞLEM İSTATİSTİKLERİ\n"
        text += "═══════════════════════════════════════\n\n"
        
        text += f"🔄 İterasyon: {debug_info.get('iteration', 0)}\n"
        text += f"📦 Toplam Engel: {debug_info.get('total_obstacles', 0)} hücre\n\n"
        
        text += "═══════════════════════════════════════\n"
        text += "➕ EKLEME İŞLEMLERİ\n"
        text += "═══════════════════════════════════════\n"
        text += f"Toplam Eklenen: {debug_info.get('obstacles_added', 0)}\n"
        
        last_added = debug_info.get('last_added')
        if last_added:
            text += f"\n📌 Son Eklenen:\n"
            text += f"   Konum: ({last_added.get('x', 0):.2f}, {last_added.get('y', 0):.2f})\n"
            text += f"   Grid: ({last_added.get('grid_x', 0)}, {last_added.get('grid_y', 0)})\n"
            text += f"   Zaman: {last_added.get('time', 'N/A')}\n"
            text += f"   Kaynak: {last_added.get('source', 'N/A')}\n"
        else:
            text += "\n   Henüz engel eklenmedi\n"
        
        text += "\n═══════════════════════════════════════\n"
        text += "➖ KALDIRMA İŞLEMLERİ\n"
        text += "═══════════════════════════════════════\n"
        text += f"Toplam Kaldırılan: {debug_info.get('obstacles_removed', 0)}\n"
        
        last_removed = debug_info.get('last_removed')
        if last_removed:
            text += f"\n📌 Son Kaldırılan:\n"
            text += f"   Konum: ({last_removed.get('x', 0):.2f}, {last_removed.get('y', 0):.2f})\n"
            text += f"   Grid: ({last_removed.get('grid_x', 0)}, {last_removed.get('grid_y', 0)})\n"
            text += f"   Zaman: {last_removed.get('time', 'N/A')}\n"
            text += f"   Kaynak: {last_removed.get('source', 'N/A')}\n"
            if 'count' in last_removed:
                text += f"   Toplu Kaldırma: {last_removed['count']} hücre\n"
        else:
            text += "\n   Henüz engel kaldırılmadı\n"
        
        # Son işlemler geçmişi
        history = debug_info.get('history', [])
        if history:
            text += "\n═══════════════════════════════════════\n"
            text += "📜 SON İŞLEMLER (Son 5)\n"
            text += "═══════════════════════════════════════\n"
            for i, entry in enumerate(history[-5:], 1):
                action = "➕ EKLENDİ" if entry.get('action') == 'add' else "➖ KALDIRILDI"
                text += f"{i}. {action}\n"
                text += f"   {entry.get('time', 'N/A')}\n"
                text += f"   {entry.get('info', '')}\n\n"
        
        self.debug_text.setPlainText(text)
        
    def closeEvent(self, event):
        """Pencere kapatıldığında"""
        # Timer'ı durdur
        if self.simulation_timer:
            self.simulation_timer.stop()
            self.simulation_timer = None
        
        # Stop callback'ini çağır
        if self.stop_callback and self.is_running:
            self.stop_callback()
        
        MapVisualizer._instance = None
        event.accept()


# Global uygulama referansı
_qt_app = None
_visualizer_window = None


def init_visualizer(grid_size_x: int = 75, grid_size_y: int = 75,
                   initial_width: int = None, initial_height: int = None,
                   position_x: int = 0, position_y: int = 50):
    """
    Görselleştirici'yi başlat
    Not: Ana thread'den çağrılmalı
    
    Args:
        grid_size_x: Grid genişliği (hücre sayısı)
        grid_size_y: Grid yüksekliği (hücre sayısı)
        initial_width: Başlangıç pencere genişliği (piksel), None ise otomatik
        initial_height: Başlangıç pencere yüksekliği (piksel), None ise otomatik
        position_x: Pencere X pozisyonu (piksel), varsayılan: 0 (en sol)
        position_y: Pencere Y pozisyonu (piksel), varsayılan: 50 (yukarıdan 50px)
    """
    global _qt_app, _visualizer_window
    
    if _qt_app is None:
        # QApplication zaten varsa kullan
        _qt_app = QApplication.instance()
        if _qt_app is None:
            _qt_app = QApplication(sys.argv)
    
    if _visualizer_window is None:
        _visualizer_window = MapVisualizer.get_instance(grid_size_x, grid_size_y,
                                                       initial_width, initial_height,
                                                       position_x, position_y)
        _visualizer_window.show()
    
    return _visualizer_window


def get_visualizer():
    """Mevcut görselleştirici penceresini al"""
    global _visualizer_window
    return _visualizer_window


def run_gui_loop():
    """GUI event loop'unu başlat (blocking)"""
    global _qt_app
    if _qt_app is not None:
        sys.exit(_qt_app.exec_())


def update_map_display(obstacle_map: Dict, start_grid: Tuple = None,
                       goal_grid: Tuple = None, path_grids: set = None,
                       robot_id: str = "Robot", status_text: str = "",
                       alt_goal_grid: Tuple = None, debug_info: Dict = None,
                       removed_cells: set = None, lidar_points: List = None,
                       robot_position: Tuple = None, robot_orientation: float = None,
                       lidar_scanning_angle: float = None, lidar_max_range: float = None):
    """
    Harita görünümünü güncelle
    
    Args:
        obstacle_map: Engel haritası {(x,y): bool}
        start_grid: Robot grid pozisyonu (x, y)
        goal_grid: Hedef grid pozisyonu (x, y)
        path_grids: Yol grid pozisyonları set{(x,y), ...}
        robot_id: Robot ID'si
        status_text: Durum mesajı
        alt_goal_grid: Alternatif hedef grid pozisyonu (x, y) - turuncu
        debug_info: Debug bilgileri (engel ekleme/kaldırma istatistikleri)
        removed_cells: Kaldırılan hücreler set{(x,y), ...} - mor renkte gösterilecek
        lidar_points: Lidar noktaları [(x, y) veya (x, y, z), ...]
        robot_position: Robot pozisyonu (x, y) - dünya koordinatları
        robot_orientation: Robot yönü (radyan)
        lidar_scanning_angle: Lidar tarama açısı (derece)
        lidar_max_range: Lidar maksimum menzili (metre)
    """
    global _visualizer_window
    
    if _visualizer_window is not None:
        try:
            _visualizer_window.update_map(
                obstacle_map, start_grid, goal_grid, 
                path_grids, robot_id, status_text, alt_goal_grid, debug_info, removed_cells,
                lidar_points, robot_position, robot_orientation, lidar_scanning_angle, lidar_max_range
            )
            
            # Qt event loop'u işle
            if _qt_app is not None:
                _qt_app.processEvents()
        except Exception as e:
            print(f"⚠ GUI güncelleme hatası (update_map_display): {e}")
            import traceback
            traceback.print_exc()
    else:
        print("⚠ GUI penceresi bulunamadı (_visualizer_window is None)")


def show_visualizer():
    """Görselleştirici penceresini göster"""
    global _visualizer_window
    if _visualizer_window is not None:
        _visualizer_window.show()


def close_visualizer():
    """Görselleştirici penceresini kapat"""
    global _visualizer_window, _qt_app
    if _visualizer_window is not None:
        _visualizer_window.close()
        _visualizer_window = None


# Bağımsız test
if __name__ == "__main__":
    app = QApplication(sys.argv)
    
    # Test verisi
    test_obstacle_map = {}
    for i in range(30, 40):
        for j in range(30, 40):
            test_obstacle_map[(i, j)] = True
    
    window = MapVisualizer(75, 75)
    window.update_map(
        test_obstacle_map,
        start_grid=(10, 10),
        goal_grid=(60, 60),
        path_grids={(i, i) for i in range(10, 61)},
        robot_id="Test Robot",
        status_text="Test Durumu - Yol Planlandı"
    )
    window.show()
    
    sys.exit(app.exec_())

