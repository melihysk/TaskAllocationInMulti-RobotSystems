"""
Robot Modülü
Robot Module
"""

import math
import uuid
import time
from typing import Tuple, Optional, List, Dict
from constants import (
    RobotStatus, TaskStatus, TaskType,
    BASE_SPEED, TURN_SPEED_FACTOR, MAX_SPEED, SLOW_SPEED, MAX_TURN_SPEED, MIN_ANGLE_FOR_FULL_SPEED,
    WAYPOINT_THRESHOLD, GOAL_THRESHOLD,
    LIDAR_HORIZONTAL_ANGLE, LIDAR_SCANNING_DENSITY, LIDAR_SAMPLE_RATE, LIDAR_MAX_RANGE,
    LIDAR_OBSTACLE_RADIUS, LIDAR_MIN_DISTANCE, SENSOR_SAFETY_DISTANCE,
    BLOCKED_GOAL_WAIT_TIME, REPLAN_INTERVAL,
    STUCK_THRESHOLD_TIME,
    MAP_UPDATE_INTERVAL
)
from task import Task
from planner import AStarPlanner


class Robot:
    """Bir robotu temsil eden sınıf"""
    
    def __init__(self, sim, robot_name: str, planner: AStarPlanner, robot_id: str = None):
        self.robot_id = robot_id or str(uuid.uuid4())[:8]
        self.robot_name = robot_name
        self.sim = sim
        self.planner = planner
        self.status = RobotStatus.IDLE
        self.current_task = None
        self.current_path = None
        self.waypoint_index = 0
        
        # LIDAR sensör sistemi
        self.lidar_handle = None
        self.lidar_sensor = None  # Actual sensor
        self.lidar_joint = None   # Joint to rotate sensor
        self.last_lidar_points: List[Tuple[float, float, float]] = []
        
        # Reaktif kontrol
        self.last_replan_time = 0
        self.blocked_goal_start_time = None
        self.is_goal_blocked = False
        self.waiting_for_blocked_goal = False
        
        # Alternatif hedef (orijinal hedef bloke olduğunda)
        self.alternative_target = None
        self.original_target = None
        
        # Sıkışma tespiti
        self.stuck_check_time = 0
        self.stuck_check_position = None
        
        # Harita güncelleme sayacı
        self.map_update_counter = 0
        
        # LIDAR tarama sayacı (performans için throttling)
        self.lidar_scan_counter = 0
        self.lidar_scan_interval = 3  # Her adımda LIDAR taraması (daha sık güncelleme)  
        
        # CoppeliaSim handles
        try:
            self.robot_handle = sim.getObject(f'/{robot_name}')
            self.left_motor = sim.getObject(f'/{robot_name}/leftMotor')
            self.right_motor = sim.getObject(f'/{robot_name}/rightMotor')
            
            # LIDAR sensörünü yükle
            self._load_lidar()
            
            print(f"✓ Robot '{robot_name}' (ID: {self.robot_id}) bağlandı")
            lidar_status = "LIDAR yüklendi" if self.lidar_handle else "LIDAR yüklenemedi"
            print(f"  → {lidar_status}")
        except Exception as e:
            print(f"✗ Robot '{robot_name}' bulunamadı: {e}")
            self.status = RobotStatus.ERROR
            raise
            
    def get_position(self) -> Tuple[float, float, float]:
        """Robotun mevcut pozisyonunu al"""
        pos = self.sim.getObjectPosition(self.robot_handle, -1)
        return pos[0], pos[1], pos[2]
    
    def get_2d_position(self) -> Tuple[float, float]:
        """Robotun 2D pozisyonunu al (x, y)"""
        pos = self.get_position()
        return pos[0], pos[1]
    
    def get_orientation(self) -> float:
        """Robotun yönünü al (z ekseni etrafında)"""
        return self.sim.getObjectOrientation(self.robot_handle, -1)[2]
    
    def _load_lidar(self):
        """2D LIDAR sensörünü yükle """
        try:
            # LIDAR base handle
            self.lidar_handle = self.sim.getObject(f'/{self.robot_name}/LaserScanner2D')
            
            # LIDAR sensor ve joint handle'ları
            self.lidar_sensor = self.sim.getObject(f'/{self.robot_name}/LaserScanner2D/sensor')
            self.lidar_joint = self.sim.getObject(f'/{self.robot_name}/LaserScanner2D/joint')
            
            print(f"  ✓ LIDAR sensörü yüklendi: LaserScanner2D")
            print(f"  ✓ LIDAR sensor ve joint bulundu")
                
        except Exception as e:
            print(f"  ✗ LIDAR yüklenemedi: {e}")
            self.lidar_handle = None
            self.lidar_sensor = None
            self.lidar_joint = None
    
    def read_lidar(self) -> List[Tuple[float, float, float]]:
        """
        LIDAR taraması yap - Joint'i döndürerek her açıda sensörü oku
        """
        if self.lidar_sensor is None or self.lidar_joint is None:
            return []
        
        detected_points = []
        
        try:
            # Tarama parametreleri
            horizontal_angle_rad = math.radians(LIDAR_HORIZONTAL_ANGLE)
            pts = int(horizontal_angle_rad * 180 * LIDAR_SCANNING_DENSITY / math.pi) + 1
            
            # Başlangıç açısı (negatif yarı açı)
            angle = -horizontal_angle_rad / 2
            
            # Açı artış miktarı
            step_size = math.pi / (LIDAR_SCANNING_DENSITY * 180)
            
            # Her açıda tarama yap (örnekleme ile - performans için)
            for i in range(pts):
                # Performans için sadece bazı açılarda örnekleme yap
                if i % LIDAR_SAMPLE_RATE != 0 and i != 0 and i != pts - 1:
                    angle += step_size
                    continue
                
                try:
                    # Joint'i bu açıya getir
                    self.sim.setJointPosition(self.lidar_joint, angle)
                    
                    # Sensörü oku (handleProximitySensor kullan - çalışan örnekteki gibi!)
                    result, distance, detected_point, detected_object, detected_normal = \
                        self.sim.handleProximitySensor(self.lidar_sensor)
                    
                    if result > 0:
                        # Global koordinatlara çevir (çalışan örnekteki gibi)
                        sensor_matrix = self.sim.getObjectMatrix(self.lidar_sensor, -1)
                        # sim.multiplyVector kullan (API fonksiyonu)
                        global_point = self.sim.multiplyVector(sensor_matrix, detected_point)
                        
                        detected_points.append(global_point)
                    
                    # Bir sonraki açıya geç
                    angle += step_size
                    
                except Exception as e:
                    # Hata durumunda devam et
                    angle += step_size
                    continue
                    
        except Exception as e:
            print(f"⚠ LIDAR okuma hatası: {e}")
        
        self.last_lidar_points = detected_points
        return detected_points
    
    def detect_obstacles_from_lidar(self, force_scan: bool = False) -> List[Tuple[float, float]]:
        """LIDAR verilerinden engel pozisyonlarını hesapla"""
        obstacles = []
        
        # Performans için tarama sıklığını kontrol et
        self.lidar_scan_counter += 1
        should_scan = force_scan or (self.lidar_scan_counter >= self.lidar_scan_interval)
        
        if should_scan:
            # LIDAR taraması yap (maliyetli işlem)
            self.read_lidar()
            self.lidar_scan_counter = 0
        
        # Son tarama sonuçlarını kullan
        robot_x, robot_y = self.get_2d_position()
        
        for point in self.last_lidar_points:
            # point bir list veya tuple: [x, y, z] veya (x, y, z)
            x = point[0]
            y = point[1]
            
            # Robottan uzaklığı hesapla
            distance = math.sqrt((x - robot_x)**2 + (y - robot_y)**2)
            
            # ÇOK YAKIN OKUMALARI YOKSAY (robot kendini veya zemini görebilir)
            # Ve maksimum menzil içinde olmalı
            if LIDAR_MIN_DISTANCE < distance < LIDAR_MAX_RANGE - 0.1:
                obstacles.append((x, y))
        
        return obstacles
    
    def update_map_with_lidar(self, show_map: bool = False):
        """LIDAR verilerini kullanarak haritayı güncelle"""
        # ÖNEMLİ: Engel kaldırma işlemi için mutlaka güncel LIDAR taraması gerekli
        # Bu yüzden önce mutlaka güncel LIDAR taraması yap
        # force_scan=True ile her zaman tarama yapılır (lidar_scan_interval kontrolü atlanır)
        obstacles = self.detect_obstacles_from_lidar(force_scan=True)
        
        # ÖNCE: LIDAR menzilindeki mevcut engelleri kontrol et ve yoksa sil
        # SADECE LIDAR'ın görüş açısı içindeki engelleri kontrol et
        robot_x, robot_y = self.get_2d_position()
        robot_orientation = self.get_orientation()
        removed_count = self.planner.check_and_remove_obstacles_in_range(
            robot_x, robot_y,
            robot_orientation,  # Robot yönü
            self.last_lidar_points,  # Güncel LIDAR verileri
            LIDAR_MAX_RANGE,
            LIDAR_HORIZONTAL_ANGLE,  # LIDAR görüş açısı
            obstacle_radius=LIDAR_OBSTACLE_RADIUS  # Engel yarıçapı - ekleme ve kaldırma için aynı değer
        )
        
        if removed_count > 0:
            print(f"🗑️  {removed_count} engel haritadan silindi (LIDAR ile tespit edilmedi)")
        
        # SONRA: Yeni engelleri haritaya ekle
        new_obstacles_added = len(obstacles) > 0
        obstacles_added_count = 0
        for obs_x, obs_y in obstacles:
            # Engel eklemeden önce kontrol et (yeni mi?)
            grid_x, grid_y = self.planner.world_to_grid(obs_x, obs_y)
            if not self.planner.obstacle_map.get((grid_x, grid_y), False):
                obstacles_added_count += 1
            self.planner.add_dynamic_obstacle(obs_x, obs_y, LIDAR_OBSTACLE_RADIUS)
        
        # ÖNEMLİ: Yeni engel eklendiyse mevcut rotayı kontrol et
        if new_obstacles_added and self.current_path is not None and self.current_task is not None:
            if not self.is_path_still_valid():
                print(f"⚠️ Yeni engel mevcut rotanın üzerinde, yeniden planlama yapılıyor...")
                
                # Haritayı güncelle ve yeniden planla
                target_x, target_y = self.current_task.target_position
                start_x, start_y = self.get_2d_position()
                
                # Orijinal hedefi sakla (ilk kez ise)
                if self.original_target is None:
                    self.original_target = (target_x, target_y)
                
                # Önce alternatif hedef varsa onun geçerliliğini kontrol et
                if self.alternative_target:
                    alt_grid_x, alt_grid_y = self.planner.world_to_grid(
                        self.alternative_target[0], self.alternative_target[1]
                    )
                    is_alt_target_blocked = not self.planner.is_valid(alt_grid_x, alt_grid_y)
                    
                    if is_alt_target_blocked:
                        print(f"⚠️ Alternatif hedef de bloke oldu, yeniden hesaplanıyor...")
                        # Alternatif hedef bloke, orijinal hedefe göre yeniden hesapla
                        nearest_point = self.planner.find_nearest_reachable_point(
                            start_x, start_y, self.original_target[0], self.original_target[1]
                        )
                        
                        if nearest_point:
                            self.alternative_target = nearest_point
                            
                            # Yeni en yakın noktaya yol planla
                            new_path = self.planner.find_path(start_x, start_y, nearest_point[0], nearest_point[1])
                            
                            if new_path and len(new_path) > 0:
                                self.current_path = new_path
                                self.waypoint_index = 1
                                print(f"🎯 Hedef bloke, en yakın noktaya gidildi: ({nearest_point[0]:.2f}, {nearest_point[1]:.2f})")
                                
                                # Alternatif hedef ile haritayı göster (turuncu)
                                self.planner.print_map(
                                    start_x, start_y, self.original_target[0], self.original_target[1], 
                                    new_path, 
                                    f"{self.robot_id} [YENİ ALTERNATİF HEDEF]",
                                    alt_goal_x=nearest_point[0], alt_goal_y=nearest_point[1]
                                )
                            else:
                                print(f"✗ Yeni en yakın noktaya da yol bulunamadı")
                        else:
                            print(f"✗ Hiçbir ulaşılabilir nokta bulunamadı")
                        
                        # Son yeniden planlama zamanını güncelle
                        self.last_replan_time = time.time()
                        return  # Bu durumda fonksiyondan çık
                
                # Hedefin kendisi geçerli mi kontrol et
                target_grid_x, target_grid_y = self.planner.world_to_grid(target_x, target_y)
                is_target_blocked = not self.planner.is_valid(target_grid_x, target_grid_y)
                
                if is_target_blocked:
                    # Hedef bloke, en yakın ulaşılabilir noktayı bul
                    print(f"⚠ Hedef nokta geçersiz (engel var)!")
                    nearest_point = self.planner.find_nearest_reachable_point(
                        start_x, start_y, target_x, target_y
                    )
                    
                    if nearest_point:
                        # En yakın noktayı alternatif hedef olarak kullan
                        self.alternative_target = nearest_point
                        
                        # En yakın noktaya yol planla
                        new_path = self.planner.find_path(start_x, start_y, nearest_point[0], nearest_point[1])
                        
                        if new_path and len(new_path) > 0:
                            self.current_path = new_path
                            self.waypoint_index = 1
                            print(f"🎯 Hedef bloke, en yakın noktaya gidildi: ({nearest_point[0]:.2f}, {nearest_point[1]:.2f})")
                            
                            # Alternatif hedef ile haritayı göster (turuncu)
                            self.planner.print_map(
                                start_x, start_y, target_x, target_y, 
                                new_path, 
                                f"{self.robot_id} [ALTERNATİF HEDEF]",
                                alt_goal_x=nearest_point[0], alt_goal_y=nearest_point[1]
                            )
                        else:
                            print(f"✗ En yakın noktaya da yol bulunamadı")
                            self.alternative_target = None
                    else:
                        print(f"✗ Yeni yol bulunamadı, mevcut yolda devam ediliyor")
                else:
                    # Hedef geçerli ama yol üzerinde engel var, normal yeniden planlama
                    # Eğer alternatif hedef varsa ona git, yoksa orijinal hedefe
                    if self.alternative_target:
                        new_path = self.planner.find_path(start_x, start_y, 
                                                         self.alternative_target[0], self.alternative_target[1])
                    else:
                        new_path = self.planner.find_path(start_x, start_y, target_x, target_y)
                    
                    if new_path and len(new_path) > 0:
                        self.current_path = new_path
                        self.waypoint_index = 1
                        print(f"✓ Yeni yol bulundu ({len(new_path)} waypoint)")
                    else:
                        print(f"✗ Yeni yol bulunamadı, mevcut yolda devam ediliyor")
                
                # Son yeniden planlama zamanını güncelle
                self.last_replan_time = time.time()
        
        # Robot pozisyonunu al (harita gösterimi için)
        robot_x, robot_y = self.get_2d_position()
        
        # Harita gösterimi (throttling ile)
        if show_map and self.current_task:
            self.map_update_counter += 1
            
            # Her N adımda bir VEYA yeni engel eklendiyse göster
            if new_obstacles_added or (self.map_update_counter % MAP_UPDATE_INTERVAL == 0):
                target_x, target_y = self.current_task.target_position
                status_suffix = "[YENİ ENGEL!]" if new_obstacles_added else "[LIDAR TARAMASI]"
                
                # Alternatif hedef varsa onu da göster (turuncu)
                alt_x, alt_y = None, None
                if self.alternative_target:
                    alt_x, alt_y = self.alternative_target
                
                self.planner.print_map(
                    robot_x, robot_y, target_x, target_y, 
                    self.current_path, 
                    f"{self.robot_id} {status_suffix}",
                    alt_goal_x=alt_x, alt_goal_y=alt_y,
                    lidar_points=self.last_lidar_points,
                    robot_orientation=robot_orientation,
                    lidar_scanning_angle=LIDAR_HORIZONTAL_ANGLE,
                    lidar_max_range=LIDAR_MAX_RANGE
                )
    
    def has_close_obstacle(self) -> bool:
        """Yakın engel var mı kontrol et (LIDAR ile)"""
        if not self.last_lidar_points:
            self.read_lidar()
        
        robot_x, robot_y = self.get_2d_position()
        
        for point in self.last_lidar_points:
            x = point[0]
            y = point[1]
            distance = math.sqrt((x - robot_x)**2 + (y - robot_y)**2)
            if distance < SENSOR_SAFETY_DISTANCE:
                return True
        
        return False
    
    def get_min_lidar_distance(self) -> float:
        """En yakın LIDAR okuma değerini döndür"""
        if not self.last_lidar_points:
            self.read_lidar()
        
        if not self.last_lidar_points:
            return LIDAR_MAX_RANGE
        
        robot_x, robot_y = self.get_2d_position()
        
        min_dist = LIDAR_MAX_RANGE
        for point in self.last_lidar_points:
            x = point[0]
            y = point[1]
            distance = math.sqrt((x - robot_x)**2 + (y - robot_y)**2)
            if distance < min_dist:
                min_dist = distance
        
        return min_dist
    
    def stop(self):
        """Robotu durdur"""
        self.sim.setJointTargetVelocity(self.left_motor, 0)
        self.sim.setJointTargetVelocity(self.right_motor, 0)
        self.status = RobotStatus.IDLE
    
    def assign_task(self, task: Task) -> bool:
        """Robota görev ata"""
        if self.status != RobotStatus.IDLE:
            print(f"⚠ Robot {self.robot_id} meşgul, görev atanamıyor")
            return False
        
        self.current_task = task
        task.assign_to_robot(self.robot_id)
        
        # RETURN görevi için return_position belirtilmediyse robotun mevcut pozisyonunu kullan
        if task.task_type == TaskType.RETURN and task.return_position is None:
            task.return_position = self.get_2d_position()
            print(f"  → RETURN görevi için başlangıç pozisyonu kaydedildi: {task.return_position}")
        
        print(f"✓ Görev {task.task_id} → Robot {self.robot_id} atandı")
        return True
    
    def plan_path_to_target(self, target_x: float, target_y: float, show_map: bool = True) -> bool:
        """Hedefe yol planla"""
        start_x, start_y = self.get_2d_position()
        
        print(f"🗺️  Robot {self.robot_id}: Yol planlanıyor...")
        print(f"   Başlangıç: ({start_x:.2f}, {start_y:.2f})")
        print(f"   Hedef: ({target_x:.2f}, {target_y:.2f})")
        
        path = self.planner.find_path(start_x, start_y, target_x, target_y)
        
        if path is None or len(path) == 0:
            print(f"✗ Robot {self.robot_id}: Yol bulunamadı!")
            # Yol bulunamadı durumunda da haritayı göster
            if show_map:
                self.planner.print_map(start_x, start_y, target_x, target_y, None, self.robot_id)
            return False
        
        self.current_path = path
        self.waypoint_index = 1  # 0 başlangıç noktası
        print(f"✓ Robot {self.robot_id}: Yol bulundu ({len(path)} waypoint)")
        
        # Haritayı terminale çiz
        if show_map:
            self.planner.print_map(start_x, start_y, target_x, target_y, path, self.robot_id)
        
        return True
    
    def is_path_blocked(self) -> bool:
        """Yolun tıkalı olup olmadığını kontrol et"""
        return self.has_close_obstacle()
    
    def is_path_still_valid(self) -> bool:
        """
        Mevcut rotanın hala geçerli olup olmadığını kontrol et
        SADECE waypoint'lerin TAM üzerinde engel olup olmadığını kontrol eder
        Yakınlık kontrolü YAPILMAZ (sonsuz döngüye girmemek için)
        
        Returns:
            True: Rota hala geçerli
            False: Rota artık geçersiz (waypoint engel içinde), yeniden planlama gerekli
        """
        if self.current_path is None or len(self.current_path) == 0:
            return True  # Rota yoksa kontrol etme
        
        # Gelecekteki waypoint'leri kontrol et (geçmiştekileri değil)
        for i in range(self.waypoint_index, len(self.current_path)):
            wp_x, wp_y = self.current_path[i]
            
            # Bu waypoint grid'de engel mi?
            grid_x, grid_y = self.planner.world_to_grid(wp_x, wp_y)
            
            # SADECE waypoint'in TAM kendisi engel mi kontrol et
            # Yanlarına BAKMA (sonsuz döngü olur)
            if not self.planner.is_valid(grid_x, grid_y):
                print(f"   ❌ Waypoint {i} ({wp_x:.2f}, {wp_y:.2f}) artık engel içinde!")
                return False
        
        return True  # Tüm waypoint'ler güvenli
    
    def handle_blocked_path(self) -> bool:
        """Yol tıkandığında yeniden planlama yap"""
        current_time = time.time()
        
        # Çok sık yeniden planlama yapma
        if current_time - self.last_replan_time < REPLAN_INTERVAL:
            return False
        
        self.last_replan_time = current_time
        
        if self.current_task is None:
            return False
        
        target_x, target_y = self.current_task.target_position
        start_x, start_y = self.get_2d_position()
        
        print(f"\n⚠ Robot {self.robot_id}: Yol tıkalı, yeniden planlama yapılıyor...")
        
        # LIDAR verilerini haritaya ekle (harita sonra gösterilecek)
        self.update_map_with_lidar(show_map=False)
        
        # Orijinal hedefi sakla (ilk kez ise)
        if self.original_target is None:
            self.original_target = (target_x, target_y)
        
        # Alternatif hedef varsa ona git, yoksa orijinal hedefe
        actual_target = self.alternative_target if self.alternative_target else (target_x, target_y)
        
        # Yeni yol planla
        new_path = self.planner.find_path(start_x, start_y, actual_target[0], actual_target[1])
        
        if new_path and len(new_path) > 0:
            self.current_path = new_path
            self.waypoint_index = 1
            print(f"✓ Robot {self.robot_id}: Yeni yol bulundu ({len(new_path)} waypoint)")
            
            # Yeni haritayı terminale çiz (alternatif hedef varsa onu da göster)
            alt_x, alt_y = None, None
            if self.alternative_target:
                alt_x, alt_y = self.alternative_target
            
            self.planner.print_map(start_x, start_y, target_x, target_y, new_path, 
                                  f"{self.robot_id} [YENİDEN PLANLAMA]",
                                  alt_goal_x=alt_x, alt_goal_y=alt_y)
            return True
        else:
            print(f"✗ Robot {self.robot_id}: Yeni yol bulunamadı!")
            
            # Yol bulunamadı durumunda da haritayı göster
            alt_x, alt_y = None, None
            if self.alternative_target:
                alt_x, alt_y = self.alternative_target
            
            self.planner.print_map(start_x, start_y, target_x, target_y, None, 
                                  f"{self.robot_id} [YOL BULUNAMADI]",
                                  alt_goal_x=alt_x, alt_goal_y=alt_y)
            return False
    
    def check_goal_blocked(self) -> bool:
        """Hedefin bloke olup olmadığını kontrol et"""
        if self.current_task is None:
            return False
        
        target_x, target_y = self.current_task.target_position
        start_x, start_y = self.get_2d_position()
        
        # LIDAR verilerini haritaya ekle (harita gösterme, sadece kontrol)
        self.update_map_with_lidar(show_map=False)
        
        # Alternatif hedef varsa ona, yoksa orijinal hedefe kontrol et
        actual_target = self.alternative_target if self.alternative_target else (target_x, target_y)
        
        # Hedefe yol var mı kontrol et
        test_path = self.planner.find_path(start_x, start_y, actual_target[0], actual_target[1])
        
        return test_path is None or len(test_path) == 0
    
    def handle_blocked_goal(self) -> bool:
        """Hedef bloke olduğunda işle"""
        current_time = time.time()
        
        if not self.is_goal_blocked:
            # İlk kez bloke tespit edildi
            self.is_goal_blocked = True
            self.blocked_goal_start_time = current_time
            self.waiting_for_blocked_goal = True
            print(f"\n⚠ Robot {self.robot_id}: Hedef bloke, {BLOCKED_GOAL_WAIT_TIME}s bekleniyor...")
            
            # Bloke durumunu harita ile göster
            target_x, target_y = self.current_task.target_position
            start_x, start_y = self.get_2d_position()
            
            # Alternatif hedef varsa onu da göster
            alt_x, alt_y = None, None
            if self.alternative_target:
                alt_x, alt_y = self.alternative_target
            
            self.planner.print_map(start_x, start_y, target_x, target_y, self.current_path, 
                                  f"{self.robot_id} [HEDEF BLOKE - BEKLİYOR]",
                                  alt_goal_x=alt_x, alt_goal_y=alt_y)
            
            self.stop()
            return False
        
        # Bekleme süresi doldu mu?
        if current_time - self.blocked_goal_start_time >= BLOCKED_GOAL_WAIT_TIME:
            print(f"\n⏰ Robot {self.robot_id}: Bekleme süresi doldu, en yakın noktaya gidiliyor...")
            
            target_x, target_y = self.current_task.target_position
            start_x, start_y = self.get_2d_position()
            
            # Orijinal hedefi sakla (ilk kez ise)
            if self.original_target is None:
                self.original_target = (target_x, target_y)
            
            # En yakın ulaşılabilir noktayı bul (her zaman orijinal hedefe göre)
            nearest_point = self.planner.find_nearest_reachable_point(
                start_x, start_y, self.original_target[0], self.original_target[1]
            )
            
            if nearest_point:
                print(f"  → En yakın nokta: ({nearest_point[0]:.2f}, {nearest_point[1]:.2f})")
                
                # Alternatif hedef olarak kaydet
                self.alternative_target = nearest_point
                
                # Yeni yol planla
                new_path = self.planner.find_path(start_x, start_y, nearest_point[0], nearest_point[1])
                if new_path:
                    self.current_path = new_path
                    self.waypoint_index = 1
                    self.waiting_for_blocked_goal = False
                    self.is_goal_blocked = False
                    self.blocked_goal_start_time = None
                    
                    # En yakın noktaya yolu harita ile göster (turuncu)
                    self.planner.print_map(start_x, start_y, self.original_target[0], self.original_target[1], 
                                          new_path, f"{self.robot_id} [EN YAKIN NOKTAYA]",
                                          alt_goal_x=nearest_point[0], alt_goal_y=nearest_point[1])
                    return True
            
            # En yakın nokta da bulunamadı, görevi başarısız say
            print(f"✗ Robot {self.robot_id}: Hiçbir yol bulunamadı, görev başarısız")
            self.current_task.fail()
            self.current_task = None
            self.waiting_for_blocked_goal = False
            self.is_goal_blocked = False
            self.blocked_goal_start_time = None
            self.stop()
            return False
        
        # Hala bekleme süresinde, tekrar kontrol et
        if self.check_goal_blocked():
            # Hala bloke
            return False
        else:
            # Artık bloke değil, devam et
            print(f"\n✓ Robot {self.robot_id}: Hedef artık erişilebilir!")
            self.is_goal_blocked = False
            self.blocked_goal_start_time = None
            self.waiting_for_blocked_goal = False
            return self.handle_blocked_path()
    
    def move_to_waypoint(self, target_x: float, target_y: float) -> float:
        """Bir waypoint'e doğru hareket et"""
        pos_x, pos_y = self.get_2d_position()
        
        dx = target_x - pos_x
        dy = target_y - pos_y
        distance = math.sqrt(dx**2 + dy**2)
        
        target_angle = math.atan2(dy, dx)
        current_angle = self.get_orientation()
        
        angle_diff = target_angle - current_angle
        while angle_diff > math.pi:
            angle_diff -= 2 * math.pi
        while angle_diff < -math.pi:
            angle_diff += 2 * math.pi
        
        # Yumuşak dönüş kontrolü: Dönüş hızını sınırla ve salınımı önle
        turn_speed = angle_diff * TURN_SPEED_FACTOR
        
        # Maksimum dönüş hızı sınırı (salınım önleme)
        turn_speed = max(-MAX_TURN_SPEED, min(MAX_TURN_SPEED, turn_speed))
        
        # Büyük açı farklarında ileri hızı azalt (dönüş öncelikli)
        abs_angle_diff = abs(angle_diff)
        if abs_angle_diff > MIN_ANGLE_FOR_FULL_SPEED:
            # Açı farkı büyükse ileri hızı azalt (dönüşe odaklan)
            # Açı farkı arttıkça ileri hız azalır
            speed_reduction = min(0.7, abs_angle_diff / (math.pi / 2))  # Maksimum %70 azalma
            base_speed = BASE_SPEED * (1.0 - speed_reduction * 0.5)  # En fazla %50 azalt
        else:
            # Küçük açı farklarında tam hız
            base_speed = BASE_SPEED
        
        # Yakın engel varsa yavaşla
        if self.has_close_obstacle():
            min_dist = self.get_min_lidar_distance()
            if min_dist < SENSOR_SAFETY_DISTANCE:
                base_speed = min(base_speed, SLOW_SPEED)
        
        left_speed = base_speed - turn_speed
        right_speed = base_speed + turn_speed
        
        left_speed = max(-MAX_SPEED, min(MAX_SPEED, left_speed))
        right_speed = max(-MAX_SPEED, min(MAX_SPEED, right_speed))
        
        self.sim.setJointTargetVelocity(self.left_motor, left_speed)
        self.sim.setJointTargetVelocity(self.right_motor, right_speed)
        
        return distance
    
    def execute_goto_task(self) -> bool:
        """GOTO görevini çalıştır - mevcut execute_task mantığı"""
        if self.current_task is None:
            return False
        
        # İlk çalıştırma 
        if self.current_task.status == TaskStatus.ASSIGNED:
            self.current_task.start()
            
            start_x, start_y = self.get_2d_position()
            target_x, target_y = self.current_task.target_position
            
            # İlk yol planlamasında harita göster
            if not self.plan_path_to_target(target_x, target_y, show_map=True):
                # Yol bulunamadı, hedefe doğrudan gitmeyi dene
                print(f"⚠ Robot {self.robot_id}: İlk yol bulunamadı, keşif modunda...")
                # Boş path ile başla, sensörlerle keşfedecek
                self.current_path = [(start_x, start_y), (target_x, target_y)]
                self.waypoint_index = 1
            
            self.status = RobotStatus.MOVING
        
        # Bloke hedef bekleme durumu
        if self.waiting_for_blocked_goal:
            self.handle_blocked_goal()
            return False
        
        # LIDAR verilerini oku ve haritayı güncelle (her adımda harita göster)
        self.update_map_with_lidar(show_map=True)
        
        # Yol takibi
        if self.current_path:
            # Hedefe olan mesafeyi kontrol et (önce hedef kontrolü)
            target_x, target_y = self.current_task.target_position
            pos_x, pos_y = self.get_2d_position()
            final_dist = math.sqrt((target_x - pos_x)**2 + (target_y - pos_y)**2)
            
            # Hedefe ulaşıldı mı?
            # Eğer alternatif hedef varsa ona, yoksa orijinal hedefe bakılır
            actual_target = self.alternative_target if self.alternative_target else (target_x, target_y)
            actual_target_dist = math.sqrt((actual_target[0] - pos_x)**2 + (actual_target[1] - pos_y)**2)
            
            if actual_target_dist < GOAL_THRESHOLD:
                if self.alternative_target:
                    print(f"🎯 Robot {self.robot_id}: Alternatif hedefe ulaşıldı (orijinal hedef bloke)!")
                else:
                    print(f"🎯 Robot {self.robot_id}: Hedefe ulaşıldı!")
                
                self.current_task.complete()
                self.stop()
                self.current_task = None
                self.current_path = None
                self.is_goal_blocked = False
                self.blocked_goal_start_time = None
                self.waiting_for_blocked_goal = False
                self.alternative_target = None
                self.original_target = None
                return True
            
            # Yakın engel kontrolü - önü tıkalı mı?
            if self.is_path_blocked():
                min_dist = self.get_min_lidar_distance()
                
                # Çok yakın engel varsa dur
                if min_dist < SENSOR_SAFETY_DISTANCE * 0.5:
                    self.stop()
                    time.sleep(0.1)
                
                # Yeniden planlama yap
                replanned = self.handle_blocked_path()
                
                if not replanned:
                    # Yeniden planlama başarısız, hedef bloke olabilir
                    if self.check_goal_blocked():
                        self.handle_blocked_goal()
                    return False
            
            # Waypoint takibi
            if self.waypoint_index < len(self.current_path):
                target_wp_x, target_wp_y = self.current_path[self.waypoint_index]
                distance = self.move_to_waypoint(target_wp_x, target_wp_y)
                
                # Waypoint'e ulaşıldı mı?
                if distance < WAYPOINT_THRESHOLD:
                    self.waypoint_index += 1
            else:
                # Tüm waypoint'ler tamamlandı ama hedefe ulaşılmadı
                # Doğrudan hedefe git
                self.move_to_waypoint(target_x, target_y)
        
        return False
    
    def execute_patrol_task(self) -> bool:
        """PATROL görevini çalıştır - waypoint'ler arasında dolaş"""
        if self.current_task is None or len(self.current_task.waypoints) == 0:
            return False
        
        # İlk çalıştırma
        if self.current_task.status == TaskStatus.ASSIGNED:
            self.current_task.start()
            self.current_task.current_waypoint_index = 0
            self.current_task.patrol_direction = 1
            self.status = RobotStatus.MOVING
            print(f"🛡️ Robot {self.robot_id}: PATROL görevi başlatıldı ({len(self.current_task.waypoints)} waypoint)")
            
            # İlk waypoint'e yol planla
            first_waypoint = self.current_task.waypoints[0]
            self.plan_path_to_target(first_waypoint[0], first_waypoint[1], show_map=True)
        
        # LIDAR verilerini oku ve haritayı güncelle
        self.update_map_with_lidar(show_map=True)
        
        # Mevcut hedef waypoint
        waypoint_index = self.current_task.current_waypoint_index
        target_x, target_y = self.current_task.waypoints[waypoint_index]
        pos_x, pos_y = self.get_2d_position()
        
        # Mevcut waypoint için alternatif hedef var mı kontrol et
        actual_target_x, actual_target_y = target_x, target_y
        is_waypoint_blocked = False
        
        if waypoint_index in self.current_task.waypoint_alternative_targets:
            # Daha önce hesaplanmış alternatif hedefi kullan
            actual_target_x, actual_target_y = self.current_task.waypoint_alternative_targets[waypoint_index]
            is_waypoint_blocked = True
            # Robot seviyesinde alternatif hedefi de set et (haritada gösterilmesi için)
            self.alternative_target = (actual_target_x, actual_target_y)
        else:
            # Alternatif hedef hesaplanmamış, hesapla
            target_grid_x, target_grid_y = self.planner.world_to_grid(target_x, target_y)
            is_waypoint_blocked = not self.planner.is_valid(target_grid_x, target_grid_y)
            
            if is_waypoint_blocked:
                nearest_point = self.planner.find_nearest_reachable_point(
                    pos_x, pos_y, target_x, target_y
                )
                if nearest_point:
                    actual_target_x, actual_target_y = nearest_point
                    # Alternatif hedefi kaydet (hem task hem robot seviyesinde)
                    self.current_task.waypoint_alternative_targets[waypoint_index] = (actual_target_x, actual_target_y)
                    self.alternative_target = (actual_target_x, actual_target_y)
                    print(f"⚠ Robot {self.robot_id}: Waypoint {waypoint_index + 1} engel içinde, en yakın noktaya gidiliyor: ({actual_target_x:.2f}, {actual_target_y:.2f})")
            else:
                # Waypoint geçerli, alternatif hedef yok
                self.alternative_target = None
        
        # Waypoint'e ulaşıldı mı kontrolü (path planlamadan önce, çünkü waypoint değişebilir)
        distance_to_actual = math.sqrt((actual_target_x - pos_x)**2 + (actual_target_y - pos_y)**2)
        distance_to_original = math.sqrt((target_x - pos_x)**2 + (target_y - pos_y)**2)
        
        # Waypoint'e ulaşıldı mı? Önce kontrol et, sonra path planla
        waypoint_reached = False
        if distance_to_actual < GOAL_THRESHOLD:
            # Alternatif hedefe veya orijinal waypoint'e ulaşıldı
            # Alternatif hedef kullanılıyorsa, orijinal waypoint'e de yakınsa waypoint'e ulaşıldı say
            if is_waypoint_blocked and waypoint_index in self.current_task.waypoint_alternative_targets:
                # Alternatif hedefe ulaşıldı - orijinal waypoint'e yakınlık kontrolü yap
                if distance_to_original < GOAL_THRESHOLD * 3:  # Alternatif hedef genellikle yakın, tolerans
                    print(f"✓ Robot {self.robot_id}: Waypoint {waypoint_index + 1}/{len(self.current_task.waypoints)} ulaşıldı (alternatif hedef): ({target_x:.2f}, {target_y:.2f})")
                    waypoint_reached = True
                else:
                    # Alternatif hedefe ulaşıldı ama orijinal waypoint'e uzak
                    # Alternatif hedefe ulaşıldı say ve sonraki waypoint'e geç
                    print(f"✓ Robot {self.robot_id}: Alternatif hedefe ulaşıldı, waypoint {waypoint_index + 1} atlanıyor: ({target_x:.2f}, {target_y:.2f})")
                    waypoint_reached = True
            else:
                # Orijinal waypoint'e ulaşıldı
                print(f"✓ Robot {self.robot_id}: Waypoint {waypoint_index + 1}/{len(self.current_task.waypoints)} ulaşıldı: ({target_x:.2f}, {target_y:.2f})")
                waypoint_reached = True
            
            if waypoint_reached:
                # Bu waypoint için alternatif hedefi temizle
                if waypoint_index in self.current_task.waypoint_alternative_targets:
                    del self.current_task.waypoint_alternative_targets[waypoint_index]
                
                # Robot seviyesinde alternatif hedefi de temizle
                self.alternative_target = None
                
                # Path'i sıfırla - yeni waypoint için yeniden planlanacak
                self.current_path = None
                self.waypoint_index = 0
                
                # Sonraki waypoint'e geç
                self.current_task.current_waypoint_index += self.current_task.patrol_direction
                
                # Sınır kontrolü - döngü için
                if self.current_task.current_waypoint_index >= len(self.current_task.waypoints):
                    # Son waypoint'e ulaşıldı, başa dön
                    self.current_task.current_waypoint_index = 0
                    print(f"🔄 Robot {self.robot_id}: Patrol turu tamamlandı, başa dönüyor...")
                elif self.current_task.current_waypoint_index < 0:
                    # İlk waypoint'ten geri gitti, sona git
                    self.current_task.current_waypoint_index = len(self.current_task.waypoints) - 1
                
        elif not is_waypoint_blocked and distance_to_original < GOAL_THRESHOLD:
            # Orijinal waypoint engel içinde değil ve ulaşıldı
            print(f"✓ Robot {self.robot_id}: Waypoint {waypoint_index + 1}/{len(self.current_task.waypoints)} ulaşıldı: ({target_x:.2f}, {target_y:.2f})")
            
            # Bu waypoint için alternatif hedefi temizle (varsa)
            if waypoint_index in self.current_task.waypoint_alternative_targets:
                del self.current_task.waypoint_alternative_targets[waypoint_index]
            
            # Robot seviyesinde alternatif hedefi de temizle
            self.alternative_target = None
            
            # Path'i sıfırla - yeni waypoint için yeniden planlanacak
            self.current_path = None
            self.waypoint_index = 0
            
            # Sonraki waypoint'e geç
            self.current_task.current_waypoint_index += self.current_task.patrol_direction
            
            # Sınır kontrolü - döngü için
            if self.current_task.current_waypoint_index >= len(self.current_task.waypoints):
                # Son waypoint'e ulaşıldı, başa dön
                self.current_task.current_waypoint_index = 0
                print(f"🔄 Robot {self.robot_id}: Patrol turu tamamlandı, başa dönüyor...")
            elif self.current_task.current_waypoint_index < 0:
                # İlk waypoint'ten geri gitti, sona git
                self.current_task.current_waypoint_index = len(self.current_task.waypoints) - 1
            
            waypoint_reached = True
        
        # Mevcut waypoint'e yol planla (gerekirse) - alternatif hedefi kullan
        # Not: waypoint_reached True ise, waypoint değişti, path zaten sıfırlandı
        # Bir sonraki iterasyonda yeni waypoint için path planlanacak
        if not waypoint_reached:
            path_needs_update = False
            if self.current_path is None or len(self.current_path) == 0:
                path_needs_update = True
            elif len(self.current_path) > 0:
                # Path'in hedefi doğru mu kontrol et (alternatif hedefe göre)
                path_target_x, path_target_y = self.current_path[-1]
                # Mevcut waypoint'e ait path var mı kontrol et
                if abs(path_target_x - actual_target_x) > 0.1 or abs(path_target_y - actual_target_y) > 0.1:
                    path_needs_update = True
            
            if path_needs_update:
                # Alternatif hedefe yol planla (haritada göster)
                if self.plan_path_to_target(actual_target_x, actual_target_y, show_map=True):
                    self.waypoint_index = 1  # Yeni path başladı, ilk waypoint'ten başla
                else:
                    # Yol bulunamadı, basit path ile devam et
                    self.current_path = [(pos_x, pos_y), (actual_target_x, actual_target_y)]
                    self.waypoint_index = 1
        
        # Waypoint takibi (normal GOTO mantığı) - alternatif hedefe gidiyoruz
        if self.current_path and self.waypoint_index < len(self.current_path):
            target_wp_x, target_wp_y = self.current_path[self.waypoint_index]
            distance_to_wp = self.move_to_waypoint(target_wp_x, target_wp_y)
            
            if distance_to_wp < WAYPOINT_THRESHOLD:
                self.waypoint_index += 1
        elif not self.current_path or len(self.current_path) == 0:
            # Path yoksa alternatif hedefe doğrudan git
            self.move_to_waypoint(actual_target_x, actual_target_y)
        
        # PATROL görevi sonsuz döngüde çalışır, hiç bitmez
        return False
    
    def execute_deliver_task(self) -> bool:
        """DELIVER görevini çalıştır - A noktasından B noktasına taşıma"""
        if self.current_task is None:
            return False
        
        if not self.current_task.pickup_position or not self.current_task.delivery_position:
            print(f"✗ Robot {self.robot_id}: DELIVER görevi için pickup/delivery pozisyonları eksik!")
            self.current_task.fail()
            self.current_task = None
            return False
        
        # İlk çalıştırma
        if self.current_task.status == TaskStatus.ASSIGNED:
            self.current_task.start()
            self.current_task.has_picked_up = False
            # İlk hedef: pickup pozisyonu
            self.current_task.target_position = self.current_task.pickup_position
            self.status = RobotStatus.MOVING
            print(f"📦 Robot {self.robot_id}: DELIVER görevi başlatıldı")
            print(f"   Alış: {self.current_task.pickup_position}, Teslim: {self.current_task.delivery_position}")
            
            # Pickup pozisyonuna yol planla
            pickup_x, pickup_y = self.current_task.pickup_position
            self.plan_path_to_target(pickup_x, pickup_y, show_map=True)
        
        # LIDAR verilerini oku ve haritayı güncelle
        self.update_map_with_lidar(show_map=True)
        
        pos_x, pos_y = self.get_2d_position()
        
        if not self.current_task.has_picked_up:
            # Pickup aşaması - alış noktasına git
            pickup_x, pickup_y = self.current_task.pickup_position
            # Alternatif hedef varsa ona, yoksa orijinal hedefe bakılır
            actual_target = self.alternative_target if self.alternative_target else (pickup_x, pickup_y)
            distance = math.sqrt((actual_target[0] - pos_x)**2 + (actual_target[1] - pos_y)**2)
            
            if distance < GOAL_THRESHOLD:
                # Obje alındı
                if self.alternative_target:
                    print(f"🎯 Robot {self.robot_id}: Alternatif hedefe ulaşıldı (alış noktası bloke)!")
                self.current_task.has_picked_up = True
                self.current_task.target_position = self.current_task.delivery_position
                print(f"✓ Robot {self.robot_id}: Obje alındı, teslim noktasına gidiliyor...")
                # Alternatif hedefi sıfırla (yeni hedef için)
                self.alternative_target = None
                self.original_target = None
                # Yeni hedefe yol planla
                self.current_path = None
                self.waypoint_index = 0
                # Delivery noktasına yol planla
                if self.plan_path_to_target(self.current_task.delivery_position[0], 
                                          self.current_task.delivery_position[1], show_map=False):
                    self.waypoint_index = 1
            else:
                # Pickup noktasına yol planla (gerekirse)
                if self.current_path is None or len(self.current_path) == 0:
                    if self.plan_path_to_target(pickup_x, pickup_y, show_map=False):
                        self.waypoint_index = 1
        else:
            # Delivery aşaması - teslim noktasına git
            delivery_x, delivery_y = self.current_task.delivery_position
            # Alternatif hedef varsa ona, yoksa orijinal hedefe bakılır
            actual_target = self.alternative_target if self.alternative_target else (delivery_x, delivery_y)
            distance = math.sqrt((actual_target[0] - pos_x)**2 + (actual_target[1] - pos_y)**2)
            
            if distance < GOAL_THRESHOLD:
                if self.alternative_target:
                    print(f"🎯 Robot {self.robot_id}: Alternatif hedefe ulaşıldı (teslim noktası bloke)!")
                # Görev tamamlandı
                print(f"✓ Robot {self.robot_id}: Obje teslim edildi, DELIVER görevi tamamlandı!")
                self.current_task.complete()
                self.stop()
                self.current_task = None
                self.current_path = None
                self.waypoint_index = 0
                # Alternatif hedefi temizle
                self.alternative_target = None
                self.original_target = None
                self.is_goal_blocked = False
                self.blocked_goal_start_time = None
                self.waiting_for_blocked_goal = False
                return True
            else:
                # Delivery noktasına yol planla (gerekirse)
                if self.current_path is None or len(self.current_path) == 0:
                    if self.plan_path_to_target(delivery_x, delivery_y, show_map=False):
                        self.waypoint_index = 1
        
        # Waypoint takibi (mevcut hedefe git)
        if self.current_path and self.waypoint_index < len(self.current_path):
            target_wp_x, target_wp_y = self.current_path[self.waypoint_index]
            distance_to_wp = self.move_to_waypoint(target_wp_x, target_wp_y)
            
            if distance_to_wp < WAYPOINT_THRESHOLD:
                self.waypoint_index += 1
        
        return False
    
    def execute_return_task(self) -> bool:
        """RETURN görevini çalıştır - bir yere git, sonra başlangıç noktasına dön"""
        if self.current_task is None:
            return False
        
        # İlk çalıştırma
        if self.current_task.status == TaskStatus.ASSIGNED:
            self.current_task.start()
            self.current_task.has_reached_destination = False
            # Başlangıç pozisyonunu kaydet
            if self.current_task.return_position is None:
                self.current_task.return_position = self.get_2d_position()
            self.status = RobotStatus.MOVING
            print(f"🔙 Robot {self.robot_id}: RETURN görevi başlatıldı")
            print(f"   Hedef: {self.current_task.target_position}, Dönüş: {self.current_task.return_position}")
            
            # Hedef pozisyonuna yol planla
            dest_x, dest_y = self.current_task.target_position
            self.plan_path_to_target(dest_x, dest_y, show_map=True)
        
        # LIDAR verilerini oku ve haritayı güncelle
        self.update_map_with_lidar(show_map=True)
        
        pos_x, pos_y = self.get_2d_position()
        
        if not self.current_task.has_reached_destination:
            # İlk aşama - hedef noktaya git
            dest_x, dest_y = self.current_task.target_position
            # Alternatif hedef varsa ona, yoksa orijinal hedefe bakılır
            actual_target = self.alternative_target if self.alternative_target else (dest_x, dest_y)
            distance = math.sqrt((actual_target[0] - pos_x)**2 + (actual_target[1] - pos_y)**2)
            
            if distance < GOAL_THRESHOLD:
                # Hedefe ulaşıldı, geri dönüş aşamasına geç
                if self.alternative_target:
                    print(f"🎯 Robot {self.robot_id}: Alternatif hedefe ulaşıldı (hedef noktası bloke)!")
                self.current_task.has_reached_destination = True
                self.current_task.target_position = self.current_task.return_position
                print(f"✓ Robot {self.robot_id}: Hedefe ulaşıldı, başlangıç noktasına geri dönülüyor...")
                # Alternatif hedefi sıfırla (yeni hedef için)
                self.alternative_target = None
                self.original_target = None
                # Yeni hedefe yol planla
                self.current_path = None
                self.waypoint_index = 0
                # Return noktasına yol planla
                if self.plan_path_to_target(self.current_task.return_position[0], 
                                          self.current_task.return_position[1], show_map=False):
                    self.waypoint_index = 1
            else:
                # Hedefe yol planla (gerekirse)
                if self.current_path is None or len(self.current_path) == 0:
                    if self.plan_path_to_target(dest_x, dest_y, show_map=False):
                        self.waypoint_index = 1
        else:
            # İkinci aşama - başlangıç noktasına dön
            return_x, return_y = self.current_task.return_position
            # Alternatif hedef varsa ona, yoksa orijinal hedefe bakılır
            actual_target = self.alternative_target if self.alternative_target else (return_x, return_y)
            distance = math.sqrt((actual_target[0] - pos_x)**2 + (actual_target[1] - pos_y)**2)
            
            if distance < GOAL_THRESHOLD:
                if self.alternative_target:
                    print(f"🎯 Robot {self.robot_id}: Alternatif hedefe ulaşıldı (dönüş noktası bloke)!")
                # Görev tamamlandı
                print(f"✓ Robot {self.robot_id}: Başlangıç noktasına dönüldü, RETURN görevi tamamlandı!")
                self.current_task.complete()
                self.stop()
                self.current_task = None
                self.current_path = None
                self.waypoint_index = 0
                # Alternatif hedefi temizle
                self.alternative_target = None
                self.original_target = None
                self.is_goal_blocked = False
                self.blocked_goal_start_time = None
                self.waiting_for_blocked_goal = False
                return True
            else:
                # Dönüş noktasına yol planla (gerekirse)
                if self.current_path is None or len(self.current_path) == 0:
                    if self.plan_path_to_target(return_x, return_y, show_map=False):
                        self.waypoint_index = 1
        
        # Waypoint takibi (mevcut hedefe git)
        if self.current_path and self.waypoint_index < len(self.current_path):
            target_wp_x, target_wp_y = self.current_path[self.waypoint_index]
            distance_to_wp = self.move_to_waypoint(target_wp_x, target_wp_y)
            
            if distance_to_wp < WAYPOINT_THRESHOLD:
                self.waypoint_index += 1
        
        return False
    
    def execute_task(self) -> bool:
        """Mevcut görevi çalıştır (bir adım) - Görev tipine göre yönlendir"""
        if self.current_task is None:
            return False
        
        # Görev tipine göre ilgili metoda yönlendir
        if self.current_task.task_type == TaskType.GOTO:
            return self.execute_goto_task()
        elif self.current_task.task_type == TaskType.PATROL:
            return self.execute_patrol_task()
        elif self.current_task.task_type == TaskType.DELIVER:
            return self.execute_deliver_task()
        elif self.current_task.task_type == TaskType.RETURN:
            return self.execute_return_task()
        else:
            print(f"⚠ Robot {self.robot_id}: Bilinmeyen görev tipi: {self.current_task.task_type}")
            return False
        
        # Bloke hedef bekleme durumu
        if self.waiting_for_blocked_goal:
            self.handle_blocked_goal()
            return False
        
        # LIDAR verilerini oku ve haritayı güncelle (her adımda harita göster)
        self.update_map_with_lidar(show_map=True)
        
        # Yol takibi
        if self.current_path:
            # Hedefe olan mesafeyi kontrol et (önce hedef kontrolü)
            target_x, target_y = self.current_task.target_position
            pos_x, pos_y = self.get_2d_position()
            final_dist = math.sqrt((target_x - pos_x)**2 + (target_y - pos_y)**2)
            
            # Hedefe ulaşıldı mı?
            # Eğer alternatif hedef varsa ona, yoksa orijinal hedefe bakılır
            actual_target = self.alternative_target if self.alternative_target else (target_x, target_y)
            actual_target_dist = math.sqrt((actual_target[0] - pos_x)**2 + (actual_target[1] - pos_y)**2)
            
            if actual_target_dist < GOAL_THRESHOLD:
                if self.alternative_target:
                    print(f"🎯 Robot {self.robot_id}: Alternatif hedefe ulaşıldı (orijinal hedef bloke)!")
                else:
                    print(f"🎯 Robot {self.robot_id}: Hedefe ulaşıldı!")
                
                self.current_task.complete()
                self.stop()
                self.current_task = None
                self.current_path = None
                self.is_goal_blocked = False
                self.blocked_goal_start_time = None
                self.waiting_for_blocked_goal = False
                self.alternative_target = None
                self.original_target = None
                return True
            
            # Yakın engel kontrolü - önü tıkalı mı?
            if self.is_path_blocked():
                min_dist = self.get_min_lidar_distance()
                
                # Çok yakın engel varsa dur
                if min_dist < SENSOR_SAFETY_DISTANCE * 0.5:
                    self.stop()
                    time.sleep(0.1)
                
                # Yeniden planlama yap
                replanned = self.handle_blocked_path()
                
                if not replanned:
                    # Yeniden planlama başarısız, hedef bloke olabilir
                    if self.check_goal_blocked():
                        self.handle_blocked_goal()
                    return False
            
            # Waypoint takibi
            if self.waypoint_index < len(self.current_path):
                target_wp_x, target_wp_y = self.current_path[self.waypoint_index]
                distance = self.move_to_waypoint(target_wp_x, target_wp_y)
                
                # Waypoint'e ulaşıldı mı?
                if distance < WAYPOINT_THRESHOLD:
                    self.waypoint_index += 1
            else:
                # Tüm waypoint'ler tamamlandı ama hedefe ulaşılmadı
                # Doğrudan hedefe git
                self.move_to_waypoint(target_x, target_y)
        
        return False
    
    def is_available(self) -> bool:
        """Robot müsait mi?"""
        return self.status == RobotStatus.IDLE and self.current_task is None
    
    def get_distance_to(self, x: float, y: float) -> float:
        """Belirli bir noktaya mesafe"""
        pos_x, pos_y = self.get_2d_position()
        return math.sqrt((x - pos_x)**2 + (y - pos_y)**2)
    
    def __repr__(self):
        return (f"Robot(id={self.robot_id}, name={self.robot_name}, "
                f"status={self.status.value}, task={self.current_task})")

