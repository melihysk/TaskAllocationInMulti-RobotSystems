"""
Görev Yöneticisi Modülü
Task Manager Module
"""

from typing import List, Dict, Tuple
from task import Task
from robot import Robot
from constants import TaskStatus, TaskType


class TaskManager:
    """Görevleri yöneten ve robotlara atayan sınıf"""
    
    def __init__(self):
        self.tasks: List[Task] = []
        self.robots: Dict[str, Robot] = {}
        self.completed_tasks: List[Task] = []
        self.failed_tasks: List[Task] = []
        
    def add_robot(self, robot: Robot):
        """Sisteme robot ekle"""
        self.robots[robot.robot_id] = robot
        print(f"✓ Robot {robot.robot_id} sisteme eklendi")
        
    def add_task(self, task: Task):
        """Sisteme görev ekle"""
        self.tasks.append(task)
        # Farklı görev tipleri için farklı mesajlar
        if task.task_type == TaskType.PATROL:
            print(f"✓ Görev {task.task_id} listeye eklendi: {task.task_type.value} ({len(task.waypoints)} waypoint)")
        elif task.task_type == TaskType.DELIVER:
            print(f"✓ Görev {task.task_id} listeye eklendi: {task.task_type.value} → {task.delivery_position}")
        elif task.task_type == TaskType.RETURN:
            print(f"✓ Görev {task.task_id} listeye eklendi: {task.task_type.value} → {task.target_position}")
        else:
            print(f"✓ Görev {task.task_id} listeye eklendi: {task.task_type.value} → {task.target_position}")
    
    def remove_task(self, task_id: str) -> bool:
        """
        Görevi sistemden sil
        
        Args:
            task_id: Silinecek görevin ID'si
        
        Returns:
            True: Görev başarıyla silindi
            False: Görev bulunamadı veya silinemedi
        """
        # Bekleyen görevlerde ara
        for task in self.tasks:
            if task.task_id == task_id:
                # Eğer görev bir robota atanmışsa, robotun görevini iptal et
                if task.assigned_robot and task.assigned_robot in self.robots:
                    robot = self.robots[task.assigned_robot]
                    if robot.current_task and robot.current_task.task_id == task_id:
                        robot.current_task = None
                        robot.current_path = []
                        from constants import RobotStatus
                        robot.status = RobotStatus.IDLE
                        print(f"✓ Robot {robot.robot_id}'nin görevi iptal edildi")
                
                self.tasks.remove(task)
                print(f"✓ Görev {task_id} silindi")
                return True
        
        # Tamamlanan görevlerde ara
        for task in self.completed_tasks:
            if task.task_id == task_id:
                self.completed_tasks.remove(task)
                print(f"✓ Tamamlanan görev {task_id} listeden kaldırıldı")
                return True
        
        # Başarısız görevlerde ara
        for task in self.failed_tasks:
            if task.task_id == task_id:
                self.failed_tasks.remove(task)
                print(f"✓ Başarısız görev {task_id} listeden kaldırıldı")
                return True
        
        print(f"✗ Görev {task_id} bulunamadı")
        return False
        
    def create_goto_task(self, x: float, y: float, priority: int = 0) -> Task:
        """GOTO görevi oluştur ve ekle"""
        task = Task(TaskType.GOTO, (x, y), priority)
        self.add_task(task)
        return task
    
    def create_patrol_task(self, waypoints: List[Tuple[float, float]], priority: int = 0) -> Task:
        """
        PATROL görevi oluştur ve ekle
        
        Args:
            waypoints: Robotun devriye gezmesi gereken noktalar listesi [(x1, y1), (x2, y2), ...]
            priority: Görev önceliği (büyük sayı = yüksek öncelik)
        
        Returns:
            Oluşturulan Task nesnesi
        """
        if not waypoints or len(waypoints) == 0:
            raise ValueError("PATROL görevi için en az bir waypoint gereklidir!")
        
        # İlk waypoint'i hedef olarak kullan
        task = Task(TaskType.PATROL, waypoints[0], priority, waypoints=waypoints)
        self.add_task(task)
        print(f"✓ PATROL görevi oluşturuldu: {len(waypoints)} waypoint")
        return task
    
    def create_deliver_task(self, pickup_x: float, pickup_y: float, 
                           delivery_x: float, delivery_y: float, 
                           priority: int = 0) -> Task:
        """
        DELIVER görevi oluştur ve ekle
        
        Args:
            pickup_x, pickup_y: Objenin alınacağı pozisyon
            delivery_x, delivery_y: Objenin teslim edileceği pozisyon
            priority: Görev önceliği (büyük sayı = yüksek öncelik)
        
        Returns:
            Oluşturulan Task nesnesi
        """
        task = Task(TaskType.DELIVER, (pickup_x, pickup_y), priority,
                   pickup_position=(pickup_x, pickup_y),
                   delivery_position=(delivery_x, delivery_y))
        self.add_task(task)
        print(f"✓ DELIVER görevi oluşturuldu: ({pickup_x:.2f}, {pickup_y:.2f}) → ({delivery_x:.2f}, {delivery_y:.2f})")
        return task
    
    def create_return_task(self, destination_x: float, destination_y: float,
                          return_x: float = None, return_y: float = None,
                          priority: int = 0) -> Task:
        """
        RETURN görevi oluştur ve ekle - Bir yere git, sonra başlangıç noktasına dön
        
        Args:
            destination_x, destination_y: Gidilecek hedef pozisyon
            return_x, return_y: Geri dönülecek pozisyon (None ise görev atandığında robot pozisyonu kullanılır)
            priority: Görev önceliği (büyük sayı = yüksek öncelik)
        
        Returns:
            Oluşturulan Task nesnesi
        """
        return_position = (return_x, return_y) if return_x is not None and return_y is not None else None
        task = Task(TaskType.RETURN, (destination_x, destination_y), priority,
                   return_position=return_position)
        self.add_task(task)
        if return_position:
            print(f"✓ RETURN görevi oluşturuldu: ({destination_x:.2f}, {destination_y:.2f}) → ({return_x:.2f}, {return_y:.2f})")
        else:
            print(f"✓ RETURN görevi oluşturuldu: ({destination_x:.2f}, {destination_y:.2f}) → (başlangıç pozisyonu)")
        return task
    
    def get_available_robots(self) -> List[Robot]:
        """Müsait robotları al"""
        return [robot for robot in self.robots.values() if robot.is_available()]
    
    def get_pending_tasks(self) -> List[Task]:
        """Bekleyen görevleri al"""
        return [task for task in self.tasks if task.status == TaskStatus.PENDING]
    
    def assign_tasks(self):
        """Bekleyen görevleri müsait robotlara ata"""
        available_robots = self.get_available_robots()
        pending_tasks = self.get_pending_tasks()
        
        if not available_robots or not pending_tasks:
            return
        
        # Önceliğe göre sırala
        pending_tasks.sort(key=lambda t: t.priority)
        
        for task in pending_tasks:
            if not available_robots:
                break
            
            # En yakın robotu bul
            best_robot = None
            min_distance = float('inf')
            
            for robot in available_robots:
                dist = robot.get_distance_to(*task.target_position)
                if dist < min_distance:
                    min_distance = dist
                    best_robot = robot
            
            if best_robot:
                if best_robot.assign_task(task):
                    available_robots.remove(best_robot)
    
    def update(self):
        """Görev sistemini güncelle (her simülasyon adımında çağrılmalı)"""
        # Görev atama
        self.assign_tasks()
        
        # Robotları güncelle
        for robot in self.robots.values():
            if robot.current_task:
                # Görevi referans olarak al (execute_task içinde None olabilir)
                current_task = robot.current_task
                completed = robot.execute_task()
                
                if completed:
                    # Tamamlanan görevi listeden kaldır
                    if current_task in self.tasks:
                        self.tasks.remove(current_task)
                    self.completed_tasks.append(current_task)
                
                # Başarısız görevleri kontrol et
                elif current_task.status == TaskStatus.FAILED:
                    # Başarısız görevi listeden kaldır
                    if current_task in self.tasks:
                        self.tasks.remove(current_task)
                    self.failed_tasks.append(current_task)
                    print(f"❌ Görev {current_task.task_id} başarısız oldu")
    
    def get_status_summary(self) -> str:
        """Sistem durumu özeti"""
        total_robots = len(self.robots)
        idle_robots = len(self.get_available_robots())
        pending = len(self.get_pending_tasks())
        in_progress = sum(1 for t in self.tasks if t.status == TaskStatus.IN_PROGRESS)
        completed = len(self.completed_tasks)
        failed = len(self.failed_tasks)
        
        summary = f"\n{'='*60}\n"
        summary += f"GÖREV SİSTEMİ DURUMU\n"
        summary += f"{'='*60}\n"
        summary += f"Robotlar: {idle_robots}/{total_robots} müsait\n"
        summary += f"Görevler: {pending} bekliyor, {in_progress} işleniyor\n"
        summary += f"         {completed} tamamlandı, {failed} başarısız\n"
        summary += f"{'='*60}\n"
        
        return summary
    
    def shutdown(self):
        """Tüm robotları durdur"""
        for robot in self.robots.values():
            robot.stop()

