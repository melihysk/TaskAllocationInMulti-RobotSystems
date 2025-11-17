"""
Görev Yöneticisi Modülü
Task Manager Module
"""

from typing import List, Dict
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
        print(f"✓ Görev {task.task_id} listeye eklendi: {task.task_type.value} → {task.target_position}")
        
    def create_goto_task(self, x: float, y: float, priority: int = 0) -> Task:
        """GOTO görevi oluştur ve ekle"""
        task = Task(TaskType.GOTO, (x, y), priority)
        self.add_task(task)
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

