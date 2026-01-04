"""
Görev Modülü
Task Module
"""

import time
import uuid
from typing import Tuple, Optional, List
from constants import TaskStatus, TaskType


class Task:
    """Bir görevi temsil eden sınıf"""
    
    def __init__(self, task_type: TaskType, target_position: Tuple[float, float],
                 priority: int = 0, task_id: str = None,
                 # PATROL için
                 waypoints: Optional[List[Tuple[float, float]]] = None,
                 # DELIVER için
                 pickup_position: Optional[Tuple[float, float]] = None,
                 delivery_position: Optional[Tuple[float, float]] = None,
                 # RETURN için
                 return_position: Optional[Tuple[float, float]] = None):
        self.task_id = task_id or str(uuid.uuid4())[:8]
        self.task_type = task_type
        self.target_position = target_position  # (x, y) - genel hedef
        self.priority = priority
        self.status = TaskStatus.PENDING
        self.assigned_robot = None
        self.created_at = time.time()
        self.started_at = None
        self.completed_at = None
        
        # Görev tipine özel parametreler
        # PATROL: waypoint'ler arasında dolaş
        self.waypoints = waypoints or []  # List[Tuple[float, float]]
        self.current_waypoint_index = 0  # Hangi waypoint'e gidiyor
        self.patrol_direction = 1  # 1: ileri, -1: geri (patrol döngüsü için)
        self.waypoint_alternative_targets = {}  # {waypoint_index: (alt_x, alt_y)} - Her waypoint için alternatif hedef
        
        # DELIVER: A'dan B'ye taşıma
        self.pickup_position = pickup_position  # Alış pozisyonu
        self.delivery_position = delivery_position  # Teslim pozisyonu
        self.has_picked_up = False  # Obje alındı mı?
        
        # RETURN: Bir yere gidip geri dön
        self.return_position = return_position  # Geri dönülecek pozisyon
        self.has_reached_destination = False  # Hedefe ulaşıldı mı?
        
    def assign_to_robot(self, robot_id: str):
        """Görevi bir robota ata"""
        self.assigned_robot = robot_id
        self.status = TaskStatus.ASSIGNED
        
    def start(self):
        """Görevi başlat"""
        self.status = TaskStatus.IN_PROGRESS
        self.started_at = time.time()
        
    def complete(self):
        """Görevi tamamla"""
        self.status = TaskStatus.COMPLETED
        self.completed_at = time.time()
        
    def fail(self):
        """Görevi başarısız say"""
        self.status = TaskStatus.FAILED
        self.completed_at = time.time()
        
    def get_duration(self) -> Optional[float]:
        """Görev süresini al"""
        if self.started_at and self.completed_at:
            return self.completed_at - self.started_at
        return None
        
    def __repr__(self):
        if self.task_type == TaskType.PATROL:
            return (f"Task(id={self.task_id}, type={self.task_type.value}, "
                    f"waypoints={len(self.waypoints)}, status={self.status.value}, "
                    f"priority={self.priority})")
        elif self.task_type == TaskType.DELIVER:
            return (f"Task(id={self.task_id}, type={self.task_type.value}, "
                    f"pickup={self.pickup_position}, delivery={self.delivery_position}, "
                    f"status={self.status.value}, priority={self.priority})")
        elif self.task_type == TaskType.RETURN:
            return (f"Task(id={self.task_id}, type={self.task_type.value}, "
                    f"destination={self.target_position}, return={self.return_position}, "
                    f"status={self.status.value}, priority={self.priority})")
        else:
            return (f"Task(id={self.task_id}, type={self.task_type.value}, "
                    f"target={self.target_position}, status={self.status.value}, "
                    f"priority={self.priority})")

