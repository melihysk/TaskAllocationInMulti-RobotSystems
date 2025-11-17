"""
Görev Modülü
Task Module
"""

import time
import uuid
from typing import Tuple, Optional
from constants import TaskStatus, TaskType


class Task:
    """Bir görevi temsil eden sınıf"""
    
    def __init__(self, task_type: TaskType, target_position: Tuple[float, float],
                 priority: int = 0, task_id: str = None):
        self.task_id = task_id or str(uuid.uuid4())[:8]
        self.task_type = task_type
        self.target_position = target_position  # (x, y)
        self.priority = priority
        self.status = TaskStatus.PENDING
        self.assigned_robot = None
        self.created_at = time.time()
        self.started_at = None
        self.completed_at = None
        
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
        return (f"Task(id={self.task_id}, type={self.task_type.value}, "
                f"target={self.target_position}, status={self.status.value}, "
                f"priority={self.priority})")

