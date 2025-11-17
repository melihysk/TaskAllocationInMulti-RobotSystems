"""
Yardımcı Fonksiyonlar
Utility Functions
"""

from typing import List
from planner import AStarPlanner
from constants import SAFETY_DISTANCE


def scan_simulation_objects(sim, planner: AStarPlanner, exclude_robots: List[str], 
                           enabled: bool = True) -> int:
    """
    Simülasyondaki tüm objeleri tara ve engelleri haritaya ekle
    
    Args:
        sim: CoppeliaSim remote API nesnesi
        planner: A* planlayıcı
        exclude_robots: Robot isimlerinin listesi (taramadan hariç tutulacak)
        enabled: True ise statik tarama yapılır, False ise atlanır (dinamik mod)
    
    Returns:
        Tespit edilen engel sayısı
    """
    if not enabled:
        print("🗺️  Statik harita taraması devre dışı (dinamik mod aktif)")
        return 0
    
    print("🗺️  Simülasyon haritası taranıyor (statik mod)...")
    
    obstacles_detected = 0
    obstacle_list = []
    
    try:
        all_objects = sim.getObjectsInTree(sim.handle_scene)
    except:
        all_objects = []
        try:
            for i in range(1000):
                try:
                    obj = sim.getObject('/*', {'index': i})
                    all_objects.append(obj)
                except:
                    break
        except:
            pass
    
    if not all_objects:
        print("⚠ Hiçbir obje bulunamadı")
        return 0
    
    print(f"  {len(all_objects)} obje bulundu, engeller filtreleniyor...")
    
    exclude_keywords = [
        'floor', 'Floor', 'FLOOR', 'ground', 'Ground', 'GROUND',
        'plane', 'Plane', 'PLANE', 'terrain', 'Terrain', 'TERRAIN',
        'ceiling', 'Ceiling', 'CEILING', 'resizableFloor', 'ResizableFloor'
    ]
    
    obstacle_keywords = [
        'wall', 'Wall', 'WALL', 'obstacle', 'Obstacle', 'OBSTACLE',
        'cylinder', 'Cylinder', 'CYLINDER', 'cube', 'Cube', 'CUBE',
        'barrier', 'Barrier', 'BARRIER', 'block', 'Block', 'BLOCK',
        'Cuboid', 'cuboid', 'CUBOID', 'sofa', 'box', 'Box', 'BOX'
    ]
    
    # Robot handle'larını al
    exclude_handles = []
    for robot_name in exclude_robots:
        try:
            exclude_handles.append(sim.getObject(f'/{robot_name}'))
        except:
            pass
    
    for obj_handle in all_objects:
        if obj_handle in exclude_handles:
            continue
        
        try:
            obj_name = sim.getObjectAlias(obj_handle)
            
            if any(keyword in obj_name for keyword in exclude_keywords):
                continue
            
            pos = sim.getObjectPosition(obj_handle, -1)
            
            if pos[2] < 0.05:
                continue
            
            is_obstacle = any(keyword in obj_name for keyword in obstacle_keywords)
            
            if is_obstacle:
                try:
                    bbox_min = sim.getObjectFloatParam(obj_handle, sim.objfloatparam_objbbox_min_x)
                    bbox_max = sim.getObjectFloatParam(obj_handle, sim.objfloatparam_objbbox_max_x)
                    size_x = abs(bbox_max - bbox_min)
                    
                    bbox_min = sim.getObjectFloatParam(obj_handle, sim.objfloatparam_objbbox_min_y)
                    bbox_max = sim.getObjectFloatParam(obj_handle, sim.objfloatparam_objbbox_max_y)
                    size_y = abs(bbox_max - bbox_min)
                    
                    radius = max(size_x, size_y) / 2 + SAFETY_DISTANCE
                    planner.mark_obstacle(pos[0], pos[1], radius)
                    
                    obstacles_detected += 1
                    obstacle_list.append((obj_name, pos[0], pos[1], size_x, size_y))
                    
                except:
                    planner.mark_obstacle(pos[0], pos[1], SAFETY_DISTANCE)
                    obstacles_detected += 1
                    obstacle_list.append((obj_name, pos[0], pos[1], 0.5, 0.5))
        
        except:
            continue
    
    print(f"✓ {obstacles_detected} engel tespit edildi")
    return obstacles_detected

