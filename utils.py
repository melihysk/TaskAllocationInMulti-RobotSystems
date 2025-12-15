"""
Yardımcı Fonksiyonlar
Utility Functions
"""

import math
from typing import List
from planner import AStarPlanner
from constants import OBSTACLE_SCAN_MARGIN


def scan_simulation_objects(sim, planner: AStarPlanner, exclude_robots: List[str]) -> int:
    """
    Simülasyondaki tüm objeleri tara ve engelleri haritaya ekle
    
    Args:
        sim: CoppeliaSim remote API nesnesi
        planner: A* planlayıcı
        exclude_robots: Robot isimlerinin listesi (taramadan hariç tutulacak)
    
    Returns:
        Tespit edilen engel sayısı
    """
    print("🗺️  Simülasyon haritası taranıyor...")
    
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
                    # Bounding box boyutlarını al
                    bbox_min_x = sim.getObjectFloatParam(obj_handle, sim.objfloatparam_objbbox_min_x)
                    bbox_max_x = sim.getObjectFloatParam(obj_handle, sim.objfloatparam_objbbox_max_x)
                    size_x = abs(bbox_max_x - bbox_min_x)
                    
                    bbox_min_y = sim.getObjectFloatParam(obj_handle, sim.objfloatparam_objbbox_min_y)
                    bbox_max_y = sim.getObjectFloatParam(obj_handle, sim.objfloatparam_objbbox_max_y)
                    size_y = abs(bbox_max_y - bbox_min_y)
                    
                    # Engelin rotasyonunu al (Z ekseni etrafında)
                    orientation = sim.getObjectOrientation(obj_handle, -1)
                    angle = orientation[2]  # gamma - Z ekseni rotasyonu
                    
                    # Kenar mesafesi ekle
                    half_x = size_x / 2 + OBSTACLE_SCAN_MARGIN
                    half_y = size_y / 2 + OBSTACLE_SCAN_MARGIN
                    
                    # Döndürülmüş dikdörtgenin 4 köşesini hesapla
                    cos_a = math.cos(angle)
                    sin_a = math.sin(angle)
                    
                    # Lokal köşeler (merkeze göre)
                    corners_local = [
                        (-half_x, -half_y),
                        ( half_x, -half_y),
                        ( half_x,  half_y),
                        (-half_x,  half_y)
                    ]
                    
                    # Döndürülmüş ve pozisyona göre global köşeler
                    corners_world = []
                    for lx, ly in corners_local:
                        wx = pos[0] + lx * cos_a - ly * sin_a
                        wy = pos[1] + lx * sin_a + ly * cos_a
                        corners_world.append((wx, wy))
                    
                    # Bounding box'ı grid koordinatlarında bul
                    all_x = [c[0] for c in corners_world]
                    all_y = [c[1] for c in corners_world]
                    min_gx, _ = planner.world_to_grid(min(all_x), min(all_y))
                    max_gx, _ = planner.world_to_grid(max(all_x), max(all_y))
                    _, min_gy = planner.world_to_grid(min(all_x), min(all_y))
                    _, max_gy = planner.world_to_grid(max(all_x), max(all_y))
                    
                    # Grid hücrelerini kontrol et - döndürülmüş dikdörtgen içinde mi?
                    for gx in range(min_gx, max_gx + 1):
                        for gy in range(min_gy, max_gy + 1):
                            if 0 <= gx < planner.grid_size_x and 0 <= gy < planner.grid_size_y:
                                # Grid hücresinin merkez koordinatını al
                                cell_x, cell_y = planner.grid_to_world(gx, gy)
                                
                                # Noktayı objenin lokal koordinat sistemine dönüştür
                                dx = cell_x - pos[0]
                                dy = cell_y - pos[1]
                                local_x = dx * cos_a + dy * sin_a
                                local_y = -dx * sin_a + dy * cos_a
                                
                                # Lokal koordinatta dikdörtgen içinde mi kontrol et
                                if abs(local_x) <= half_x and abs(local_y) <= half_y:
                                    planner.obstacle_map[(gx, gy)] = True
                    
                    obstacles_detected += 1
                    obstacle_list.append((obj_name, pos[0], pos[1], size_x, size_y))
                    
                except:
                    # Fallback - sadece merkez hücreyi işaretle
                    gx, gy = planner.world_to_grid(pos[0], pos[1])
                    if 0 <= gx < planner.grid_size_x and 0 <= gy < planner.grid_size_y:
                        planner.obstacle_map[(gx, gy)] = True
                    obstacles_detected += 1
                    obstacle_list.append((obj_name, pos[0], pos[1], 0.2, 0.2))
        
        except:
            continue
    
    print(f"✓ {obstacles_detected} engel tespit edildi")
    return obstacles_detected

