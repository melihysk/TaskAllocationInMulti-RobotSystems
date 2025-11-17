"""
Çoklu Robot Sistemi - Örnek Kullanım
Multi-Robot System - Example Usage

Bu dosya modüler sistemi kullanarak çoklu robot sistemi kurmanın
farklı yollarını gösterir.
"""

from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import time

from constants import *
from planner import AStarPlanner
from robot import Robot
from task_manager import TaskManager
from utils import scan_simulation_objects

# GUI Harita görselleştirme
try:
    from map_visualizer import init_visualizer
    GUI_AVAILABLE = True
except ImportError:
    GUI_AVAILABLE = False


def example_single_robot():
    """Örnek 1: Tek robot ile görev sistemi"""
    print("\n" + "="*60)
    print("ÖRNEK 1: Tek Robot ile Görev Sistemi")
    print("="*60 + "\n")
    
    # GUI başlat
    if GUI_AVAILABLE:
        print("🖥️  GUI harita görselleştirme başlatılıyor...")
        init_visualizer(GRID_SIZE_X, GRID_SIZE_Y)
    
    # Bağlantı kur
    client = RemoteAPIClient()
    sim = client.getObject('sim')
    print("✓ CoppeliaSim'e bağlanıldı")
    
    # Planlayıcı ve görev yöneticisi
    planner = AStarPlanner(GRID_SIZE_X, GRID_SIZE_Y, GRID_RESOLUTION, 
                          GRID_OFFSET_X, GRID_OFFSET_Y)
    task_manager = TaskManager()
    
    # Robot ekle
    robot = Robot(sim, "PioneerP3DX", planner, robot_id="Robot1")
    task_manager.add_robot(robot)
    
    # Simülasyonu başlat
    sim.startSimulation()
    time.sleep(0.5)
    
    try:
        # Harita hazırlığı (statik tarama - dinamik mod için enabled=False)
        scan_simulation_objects(sim, planner, ["PioneerP3DX"], enabled=False)
        if ADD_BOUNDARY_WALLS:
            planner.add_boundary_walls(thickness=WALL_THICKNESS)
        
        # Görevler ekle
        task_manager.create_goto_task(6.0, 5.0, priority=1)
        task_manager.create_goto_task(-3.0, 4.0, priority=0)
        task_manager.create_goto_task(2.0, -2.0, priority=2)
        
        # Ana döngü
        iteration = 0
        while iteration < MAX_ITERATIONS:
            iteration += 1
            task_manager.update()
            
            # Tüm görevler tamamlandı mı?
            if (len(task_manager.get_pending_tasks()) == 0 and 
                all(r.is_available() for r in task_manager.robots.values())):
                print("\n✓ Tüm görevler tamamlandı!")
                break
            
            sim.step()
            time.sleep(0.01)
        
        print(task_manager.get_status_summary())
        
    finally:
        try:
            task_manager.shutdown()
        except Exception as e:
            print(f"⚠ Robot durdurma hatası: {e}")
        
        try:
            sim.pauseSimulation()
            print("✓ Simülasyon Durduruldu")
        except Exception as e:
            print(f"⚠ Simülasyon durdurma hatası: {e}")


def example_multi_robot():
    """Örnek 2: Çoklu robot sistemi"""
    print("\n" + "="*60)
    print("ÖRNEK 2: Çoklu Robot Sistemi")
    print("="*60 + "\n")
    
    client = RemoteAPIClient()
    sim = client.getObject('sim')
    print("✓ CoppeliaSim'e bağlanıldı")
    
    planner = AStarPlanner(GRID_SIZE_X, GRID_SIZE_Y, GRID_RESOLUTION, 
                          GRID_OFFSET_X, GRID_OFFSET_Y)
    task_manager = TaskManager()
    
    # Birden fazla robot ekle
    # NOT: CoppeliaSim'de bu robotların olması gerekir
    # Kopyala-Yapıştır ile PioneerP3DX#0, PioneerP3DX#1 gibi robotlar ekleyin
    robot_names = ["PioneerP3DX[0]", "PioneerP3DX[1]"]
    
    robots_added = []
    for i, name in enumerate(robot_names):
        try:
            robot = Robot(sim, name, planner, robot_id=f"R{i+1}")
            task_manager.add_robot(robot)
            robots_added.append(name)
        except Exception as e:
            print(f"⚠ Robot '{name}' eklenemedi: {e}")
    
    if not robots_added:
        print("✗ Hiç robot eklenemedi!")
        return
    
    print(f"\n✓ {len(robots_added)} robot sisteme eklendi\n")
    
    sim.startSimulation()
    time.sleep(0.5)
    
    try:
        # Harita hazırlığı (statik tarama - dinamik mod için enabled=False)
        scan_simulation_objects(sim, planner, robots_added, enabled=False)
        if ADD_BOUNDARY_WALLS:
            planner.add_boundary_walls(thickness=WALL_THICKNESS)
        
        # Birçok görev ekle
        print("📋 Görevler ekleniyor...\n")
        task_positions = [
            (6.0, 5.0), (-3.0, 4.0), (2.0, -2.0),
            (4.0, -3.0), (-5.0, -4.0), (3.0, 3.0),
            (-2.0, 2.0), (5.0, -1.0), (-4.0, 1.0)
        ]
        
        for i, (x, y) in enumerate(task_positions):
            task_manager.create_goto_task(x, y, priority=i % 3)
        
        print(task_manager.get_status_summary())
        
        # Ana döngü
        iteration = 0
        while iteration < MAX_ITERATIONS:
            iteration += 1
            task_manager.update()
            
            # Her 200 iterasyonda durum raporu
            if iteration % 200 == 0:
                print(f"\n[İterasyon {iteration}]")
                for robot in task_manager.robots.values():
                    pos_x, pos_y = robot.get_2d_position()
                    status = robot.status.value
                    task_info = f"→ Görev {robot.current_task.task_id}" if robot.current_task else "Boşta"
                    print(f"  {robot.robot_id}: ({pos_x:.1f}, {pos_y:.1f}) | {status} | {task_info}")
            
            # Tüm görevler tamamlandı mı?
            if (len(task_manager.get_pending_tasks()) == 0 and 
                all(r.is_available() for r in task_manager.robots.values())):
                print("\n✓ Tüm görevler tamamlandı!")
                break
            
            sim.step()
            time.sleep(0.01)
        
        print(task_manager.get_status_summary())
        
        print("\n📊 Performans Özeti:")
        total_time = sum(t.get_duration() for t in task_manager.completed_tasks if t.get_duration())
        print(f"  • Toplam görev süresi: {total_time:.1f}s")
        print(f"  • Ortalama görev süresi: {total_time/len(task_manager.completed_tasks):.1f}s")
        
    finally:
        try:
            task_manager.shutdown()
        except Exception as e:
            print(f"⚠ Robot durdurma hatası: {e}")
        
        try:
            sim.pauseSimulation()
            print("✓ Simülasyon Durduruldu")
        except Exception as e:
            print(f"⚠ Simülasyon durdurma hatası: {e}")


def example_custom_task_priority():
    """Örnek 3: Öncelikli görev sistemi"""
    print("\n" + "="*60)
    print("ÖRNEK 3: Öncelikli Görev Sistemi")
    print("="*60 + "\n")
    
    client = RemoteAPIClient()
    sim = client.getObject('sim')
    print("✓ CoppeliaSim'e bağlanıldı")
    
    planner = AStarPlanner(GRID_SIZE_X, GRID_SIZE_Y, GRID_RESOLUTION, 
                          GRID_OFFSET_X, GRID_OFFSET_Y)
    task_manager = TaskManager()
    
    robot = Robot(sim, "PioneerP3DX", planner, robot_id="R1")
    task_manager.add_robot(robot)
    
    sim.startSimulation()
    time.sleep(0.5)
    
    try:
        # Harita hazırlığı (statik tarama - dinamik mod için enabled=False)
        scan_simulation_objects(sim, planner, ["PioneerP3DX"], enabled=False)
        if ADD_BOUNDARY_WALLS:
            planner.add_boundary_walls(thickness=WALL_THICKNESS)
        
        # Farklı önceliklerde görevler ekle
        print("📋 Öncelikli görevler ekleniyor...\n")
        task_manager.create_goto_task(6.0, 5.0, priority=0)    # Düşük öncelik
        task_manager.create_goto_task(-3.0, 4.0, priority=10)  # Yüksek öncelik - ilk yapılacak
        task_manager.create_goto_task(2.0, -2.0, priority=5)   # Orta öncelik
        task_manager.create_goto_task(4.0, 3.0, priority=8)    # Yüksek öncelik
        
        print("ℹ️  Görevler öncelik sırasına göre atanacak (büyükten küçüğe)")
        print(task_manager.get_status_summary())
        
        # Ana döngü
        iteration = 0
        while iteration < MAX_ITERATIONS:
            iteration += 1
            task_manager.update()
            
            if iteration % 100 == 0:
                pending = task_manager.get_pending_tasks()
                if pending:
                    print(f"\n[İterasyon {iteration}] Bekleyen görevler:")
                    for task in pending:
                        print(f"  • {task.task_id}: öncelik={task.priority}, hedef={task.target_position}")
            
            if (len(task_manager.get_pending_tasks()) == 0 and 
                all(r.is_available() for r in task_manager.robots.values())):
                print("\n✓ Tüm görevler tamamlandı!")
                break
            
            sim.step()
            time.sleep(0.01)
        
        print(task_manager.get_status_summary())
        
        if task_manager.completed_tasks:
            print("\n📊 Tamamlanma sırası:")
            for i, task in enumerate(task_manager.completed_tasks, 1):
                if task:  # None kontrolü
                    print(f"  {i}. Görev {task.task_id}: öncelik={task.priority}, hedef={task.target_position}")
        
        if task_manager.failed_tasks:
            print("\n❌ Başarısız görevler:")
            for task in task_manager.failed_tasks:
                if task:  # None kontrolü
                    print(f"  ✗ {task.task_id}: öncelik={task.priority}, hedef={task.target_position}")
        
    finally:
        try:
            task_manager.shutdown()
        except Exception as e:
            print(f"⚠ Robot durdurma hatası: {e}")
        
        try:
            sim.pauseSimulation()
            print("✓ Simülasyon Durduruldu")
        except Exception as e:
            print(f"⚠ Simülasyon durdurma hatası: {e}")


def example_dynamic_task_addition():
    """Örnek 4: Dinamik görev ekleme"""
    print("\n" + "="*60)
    print("ÖRNEK 4: Dinamik Görev Ekleme")
    print("="*60 + "\n")
    
    client = RemoteAPIClient()
    sim = client.getObject('sim')
    print("✓ CoppeliaSim'e bağlanıldı")
    
    planner = AStarPlanner(GRID_SIZE_X, GRID_SIZE_Y, GRID_RESOLUTION, 
                          GRID_OFFSET_X, GRID_OFFSET_Y)
    task_manager = TaskManager()
    
    robot = Robot(sim, "PioneerP3DX", planner, robot_id="R1")
    task_manager.add_robot(robot)
    
    sim.startSimulation()
    time.sleep(0.5)
    
    try:
        # Harita hazırlığı (statik tarama - dinamik mod için enabled=False)
        scan_simulation_objects(sim, planner, ["PioneerP3DX"], enabled=False)
        if ADD_BOUNDARY_WALLS:
            planner.add_boundary_walls(thickness=WALL_THICKNESS)
        
        # İlk görev
        print("📋 İlk görev ekleniyor...\n")
        task_manager.create_goto_task(6.0, 5.0, priority=1)
        
        # Ana döngü
        iteration = 0
        tasks_added_at_1000 = False
        tasks_added_at_2000 = False
        
        while iteration < MAX_ITERATIONS:
            iteration += 1
            task_manager.update()
            
            # Belirli iterasyonlarda yeni görevler ekle
            if iteration == 1000 and not tasks_added_at_1000:
                print(f"\n[İterasyon {iteration}] 🆕 Yeni görevler ekleniyor!")
                task_manager.create_goto_task(-3.0, 4.0, priority=5)
                task_manager.create_goto_task(2.0, -2.0, priority=3)
                tasks_added_at_1000 = True
            
            if iteration == 2000 and not tasks_added_at_2000:
                print(f"\n[İterasyon {iteration}] 🆕 Acil görev ekleniyor!")
                task_manager.create_goto_task(4.0, 3.0, priority=10)
                tasks_added_at_2000 = True
            
            if iteration % 200 == 0:
                pos_x, pos_y = robot.get_2d_position()
                pending = len(task_manager.get_pending_tasks())
                completed = len(task_manager.completed_tasks)
                print(f"[İterasyon {iteration}] Pos: ({pos_x:.1f}, {pos_y:.1f}) | "
                      f"Bekleyen: {pending} | Tamamlanan: {completed}")
            
            if (len(task_manager.get_pending_tasks()) == 0 and 
                all(r.is_available() for r in task_manager.robots.values())):
                print("\n✓ Tüm görevler tamamlandı!")
                break
            
            sim.step()
            time.sleep(0.01)
        
        print(task_manager.get_status_summary())
        
    finally:
        try:
            task_manager.shutdown()
        except Exception as e:
            print(f"⚠ Robot durdurma hatası: {e}")
        
        try:
            sim.pauseSimulation()
            print("✓ Simülasyon Durduruldu")
        except Exception as e:
            print(f"⚠ Simülasyon durdurma hatası: {e}")


if __name__ == "__main__":
    # Hangi örneği çalıştırmak istediğinizi seçin:
    
    print("\n" + "="*60)
    print("ÇOKLU ROBOT SİSTEMİ - ÖRNEKLER")
    print("="*60)
    print("\nHangi örneği çalıştırmak istersiniz?")
    print("1. Tek robot ile görev sistemi")
    print("2. Çoklu robot sistemi (birden fazla robot gerekir)")
    print("3. Öncelikli görev sistemi")
    print("4. Dinamik görev ekleme")
    print()
    
    choice = input("Seçiminiz (1-4): ").strip()
    
    try:
        if choice == "1":
            example_single_robot()
        elif choice == "2":
            example_multi_robot()
        elif choice == "3":
            example_custom_task_priority()
        elif choice == "4":
            example_dynamic_task_addition()
        else:
            print("Geçersiz seçim! Örnek 1 çalıştırılıyor...")
            example_single_robot()
    except Exception as e:
        print(f"\n✗ Hata oluştu: {e}")
        import traceback
        traceback.print_exc()
