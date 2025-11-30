"""
CoppeliaSim Çoklu Robot Görev Yönetim Sistemi - Ana Dosya
Multi-Robot Task Management System for CoppeliaSim - Main File

Bu dosya modülleri import eder ve basit bir örnek kullanım sağlar.
Daha fazla örnek için multi_robot_example.py dosyasına bakın.
"""

from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import time

# Modülleri import et
from constants import *
from planner import AStarPlanner
from task import Task
from robot import Robot
from task_manager import TaskManager
from utils import scan_simulation_objects
import time

# GUI Harita görselleştirme
try:
    from map_visualizer import init_visualizer, get_visualizer, run_gui_loop
    GUI_AVAILABLE = True
except ImportError:
    GUI_AVAILABLE = False
    print("PyQt5 bulunamadi, GUI goerselleştirme devre disi")
    print("  Kurulum: pip install PyQt5")


# ========================
# ANA PROGRAM
# ========================

if __name__ == "__main__":
    print("="*60)
    print("CoppeliaSim Coklu Robot Gorev Yonetim Sistemi")
    print("="*60)
    print()
    
    if not GUI_AVAILABLE:
        print("HATA: PyQt5 gereklidir. Lutfen 'pip install PyQt5' komutuyla yukleyin.")
        exit(1)
    
    # CoppeliaSim'e baglan
    client = RemoteAPIClient()
    sim = client.getObject('sim')
    print("CoppeliaSim'e baglandi\n")
    
    # Planlayici olustur
    planner = AStarPlanner(GRID_SIZE_X, GRID_SIZE_Y, GRID_RESOLUTION, 
                          GRID_OFFSET_X, GRID_OFFSET_Y)
    
    # Gorev yoneticisi olustur
    task_manager = TaskManager()
    
    # Robot ekle (ornek - tek robot)
    try:
        robot1 = Robot(sim, "PioneerP3DX[0]", planner, robot_id="R1")
        task_manager.add_robot(robot1)
        # Birden fazla robot eklemek icin:
        # robot2 = Robot(sim, "PioneerP3DX[1]", planner, robot_id="R2")
        # task_manager.add_robot(robot2)
        print("Robot(lar) eklendi\n")
    except Exception as e:
        print(f"Robot eklenemedi: {e}")
        exit(1)
    
    # Simulasyon durumu - mutable dictionary kullaniyoruz
    state = {
        'started': False,
        'iteration': 0
    }
    
    # Callback fonksiyonlari
    def on_start():
        """Simulasyonu baslat"""
        print("\n--- Simulasyon baslatiliyor ---")
        sim.startSimulation()
        time.sleep(0.5)
        
        # Haritayi tara (opsiyonel - dinamik mod icin False yapin)
        ENABLE_STATIC_SCAN = False  # Dinamik mod icin False
        scan_simulation_objects(sim, planner, ["PioneerP3DX"], enabled=ENABLE_STATIC_SCAN)
        
        # Sinir duvarlari ekle
        if ADD_BOUNDARY_WALLS:
            planner.add_boundary_walls(thickness=WALL_THICKNESS)
            print("Sinir duvarlari eklendi\n")
        
        # Örnek görevler kaldırıldı - artık GUI'den eklenebilir
        print("Simulasyon hazir! GUI'den gorev ekleyebilirsiniz.\n")
        
        state['started'] = True
        state['iteration'] = 0
    
    def on_pause(is_paused):
        """Simulasyonu duraklat/devam ettir"""
        if is_paused:
            try:
                sim.pauseSimulation()
                print("\n--- Simulasyon duraklatildi ---")
            except Exception as e:
                print(f"Duraklat hatasi: {e}")
        else:
            try:
                sim.startSimulation()
                print("\n--- Simulasyon devam ediyor ---")
            except Exception as e:
                print(f"Devam ettir hatasi: {e}")
    
    def on_stop():
        """Simulasyonu durdur ve kapat"""
        print("\n--- Sistem kapatiliyor ---")
        
        # Robotlari durdur
        try:
            task_manager.shutdown()
        except Exception as e:
            print(f"Robot durdurma hatasi: {e}")
        
        # Birkac adim bekle
        try:
            for _ in range(10):
                sim.step()
                time.sleep(0.01)
        except Exception as e:
            print(f"Simulasyon adim hatasi: {e}")
        
        # Simulasyonu durdur
        try:
            sim.pauseSimulation()
            print("Simulasyon durduruldu")
        except Exception as e:
            print(f"Simulasyon durdurma hatasi: {e}")
        
        # Final raporu
        if state['started']:
            print("\n" + task_manager.get_status_summary())
            
            if task_manager.completed_tasks:
                print("\nTamamlanan gorevler:")
                for task in task_manager.completed_tasks:
                    if task:
                        duration = task.get_duration()
                        duration_str = f"({duration:.1f}s)" if duration else ""
                        print(f"  {task.task_id}: {task.target_position} {duration_str}")
            
            if task_manager.failed_tasks:
                print("\nBasarisiz gorevler:")
                for task in task_manager.failed_tasks:
                    if task:
                        print(f"  {task.task_id}: {task.target_position}")
    
    def on_update():
        """Simulasyon guncelleme dongüsü (her adimda cagirilir)"""
        if not state['started']:
            return True
        
        try:
            state['iteration'] += 1
            
            # Gorev sistemini guncelle
            task_manager.update()
            
            # Debug modu: Her iterasyonda özet göster
            if DEBUG_MODE:
                print("\n" + "="*70)
                print(f"🔍 DEBUG MODU - İterasyon {state['iteration']}")
                print("="*70)
                
                # Robot durumları
                print("\n📊 ROBOT DURUMLARI:")
                for robot in task_manager.robots.values():
                    pos_x, pos_y = robot.get_2d_position()
                    status = robot.status.value
                    task_info = f"Gorev: {robot.current_task.task_id}" if robot.current_task else "Bosta"
                    print(f"  🤖 Robot {robot.robot_id}:")
                    print(f"     Pozisyon: ({pos_x:.2f}, {pos_y:.2f})")
                    print(f"     Durum: {status}")
                    print(f"     {task_info}")
                
                # Engel istatistikleri
                print("\n📦 ENGEL İSTATİSTİKLERİ:")
                debug_stats = planner.debug_stats
                print(f"  ➕ Toplam Eklenen: {debug_stats['obstacles_added']} hücre")
                print(f"  ➖ Toplam Kaldırılan: {debug_stats['obstacles_removed']} hücre")
                print(f"  📊 Toplam Engel: {sum(1 for v in planner.obstacle_map.values() if v)} hücre")
                
                if debug_stats['last_added']:
                    last = debug_stats['last_added']
                    print(f"\n  ➕ Son Eklenen:")
                    print(f"     Konum: ({last.get('x', 0):.2f}, {last.get('y', 0):.2f})")
                    print(f"     Grid: ({last.get('grid_x', 0)}, {last.get('grid_y', 0)})")
                    print(f"     Kaynak: {last.get('source', 'N/A')}")
                    print(f"     Zaman: {last.get('time', 'N/A')}")
                
                if debug_stats['last_removed']:
                    last = debug_stats['last_removed']
                    print(f"\n  ➖ Son Kaldırılan:")
                    print(f"     Konum: ({last.get('x', 0):.2f}, {last.get('y', 0):.2f})")
                    print(f"     Grid: ({last.get('grid_x', 0)}, {last.get('grid_y', 0)})")
                    print(f"     Kaynak: {last.get('source', 'N/A')}")
                    print(f"     Zaman: {last.get('time', 'N/A')}")
                
                # Görev durumu
                print("\n📋 GÖREV DURUMU:")
                pending = task_manager.get_pending_tasks()
                print(f"  Bekleyen: {len(pending)}")
                print(f"  Tamamlanan: {len(task_manager.completed_tasks)}")
                print(f"  Başarısız: {len(task_manager.failed_tasks)}")
                
                print("\n" + "="*70)
                
                # Debug bilgilerini planner'a ekle (GUI için)
                if hasattr(planner, 'debug_stats'):
                    planner.debug_stats['iteration'] = state['iteration']
                
                # Debug modunda her iterasyonda duraklat
                if DEBUG_PAUSE_ON_ITERATION:
                    print("⏸️  Simülasyon duraklatıldı (Debug modu)")
                    print("   Devam etmek için GUI'deki 'Devam Ettir' butonuna basın")
                    # Simülasyonu duraklat
                    try:
                        sim.pauseSimulation()
                    except:
                        pass
                    # GUI'yi güncelle (debug bilgileriyle)
                    if visualizer:
                        visualizer.is_paused = True
                        visualizer.pause_button.setText("Devam Ettir")
                        visualizer.pause_button.setStyleSheet("""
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
                        # Timer'ı durdur
                        if visualizer.simulation_timer:
                            visualizer.simulation_timer.stop()
                    return True  # Devam et ama duraklatılmış durumda
            
            # Normal mod: Sadece belirli aralıklarla rapor
            elif state['iteration'] % DEBUG_INTERVAL == 0:
                print(f"\n[Iterasyon {state['iteration']}]")
                for robot in task_manager.robots.values():
                    pos_x, pos_y = robot.get_2d_position()
                    status = robot.status.value
                    task_info = f"Gorev: {robot.current_task.task_id}" if robot.current_task else "Bosta"
                    print(f"  Robot {robot.robot_id}: Pos({pos_x:.2f}, {pos_y:.2f}) | {status} | {task_info}")
                
                # Görev listesini güncelle
                if visualizer:
                    visualizer.update_task_list()
                    visualizer.update_task_goals_on_map()
            
            # Her iterasyonda görev listesini güncelle (daha sık güncelleme için)
            if state['iteration'] % 10 == 0:
                if visualizer:
                    visualizer.update_task_list()
                    visualizer.update_task_goals_on_map()
            
            # Tum gorevler tamamlandi mi?
            if (len(task_manager.get_pending_tasks()) == 0 and 
                all(r.is_available() for r in task_manager.robots.values())):
                print("\nTum gorevler tamamlandi!")
                # Pencereyi kapatma, sadece mesaj göster
                if visualizer:
                    visualizer.update_task_list()
                return True  # Simulasyonu durdurma, arayüz açık kalsın
            
            # Maksimum iterasyon kontrolu
            if state['iteration'] >= MAX_ITERATIONS:
                print(f"\nMaksimum iterasyon sayisina ulasildi ({MAX_ITERATIONS})")
                return False  # Simulasyonu durdur
            
            sim.step()
            return True  # Devam et
            
        except Exception as e:
            print(f"\nHata: {e}")
            import traceback
            traceback.print_exc()
            return False  # Hata olursa durdur
    
    def on_create_task(task_type: str, params: dict):
        """GUI'den gorev olusturma callback'i"""
        try:
            if task_type == 'goto':
                task_manager.create_goto_task(params['x'], params['y'], priority=params['priority'])
            elif task_type == 'deliver':
                task_manager.create_deliver_task(
                    pickup_x=params['pickup_x'], pickup_y=params['pickup_y'],
                    delivery_x=params['delivery_x'], delivery_y=params['delivery_y'],
                    priority=params['priority']
                )
            elif task_type == 'return':
                task_manager.create_return_task(
                    destination_x=params['x'], destination_y=params['y'],
                    priority=params['priority']
                )
            elif task_type == 'patrol':
                task_manager.create_patrol_task(
                    waypoints=params['waypoints'],
                    priority=params['priority']
                )
            print(f"✓ Yeni görev eklendi: {task_type}")
            print(task_manager.get_status_summary())
            
            # GUI'yi güncelle
            if visualizer:
                visualizer.update_task_list()
                visualizer.update_task_goals_on_map()
        except Exception as e:
            print(f"✗ Görev oluşturma hatası: {e}")
            import traceback
            traceback.print_exc()
    
    def get_tasks():
        """Tüm görevleri döndür (GUI için)"""
        all_tasks = task_manager.tasks + task_manager.completed_tasks + task_manager.failed_tasks
        return all_tasks
    
    # GUI Harita Goerselleştirme Penceresini Baslat
    print("GUI harita goerselleştirme baslatiliyor...")
    visualizer = init_visualizer(GRID_SIZE_X, GRID_SIZE_Y, 
                   initial_width=GUI_WINDOW_WIDTH, 
                   initial_height=GUI_WINDOW_HEIGHT,
                   position_x=GUI_WINDOW_POS_X, 
                   position_y=GUI_WINDOW_POS_Y)
    print("GUI penceresi acildi\n")
    
    # Callback'leri ayarla
    visualizer.set_callbacks(
        start_callback=on_start,
        pause_callback=on_pause,
        stop_callback=on_stop,
        update_callback=on_update,
        create_task_callback=on_create_task,
        get_tasks_callback=get_tasks
    )
    
    # İlk görev listesini güncelle
    visualizer.update_task_list()
    
    print("="*60)
    print("Simulasyon hazir!")
    print("Baslatmak icin GUI uzerindeki 'Simulasyonu Baslat' butonuna basin")
    print("="*60)
    print()
    
    # GUI event loop'una kontrolu ver (blocking)
    run_gui_loop()

