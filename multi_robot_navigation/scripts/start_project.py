#!/usr/bin/env python3
import os
import sys
import random
import subprocess
from ament_index_python.packages import get_package_share_directory

# A hálózat izolálása és a stabilabb CycloneDDS kényszerítése
#os.environ["ROS_DOMAIN_ID"] = "1"
#os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST" # Az elavult ROS_LOCALHOST_ONLY helyett
#os.environ["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"

# === KOORDINÁTA SABLONOK (PRESETEK) ===
WORLD_PRESETS = {
    'home.sdf': {
        'Dobozos szoba':    [[1.5, -5.5],   [4.0, -5.0],    [4.0, -3.0]],
        'Kukás szoba':      [[1.0, 5.0],    [4.0, 1.0],     [2.0, 2.0]],
        'Asztalos szoba':   [[-2.0, 5.0],   [-3.0, 4.0],    [-5.0, 4.0]],
        'Középső szoba':    [[-2.2, 1.0],   [-1.0, -0.2]],
        'Kicsi szoba':      [[-1.0, -2.2],  [-2.3, -3.3]]
    },
    'maze.sdf': {
        'Kör':              [[-6.5, -0.5],  [-6.0, 2.5],    [-2.0, 0.0]],
        'Bal felső sarok':  [[3.0, 6.0],    [6.0, 8.0]],
        'Folyosó':          [[5.0, 0.5],    [5.0, -2.2],    [3.0, -6.0]],
        'Jobb felső T':     [[8.5, -9.0],   [9.0, -14.0],   [5.0, -11.0]],
        'Jobb szélső':      [[2.5, -13.0],  [-3.0, -14.0]],
        'Jobb alsó T':      [[-3.0, -11.0], [-3.0, -7.0],   [-1.0, -8.0]]
    },
    'house.sdf': {
        'Bal felső':        [[2.0, 1.5],    [2.8, 3.0],     [4.0, 2.5]],
        'Jobb felső':       [[4.0, 0.0],    [3.0, -1.0]],
        'Bal alsó':         [[0.0, 3.0],    [-1.0, 2.0]],
        'Jobb alsó':        [[-1.5, -1.2],  [-0.5, -0.2]],
    }
}

def select_room_for_robot(robot_name, rooms_dict):
    """Megjeleníti a szobák listáját és bekéri a választást a robothoz."""
    room_names = list(rooms_dict.keys())
    
    print(f"\n--- \033[95m{robot_name}\033[0m indítási helye ---")
    for idx, room in enumerate(room_names, start=1):
        print(f" {idx} -> {room} ({len(rooms_dict[room])} lehetséges pont)")
        
    while True:
        try:
            valasztas = input(f"Válassz helyiséget a {robot_name} számára (1-{len(room_names)}): ")
            if not valasztas: # Alapértelmezetten az első szoba
                return room_names[0]
            
            idx = int(valasztas) - 1
            if 0 <= idx < len(room_names):
                return room_names[idx]
            else:
                print(f"Kérlek a megadott tartományból válassz (1-{len(room_names)})!")
        except ValueError:
            print("Érvénytelen szám, kérlek próbáld újra!")

def get_manual_coords(robot_name):
    """Bekéri a koordinátákat kézzel a felhasználótól."""
    print(f"\n--- \033[96m{robot_name}\033[0m kézi koordináták ---")
    while True:
        try:
            x = float(input(f" {robot_name} X pozíció: "))
            y = float(input(f" {robot_name} Y pozíció: "))
            return [x, y]
        except ValueError:
            print("Érvénytelen számformátum! Kérlek használj pontot a tizedesekhez (pl: 2.5).")

def main():
    print("\n=== ROS 2 Interaktív Multi-Robot Indító ===")
    
    # 1. LÉPÉS: Világok mappa dinamikus beolvasása
    try:
        pkg_path = get_package_share_directory('multi_robot_navigation')
        worlds_dir = os.path.join(pkg_path, 'worlds')
    except Exception as e:
        print(f"[HIBA] Nem található a csomag share könyvtára: {e}")
        sys.exit(1)

    # DInamikusan megkeressük a Git repóból telepített XML fájlt, így bárki gépén működni fog!
    cyclonedds_path = os.path.join(pkg_path, 'config', 'cyclonedds.xml')
    os.environ["CYCLONEDDS_URI"] = f"file://{cyclonedds_path}"

    if not os.path.exists(worlds_dir):
        print(f"[HIBA] A worlds mappa nem létezik: {worlds_dir}")
        sys.exit(1)

    sdf_worlds = [f for f in os.listdir(worlds_dir) if f.endswith('.sdf')]
    sdf_worlds.sort()

    if not sdf_worlds:
        print("[HIBA] Nem található .sdf világfájl!")
        sys.exit(1)

    print("\nElérhető világok:")
    for idx, world in enumerate(sdf_worlds, start=1):
        has_preset = " \033[92m[Van szobalista]\033[0m" if world in WORLD_PRESETS else " \033[93m[Nincs szobalista]\033[0m"
        print(f" {idx} -> {world}{has_preset}")

    while True:
        try:
            valasztas = input(f"\nVálassz egy világot (1-{len(sdf_worlds)}): ")
            if not valasztas:
                selected_world = sdf_worlds[0]
                break
            valasztas_idx = int(valasztas) - 1
            if 0 <= valasztas_idx < len(sdf_worlds):
                selected_world = sdf_worlds[valasztas_idx]
                break
            else:
                print("Tartományon kívüli szám!")
        except ValueError:
            print("Érvénytelen szám!")

    print(f"-> Kiválasztott világ: \033[94m{selected_world}\033[0m")
    has_preset = selected_world in WORLD_PRESETS

    # 2. LÉPÉS: Pozícionálási mód kiválasztása
    print("\nPozícionálási opciók:")
    if has_preset:
        print(" 1 -> Előre megadott helyiségek (Preset)")
    else:
        print(" 1 -> Alapértelmezett fix koordináták (robot_1: 0,0 ; robot_2: 1,1)")
    print(" 2 -> Kézi koordináta megadás")
    print(" 3 -> Teljesen véletlenszerű (Random) pozíciók")

    while True:
        mode_choice = input("\nVálassz indítási módot (1-3): ")
        if not mode_choice:
            mode_choice = '1'
        if mode_choice in ['1', '2', '3']:
            break
        print("Érvénytelen opció! Kérlek 1, 2 vagy 3-at írj be.")

    # Változók inicializálása a jelentéshez
    loc_summary_r1 = ""
    loc_summary_r2 = ""
    pt1 = [0.0, 0.0]
    pt2 = [0.0, 0.0]

    # Véletlenszerű Yaw szög generálása MINDEN üzemmódhoz (-pi és pi között)
    yaw1 = round(random.uniform(-3.1416, 3.1416), 4)
    yaw2 = round(random.uniform(-3.1416, 3.1416), 4)

    # 3. LÉPÉS: Koordináták meghatározása a választott mód alapján
    if mode_choice == '1':
        if has_preset:
            # Van preset -> Szobaválasztás menü
            available_rooms = WORLD_PRESETS[selected_world]
            room_r1 = select_room_for_robot("robot_1", available_rooms)
            room_r2 = select_room_for_robot("robot_2", available_rooms)
            
            pt1 = random.choice(available_rooms[room_r1])
            pt2 = random.choice(available_rooms[room_r2])
            loc_summary_r1 = f"Preset helyiség: {room_r1}"
            loc_summary_r2 = f"Preset helyiség: {room_r2}"
        else:
            # Nincs preset -> Automatikus fix koordináták (Nem kér be semmit)
            pt1 = [0.0, 0.0]
            pt2 = [1.0, 1.0]
            loc_summary_r1 = "Alapértelmezett fix pont"
            loc_summary_r2 = "Alapértelmezett fix pont"

    elif mode_choice == '2':
        # Kézi koordináta megadás
        pt1 = get_manual_coords("robot_1")
        pt2 = get_manual_coords("robot_2")
        loc_summary_r1 = "Kézzel megadott"
        loc_summary_r2 = "Kézzel megadott"

    elif mode_choice == '3':
        # Teljesen random pozíciók (pl. a labirintus és ház méreteihez igazítva -6 és +6 méter között)
        pt1 = [round(random.uniform(-6.0, 6.0), 2), round(random.uniform(-6.0, 6.0), 2)]
        pt2 = [round(random.uniform(-6.0, 6.0), 2), round(random.uniform(-6.0, 6.0), 2)]
        loc_summary_r1 = "Véletlenszerűen generált"
        loc_summary_r2 = "Véletlenszerűen generált"

    # 4. Összegzés megjelenítése
    print(f"\n==========================================")
    print(f" \033[1mINDÍTÁSI JELENTÉS\033[0m")
    print(f"------------------------------------------")
    print(f" Világ:  {selected_world}")
    print(f" robot_1: {loc_summary_r1} -> X: {pt1[0]}, Y: {pt1[1]}, Yaw: {yaw1} rad")
    print(f" robot_2: {loc_summary_r2} -> X: {pt2[0]}, Y: {pt2[1]}, Yaw: {yaw2} rad")
    print(f"==========================================")

    # 5. ROS 2 Launch indítása
    cmd = [
        "ros2", "launch", "multi_robot_navigation", "multirobot_navigation_slam_toolbox.launch.py",
        f"world:={selected_world}",
        f"r1_x:={pt1[0]}", f"r1_y:={pt1[1]}", f"r1_yaw:={yaw1}",
        f"r2_x:={pt2[0]}", f"r2_y:={pt2[1]}", f"r2_yaw:={yaw2}"
    ]
    
    print("\nROS 2 rendszer indítása...")
    try:
        subprocess.run(cmd)
    except KeyboardInterrupt:
        print("\nSzimuláció leállítva.")

if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print("\n\nKilépés...")