# Kooperatív 2 robotos  Térképezési Projekt kiterjesztése több világra

---

## Tartalomjegyzék

- [Kooperatív 2 robotos  Térképezési Projekt kiterjesztése több világra](#kooperatív-2-robotos--térképezési-projekt-kiterjesztése-több-világra)
  - [Tartalomjegyzék](#tartalomjegyzék)
  - [Több-robotos felfedezés](#több-robotos-felfedezés)
  - [Python függőség](#python-függőség)
  - [Továbbfejlesztett felfedezés: tetszőleges robotok](#továbbfejlesztett-felfedezés-tetszőleges-számú-robot)
    - [Szkennelési eljárás:](#szkennelési-eljárás)
    - [Marker színek](#marker-színek)
    - [Blacklisting](#blacklisting)
- [Az explore\_map\_any\_robots.py Továbbfejlesztése és Holtpont-kezelése](#az-explore_map_any_robotspy-továbbfejlesztése-és-holtpont-kezelése)
  - [1. Könyvtárak és Kommunikációs Architektúra Cseréje](#1-könyvtárak-és-kommunikációs-architektúra-cseréje)
  - [2. Új Adatstruktúrák az Állapotkezeléshez](#2-új-adatstruktúrák-az-állapotkezeléshez)
  - [3. Új és Módosított Függvények](#3-új-és-módosított-függvények)
    - [`clean_expired_blacklists`](#clean_expired_blacklists)
    - [`check_and_blacklist_stuck_targets`](#check_and_blacklist_stuck_targets)
    - [`get_home_pose`](#get_home_pose)
    - [`map_callback`](#map_callback)
    - [`publish_selected_frontier` és `publish_blacklist_markers`](#publish_selected_frontier-és-publish_blacklist_markers)
  - [4. Navigációs Paraméterek Javítása](#4-navigációs-paraméterek-javítása)
    - [A probléma gyökere: Nem Egyező Robot-rádiusz](#a-probléma-gyökere-nem-egyező-robot-rádiusz)
    - [Alkalmazott javítások](#alkalmazott-javítások)
  - [5. Összegzés](#5-összegzés)
- [A Dinamikus N-Robotos Architektúra Kialakítása (Launch, Map Merge és RViz)](#a-dinamikus-n-robotos-architektúra-kialakítása-launch-map-merge-és-rviz)
  - [1. Dinamikus Launch Fájl és Jinja2 Sablonok](#1-dinamikus-launch-fájl-és-jinja2-sablonok)
  - [2. N-Robotos Térkép-összefűzés (Global Bounding Box Algorithm)](#2-n-robotos-térkép-összefűzés-global-bounding-box-algorithm)
  - [3. Dinamikus és Szinkronizált RViz Vizualizáció](#3-dinamikus-és-szinkronizált-rviz-vizualizáció)

---

## Több-robotos felfedezés
**Fontos:** először el kell indítani a launch fájlt *(multirobot_navigation_slam_toolbox.launch.py)*, majd futtatni kell a felfedező logikát **egy külön terminálban** *(explore_map2)*.

**Először:**

```bash
ros2 launch multi_robot_navigation multirobot_navigation_slam_toolbox.launch.py
```

**Majd egy külön terminálablakban:**
```bash
ros2 run multi_robot_explore explore_map2
```

## Python függőség
Amennyiben probléma merülne fel a működéssel, érdemes megpróbálni telepíteni a shapely Python csomagot.

Először meg kell bizonyosodni arról, hogy a rendszer naprakész:

```bash
sudo apt update
```

Szükség esetén elvégezhető a frissítés:

```bash
sudo apt upgrade
```

Ezután telepíteni kell a függőséget:

```bash
sudo apt install python3-shapely
```

Nem szabad megfeledkezni a fordításról (```colcon build```) és a bash fájl source-olásáról (```source install/setup.bash```)! Ha továbbra sem működik, meg kell próbálni törölni a generált fájlokat az (```rm -rf build/ install/ log/ src/build/ src/install/ src/log/```) paranccsal, majd újra kell fordítani a rendszert a (```colcon build```) paranccsal. 

## Továbbfejlesztett felfedezés: tetszőleges számú robot
A felfedező logika módosításra került: két fixen kódolt (hardcoded) robot helyett ez az új felfedező logika mostantól automatikusan szkenneli a robotokat.
Létrehoztunk egy új fájlt ehhez a felfedező logikához:
***multi_robot_explore/multi_robot_explore/explore_map_any_robots.py***, amelyet ezzel a paranccsal lehet elindítani:
```bash
ros2 run multi_robot_explore explore_map_any_robots
```
**Mivel az elérhető robotokat automatikusan kezeli, nem számít, hogy a launch fájl előtt vagy után kerül elindításra ez a node.**

### Szkennelési eljárás:
A szkennelési eljárás 10 másodpercenként indul el egy timer callback segítségével. Az összes elérhető topic közül megkeresi azokat, amelyek *"/robot_description"* végződésűek, feltételezve, hogy minden robot publikál ilyen típusú topicot. Ha a robot neve nem szerepel a robotnevek szótárában (dictionary), akkor a robot hozzáadásra kerül a megfelelő belső szótárakhoz az új robot kezelése érdekében.

### Marker színek
Fontos, hogy minden robotnak külön marker színe legyen. A *robot_1* és *robot_2* fixen kódolt színei helyett egy egyedi szín generálódik a robot nevéből. Egy egyenletes hash függvény használatával történik a robotok neveinek 0 és 1 közötti színárnyalat (hue) értékekre történő leképezése. Ez azt jelenti, hogy minden robotnak más lesz a marker színe, és ugyanaz a robot minden indításnál mindig ugyanazt a marker színt kapja.

### Blacklisting
Eredetileg egy potenciálisan elérhetetlen célpozíció csak akkor került feketelistára, ha a robot közelebb volt hozzá, mint 1 méter. Ez azonban a robotok elakadását okozta, mivel lehetnek távolabb is elérhetetlen pozíciók, így ez a küszöbérték 5 méterre lett növelve, ami megoldotta a robotok elakadásának problémáját.

# Az explore_map_any_robots.py Továbbfejlesztése és Holtpont-kezelése

A projekt során az eredeti `explore_map_any_robots.py` kód jelentős architekturális és logikai átalakításon esett át. Az eredeti implementáció (amely a Nav2 Action Servert használta és statikus feketelistákat alkalmazott) szűk folyosókon és dinamikus akadályok (pl. a másik robot) esetén elakadást idézett elő (deadlock). Valamint az eredeti alapkódban volt egy hiba ami a sarkokba való beragadáshoz vezetett. 

Az alábbi dokumentáció részletezi a robusztusabb, hiba-ellenálló működés érdekében bevezetett módosításokat.

## 1. Könyvtárak és Kommunikációs Architektúra Cseréje

* **Új importok:** Bekerült a `ClearEntireCostmap` szerviz hívása. Erre a robotok "memóriájának" programozott tisztításához van szükség. Szintén bekerült a `hashlib` és a `colorsys` a dinamikus, robot-specifikus vizualizációhoz.

```python
from nav2_msgs.srv import ClearEntireCostmap
import hashlib
import colorsys

```

* **Action Server helyett Publisher:** Az eredeti kód `ActionClient`-et használt a `MapsToPose` híváshoz. Ezt lecseréltük egy közvetlen `Publisher`-re, amely a `/{robot_name}/goal_pose` topicra küldi a célokat.
* Ez azért volt hasznos, mert az Action Server szigorú állapotgépe hajlamos volt beragadni. A közvetlen topic-publikálás azonnali útvonal-újratervezést kényszerít ki a Nav2-ből, felgyorsítva a felderítést.



## 2. Új Adatstruktúrák az Állapotkezeléshez

Az osztály `__init__` függvényében a statikus változókat lecseréltük dinamikus, időalapú szótárakra (Dictionaries), amelyek tárolják az állapotokat:

```python
# Célpontok kizárása időbélyeggel: {robot_name: {(y, x): timestamp}}
self.blacklists = {}          

# Menekülési fázis időzítője: {robot_name: timestamp}
self.retreat_until = {}       

```

## 3. Új és Módosított Függvények

### `clean_expired_blacklists`

```python
def clean_expired_blacklists(self):

```

* **Működése a következő:** Minden térképfrissítéskor végigiterál a `blacklists` szótáron, és törli azokat a bejegyzéseket, amelyek régebbiek 60 másodpercnél.
* Így az eredeti kód véglegesen kizárt területeket. Az időbélyeges "felejtés" garantálja, hogy a dinamikus akadályok távozása után a rendszer újra megpróbálja feltérképezni a kimaradt részeket.

### `check_and_blacklist_stuck_targets`

```python
def check_and_blacklist_stuck_targets(self, map_msg):

```

Ez a rendszer legfontosabb része a módosításoknak, amely a holtpontok feloldásáért felel. Három lépésben avatkozik be, ha egy robot 10 másodpercig megakad (Deadlock):

1. **Costmap Törlése:** Meghívja a `ClearEntireCostmap` szervizt a `local_costmap` és a `global_costmap` esetében is, törölve a fals akadályokat a memóriából.
2. **Időleges Blacklist:** Ha a robot a cél 5 méteres körzetében ragadt be, a célpontot hozzáadja a `blacklists` szótárhoz a jelenlegi időbélyeggel.
3. **Menekülő Manőver:** Beállítja a `retreat_until` időzítőt `aktuális_idő + 15 másodperc` értékre, és új célként a robot kezdőpontját (`home_pose`) adja meg.

*Példa a Costmap törlési hívásra a függvényből:*

```python
client_local = self.create_client(ClearEntireCostmap, f'/{robot}/local_costmap/clear_entirely_local_costmap')
if client_local.wait_for_service(timeout_sec=0.5):
    client_local.call_async(ClearEntireCostmap.Request())

```

### `get_home_pose`

```python
def get_home_pose(self, map_msg, robot_name):

```

* **Működése:** Kiszámolja a robot saját `/map` koordináta-rendszerének origóját (0,0), és a `tf2` segítségével transzformálja azt a közös `world` keretbe.
* Ez biztosítja a garantált visszavonulási pontot. Mivel a robotok a térkép különböző pontjairól indulnak, a "hazaküldésük" szétválasztja őket egy szűk folyosón történt találkozás esetén de természetesn nem mennek el teljesen a kiinduló pozícióig csak 15 másodpercig mennek annak az irányába majd új "úticélt" kapnak. Ez lehetőséget ad, hogy új célokkal új útvonalakon próbálkozva addig próbáljanak elmenni egymás mellett, amíg nem sikerül.

### `map_callback`

```python
def map_callback(self, msg):

```

* Elsőként meghívja a tisztító és az elakadásellenőrző rutinokat.
* De még mielőtt új felderítési célt adna egy robotnak, ellenőrzi a `retreat_until` szótárat. Ha a robot épp 15 másodperces visszavonulásban van, **nem kap új célt** (`continue`), így a Nav2 zavartalanul végrehajthatja a kikerülési manővert.

### `publish_selected_frontier` és `publish_blacklist_markers`

* Ez a vizuális diagnosztikai eszközök (Markers) publikálása az RViz számára.
* Ezek a markerek teszik lehetővé számunkra, fejlesztőknek, hogy valós időben lássuk a szoftver döntéseit. A kiválasztott célpontok a robot saját egyedi színével nagy gömbként, míg a tiltólistás pontok kis piros gömbökként jelennek meg.

---

## 4. Navigációs Paraméterek Javítása

A robotok sarokban történő beragadásának egyik okaként azonosítottuk, hogy a `global_costmap` és a `local_costmap` konfigurációjában inkonzisztencia volt, amely a `navigation_1.yaml` és `navigation_2.yaml` fájlokban egyaránt jelentkezett.

### A probléma gyökere: Nem Egyező Robot-rádiusz
Eredetileg a robot-rádiusz (`robot_radius`) paraméterek eltértek a két réteg között:
* **Local Costmap:** `0.2m` (A robot itt "kicsinek" érezte magát, ezért bátran bement a szűk sarkokba.)
* **Global Costmap:** `0.4m` (A globális tervező viszont "nagynak" látta a robotot, és a sarokba érve azt érzékelte, hogy a robot félig belelóg a falba.)

**Eredmény:** Amikor a robot beállt a sarokba, a globális útvonaltervező (Global Planner) ütközést észlelt a `0.4m`-es sugár miatt, és **megtagadta a további útvonaltervezést**. A robot így véglegesen beragadt a sarokban, mivel nem tudott kijelölni utat a biztonságos területre.

### Alkalmazott javítások
A konfigurációs fájlokban (`navigation_1.yaml`, `navigation_2.yaml`) az alábbi egységesítést és optimalizálást hajtottuk végre:

```yaml
# Robot-rádiusz egységesítése a tervezési hibák elkerüléséhez
local_costmap:
  robot_radius: 0.2
  
global_costmap:
  robot_radius: 0.2  # Módosítva 0.4-ről, hogy konzisztens legyen

# Mozgási optimalizációk
footprint_clearing_enabled: true  # Dinamikus akadályok törlése
inflation_radius: 0.4           # A biztonsági zóna szűkítése a jobb mozgékonyságért
cost_scaling_factor: 7.0        # Meredekebb költség-gradiens a falak mentén

```

---

## 5. Összegzés

A fenti kiegészítésekkel az `explore_map_any_robots.py` igyekeztünk az eddigi elakadásokat dinamikusan beavatkozással elkerülni. Így már a robotok kooperatív kikerülési és elakadási manővereket tudnak végrehajani és lekezelik a nem állandó akadályok (pl másik robot de akár emberk) jelenlétét is ezzel javítva a sikeresebb és pontosabb  a térképezés végrehajtását.


# A Dinamikus N-Robotos Architektúra Kialakítása (Launch, Map Merge és RViz)

A projekt kezdeti fázisában a rendszer szigorúan két robot (`robot_1` és `robot_2`) egyidejű szimulációjára és térképezésére volt felkészítve. Az architektúra továbbfejlesztése során a teljes kódbázist átalakítottuk egy **tetszőleges számú (N) robotot kezelni képes, dinamikusan skálázható rendszerré**. Ez a módosítás érintette a szimuláció indítását (Launch), a térképek összefűzését (Map Merge) és a vizualizációt (RViz) is.

Az alábbiakban részletezzük azokat az architekturális fejlesztéseket, amelyek ezt a rugalmasságot lehetővé teszik.

## 1. Dinamikus Launch Fájl és Jinja2 Sablonok

Az eredeti statikus YAML konfigurációs fájlokat és a duplikált indítási (Launch) node-okat egy **Jinja2 sablon alapú (templating) rendszerre** cseréltük.

* **Központi Robot Konfiguráció:** A `multirobot_navigation_slam_toolbox.launch.py` fájl elején egyetlen `ROBOTS` lista (tömb) határozza meg az indítandó robotok nevét, kezdeti koordinátáit és egyedi RGB színét. Új robot hozzáadása mindössze egyetlen új sor beszúrását igényli ebbe a listába.
* **Automatikus Fájlgenerálás:** A rendszer a Jinja2 sablonok (`.jinja`) alapján a háttérben (a `/tmp` könyvtárba) legenerálja az összes szükséges Nav2 és SLAM Toolbox paraméterfájlt minden egyes robothoz az indítás pillanatában.
* **Késleltetett Spawning (Staggered Launch):** A robotok egyszerre történő betöltése a Gazebo szimulátor összeomlásához vagy a CPU túlterheléséhez vezethetett. A dinamikus ciklusba beépítettünk egy 3 másodperces késleltetést (`TimerAction`), így a robotok egymás után, biztonságosan jellenek meg a virtuális térben.

## 2. N-Robotos Térkép-összefűzés (Global Bounding Box Algorithm)

A `map_merge.py` szkript eredetileg fixen a `map1` és `map2` változókat várta, amivel képtelen volt kezelni egy harmadik vagy többedik robotot. Ezt egy teljesen dinamikus, globális keretrendszerre cseréltük:

* **Dinamikus Feliratkozás (Subscribers):** A node bemenetként egy dinamikus `robot_names` paramétert kap a Launch fájltól, és egy ciklus segítségével generálja le a megfelelő feliratkozókat (Subscribers) és szótárakat (Dictionaries).
* **Globális Befoglalókeret (Bounding Box):** Az új algoritmus kiválaszt egy "horgony" (Anchor) térképet, majd az összes többi robot térképén ORB feature matching (illesztés) vizsgálatot végez. Kiszámol egy olyan hatalmas, közös vásznat (canvas), amelybe az összes sikeresen illesztett térkép belefér, majd ezeket eltolva és forgatva egyetlen globális térképpé olvasztja össze.
* **Dinamikus TF Generálás:** A sikeres térképillesztés után a szkript automatikusan kiszámítja és publikálja minden robot `map` -> `world` transzformációját (TF tree), garantálva, hogy a navigációs hálózat (Nav2) tudja, hol vannak a robotok a közös térben.
* **OpenCV UI Optimalizáció:** A fejlesztői vizualizációs ablakban a robotok kameráit és részeredményeit mutató miniatűrök (thumbnails) automatikus sortörést (wrapping) kaptak, így nagyszámú robot esetén sem fagynak ki a képernyőről.

## 3. Dinamikus és Szinkronizált RViz Vizualizáció

Ahogy a robotok száma dinamikussá vált, az RViz konfigurációs fájlt (`navigation.rviz`) is automatizálni kellett, hogy ne kelljen manuálisan hozzáadni a GUI-ban a további robotok vizualizációs rétegeit.

* **Jinja2 RViz Konfiguráció:** Létrehoztunk egy `navigation_template.rviz.jinja` sablont. A Launch fájl futtatásakor ez a sablon generálja le a végleges RViz fájlt, automatikusan létrehozva a `RobotModel`, `LaserScan`, `Path` és `Costmap` rétegeket minden egyes robothoz.
* **Szín-szinkronizáció:** A vizuális zaj csökkentése és az átláthatóság növelése érdekében a `ROBOTS` listában definiált egyedi RGB színeket a Launch fájl átadja mind az RViz sablonnak, mind az explorációs szkriptnek (`explore_map_any_robots.py`). Ennek köszönhetően a robotok által hagyott útvonal-nyomvonalak (Trajectory), a lézerszkennerek sugarai és az általuk kiválasztott célpont-gömbök (Target Markers) tökéletesen egyező színkódot kaptak, miközben a redundáns, alapértelmezett RViz célpont-nyilakat eltávolítottuk a letisztult felület érdekében.
