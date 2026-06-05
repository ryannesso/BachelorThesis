# BachelorThesis

Tento repozitár obsahuje zdrojové kódy a experimentálne podklady k bakalárskej práci zameranej na hybridnú navigáciu mobilného robota MRVK v dynamickom, čiastočne neznámom prostredí. Projekt je postavený na prostredí ROS Noetic a Gazebo a obsahuje vlastný lokálny plánovač `Improved DWA`, podporné moduly pre spracovanie prekážok a skripty na zber a vyhodnotenie experimentov.

## Obsah repozitára

- `src/TP_MRVK/`  
  Hlavný balík so simuláciou, modelom prostredia, launch súbormi, konfiguráciou navigácie a experimentálnymi skriptmi.
- `src/improved_dwa_local_planner/`  
  Implementácia vlastného pluginu `improved_dwa_local_planner/ImprovedDWALocalPlanner`.
- `src/tracked_obstacle_msgs/`  
  Definície správ používaných pri publikovaní sledovaných dynamických prekážok.
- `src/dynamic_obstacle_layer/`  
  Vlastná costmap vrstva pracujúca so sledovanými objektmi.
- `src/obstacle_detector/`  
  Balík na detekciu a sledovanie kruhových prekážok zo skenu.

## Požiadavky

Predpokladá sa pracovné prostredie založené na:

- Ubuntu 20.04,
- ROS Noetic,
- Gazebo,
- `catkin_make`,
- `rosdep`.

Pre experimentálne skripty je vhodné mať dostupné aj:

- `python3`,
- `rosbag`,
- základné Python knižnice používané vo vyhodnocovacích skriptoch.

## Príprava pracovného priestoru

Repozitár je určený na použitie ako `catkin` pracovný priestor alebo jeho koreňová časť. Typický postup:

```bash
cd ${ROS_WS}
git clone https://github.com/ryannesso/BachelorThesis.git
cd BachelorThesis
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
export GAZEBO_MODEL_DATABASE_URI=http://models.gazebosim.org
```

Ak je repozitár použitý ako súčasť väčšieho existujúceho pracovného priestoru, je potrebné skontrolovať, že adresár `src/` obsahuje všetky balíky z tohto repozitára.

## Hlavné balíky a ich úloha

### `TP_MRVK`

Balík obsahuje:

- launch súbory pre spustenie simulácie,
- model robota MRVK,
- konfiguračné súbory pre `move_base`, costmapy a `slam_toolbox`,
- skripty pre experimentálne scenáre,
- vyhodnocovacie skripty a reporty v `docs/bags/`.

### `improved_dwa_local_planner`

Balík implementuje vlastný lokálny plánovač založený na princípe DWA. Plugin je zaregistrovaný ako:

```text
improved_dwa_local_planner/ImprovedDWALocalPlanner
```

Jeho hlavná implementácia sa nachádza v:

```text
src/improved_dwa_local_planner/src/improved_dwa_local_planner.cpp
```

### `dynamic_filter`

V balíku `src/TP_MRVK/dynamic_filter/` sa nachádza implementácia uzla `scan_cleaner_node`, ktorý publikuje:

- `/scan_cleaned`,
- `/scan_for_slam`,
- `/obstacles_tracked`.

### `obstacle_detector`

Balík poskytuje uzly na:

- zlučovanie skenov,
- extrakciu prekážok,
- sledovanie prekážok.

## Základné spustenie simulácie

Základné spustenie navigačnej simulácie:

```bash
roslaunch mrvk_gazebo robot.launch
```

Súbor `robot.launch` štandardne:

- spustí Gazebo a model robota MRVK,
- aktivuje `ekf_localization_node`,
- zapne filtrovanie laserového skenu,
- spustí uzly z `obstacle_detector`,
- spustí `slam_toolbox`,
- spustí `move_base`,
- vytvorí dynamické prekážky,
- spustí experimentálny skript `head.py`.

## Dôležité konfiguračné súbory

Najdôležitejšie súbory pre konfiguráciu riešenia:

- `src/TP_MRVK/mrvk_gazebo/launch/robot.launch`
- `src/TP_MRVK/mrvk_gazebo/launch/move_base_new.launch`
- `src/TP_MRVK/mrvk_gazebo/config/navigation/move_base.yaml`
- `src/TP_MRVK/mrvk_gazebo/config/navigation/improved_dwa_params.yaml`
- `src/TP_MRVK/mrvk_gazebo/config/navigation/dwa_local_planner.yaml`
- `src/TP_MRVK/mrvk_gazebo/config/navigation/teb.yaml`
- `src/TP_MRVK/mrvk_gazebo/config/slam/slam_toolbox_params.yaml`
- `src/TP_MRVK/mrvk_gazebo/config/costmap/costmap_common.yaml`
- `src/TP_MRVK/mrvk_gazebo/config/costmap/local_costmap.yaml`
- `src/TP_MRVK/mrvk_gazebo/config/costmap/global_costmap.yaml`

## Prepínanie lokálneho plánovača

Výber lokálneho plánovača je definovaný v:

```text
src/TP_MRVK/mrvk_gazebo/config/navigation/move_base.yaml
```

Parameter:

```yaml
base_local_planner:
```

možno nastaviť napríklad na:

- `teb_local_planner/TebLocalPlannerROS`,
- `dwa_local_planner/DWAPlannerROS`,
- `improved_dwa_local_planner/ImprovedDWALocalPlanner`.

Ak sa má použiť `Improved DWA`, je potrebné zároveň načítať:

```text
src/TP_MRVK/mrvk_gazebo/config/navigation/improved_dwa_params.yaml
```

Na tento účel slúži aj pomocný launch súbor:

```bash
roslaunch mrvk_gazebo move_base_new.launch
```

Pri porovnávaní plánovačov je vhodné mať konzistentne nastavené:

- rovnaký svet,
- rovnakú počiatočnú polohu,
- rovnaký cieľ,
- rovnaký seed experimentu.

### Odporúčané prepnutie vstupov pre `DWA` a `Improved DWA`

Pri reprodukcii experimentov je vhodné prepínať nielen lokálny plánovač, ale aj zdroj skenov:

- pre `Improved DWA` je potrebné aktivovať uzol `scan_cleaner_node` v `robot.launch`, teda odkomentovať jeho blok,
- pre `Improved DWA` je vhodné nastaviť costmapy a `slam_toolbox` tak, aby pracovali so skenom `scan_cleaned`,
- pre štandardný `DWA` sa používa nevyčistený alebo základne filtrovaný sken, teda bez aktivovaného `ScanCleaner`.

Prakticky to znamená:

- v `robot.launch` odkomentovať blok uzla `scan_cleaner_node`,
- v `src/TP_MRVK/mrvk_gazebo/config/costmap/costmap_common.yaml` skontrolovať, z akého skenu vychádza navigačná časť,
- v `src/TP_MRVK/mrvk_gazebo/config/slam/slam_toolbox_params.yaml` a v remapoch launch súboru nastaviť pre `Improved DWA` vstup na `scan_cleaned`,
- pri návrate k štandardnému `DWA` použiť pôvodné nastavenie so skenom `scan_filtered`.

## Zadanie cieľa

Navigačný cieľ možno zadať dvoma spôsobmi:

1. priamo argumentmi `goal_x` a `goal_y` pri spustení `robot.launch`,
2. publikovaním cieľa cez `send_goal.py`.

Príklad:

```bash
rosrun mrvk_gazebo send_goal.py
```

Skript publikuje cieľ na tému:

```text
/move_base_simple/goal
```

## Experimentálne scenáre

V repozitári sa nachádzajú scenáre používané pri experimentálnom overení.

### Čelný stret

Skript:

```text
src/TP_MRVK/mrvk_gazebo/scripts/bp_real_working/head.py
```

Scenár vytvára dynamickú prekážku pohybujúcu sa po trase robota a zároveň zaznamenáva vybrané témy do `rosbag`.

### Koridor

Skript:

```text
src/TP_MRVK/mrvk_gazebo/scripts/bp_real_working/corridor.py
```

Scenár obsahuje dve dynamické prekážky pohybujúce sa naprieč koridorom.

### Deväť dynamických prekážok

Skript:

```text
src/TP_MRVK/mrvk_gazebo/scripts/bp_real_working/run9notrandom.py
```

Skript vytvára deterministický scenár s deviatimi pohybujúcimi sa objektmi. Seed je nastavovaný parametrom `seed`.

## Automatizované dávkové behy

Na opakované spúšťanie scenárov a automatický zber dát slúžia skripty v:

```text
src/TP_MRVK/docs/bags/
```

Najdôležitejšie skripty:

- `batch_run_9sph.py`  
  Dávkové spúšťanie scenára s deviatimi objektmi.
- `new_metrics.py`  
  Výpočet metrík nad záznamami.
- `gp.py`  
  Generovanie základných trajektórnych a bezpečnostných grafov.
- `gp_composite.py`  
  Generovanie zložených časových priebehov a rozšírených trajektórnych výstupov.
- `run_gp_batch.py`  
  Hromadné generovanie grafov pre viaceré záznamy.

Príklad dávkového spustenia:

```bash
cd src/TP_MRVK/docs/bags
python3 batch_run_9sph.py --runs 30 --seed-start 1
```

Skript vytvorí:

- zoznam seedov,
- `rosbag` záznamy,
- súhrnný CSV pre jednotlivé behy,
- grafické výstupy nad jednotlivými záznamami.

## Výstupy experimentov

Adresár `src/TP_MRVK/docs/bags/` obsahuje:

- ukážkové `rosbag` záznamy,
- CSV reporty,
- Markdown reporty,
- exportované obrázky a PDF grafy pre jednotlivé scenáre.

Pre scenáre použité v práci sú dôležité najmä adresáre:

- `cohead/`,
- `corridor/`,
- `corridor_new_dwa/`,
- `dwa9_4/`,
- `imp9_7/`.

## Odporúčaný pracovný postup

Pre reprodukciu experimentu je vhodný tento postup:

1. zostaviť pracovný priestor cez `catkin_make`,
2. načítať prostredie cez `source devel/setup.bash`,
3. skontrolovať nastavenie lokálneho plánovača,
4. spustiť `robot.launch`,
5. overiť dostupnosť tém `/odometry/filtered`, `/scan_filtered`, `/map` a prípadne `/obstacles_tracked`,
6. spustiť alebo nechať automaticky prebehnúť vybraný scenár,
7. spracovať výsledné `rosbag` záznamy skriptmi z `docs/bags`.

## Poznámka k práci s vetvami

Praktická implementácia v repozitári sa vyvíjala postupne. Pri práci s repozitárom je vhodné skontrolovať, na ktorej vetve sa používateľ nachádza a či zodpovedá experimentálnej konfigurácii, ktorú chce reprodukovať.
