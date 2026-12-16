# drone_nav — автономна навігація БпЛА (курсовий проєкт, варіант 22)

Дисципліна «Програмно-апаратне забезпечення систем рухомих об'єктів», НУ «Львівська політехніка».

| Варіант 22 | |
|---|---|
| Маршрут | R08: (5,8; 1,4) → (8,2; 0,5) → (7,0; −0,4) → (5,2; −1,1) → (4,0; −0,1), ціль = (x₀ − Δx; y₀ − Δy) |
| Алгоритм | B — A*, діагональна евристика, 8 сусідів, w = 1,0 |
| Безпечний відступ / швидкість | 0,7 м / 0,7 м/с |
| Досліджуваний параметр | допустима помилка досягнення точки: 0,10 / 0,20 / 0,40 м |

## Структура

```
drone_coursework/
├── docs/                  розділи пояснювальної записки (аналіз, огляд, проєктування, експерименти)
└── src/drone_nav/
    ├── config/            params_v22.yaml — усі параметри; ardupilot_slam.parm — параметри EKF
    ├── launch/            sim / mission / full.launch.py
    ├── drone_nav/core/    алгоритми без ROS: карта, A*, шлях, місія, швидкість, перешкоди, метрики
    ├── drone_nav/nodes/   ROS 2 вузли: mission_manager, planner, path_follower, safety_monitor, logger
    ├── test/              модульні тести (pytest)
    └── tools/             перешкоди в Gazebo, серії експериментів, аналіз і графіки
```

## Запуск через Docker (рекомендовано для Windows)

Усе середовище (ROS 2 Humble, Gazebo Harmonic, ArduPilot SITL, Cartographer) зібрано в образі.
Покрокова інструкція — `docs/05_docker.md`. Коротко, з терміналу Ubuntu (WSL) у папці `drone_coursework`:

```bash
docker compose build
docker compose run --rm drone
```

## Демонстрація: команди по порядку

Інструкція для запуску й запису відео. Кожна команда стоїть в окремому блоці: кнопка копіювання праворуч від блоку копіює саме її. Після кожної команди натиснути **Enter**, якщо не сказано інше.

### Підготовка

1. Запустити **Docker Desktop** і дочекатися, поки значок кита біля годинника перестане рухатися.
2. Відкрити **PowerShell** (Пуск → «PowerShell») і вставити команду, яка відкриває одне вікно з трьома терміналами Ubuntu, уже в папці проєкту:

```powershell
wt.exe wsl.exe -d Ubuntu-22.04 --cd /home/enovo/drone_coursework `; split-pane -V wsl.exe -d Ubuntu-22.04 --cd /home/enovo/drone_coursework `; split-pane -H wsl.exe -d Ubuntu-22.04 --cd /home/enovo/drone_coursework
```

   * **Вікно 1** — ліва половина (симуляція);
   * **Вікно 2** — праворуч угорі (місія);
   * **Вікно 3** — праворуч унизу (перешкода і результат).

   Перед кожною командою клацнути мишкою в потрібну частину. Вставка — **правою кнопкою миші**.

**Крок 0. Вікно 1** — прибрати старий контейнер, якщо лишився від попереднього запуску:

```bash
docker rm -f drone1
```

Увімкнути запис екрана: **Win + Shift + R** → виділити весь екран → увімкнути мікрофон → **Пуск**.

---

### Політ 1 — без перешкод

**Крок 1. Вікно 1** — зайти в контейнер:

```bash
docker compose run --rm --name drone1 drone
```

Дочекатися рядка `root@docker-desktop:~/ardu_ws#`.

**Крок 2. Вікно 1** — запустити симуляцію:

```bash
ros2 launch drone_nav sim.launch.py
```

Відкриваються **Gazebo** і **RViz**. **Почекати 1–2 хв**, поки у Вікні 1 з'явиться `EKF3 IMU0 is using external nav data`.
У Gazebo: праворуч в **Entity Tree** правою кнопкою по **iris** → **Follow** (камера стежить за дроном).

**Крок 3. Вікно 2** — підключитися до контейнера:

```bash
docker exec -it drone1 bash
```

**Крок 4. Вікно 2** — запустити місію:

```bash
ros2 launch drone_nav mission.launch.py waypoint_tolerance:=0.20 experiment_name:=video_T2
```

Дрон злітає і проходить 5 точок (5–7 хв реального часу). У RViz зелена лінія — запланований шлях, синя — траєкторія.
Політ закінчився, коли у Вікні 2 знову з'явився `root@docker-desktop:~/ardu_ws#`.

---

### Перехід до польоту 2

**Крок 5. Вікно 1** — натиснути **Ctrl + C**, дочекатися, поки закриються Gazebo і RViz, потім вийти з контейнера:

```bash
exit
```

Вікно 2 саме вийде з контейнера. Другий політ запускається тільки в **новому** контейнері.

---

### Політ 2 — перешкода під час польоту

**Крок 6. Вікно 1** — новий контейнер:

```bash
docker compose run --rm --name drone1 drone
```

**Вікно 1** — симуляція:

```bash
ros2 launch drone_nav sim.launch.py
```

**Почекати 1–2 хв** до `EKF3 IMU0 is using external nav data`. У Gazebo знову **iris** → **Follow**.

**Крок 7. Вікно 2** — підключитися до нового контейнера:

```bash
docker exec -it drone1 bash
```

**Крок 8. Вікно 3** — підключитися до нового контейнера:

```bash
docker exec -it drone1 bash
```

Потім вставити команду перешкоди, але **НЕ натискати Enter**:

```bash
python3 src/drone_nav/tools/spawn_obstacle.py --x -4.2 --y -1.01 --name obs
```

**Крок 9. Вікно 2** — запустити місію:

```bash
ros2 launch drone_nav mission.launch.py waypoint_tolerance:=0.20 experiment_name:=video_T4
```

**Крок 10. Вікно 3** — коли дрон **злетів і полетів до першої точки**, клацнути у Вікно 3 і натиснути **Enter**.
З'являється перешкода, дрон перебудовує шлях (зелена лінія в RViz іде в обхід) і облітає її.

**Крок 11. Вікно 3** — коли у Вікні 2 знову з'явився `root@docker-desktop:~/ardu_ws#`, показати підсумок:

```bash
cat $(ls -td ~/drone_nav_logs/*video_T4 | head -1)/summary.json
```

Має бути `"waypoints_reached": 5` і `"success": true`. Що означають поля:
* `waypoints_reached` — скільки точок пройдено (має бути 5);
* `mission_time_s` — час місії в секундах симуляції;
* `replans` — скільки разів перебудовано шлях;
* `mean_wp_error_m` — середня похибка в точках, м;
* `min_distance_m` — найменша відстань до перешкоди, м.

---

### Завершення

1. Зупинити запис екрана кнопкою **Стоп**. Відео зберігається в «Відео → Записи екрана».
2. **Вікно 1** — натиснути **Ctrl + C**, потім:

```bash
exit
```

3. **Вікно 2** і **Вікно 3** — вийти з контейнера:

```bash
exit
```

---

### Якщо щось пішло не так

| Що видно | Що зробити |
|---|---|
| `container name "/drone1" is already in use` | у Вікні 1 виконати крок 0, потім повторити крок 1 (або 6) |
| Gazebo або RViz не відкрилися за 2 хв | у Вікні 1 **Ctrl + C**, `exit`, повторити з кроку 0 |
| Дрон не злітає понад 2 хв | у Вікні 2 **Ctrl + C**, почекати 30 с, повторити крок 4 (або 9) |
| `Cannot connect to the Docker daemon` | запустити Docker Desktop і зачекати 1–2 хв |
| `No such container: drone1` | у Вікні 1 не виконано крок 1 або контейнер уже зупинено |

Видалити старий контейнер:

```bash
docker rm -f drone1
```

## Вимоги (встановлення без Docker)

* Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic
* ArduPilot SITL з DDS і пакети `ardupilot_gz`, `ardupilot_ros` (Cartographer). Інструкції:
  ArduPilot Dev Docs → ROS 2 → «ROS 2 with SITL», «ROS 2 with Gazebo», «Cartographer SLAM with ROS 2 in SITL»
* Python: `numpy`, `matplotlib`, `pytest` (`sudo apt install python3-numpy python3-matplotlib python3-pytest`)

## Збирання

Пакет кладеться в той самий workspace, де зібрано `ardupilot_gz` і `ardupilot_ros`
(наприклад, `~/ardu_ws`):

```bash
cp -r drone_coursework/src/drone_nav ~/ardu_ws/src/
cd ~/ardu_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select drone_nav
source install/setup.bash
```

### Налаштування ArduPilot для SLAM

Окремо нічого робити не потрібно: `sim.launch.py` передає SITL файл `config/ardupilot_slam.parm`
(EKF3 за зовнішньою навігацією, без GPS і компаса) через аргумент `defaults`, а TF `odom → base_link`
від Cartographer ретранслюється в `/ap/v1/tf`. Готовність видно в журналі SITL:
`EKF3 IMU0 is using external nav data`.

Аргументи `sim.launch.py`: `gui:=true|false`, `rviz:=true|false`, `spawn_x:=8.2 spawn_y:=1.4`
(старт, за якого весь маршрут R08 лежить у лабіринті `maze.sdf`), `slam_delay:=8`,
`ap_prefix:=/ap/v1` (для ArduPilot до 4.7 — `/ap`).

## Запуск

```bash
ros2 launch drone_nav full.launch.py

ros2 launch drone_nav full.launch.py waypoint_tolerance:=0.10 experiment_name:=tol_010

ros2 launch drone_nav sim.launch.py
ros2 launch drone_nav mission.launch.py waypoint_tolerance:=0.20
```

Після посадки логер записує підсумок, і запуск завершується сам. Зупинка вручну: `Ctrl+C`.

Перешкода (T3/T4):

```bash
python3 src/drone_nav/tools/spawn_obstacle.py --x -4.2 --y -1.01 --name obs
python3 src/drone_nav/tools/spawn_obstacle.py --name obs --remove
```

Серії експериментів (з Ubuntu/WSL у папці `drone_coursework`; кожен запуск — свіжа симуляція в
контейнері `drone1`, після місії зберігається карта SLAM `map.npz`):

```bash
./tools_host_run_series.sh T2 T3 T4 tol_010_r1 tol_020_r1 tol_040_r1
```

Аналіз і графіки:

```bash
python3 src/drone_nav/tools/analyze_experiments.py logs/experiments.csv --out results --prefix tol_
python3 src/drone_nav/tools/plot_run.py logs/<каталог_запуску> --walls 8.2 1.4
python3 src/drone_nav/tools/plot_run.py logs/<каталог_T4> --map logs/<каталог_T4>/map.npz --obstacle -4.2 -1.01
```

## Перевірка роботи

```bash
ros2 topic echo /mission/state
ros2 topic echo /mission/events
ros2 topic echo /planner/stats
rviz2
```

## Тести

Однією командою, без ROS і симулятора:

```bash
cd src/drone_nav
python3 -m pytest test -v
python3 -m coverage run --source=drone_nav -m pytest test && python3 -m coverage report
```

або через colcon: `colcon test --packages-select drone_nav && colcon test-result --verbose`.

## Параметри

Усі параметри зберігаються в `config/params_v22.yaml` (NFR-2). Основні:

| Параметр | Вузол | Значення |
|---|---|---|
| `route_dx`, `route_dy`, `target_sign` | mission_manager | маршрут R08, −1 |
| `waypoint_tolerance` | mission_manager | 0,20 (досліджуваний) |
| `algorithm` | planner | B (можна A, C, D) |
| `safety_margin` | planner | 0,7 |
| `smoothing` | planner | until_stable |
| `max_speed` | path_follower | 0,7 |
| `cmd_rotation_deg` | path_follower | 90 (компенсація осей cmd_vel у AP_DDS) |
| `ap_prefix` | mission_manager, path_follower | /ap/v1 |
| тайм-аути (час симуляції) | mission_manager | ready 120, takeoff 40, plan 5, replan 10, segment 90, mission 600 с |

## Результати

Курсова робота (звіт) — `docs/Курсова робота_Стронський_ІР-33.docx` (і `.pdf`), рисунки — `docs/img/`.
Журнали всіх запусків — `logs/`, зведення — `logs/experiments.csv`, аналіз — `docs/04_experiments.md`,
тести й покриття — `docs/06_tests.md`. Знімки Gazebo для записки знімає `./tools_host_screenshots.sh`
(запуск T4 з GUI, результат у `logs/shots/`).
Сценарії T1–T5 пройдено: T2 (базовий маршрут), T3 (статична перешкода), T4 (перешкода під час
польоту: зупинка, перебудова, посадка) і T5 (допуск 0,10 / 0,20 / 0,40 м, по 3 повтори).

## Використані джерела

* ArduPilot Dev Docs: ROS 2 Interfaces; Cartographer SLAM with ROS 2 in SITL
* ROS 2 Humble Documentation
* Hart P., Nilsson N., Raphael B. A Formal Basis for the Heuristic Determination of Minimum Cost Paths, 1968
