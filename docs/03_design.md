# Етап 3. Проєктування системи

## 3.1. Структурна схема

```mermaid
flowchart LR
  subgraph SIM[Симуляція]
    GZ[Gazebo Sim<br/>світ, Iris, 2D LiDAR]
    AP[ArduPilot SITL<br/>ArduCopter + AP_DDS]
  end
  CARTO[Cartographer SLAM]
  subgraph PKG[Пакет drone_nav]
    MM[mission_manager]
    PL[planner]
    PF[path_follower]
    SM[safety_monitor]
    LG[logger]
  end
  GZ -- /scan --> CARTO
  GZ -- /scan --> PF
  GZ -- /scan --> SM
  CARTO -- /map, TF map→base_link --> PL
  CARTO -- TF --> PF
  CARTO -- /map --> SM
  CARTO -- TF odom→base_link через relay /tf → /ap/v1/tf --> AP
  MM -- сервіси /ap/v1/mode_switch, /ap/v1/arm_motors, /ap/v1/experimental/takeoff --> AP
  MM -- /mission/goal --> PL
  PL -- /planned_path --> PF
  PF -- /ap/v1/cmd_vel --> AP
  PF -- /planner/replan_request --> PL
  SM -- /safety/status --> MM
  SM -- /safety/status --> PF
  MM & PL & PF & SM -- /mission/events --> LG
```

## 3.2. Вузли та їхня відповідальність

| Вузол | Відповідальність | Ядро (без ROS) |
|---|---|---|
| `mission_manager` | машина станів місії; arm/GUIDED/зліт/посадка; обчислення цілей (3)–(4); перевірка досягнення точки (8); тайм-аути; FAILSAFE | `core/mission.py`, `core/state_machine.py` |
| `planner` | приймає карту і ціль, будує costmap з відступом, запускає планувальник через фабрику, скорочує/згладжує шлях, перевіряє блокування шляху при оновленні карти; при перебудові додає свіжі точки LiDAR як перешкоди (SLAM оновлює карту із запізненням) | `core/grid.py`, `core/planners/*`, `core/path_utils.py` |
| `path_follower` | публікує команди швидкості 20 Гц за методом «морквини»; гальмує біля точки; зупиняється, якщо точка LiDAR лежить ближче `path_clearance` до шляху попереду (на `stop_distance`), і просить перебудову | `core/velocity.py`, `core/obstacle.py` |
| `safety_monitor` | контролює свіжість `/scan`, `/map`, TF; мінімальну відстань LiDAR; публікує стан безпеки | `core/obstacle.py` |
| `logger` | збирає події, телеметрію й показники; пише `events.jsonl`, `trajectory.csv`, `summary.json`, рядок у `experiments.csv` | `core/metrics.py` |

Алгоритмічне ядро `drone_nav.core` не імпортує `rclpy`, тому його покривають
модульні тести без симулятора (NFR-5, NFR-11).

## 3.3. Теми та сервіси

| Тема / сервіс | Тип | Видавець → Отримувач |
|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | Gazebo → follower, safety, cartographer |
| `/map` | `nav_msgs/OccupancyGrid` | cartographer → planner, safety |
| TF `map → base_link` | `tf2_msgs/TFMessage` | cartographer → усі |
| `/mission/goal` | `std_msgs/String` (JSON: id, index, x, y) | mission_manager → planner |
| `/mission/goal_pose` | `geometry_msgs/PoseStamped` | mission_manager → RViz (візуалізація) |
| `/mission/state` | `std_msgs/String` | mission_manager → follower, logger |
| `/planned_path` | `nav_msgs/Path` | planner → follower, logger |
| `/planner/stats` | `std_msgs/String` (JSON) | planner → mission_manager, logger |
| `/planner/replan_request` | `std_msgs/String` (причина) | follower → planner |
| `/follower/enable` | `std_msgs/Bool` | mission_manager → follower |
| `/follower/status` | `std_msgs/String` (JSON) | follower → mission_manager, logger |
| `/safety/status` | `std_msgs/String` (JSON) | safety → mission_manager, follower, logger |
| `/mission/events` | `std_msgs/String` (JSON) | усі → logger |
| `/ap/v1/cmd_vel` | `geometry_msgs/TwistStamped` | follower → ArduPilot |
| `/ap/v1/mode_switch`, `/ap/v1/arm_motors`, `/ap/v1/experimental/takeoff`, `/ap/v1/prearm_check` | сервіси | mission_manager → ArduPilot |
| `/ap/v1/status` | `ardupilot_msgs/Status` | ArduPilot → mission_manager |
| `/ap/v1/gps_global_origin/filtered` | `geographic_msgs/GeoPointStamped` | ArduPilot → mission_manager (готовність EKF) |
| `/ap/v1/tf` | `tf2_msgs/TFMessage` | relay `/tf` → ArduPilot (зовнішня навігація) |

JSON у `std_msgs/String` обрано, щоб не створювати окремий пакет
інтерфейсів: формат подій легко розширювати без перескладання (NFR-9).

## 3.4. Стани місії

```mermaid
stateDiagram-v2
  [*] --> WAIT_READY
  WAIT_READY --> SET_GUIDED: теми, TF, сервіси, початок EKF готові
  SET_GUIDED --> ARMING: режим GUIDED
  ARMING --> TAKEOFF: armed
  TAKEOFF --> PLANNING: висота досягнута
  PLANNING --> FOLLOWING: шлях отримано
  FOLLOWING --> BLOCKED: перешкода / шлях заблоковано
  BLOCKED --> FOLLOWING: новий шлях
  FOLLOWING --> HOLD: e ≤ допуску
  HOLD --> PLANNING: є наступна точка
  HOLD --> LANDING: остання точка
  LANDING --> DONE: disarmed
  WAIT_READY --> FAILSAFE: тайм-аут
  SET_GUIDED --> FAILSAFE
  ARMING --> FAILSAFE
  TAKEOFF --> FAILSAFE
  PLANNING --> FAILSAFE: шлях не знайдено за plan_timeout
  FOLLOWING --> FAILSAFE: тайм-аут ділянки / втрата даних
  BLOCKED --> FAILSAFE: перебудова не вдалася за replan_timeout
  HOLD --> FAILSAFE
  FAILSAFE --> LANDING: команда LAND
  DONE --> [*]
```

Підсумок місії: `success = true`, якщо всі точки досягнуто і стан `DONE`
настав без проходження через `FAILSAFE`.

## 3.5. Обробка помилок (розділ 8.5)

| Помилка | Виявлення | Реакція |
|---|---|---|
| немає одометрії / TF / карти / LiDAR | `safety_monitor`: вік повідомлення > `data_timeout` | FAILSAFE → LAND |
| відмова сервісу mode / arm / takeoff / land | відповідь `false` або тайм-аут виклику | до `service_retries` повторів, потім FAILSAFE |
| неочікуване роззброєння | `/ap/v1/status.armed == false` у польоті | FAILSAFE, місія неуспішна |
| немає шляху до точки | `planner/stats.found == false` довше `plan_timeout` | FAILSAFE → LAND |
| немає оновлення маршруту після блокування | стан BLOCKED довше `replan_timeout` | FAILSAFE → LAND |
| тайм-аут зльоту / ділянки / місії | `takeoff_timeout`, `segment_timeout`, `mission_timeout` | FAILSAFE → LAND |
| перешкода ближче критичної відстані | min LiDAR < `critical_distance` | нульова швидкість; якщо триває > 3 с — FAILSAFE |

## 3.6. Проєктні рішення

| Питання (розділ 6) | Рішення |
|---|---|
| Структура пакета | один ament_python пакет `drone_nav`: `core/` (чисті алгоритми), `nodes/` (тонкі ROS-обгортки) |
| Формат контрольних точок | YAML-список зміщень `[dx, dy]`; знак формули `target_sign: -1` |
| Умова перемикання точки | e ≤ `waypoint_tolerance` протягом `hold_time` = 0,5 с, потім нульова швидкість і перехід |
| Клітина ↔ світ | `floor` за (5)–(6), назад — центр клітини |
| Згладжування | видалення колінеарних точок + line-of-sight до припинення змін |
| Припинення застарілого маршруту | follower зупиняється при новому `/planned_path` з іншим `plan_id` або за командою stop; planner публікує порожній шлях при скасуванні |
| Тимчасова відсутність маршруту | дрон зависає (нульова швидкість), лічиться `replan_timeout` |
| Тайм-аути (с часу симуляції) | `ready_timeout` 120 с, `data_timeout` 1,5 с, `takeoff_timeout` 40 с, `plan_timeout` 5 с, `replan_timeout` 10 с, `segment_timeout` 90 с, `mission_timeout` 600 с |
| Критерії аварійної посадки | будь-яка подія з таблиці 3.5 |
| Виявлення нової перешкоди | точки LiDAR порівнюються із запланованим шляхом попереду, а не з прямим коридором: відомі стіни (на відстані відступу 0,7 м) не спричиняють хибних зупинок |
| Невідомі клітини | прохідні з підвищеною вартістю (`unknown_cost` = 3), рух контролюється LiDAR |
| Заміна алгоритму | параметр `planner.algorithm` (A/B/C/D або явні `neighbors/heuristic/weight`) |
| Відлік часу | усі тайм-аути й тривалості рахуються за годинником ROS (`use_sim_time`, тема `/clock`), а не за годинником комп'ютера: на слабкому ПК Gazebo працює на 15–20 % реальної швидкості, і «настінні» тайм-аути спрацьовували б у 5–7 разів раніше |
| Готовність до зльоту | крім тем, сервісів і TF потрібен початок координат EKF (`/ap/v1/gps_global_origin/filtered` ≠ 0): без нього ArduPilot відхиляє зліт у GUIDED |
| Простір імен ArduPilot | параметр `ap_prefix` (`/ap/v1` для ArduPilot 4.7+, `/ap` для старіших) |
| Навігація ArduPilot за SLAM | `config/ardupilot_slam.parm` передається SITL під час старту (`defaults`); TF `odom → base_link` від Cartographer ретранслюється в `/ap/v1/tf` (AP_DDS_External_Odom); TF Gazebo вимкнено (`use_gz_tf:=false`), щоб не було двох джерел `odom → base_link` |
| Кадр команд швидкості | ArduPilot приймає одометрію як FLU (вісь x карти = північ), а `cmd_vel` у кадрі `map` — як ENU (x = схід), тому без компенсації команда повертається на −90° (дрон летів по дузі). Вузол `path_follower` попередньо повертає вектор на `cmd_rotation_deg` = 90° (функція `map_to_ap_command`, покрита тестом). Кадр `base_link` не використано, бо AP_DDS не змінює знак осі y при переході FLU → FRD |
| Стартова позиція | у світі `maze.sdf` старт за замовчуванням (0; 0) розташований біля західної стіни, і за формулами (3)–(4) усі точки R08 опиняються за стіною (за знака «+» точка P4 потрапляє в стіну y = −1). Дрон спавниться в точці (8,2; 1,4): це максимум мінімальної відстані від усіх точок маршруту до стін (0,84 м > відступу 0,7 м), знайдений перебором із кроком 0,1 м. Тоді цілі в системі карти: (−5,8; −1,4), (−8,2; −0,5), (−7,0; 0,4), (−5,2; 1,1), (−4,0; 0,1) |

## 3.7. Параметри

Усі параметри зібрано у `config/params_v22.yaml`. Для експериментів
допуск перевизначається аргументом launch:
`waypoint_tolerance:=0.10 | 0.20 | 0.40`.
