# Запуск проєкту через Docker на Windows

## Крок 1. WSL2 з Ubuntu (≈15 хв)

Docker Desktop працює поверх WSL2, а графіка Gazebo показується через WSLg.

1. Пуск → PowerShell → «Запуск від імені адміністратора»:
   ```
   wsl --install -d Ubuntu-22.04
   ```
2. Перезавантажте комп'ютер. У вікні Ubuntu створіть користувача (латиницею) і пароль.

Перевірка: у PowerShell `wsl -l -v` показує `Ubuntu-22.04` з `VERSION 2`.

## Крок 2. Docker Desktop (≈10 хв)

1. Завантажте Docker Desktop з docker.com і встановіть, залишивши галочку **Use WSL 2**.
2. Запустіть Docker Desktop → Settings → Resources → **WSL integration** → увімкніть
   `Ubuntu-22.04` → Apply & restart.
3. Settings → Resources → Advanced: виділіть контейнерам щонайменше 6 ГБ пам'яті й 4 ядра
   (якщо цей пункт є; у режимі WSL2 межі задаються файлом `%USERPROFILE%\.wslconfig`).

Перевірка: у терміналі Ubuntu `docker run --rm hello-world` пише «Hello from Docker!».

## Крок 3. Проєкт у Linux (≈1 хв)

У терміналі Ubuntu (замініть `ІМʼЯ` на назву папки користувача Windows):

```bash
cp -r "/mnt/c/Users/ІМʼЯ/Downloads/drone_coursework" ~/
cd ~/drone_coursework
```

Копіювати потрібно, бо робота з диском C: усередині WSL у рази повільніша.
З Windows ця папка доступна в провіднику за адресою `\\wsl$\Ubuntu-22.04\home\<користувач>\drone_coursework`.

## Крок 4. Збирання образу (40–90 хв, один раз)

```bash
docker compose build
```

Знадобиться ≈15 ГБ на диску й стабільний інтернет. Наприкінці має з'явитися `Built` / `naming to docker.io/library/drone_nav:humble`.

## Крок 5. Модульні тести в контейнері

```bash
docker compose run --rm drone bash -c "cd src/drone_nav && python3 -m pytest test -v"
```

Перевірка: `78 passed`.

## Крок 6. Перевірка графіки

```bash
docker compose run --rm drone ros2 launch ardupilot_gz_bringup iris_maze.launch.py lidar_dim:=2
```

Мають відкритися Gazebo (дрон у лабіринті) і RViz. Закрити: Ctrl+C.
Якщо вікна чорні або програма падає, запустіть із програмним рендерингом:
`LIBGL_ALWAYS_SOFTWARE=1 docker compose run --rm drone ...`

## Крок 7. Місія (T1, T2)

**Термінал 1** — контейнер і симуляція:
```bash
cd ~/drone_coursework
docker compose run --rm --name drone1 drone
ros2 launch drone_nav sim.launch.py
```

Параметри ArduPilot для SLAM (`config/ardupilot_slam.parm`) `sim.launch.py` передає SITL
під час старту, окремо записувати їх не потрібно (`tools/set_ap_params.py` лишено лише
для ручного налаштування: він перезавантажує SITL, після чого Gazebo може зависнути).
Дрон з'являється в точці світу (8,2; 1,4) — аргументи `spawn_x`, `spawn_y`.
Дочекайтеся в журналі рядка `EKF3 IMU0 is using external nav data` (≈1–2 хв).

**Термінал 2** (новий термінал Ubuntu), **T1**:
```bash
docker exec -it drone1 bash
ros2 topic list | grep -E "scan|map|ap/"
ros2 service list | grep /ap/
```
Мають бути `/scan`, `/map`, `/ap/v1/cmd_vel`, `/ap/v1/arm_motors`, `/ap/v1/mode_switch`
(у версіях ArduPilot до 4.7 — без `v1`; тоді додайте до запуску місії `ap_prefix:=/ap`).

**T2** — запуск місії (термінал 2):
```bash
ros2 launch drone_nav mission.launch.py waypoint_tolerance:=0.20 experiment_name:=T2_baseline
```

**Термінал 3** — стан місії:
```bash
docker exec -it drone1 bash
ros2 topic echo /mission/state
```

Стани: `WAIT_READY → SET_GUIDED → ARMING → TAKEOFF → PLANNING → FOLLOWING → HOLD → … → LANDING → DONE`.

Результати з'являються в `~/drone_coursework/logs/` (на Windows — `\\wsl$\Ubuntu-22.04\home\<користувач>\drone_coursework\logs`).

## Крок 8. Перешкоди і серія експериментів

* T3/T4: у терміналі 2 `python3 src/drone_nav/tools/spawn_obstacle.py --x … --y …`
* T5: для кожного допуску перезапустіть лише місію (симуляція працює далі; перед новим запуском дрон має стояти на землі):
  ```bash
  ros2 launch drone_nav mission.launch.py waypoint_tolerance:=0.10 experiment_name:=tol_010_r1
  ros2 launch drone_nav mission.launch.py waypoint_tolerance:=0.20 experiment_name:=tol_020_r1
  ros2 launch drone_nav mission.launch.py waypoint_tolerance:=0.40 experiment_name:=tol_040_r1
  ```
* Аналіз:
  ```bash
  python3 src/drone_nav/tools/analyze_experiments.py /root/drone_nav_logs/experiments.csv --out /root/drone_nav_logs/results --prefix tol_
  ```

## Якщо щось пішло не так

| Симптом | Що робити |
|---|---|
| `docker: command not found` у Ubuntu | Docker Desktop → Settings → WSL integration → увімкнути Ubuntu-22.04 |
| `cannot open display` | оновити WSL: `wsl --update` у PowerShell, перезапустити |
| збирання образу обірвалося | повторити `docker compose build`: готові шари збережуться |
| місія зупинилась у `WAIT_READY` | SLAM ще не стартував або EKF ще не має початку координат (`ekf_origin_set` у журналі) — зачекайте |
| `takeoff_failed` | зліт до встановлення початку координат EKF; перезапустіть місію через хвилину |
| `FAILSAFE` з `no_path` | ціль маршруту потрапила в зону стіни: перевірте `spawn_x`, `spawn_y` |
| симуляція дуже повільна | `gui:=false rviz:=false`; швидкість видно в журналі Cartographer (`pulsed at NN% real time`) |
