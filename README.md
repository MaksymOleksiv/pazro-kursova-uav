# Курсовий проєкт: автономна система керування БПЛА (варіант 12)

Дрон у симуляції сам злітає, будує карту за даними LiDAR (SLAM), планує шлях
алгоритмом Weighted A\*, проходить маршрут із п'яти контрольних точок, обходить
перешкоди (зокрема ті, що з'являються під час польоту) і сідає.

| Параметр варіанта 12 | Значення |
|---|---|
| Маршрут R12, (Δx; Δy), м | (5,8; −1,1) → (8,2; −0,1) → (7,0; 1,4) → (5,2; 0,5) → (4,0; −0,4) |
| Алгоритм C | Weighted A\*, діагональна евристика, 8 сусідів, вага h = 1,5 |
| Безпечний відступ | 0,6 м |
| Гранична швидкість | 0,8 м/с |
| Досліджуваний параметр | допустима помилка досягнення точки: 0,10; 0,20; 0,40 м |

## Вимоги

- Docker (на macOS — Docker Desktop, щонайменше 4 ядра і 8 ГБ пам'яті).
- Усе інше (Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic, ArduPilot SITL, slam_toolbox,
  pytest) встановлюється в Docker-образ.

| Компонент | Версія |
|---|---|
| ROS 2 | Humble |
| Gazebo Sim | Harmonic |
| ArduPilot SITL | master з DDS (`ardupilot_gz`) |
| SLAM | slam_toolbox (онлайн, асинхронний режим) |
| Python | 3.10 |

## Швидкий старт

```bash
bash scripts/build_image.sh      # збирання образу (перший раз 30–40 хв)
bash scripts/test.sh             # модульні тести з покриттям (симуляція не потрібна)
bash scripts/start.sh            # Gazebo + SITL + SLAM, чекає готовності до arm
                                 # (start.sh rviz:=true — ще й RViz: карта, скан, шлях)
bash scripts/mission.sh          # місія з параметрами config/params.yaml
bash scripts/stop.sh             # зупинити все
```

Вікно Gazebo на macOS: <http://localhost:6080/vnc.html?autoconnect=1&resize=remote>.

### Сценарії випробувань

Кожен сценарій починається з чистого запуску симуляції:

```bash
bash scripts/scenario.sh T2                          # маршрут без додаткової перешкоди
bash scripts/scenario.sh T3                          # перешкода створена до зльоту
bash scripts/scenario.sh T4                          # перешкода з'являється під час польоту
bash scripts/scenario.sh T5 tolerance:=0.1           # T5: маршрут T2 зі зміненим параметром
```

Уся програма випробувань одним запуском (T1–T4 і T5 з допуском 0,10 / 0,20 / 0,40 м по
3 повтори, ~45 хв), далі таблиці та графіки:

```bash
bash scripts/experiments.sh          # або: experiments.sh 5 — п'ять повторів T5
```

| Файл | Вміст |
|---|---|
| `results/T1_system_check.txt` | T1: вузли, теми, сервіси, TF, pre-arm, частоти (`scripts/check_system.sh`) |
| `results/experiments.csv` | усі запуски, по рядку на запуск |
| `results/scenarios_table.md`, `results/scenarios.png` | T2–T4: показники і траєкторії |
| `results/T5_table.md`, `results/T5_tolerance.png` | T5: середнє ± ст. відхилення за значенням допуску |
| `results/T5_conclusion.md` | T5: аналіз і вибір значення допуску |
| `results/runs/T4_*/obstacle_spawn.txt` | T4: де був дрон, коли з'явилася перешкода |

Повторна обробка без нових польотів: `python3 analysis/experiments.py` у контейнері.

Відео польоту T4 з камерою згори (окреме вікно Gazebo лише з 3D-сценою, запис з моменту
arm; потрібен ffmpeg на комп'ютері — `brew install ffmpeg`):

```bash
bash scripts/record_video.sh              # T4 → results/flight_T4.mp4 (~1 хв відео, ~5 хв загалом)
SCENARIO=T2 bash scripts/record_video.sh  # T2 → results/flight_T2.mp4 (так само T3)
bash scripts/record_t1.sh                 # T1 → results/flight_T1.mp4 (Gazebo + термінал з перевірками)
python3 presentation/make_video.py        # повне відео: слайди з озвученням + T1–T4 → results/kursova_video.mp4
```

Перешкоду можна додати вручну в будь-який момент (наприклад, на захисті):

```bash
bash scripts/obstacle.sh add -3.0 0.57    # коробка 0,6 × 0,6 × 3 м
bash scripts/obstacle.sh remove
```

### Результати запуску

`results/runs/<run_name>/`:

| Файл | Вміст |
|---|---|
| `summary.json` | усі показники таблиці 7: довжина шляху, пройдена відстань, час планування, розгорнуті клітини, перебудови, переходи, повороти, час місії, мінімальна відстань до перешкод, похибки точок, успішність |
| `events.csv` | зміни станів, цілі, плани, досягнуті точки, помилки |
| `telemetry.csv` | положення, команди швидкості, мінімальна відстань LiDAR (5 Гц) |
| `trajectory.png` | графік траєкторії |

## Архітектура

```
Gazebo (світ course_maze, Iris + LiDAR) ──/scan, /odometry, TF──┐
ArduPilot SITL ── DDS ── /ap/v1/* (status, cmd_vel, сервіси)     │
slam_toolbox  ── /map, TF map→odom ◄─────────────────────────────┘
planner_node  ── /map + TF + /mission/goal → /mission/path, /mission/plan_info
mission_node  ── машина станів, рух за шляхом, безпека, журнал → /ap/v1/cmd_vel
```

| Компонент методички | Де реалізовано |
|---|---|
| Mission manager | `mission_node` + `core/route.py` |
| Planner | `planner_node` + `core/planners.py`, `core/grid.py`, `core/smoothing.py` |
| Path follower | `core/follower.py`, викликається з `mission_node` |
| Safety monitor | `core/safety.py`, перевірки в `mission_node.control_loop` |
| Logger | `core/metrics.py` (`RunSummary`), CSV у `mission_node` |

Алгоритми в `uav_mission/core/` не залежать від ROS, тому їх перевіряють модульні тести
без симуляції. Алгоритм планування змінюється параметром `algorithm` (A, B, C, D з
Додатку В) без змін у вузлах.

Стани місії: `WAIT_READY → PREARM → SET_GUIDED → ARM → TAKEOFF → CLIMB →
(REQUEST_PATH → WAIT_PATH → FOLLOW ⇄ HOLD → SETTLE) × 5 → LAND → WAIT_LANDED → DONE`.
Критична помилка в будь-якому стані веде до безпечного завершення (зупинка і посадка).

## Реакція на перешкоди

- **Карта для планування** = `/map` від SLAM + точки останнього скану LiDAR (до 5 м).
  slam_toolbox додає скани лише під час руху, тому без шару скану перешкода, що
  з'явилась, поки дрон стоїть або зависає в точці, була б відсутня на карті.
- **Відступ** рахується від центру клітини до *краю* клітини-перешкоди, щоб
  дискретність карти не «з'їдала» частину безпечної відстані.
- **Перевірка шляху** відбувається раз на секунду на новій карті або скані. Шлях
  будується з повним відступом 0,6 м, а перекритим вважається, коли перешкода ближче
  0,75 · 0,6 = 0,45 м. Цей гістерезис не дає шляху, що йде по межі зони відступу,
  «перекриватися» від кожної нової грані перешкоди.
- **Порядок дій (розділ 8.4):** шлях перекрито → `mission_node` зупиняє горизонтальний
  рух (стан `HOLD`) → `planner_node` будує новий шлях від поточного положення → рух
  продовжується. Якщо шляху немає 20 с — безпечна посадка. Окремо: якщо LiDAR бачить
  перешкоду в напрямку руху ближче 0,7 м, дрон зупиняється і просить перепланування.

Перешкоду не можна ставити ближче 0,6 м до контрольної точки: тоді точка потрапляє в
зону відступу, шлях до неї неможливий, і місія завершується аварійною посадкою (FR-12).
Для R12 це означає, що на відрізку старт→P1 центр коробки 0,6 м має бути при x ≥ −3,05
(далі — зона точки P5 (−4,0; 0,4)).

## Світ симуляції

Світ `ros_ws/src/uav_mission/worlds/course_maze.sdf` — копія `maze.sdf` з `ardupilot_gz`,
у якій одна стіна зсунута з y = −1 до y = −2,5. У стандартному світі дрон стартує в
(0, 0) за 1 м від стіни, а маршрути методички займають по y від −1,4 до 1,4 м: точка P1
маршруту R12 опинялася в стіні. Перевірка: `python3 analysis/world_check.py`.

Ціль рахується точно за формулами (3)–(4): x = x0 − Δx, y = y0 − Δy (параметр
`offset_sign: -1.0`). Тому маршрут R12 лежить у бік −x від старту. У стандартному
лабіринті там стіни, тож модель лабіринту в `course_maze.sdf` повернуто на 180° навколо
точки старту: дрон і далі стартує в (0, 0), а точки R12 потрапляють у вільні коридори.

## Структура

```
docker/                    Dockerfile (ROS 2 + Gazebo + ArduPilot + slam_toolbox)
scripts/                   запуск, тести, сценарії, перешкоди
ros_ws/src/uav_mission/
  uav_mission/core/        алгоритми без ROS
  uav_mission/nodes/       planner_node, mission_node
  config/                  params.yaml, slam.yaml
  launch/                  sim.launch.py, mission.launch.py, slam.launch.py
  worlds/                  course_maze.sdf
  test/                    модульні тести (pytest)
analysis/                  графіки й перевірка світу
results/                   результати запусків
```

## Тести

```bash
bash scripts/test.sh
```

Тести покривають карту і перетворення координат, розширення перешкод, A\*/Weighted A\*/
Dijkstra (оптимальність, заборона «зрізання» кутів, недосяжна ціль, вихід із зони
відступу), згладжування, перевірку перетину шляху, маршрут і похибку, розрахунок
швидкості, тайм-аути даних, обробку LiDAR і підсумок запуску.

## Використані джерела

- ArduPilot ROS 2 / Gazebo: <https://ardupilot.org/dev/docs/ros2.html>, `ardupilot_gz`
  (світ `maze.sdf` і `iris_lidar.launch.py` взято звідти).
- slam_toolbox: <https://github.com/SteveMacenski/slam_toolbox>
  (параметри `config/slam.yaml` за прикладом `mapper_params_online_async.yaml`).
- Supercover-лінія для перевірки видимості: Amanatides & Woo, «A Fast Voxel Traversal
  Algorithm», 1987.
