# Складской робот-курьер

Робот исследует склад в Gazebo и посещает станции в заданном порядке. explore_lite выбирает неизученные области, SLAM Toolbox строит карту по лидару, а Nav2 прокладывает путь с помощью собственного планировщика A* на C++.

## Сборка

Ubuntu 24.04, ROS 2 Jazzy Desktop, Gazebo Harmonic, colcon и vcstool. Команды для zsh. В Bash замените `.zsh` на `.bash`.

```zsh
cd ~/ros2_ws
source /opt/ros/jazzy/setup.zsh
[ -d src/m_explore_ros2 ] || vcs import src < exploration.repos
sudo apt install ros-jazzy-{ros-gz,gz-ros2-control,ros2-controllers,xacro,navigation2,nav2-bringup,slam-toolbox}
colcon build --symlink-install --packages-select explore_lite_msgs explore_lite courier_navigation courier_description
source install/setup.zsh
```

## 1. Автономное построение карты

В первом терминале запустите исследование. Для быстрого показа можно сразу перейти к шагу 2 с сохранённой картой из репозитория.

```zsh
ros2 launch courier_description explore.launch.py
```

В RViz следите за появлением стен и стеллажей. После сообщения **«Карта сохранена»** остановите симуляцию через Ctrl+C. Робот сохраняет карту в координатах склада, учитывая позицию и угол старта.

## 2. Поездка по точкам

В первом терминале запустите новую симуляцию на построенной карте. Без аргумента `map` загружается эталонная карта из генератора склада.

```zsh
ros2 launch courier_description navigation.launch.py map:="$PWD/maps/explored_warehouse.yaml"
```

Для другого старта добавьте к команде `x:=-4.5 y:=-2.7 yaw:=0.5`.

Когда в RViz появится карта и Nav2 станет активным, во втором терминале задайте маршрут.

```zsh
source ~/ros2_ws/install/setup.zsh
ros2 run courier_description follow_route.py BCDA
```

**A** — жёлтая база, **B** — зелёная станция, **C** — синяя, **D** — красная. Маршрут `BCDA` проходит через все станции и завершается на базе. Для возврата после каждой доставки используйте `BACADA`. Флаг `--result-file /tmp/route.json` сохраняет статус, время и длину пути по одометрии.

## Проверка препятствий

Запустите шаг 2 со стандартной базы. Вместо обычной поездки выполните во втором терминале одну из команд. Перед следующим испытанием перезапустите симуляцию.

```zsh
ros2 run courier_description test_blocked_route.py bypass --report /tmp/bypass.json
ros2 run courier_description test_blocked_route.py blocked --report /tmp/blocked.json
```

В первом случае робот должен объехать перегородку и вернуться на базу, во втором — сообщить, что B недоступна. Отчёт содержит время, длину пути по оценке положения и проверку пересечения контура робота с перегородкой. Это геометрическая оценка без датчика контакта.

## Структура

- `src/courier_description/` — модель робота, склад, настройки, запуск и сценарии в `scripts/`.
- `src/courier_navigation/` — алгоритм A*, плагин Nav2 и тесты.
- `exploration.repos` — версия explore_lite для автономного исследования.
- `maps/` — карта SLAM в координатах склада. Точки заданы в `src/courier_description/maps/stations.yaml`.
- [results/validation.json](results/validation.json) — результаты двух поездок и двух испытаний с перегородкой.
