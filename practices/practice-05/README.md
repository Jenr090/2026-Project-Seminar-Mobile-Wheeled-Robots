# Практика 5 · SLAM в Webots · Вариант 12

## Запуск на Apple Silicon

Нужны Webots R2025a на Mac, Ubuntu в UTM с общей папкой и контейнер курса ROS 2 Jazzy. Настройка сети и .env.local описана в корневом README курса. Для загрузки внешних стандартных PROTO Webots нужен интернет.

На macOS 27 эти заезды проверены с официальной сборкой [Webots R2025a от 1 декабря 2026](https://github.com/cyberbotics/webots/releases/tag/nightly_1_12_2026), где исправлена ложная ошибка занятости порта. При запуске этой сборки задайте `WEBOTS_HOME` по фактическому пути к её Webots.app. Сервер запуска принимает соединения на порту 2000, внешние контроллеры используют порт 12700. Общая папка для Webots предназначена для временных файлов, так как драйвер очищает её при завершении запуска.

1. В Терминале Mac запустите сервер и оставьте окно открытым.

```sh
WEBOTS_HOME=/Applications/Webots.app python3 ~/mobile-robots-project-seminar/local_simulation_server.py
```

2. В Ubuntu поместите пакет в practices/practice-05 в репозитории курса. Из корня репозитория запустите контейнер с настроенными общими папками.

```sh
export HOST_XAUTHORITY="$XAUTHORITY"
dc() { docker compose --env-file .env --env-file .env.local -f docker-compose.yaml -f docker-compose.gpu.yaml -f docker-compose.webots-mac.yaml "$@"; }
dc up -d
dc exec -it ros2-base zsh
```

3. В контейнере установите зависимости анализа и запустите серию.

```sh
sudo apt-get update
sudo apt-get install -y python3-nbclient python3-nbformat python3-ipykernel python3-matplotlib python3-numpy python3-pandas python3-pil python3-yaml ros-jazzy-rosbag2-storage-sqlite3
bash ~/practices_ws/src/practice-05/run.sh
```

Скрипт собирает slam12, запускает четыре независимые симуляции и сохраняет графики, таблицы и текст анализа в analysis/slam.ipynb. Для записи видео запустите запись экрана до первого запуска и разместите рядом Webots и RViz. Отключите слой Reference map в RViz, если он перекрывает карту SLAM. Для серии без RViz задайте RVIZ=false перед bash.

Скрипт выделяет каждому режиму отдельный домен ROS 2 (41–44), чтобы узлы разных заездов не обменивались сообщениями. При отдельном запуске все подключаемые ROS-узлы должны использовать тот же ROS_DOMAIN_ID.

Готовые записи используются повторно. Для нового испытания перенесите прежнюю папку запуска из bags в резервную папку. При изменении геометрии или контроллера повторите всю серию.

## Отдельный запуск и повторный анализ в контейнере

```sh
cd ~/practices_ws
colcon build --packages-select slam12
source install/setup.zsh
ros2 launch slam12 experiment.launch.py run:=clean use_rviz:=true
```

После четырёх заездов выполните `python3 ~/practices_ws/src/practice-05/analysis/execute.py`. Для интерактивной работы откройте ноутбук с ядром Python 3 контейнера. Рабочая папка ядра — analysis.

## Условия эксперимента

| run | encoderNoise, рад | Профиль |
|---|---:|---|
| clean | 0 | base |
| low | 0.02 | base |
| high | 0.1 | base |
| tuned | 0 | tuned |

Базовый YAML повторяет конфигурацию example_webots_slam курса без изменения численных параметров. Режим online_async, mapping с пустой картой, /scan, base_footprint, разрешение 0.05 м, use_sim_time=true. Настройка tuned уменьшает minimum_travel_distance с 0.5 до 0.15 м, minimum_travel_heading с 0.5 до 0.12 рад, minimum_time_interval с 0.5 до 0.25 с. Гипотеза — более частое сопоставление сканов улучшит локализацию на короткой трассе. Критерии — уменьшение ATE и увеличение IoU при сопоставимом Coverage.

Супервизор, RViz и основа запуска взяты из example_webots_slam, локальный PROTO — из example_webots_odometry. Контроллер использует конфигурацию webots_ros2_turtlebot и множитель колеи 1.1 из примера. Площадка 5 × 5 м, стены толщиной 5 см, высота препятствий 40 см. Единица со ступенчатым выступом нарушает симметрию. Старт (1.5, 0, π/2), команды 0.18 м/с и 0.12 рад/с с частотой 10 Гц. GT определяет момент остановки после четырёх оборотов вокруг центра. Коррекций скорости по GT нет.

## Данные и оценка

В bags/<run> записаны /tf (world → base_link_gt, odom → base_link, map → odom) и /map (OccupancyGrid). Время записи берётся из /clock. motion.txt содержит время первой ненулевой и первой нулевой команды. Программа ждёт подписки рекордера перед стартом и обновления карты после остановки. Эталон публикуется отдельно в /reference_map только для отображения.

Преобразование world → map фиксировано стартовой позой сцены. Для чистой одометрии world → odom определяется однократно по GT и odom в момент старта. Интерполяция использует метки TF. Возврат — минимум расстояния GT до старта в пределах ±0.15 оборота от очередного полного круга. Сравнение карт охватывает площадку со стенами по центрам клеток эталона, с учётом поворота и смещения сетки. Неизвестные клетки исключены из IoU. Перед сдачей проверьте карты и графики, дополните выводы наблюдениями и сохраните ноутбук с результатами.
