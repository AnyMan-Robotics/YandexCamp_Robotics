# training_config.yaml — справочник по параметрам

Конфиг для `mlagents-learn` (обучение поведения `GFSX_Brain`). Ниже — за что отвечает каждая группа параметров и в каком скрипте она читается.

## `behaviors.GFSX_Brain` — гиперпараметры обучения (ML-Agents PPO)

Стандартные параметры трейнера ML-Agents, не специфичные для этого проекта:

| Параметр | За что отвечает |
| :--- | :--- |
| `trainer_type` | Алгоритм обучения — PPO. |
| `hyperparameters.batch_size` | Размер батча на шаг обновления политики. |
| `hyperparameters.buffer_size` | Размер буфера опыта перед обновлением. |
| `hyperparameters.learning_rate` | Скорость обучения. |
| `hyperparameters.beta` | Вес энтропийного бонуса (поощряет исследование). |
| `hyperparameters.epsilon` | Порог клиппинга PPO. |
| `hyperparameters.lambd` | Параметр GAE (баланс смещение/дисперсия оценки advantage). |
| `hyperparameters.num_epoch` | Число проходов по буферу за одно обновление. |
| `hyperparameters.learning_rate_schedule` | Затухание learning rate — линейное до нуля к `max_steps`. |
| `network_settings.normalize` | Нормализация входных наблюдений. |
| `network_settings.hidden_units` | Ширина скрытых слоёв сети. |
| `network_settings.num_layers` | Число скрытых слоёв. |
| `network_settings.memory.sequence_length` | Длина последовательности для LSTM-памяти. |
| `network_settings.memory.memory_size` | Размер скрытого состояния LSTM. |
| `reward_signals.extrinsic.gamma` | Коэффициент дисконтирования будущей награды. |
| `reward_signals.extrinsic.strength` | Множитель внешней (нашей) награды. |
| `keep_checkpoints` | Сколько последних чекпоинтов хранить на диске. |
| `max_steps` | Общий лимит шагов обучения. |
| `time_horizon` | Горизонт эпизода для расчёта advantage (не путать с лимитом эпизода `episode_time_limit`). |
| `summary_freq` | Частота (в шагах) записи статистики в TensorBoard. |

`env_settings` / `engine_settings` в файле закомментированы — используются дефолты ML-Agents (запуск через редактор, а не через отдельный билд).

## `environment_parameters` — параметры сцены и агента

Пробрасываются в Unity через `Academy.Instance.EnvironmentParameters` и читаются каждым владеющим компонентом в его `LoadEnvironmentParameters()` / `ApplyEnvironmentParameters()` — см. `Assets/Scripts/RobotBrain.cs`, `Assets/Scripts/VirtualSensors.cs`, `Assets/Scripts/Arena/ArenaGenerator.cs`.

### ArenaSpawner — число параллельных арен

| Параметр | За что отвечает |
| :--- | :--- |
| `arena_rows`, `arena_columns` | Сетка параллельных арен (rows × columns) для ускорения сбора опыта. |
| `arena_spacing_x`, `arena_spacing_z` | Расстояние между соседними аренами по X/Z. |

### Sensors (VirtualSensors)

| Параметр | За что отвечает |
| :--- | :--- |
| `sensor_us_max_distance` | Максимальная дальность УЗ-датчика (м) — она же радиус рейкаста, она же коэффициент нормировки `USNormalized`, она же (подтверждено реальными замерами) физический "потолок", который сам датчик репортит при неудачном эхе. Одно и то же число намеренно, см. `dr_us_reliable_range_*` ниже. |
| `sensor_us_ray_count` | Число лучей в конусе УЗ-датчика (усреднение по конусу). |
| `sensor_us_cone_angle` | Угол раствора конуса УЗ-датчика (град). |
| `sensor_ir_obstacle_distance` | Дальность срабатывания боковых ИК-датчиков препятствий. |
| `sensor_ir_gripper_distance` | Дальность срабатывания ИК-датчика мяча в клешне. |

### Sensors (SimulatedYoloCamera)

| Параметр | За что отвечает |
| :--- | :--- |
| `sensor_cam_distance_normalization` | Фиксированный коэффициент нормировки (м) для `NormalizedDistance` — сколько метров соответствует 1.0. Намеренно НЕ участвует в Domain Randomization (в отличие от `dr_cam_detection_range_*` ниже): если бы нормировка сама рандомизировалась по эпизодам, одно и то же нормированное значение значило бы разную физическую дистанцию от эпизода к эпизоду, и сеть не смогла бы выучить стабильную связь наблюдения с реальным расстоянием. |

### RobotBrain: формирование награды (reward shaping)

`reward_grab_success` должен чётко доминировать над накопленным за эпизод shaping-сигналом — иначе «аккуратное блуждание» может конкурировать по итоговой награде с реальным захватом мяча.

| Параметр | За что отвечает |
| :--- | :--- |
| `reward_near_threshold` | Порог дистанции до мяча (м), после которого включается «ближний» вес награды за сближение. |
| `reward_distance_near_weight` | Вес награды за сближение с мячом на дистанции < `reward_near_threshold`. |
| `reward_distance_far_weight` | Вес награды за сближение на дистанции ≥ `reward_near_threshold`. |
| `reward_step_penalty` | Небольшой штраф за каждый шаг (побуждает не тянуть время). |
| `reward_action_rate_penalty_weight` | Штраф за резкость управления (скачки газа/руля между шагами). |
| `reward_facing_weight` | Бонус за центрирование мяча в кадре камеры. |
| `reward_body_facing_weight` | Бонус за разворот КОРПУСА (не камеры) на мяч, растёт по мере приближения (активен только внутри `reward_near_threshold`) — камера вращается на своём сервоприводе независимо от шасси, так что `reward_facing_weight` не гарантирует, что клешня (жёстко закреплена на корпусе) смотрит на мяч к моменту захвата. |
| `reward_wall_proximity_penalty_weight` | Штраф за близость к стенам/препятствиям (по ИК и УЗ). |
| `reward_reverse_penalty_weight` | Штраф за движение задним ходом, пропорционален газу в минус. |
| `reward_obstacle_collision_enter_penalty` | Разовый штраф в момент касания стены/препятствия. |
| `reward_obstacle_collision_stay_penalty` | Штраф за каждый физический тик, пока касание продолжается. |
| `reward_grab_success` | Терминальная награда за успешный захват мяча (начисляется после `grab_hold_required_ticks` шагов непрерывного удержания). |
| `reward_grab_hold_tick` | Небольшая награда за каждый шаг непрерывного удержания мяча в клешне, пока порог `grab_hold_required_ticks` ещё не достигнут. |
| `grab_hold_required_ticks` | Сколько шагов подряд клешня должна непрерывно удерживать мяч, прежде чем захват засчитается как терминальный успех. Счётчик обнуляется, если мяч выпал. |
| `reward_fall_penalty` | Терминальный штраф за падение робота с арены/уход слишком далеко от старта. |
| `reward_ball_lost_penalty` | Терминальный штраф за то, что мяч упал/укатился с арены. |

### RobotBrain: лимиты эпизода/арены

| Параметр | За что отвечает |
| :--- | :--- |
| `episode_arena_fall_height` | Высота Y, ниже которой робот/мяч считается упавшим с арены. |
| `episode_max_arena_distance` | Максимальное удаление робота/мяча от точки старта эпизода — превышение завершает эпизод. |
| `episode_time_limit` | Лимит времени эпизода (сек) — по истечении эпизод завершается принудительно. |
| `episode_timeout_penalty` | Штраф при завершении эпизода по таймауту. |

### ArenaGenerator — геометрия и раскладка арены

| Параметр | За что отвечает |
| :--- | :--- |
| `arena_size_x`, `arena_size_z` | Размер арены по X/Z (м). |
| `arena_floor_thickness` | Толщина пола. |
| `arena_edge_margin` | Отступ от стен, внутри которого спавнятся робот/мяч/препятствия. |
| `arena_spawn_clearance` | Небольшой зазор над полом при спавне робота/мяча. |
| `arena_wall_height` | Высота стен. Строятся с трёх сторон периметра — со стороны спавна робота (sideA, см. ArenaGenerator) стены нет: соответствующая стена реальной комнаты отсутствует, комната там открыта. |
| `arena_wall_thickness` | Толщина стен. |
| `arena_zone_buffer_width` | Ширина нейтральной полосы между зоной робота и зоной мяча. |
| `arena_robot_spawn_zone_depth` | Глубина полосы у открытого края арены (без стены), в пределах которой спавнится робот — не по всей зоне робота (sideA), а только у самого края. |
| `arena_ball_wall_bias_depth` | Отступ от нейтральной полосы, на который сужается зона мяча (sideB) со стороны буфера — смещает спавн мяча чуть ближе к дальней стене (напротив открытой стороны/окна). |
| `arena_divider_jitter` | Случайный сдвиг по X разделяющей коробки в нейтральной полосе. |
| `arena_min_robot_ball_distance` | Минимальная дистанция между стартовыми точками робота и мяча. |
| `arena_max_spawn_attempts` | Число попыток перевыбрать точку мяча, если она оказалась слишком близко к роботу. |
| `arena_min_obstacles`, `arena_max_obstacles` | Диапазон количества дополнительных препятствий за эпизод. |
| `arena_obstacle_min_size_x/y/z`, `arena_obstacle_max_size_x/y/z` | Диапазон размеров препятствия по осям. |
| `arena_obstacle_keep_clear_radius` | Минимальное расстояние от препятствия до робота/мяча при спавне. |
| `arena_obstacle_min_separation` | Минимальное расстояние между самими препятствиями. |
| `arena_obstacle_max_placement_attempts` | Число попыток найти свободную точку для препятствия, прежде чем пропустить его. |

### Domain Randomization

См. `Третий день 15.07/P5_Domain_Randomization_Guide.md`. Реализация — `RobotBrain.ApplyDomainRandomization()` (вызывается из `OnEpisodeBegin`), `RobotBrain.CollectObservations()` и `RobotBrain.OnActionReceived()`; рандомизация привода — через новые свойства `TrackController.MoveSpeed` / `TurnSpeed` / `Smoothing`.

| Параметр | За что отвечает |
| :--- | :--- |
| `dr_enabled` | Общий рубильник Domain Randomization (1.0 — включено, 0.0 — выключено). Выключают, например, для отладки в Editor без разброса физики/шумов. |
| `dr_robot_mass_min`, `dr_robot_mass_max` | Диапазон случайной массы робота (кг) на каждый эпизод. |
| `dr_move_speed_min`, `dr_move_speed_max` | Диапазон линейной скорости привода (м/с; базовое значение 0.57). |
| `dr_turn_speed_min`, `dr_turn_speed_max` | Диапазон скорости поворота привода (град/с; базовое значение 120). |
| `dr_drive_smoothing_min`, `dr_drive_smoothing_max` | Диапазон «инерции» привода — `TrackController.maxPwmStep` (лимит изменения ШИМ за тик; базовое значение 15). |
| `dr_motor_pwm_gain_min`, `dr_motor_pwm_gain_max` | Диапазон независимого коэффициента усиления ШИМ левого/правого борта (`TrackController.LeftPwmGain`/`RightPwmGain`, сэмплируются независимо друг от друга каждый эпизод, применяется до мёртвой зоны/рамп-лимита). Имитирует разброс редукторов/трения между бортами реального робота. |
| `dr_ir_threshold_asymmetry` | Амплитуда `±` джиттера порога срабатывания каждого ИК-датчика (левый/правый/клешня — независимо друг от друга) относительно номинала `sensor_ir_obstacle_distance`/`sensor_ir_gripper_distance`. Пересэмплируется заново на каждом отдельном считывании сенсора (`InfraredObstacleSensor`/`GripperInfraredSensor.Sense()`), а не фиксируется на весь эпизод — имитирует шум/чувствительность к отражающей поверхности реального ИК-датчика. |
| `dr_ball_mass_scale_min`, `dr_ball_mass_scale_max` | Диапазон множителя массы мяча относительно значения на сцене. |
| `dr_ball_scale_min`, `dr_ball_scale_max` | Диапазон множителя масштаба мяча относительно значения на сцене. |
| `dr_us_noise_amplitude` | Амплитуда белого шума `±` к нормализованному значению УЗ-дальномера (0..1). |
| `dr_us_reliable_range_min`, `dr_us_reliable_range_max` | Диапазон (м) надёжной дальности УЗ, откалиброван по реальным замерам HC-SR04 на роботе: адекватно измеряет только в пределах ~2-3м, дальше стабильно репортит константный потолок (сам `sensor_us_max_distance`=5м, а не продолжает линейно мерить). Смоделировано как жёсткое насыщение, а не постепенный шум. Влияет только на то, что видит сеть (`RobotBrain.SampleCurrentSensors()`) — `wallPenalty` в reward по-прежнему читает истинную дистанцию напрямую. |
| `dr_us_dropout_spike_chance` | Вероятность (на каждое физическое считывание, ~10Гц) спонтанного скачка в тот же потолок даже внутри надёжной зоны — имитирует пропущенное эхо реального датчика. |
| `dr_dropout_angular_speed_threshold` | Порог угловой скорости робота (град/с), выше которого может сработать Burst Dropout. |
| `dr_dropout_chance` | Вероятность запуска Burst Dropout на шаге, где превышен порог угловой скорости. |
| `dr_dropout_min_steps`, `dr_dropout_max_steps` | Диапазон длительности Burst Dropout (число шагов, на которое обнуляются наблюдения по мячу). |
| `dr_cam_horizontal_fov_min`, `dr_cam_horizontal_fov_max`, `dr_cam_vertical_fov_min`, `dr_cam_vertical_fov_max` | Диапазон угла обзора камеры (град; база 40°/30° гор./верт.) — разброс объектива/прошивки YOLO между экземплярами робота. |
| `dr_cam_detection_range_min`, `dr_cam_detection_range_max` | Диапазон дальности детекции мяча (м; база 2.0) — разброс надёжности распознавания YOLO (освещение, контраст мяча, порог уверенности модели) между условиями/экземплярами робота. Влияет только на видимость (`BallVisible`), не на нормировку `NormalizedDistance` — см. `sensor_cam_distance_normalization` выше. |
| `dr_action_latency_min_steps`, `dr_action_latency_max_steps` | Диапазон задержки команд движения (число физических шагов между решением сети и его применением — имитация пинга Wi-Fi/ROS). |
| `dr_observation_latency_min_steps`, `dr_observation_latency_max_steps` | Диапазон задержки входящих сенсорных данных (УЗ+ИК+камера), в тех же «шагах», что и `dr_action_latency_*`. |

## `checkpoint_settings`

| Параметр | За что отвечает |
| :--- | :--- |
| `run_id` | Имя запуска — определяет подпапку в `results_dir` для чекпоинтов и логов TensorBoard. |
| `initialize_from` | Имя другого run_id, из чекпоинта которого стартовать веса (transfer learning). `null` — старт с нуля. |
| `load_model` | Загрузить существующую модель перед обучением. |
| `resume` | Продолжить прерванный запуск с того же `run_id`. |
| `force` | Перезаписать существующие результаты `run_id`, если он уже есть. |
| `train_model` | Обучать модель (в противном случае — только инференс). |
| `inference` | Режим инференса без обучения. |
| `results_dir` | Папка для чекпоинтов, логов и экспортированных моделей. |

## Прочее

| Параметр | За что отвечает |
| :--- | :--- |
| `debug` | Общий флаг отладочного вывода ML-Agents. |
