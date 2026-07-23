using System.Collections.Generic;
using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Sensors;
using UnityEngine;
using UnityEngine.InputSystem;

[RequireComponent(typeof(Rigidbody))]
[RequireComponent(typeof(TrackController))]
[RequireComponent(typeof(VirtualSensors))]
[RequireComponent(typeof(GripperController))]
public class RobotBrain : Agent
{
    [Header("Component References")]
    [SerializeField] private TrackController trackController;
    [SerializeField] private VirtualSensors sensors;
    [SerializeField] private GripperController gripper;
    [SerializeField] private SimulatedYoloCamera yoloCamera;
    [SerializeField] private Transform cameraServo;
    [SerializeField] private Transform targetBall;
    [SerializeField] private string ballTag = "TargetBall";
    [Tooltip("Тег стен/препятствий (см. ArenaGenerator.obstacleTag) — по нему отличаем столкновение со сценой от касания пола/мяча/себя.")]
    [SerializeField] private string obstacleTag = "Obstacle";
    [Tooltip("Если задан, каждый эпизод стартует со случайной раскладки (спавн робота/мяча, препятствия). Если не задан — используется фиксированная точка старта из сцены.")]
    [SerializeField] private ArenaGenerator arenaGenerator;

    [Header("Telemetry")]
    [Tooltip("Включает CSV-телеметрию через DiagnosticLogger (см. компонент на этом же GameObject) для " +
             "одиночного ручного тестового заезда. Во время обучения через mlagents-learn держите выключенным — " +
             "ArenaSpawner поднимает несколько параллельных копий арены, каждая со своим DiagnosticLogger. Если " +
             "training_config.yaml явно передаёт environment_parameters.diag_logging_enabled, это значение " +
             "переопределяется в LoadEnvironmentParameters() и выигрывает над чекбоксом здесь.")]
    [SerializeField] private bool diagLoggingEnabled = false;

    private Rigidbody rb;
    private DiagnosticLogger diagLogger;

    // Снимок вектора наблюдений, переданного политике на этом шаге — заполняется в конце
    // CollectObservations() и читается в OnActionReceived() при вызове diagLogger.LogStep().
    // Нужен отдельно от локальных переменных CollectObservations(), т.к. к моменту
    // OnActionReceived() поля вроде previousGas/previousSteer уже перезаписаны текущим
    // действием — без снимка лог писал бы "последний газ/руль" равным только что применённому,
    // а не тому, что реально видела политика как часть наблюдения.
    private float logUS, logBallAngle, logBallDist, logLastKnownAngle, logCamYaw;
    private float logLastGas, logLastSteer, logTimeSinceLastSeen, logUsClosingRate, logSearchHeading;
    private bool logIrL, logIrR, logGripIR, logBallSeen, logHasBall;

    // Числовые параметры ниже читаются через Academy.EnvironmentParameters (пробрасываются из
    // environment_parameters в training_config.yaml для mlagents-learn) в LoadEnvironmentParameters().
    // Значения по умолчанию используются, если конкретный ключ не передан (например, при ручном
    // тестировании в Editor без запущенного mlagents-learn).

    // Reward Shaping. Терминальный успех (grabSuccessReward) должен чётко доминировать над
    // накопленным за эпизод shaping-сигналом (distance/facing/wall/action/reverse) — иначе
    // "аккуратное блуждание" может конкурировать по итоговой награде с реальным захватом.
    private float nearThreshold = 1f;
    private float distanceRewardNearWeight = 6f;
    private float distanceRewardFarWeight = 3f;
    // Штраф за газ на подъезде к мячу (растёт по мере приближения к currentDistance=0) — без него
    // distanceReward выгоднее всего максимизировать на полной скорости, что приводит к тому, что
    // робот таранит мяч корпусом вместо аккуратного позиционирования клешни.
    private float nearBallSpeedPenaltyWeight = 0.05f;
    // Штраф за "спугнутый" мяч — если мяч не удерживается клешнёй, но при этом быстро движется
    // (робот толкнул его корпусом), а не покоится/катится сам по себе.
    private float ballDisturbanceSpeedThreshold = 0.3f;
    private float ballDisturbancePenaltyWeight = 0.05f;
    private float stepPenalty = -0.01f;
    private float actionRatePenaltyWeight = 0.02f;
    private float facingRewardWeight = 0.03f;
    // Награда за центрирование КОРПУСА (не камеры) на мяче, растёт по мере приближения — камера
    // вращается на своём сервоприводе независимо от шасси, так что facingRewardWeight выше не
    // гарантирует, что клешня (жёстко закреплённая на корпусе) реально смотрит на мяч к моменту
    // захвата. Активна только внутри nearThreshold (см. CalculateRewards) — вдали от мяча
    // ориентация корпуса не важна и не должна мешать поиску/объезду препятствий.
    private float bodyFacingRewardWeight = 0.03f;
    private float wallProximityPenaltyWeight = 0.02f;
    private float reversePenaltyWeight = 0.1f;          // штраф за движение задом, пропорционально газу в минус
    private float obstacleCollisionEnterPenalty = -0.3f; // разовый штраф в момент касания стены/препятствия
    private float obstacleCollisionStayPenalty = -0.002f; // штраф за каждый физический тик, пока касание продолжается
    // Жёсткий режим (curriculum): вместо мягкого шейпинга выше — любое касание стены/препятствия
    // сразу завершает эпизод большим штрафом. Выключено по умолчанию, чтобы недообученная политика
    // не обрывала эпизоды почти сразу же, не успевая доучиться захватывать мяч; включается через
    // environment_parameters на поздних lessons curriculum, когда столкновения уже стали редкими.
    private bool obstacleCollisionTerminates = false;
    private float obstacleTerminalPenalty = -5.0f;
    private float grabSuccessReward = 40.0f;
    private float grabHoldTickReward = 0.05f;   // небольшая награда за каждый шаг непрерывного удержания мяча
    private int grabHoldRequiredTicks = 25;     // сколько шагов подряд нужно удержать мяч, чтобы засчитать успех
    // Бонус за скорость прохождения — добавляется к grabSuccessReward один раз, в момент терминального
    // успеха, пропорционально доле НЕИЗРАСХОДОВАННОГО времени эпизода (episodeTimeLimit): захват на
    // первой же секунде даёт полный бонус, захват на самой границе таймаута — нулевой. Намеренно не
    // сырая награда за скорость/газ на каждый шаг — та фармилась бы бесцельным гонянием по кругу и
    // спорила бы с nearBallSpeedPenaltyWeight (тормозим на подъезде к мячу); этот бонус неотделим от
    // самого успеха, так что нафармить его без реального захвата нельзя.
    private float grabSpeedBonusWeight = 10.0f;
    private float fallPenalty = -2.0f;
    private float ballLostPenalty = -3.0f;

    // Episode / Arena Settings
    private float arenaFallHeight = -1f;
    private float maxArenaDistance = 20f;
    private float episodeTimeLimit = 300f;
    private float timeoutPenalty = -1.0f;

    // Domain Randomization (см. Третий день 15.07/P5_Domain_Randomization_Guide.md). Диапазоны
    // читаются через Academy.EnvironmentParameters (dr_* ключи в training_config.yaml) в
    // LoadEnvironmentParameters(), как и остальные параметры выше. dr_enabled — общий рубильник:
    // выключается, например, при ручном тестировании в Editor без mlagents-learn, где разброс
    // физики/шумов только мешал бы отлаживать поведение.
    private bool domainRandomizationEnabled = true;
    private float drRobotMassMin = 1.0f;
    private float drRobotMassMax = 4.0f;
    private float drMoveSpeedMin = 0.35f;
    private float drMoveSpeedMax = 0.8f;
    private float drTurnSpeedMin = 80f;
    private float drTurnSpeedMax = 160f;
    // База 0.25 м/с — калибровка под софтверный клэмп MAX_LINEAR=0.25 в
    // gfsx-started/unity_master_team2.py:179 (TrackController.MaxLinearCmd).
    private float drMaxLinearCmdMin = 0.20f;
    private float drMaxLinearCmdMax = 0.30f;
    private float drDriveSmoothingMin = 5f;
    private float drDriveSmoothingMax = 30f;
    private float drMotorPwmGainMin = 0.9f;
    private float drMotorPwmGainMax = 1.1f;
    private float drTrackFrictionMin = 0.5f;
    private float drTrackFrictionMax = 1.0f;
    private float drIrThresholdAsymmetry = 0.15f;
    private float drBallMassScaleMin = 0.5f;
    private float drBallMassScaleMax = 2.0f;
    private float drBallScaleMin = 0.8f;
    private float drBallScaleMax = 1.2f;
    private float drUsNoiseAmplitude = 0.05f;
    // Дублирует sensor_us_max_distance (VirtualSensors/UltrasonicSensor — единственный физический
    // владелец этого значения) — читается здесь ТОЛЬКО чтобы перевести dr_us_reliable_range_*
    // (в метрах, для читаемости конфига) в ту же нормированную 0..1 шкалу, что и USNormalized.
    private float usMaxDistanceMeters = 5f;
    // Реальный HC-SR04 (замеры пользователя) надёжно измеряет только в пределах ~2-3м; за этой
    // границей стабильно репортит константный "потолок" — тот же sensor_us_max_distance (5м), а
    // не продолжает линейно мерить дальше. Диапазон, а не одно число — граница отказа плавает от
    // замера к замеру. Сэмплируется раз в эпизод (см. ApplyDomainRandomization()).
    private float drUsReliableRangeMinMeters = 2.0f;
    private float drUsReliableRangeMaxMeters = 3.0f;
    // Изредка (пропущенное эхо) датчик спонтанно репортит тот же "потолок" даже когда истинная
    // дистанция внутри надёжной зоны — независимая от dr_us_reliable_range_* вероятность на
    // КАЖДОЕ физическое считывание (~10Гц, см. SampleCurrentSensors()), не на каждый физический тик.
    private float drUsDropoutSpikeChance = 0.05f;
    // Сэмплированная на этот эпизод граница надёжной зоны в той же 0..1 шкале, что и USNormalized
    // (currentUsReliableRangeMeters / usMaxDistanceMeters) — см. ApplyDomainRandomization().
    private float currentUsReliableRangeNormalized = 1f;
    private float drCamAngleNoiseAmplitude = 0.03f;    // +- к HorizontalAngle (-1..1)
    private float drCamDistanceNoiseAmplitude = 0.07f; // +- к NormalizedDistance (0..1)
    private float drCamHorizontalFovMin = 35f;  // база horizontalFov = 40
    private float drCamHorizontalFovMax = 45f;
    private float drCamVerticalFovMin = 25f;    // база verticalFov = 30
    private float drCamVerticalFovMax = 35f;
    // Дальность детекции мяча камерой (Domain Randomization) — не то же самое, что нормировка
    // NormalizedDistance (та фиксирована отдельным sensor_cam_distance_normalization, см.
    // SimulatedYoloCamera.ApplyEnvironmentParameters()). База maxViewDistance = 2.
    private float drCamDetectionRangeMin = 1.3f;
    private float drCamDetectionRangeMax = 2.7f;
    private float drCamTiltMin = -3f;  // град, смещение относительно запечённого в префабе наклона 10°
    private float drCamTiltMax = 3f;
    private float drDropoutAngularSpeedThreshold = 30f; // град/с
    private float drDropoutChance = 0.15f;
    private int drDropoutMinSteps = 5;
    private int drDropoutMaxSteps = 15;
    private int drActionLatencyMinSteps = 8;
    private int drActionLatencyMaxSteps = 13;
    // Задержка ВХОДЯЩИХ сенсорных данных (УЗ+ИК+камера — на реальном роботе идут по сети с тем же
    // пингом, что и исходящие команды выше) — в тех же "шагах", что и dr_action_latency_*_steps.
    // ВАЖНО: несмотря на название, drActionLatency*Steps тоже считает физические тики, а не
    // decision-шаги — из-за TakeActionsBetweenDecisions=1 (см. DecisionRequester.cs) Academy вызывает
    // Agent.RequestAction()/OnActionReceived() КАЖДЫЙ физический тик, просто повторяя то же самое
    // действие между реальными решениями, а не только раз в DecisionPeriod тиков. Так что 1 шаг
    // здесь = 1 шаг там = один вызов FixedUpdate = Time.fixedDeltaTime (0.02с). Дефолт 0/0 — фича
    // новая, без явной настройки в training_config.yaml поведение не меняется.
    private int drObservationLatencyMinSteps = 0;
    private int drObservationLatencyMaxSteps = 0;
    // Частота обновления УЗ+ИК+клешни (Domain Randomization) — на реальном роботе эти три датчика
    // идут одним сообщением /sensor/data с таймера ~10Гц, а не считываются на каждом физическом
    // тике (50Гц), как раньше делала симуляция. Камера/YOLO сюда сознательно НЕ входит — это
    // отдельный UDP-поток со своей частотой (FPS камеры/скорость инференса YOLO, не 10Гц), смешивать
    // с частотой /sensor/data было бы неточно (см. SampleCurrentSensors()).
    private float drSensorUpdateRateHzMin = 8f;
    private float drSensorUpdateRateHzMax = 12f;

    // Оставшееся число шагов симулированной потери мяча из вида YOLO (Burst Dropout).
    private int burstDropoutRemaining;

    // FIFO-буфер задержки команд (имитация пинга Wi-Fi/ROS) — см. ApplyDomainRandomization()/
    // OnActionReceived(). Каждый элемент — [gas, steer].
    private readonly Queue<float[]> actionBuffer = new Queue<float[]>();
    private int currentActionLatency;

    // Снимок "сырых" (до Domain Randomization шума) показаний сенсоров — УЗ/ИК/камера приходят на
    // реальном роботе по сети с задержкой (~пинг), поэтому FixedUpdate()/CollectObservations()
    // читают не sensors.*/yoloCamera.* напрямую, а delayedSensors (см. SampleCurrentSensors(),
    // ApplyDomainRandomization(), FixedUpdate()). gripper.IsHoldingBall — ground-truth величина
    // симуляции, не идёт по сети отдельным пакетом, задержке сознательно не подвергается.
    private struct SensorSnapshot
    {
        public float usNormalized;
        public bool leftIr;
        public bool rightIr;
        public bool gripperIr;
        public bool ballVisible;
        public float horizontalAngle;
        public float normalizedDistance;
    }

    private readonly Queue<SensorSnapshot> observationBuffer = new Queue<SensorSnapshot>();
    private int currentObservationLatencyTicks;
    private SensorSnapshot delayedSensors;

    // Кэш последнего "физически считанного" значения УЗ/ИК/клешни — обновляется не каждый тик, а
    // раз в currentSensorUpdatePeriodSeconds (Domain Randomization), имитируя реальную частоту
    // /sensor/data (~10Гц). Между обновлениями SampleCurrentSensors() отдаёт именно эти сохранённые
    // значения, а не свежий sensors.* — см. SampleCurrentSensors().
    private float cachedUsNormalized = 1f;
    private bool cachedLeftIr;
    private bool cachedRightIr;
    private bool cachedGripperIr;
    private float nextSensorRefreshTime;
    private float currentSensorUpdatePeriodSeconds;

    // Базовые масса/масштаб мяча, снятые один раз в Initialize() — рандомизация в OnEpisodeBegin
    // масштабирует относительно них, а не относительно результата предыдущего эпизода.
    private float ballBaseMass = 1f;
    private Vector3 ballBaseScale = Vector3.one;

    [Header("Debug")]
    // Значение по умолчанию для ручного тестирования в Editor без mlagents-learn — при реальном
    // обучении переопределяется через environment_parameters (debug_logging_enabled, см.
    // LoadEnvironmentParameters()), т.к. билды плеера параметризуются на лету, а не пересобираются
    // под каждый запуск.
    [SerializeField] private bool debugLogging = true;

    private Vector3 episodeStartPosition;
    private Quaternion episodeStartRotation;
    private float previousDistanceToBall;
    private float previousGas;
    private float previousSteer;
    private float lastKnownHorizontalAngle;
    // Зашумлённое чтение камеры за текущий физический тик (Domain Randomization) — сэмплируется
    // один раз в FixedUpdate() и переиспользуется в CollectObservations(), чтобы наблюдение и
    // аккумулятор lastKnownHorizontalAngle не расходились на два разных случайных значения за
    // один и тот же кадр детекции.
    private float noisyCamAngle;
    private float noisyCamDistance = 1f;
    private float timeSinceLastSeen;
    private float smoothedUsDistance = 1f;      // EMA сглаженная УЗ-дистанция (для расчёта производной)
    private float previousSmoothedUsDistance = 1f;
    private float searchHeadingAccum;           // накопленный угол поворота с момента последнего виденья мяча (град, wrapped -180..180)
    private const float UsSmoothingAlpha = 0.3f; // коэффициент EMA-сглаживания УЗ перед дифференцированием
    private Quaternion cameraServoBaseRotation;
    private Vector3 ballStartPosition;
    private Quaternion ballStartRotation;
    private Rigidbody ballRigidbody;
    private float episodeElapsedTime;
    private float robotGroundOffset;
    private float ballGroundOffset;

    // Накопители вклада каждой компоненты награды за текущий эпизод — используются только
    // для вывода разбивки в TensorBoard (через StatsRecorder), на саму награду не влияют.
    private float episodeStepPenaltySum;
    private float episodeDistanceRewardSum;
    private float episodeActionPenaltySum;
    private float episodeFacingRewardSum;
    private float episodeBodyFacingRewardSum;
    private float episodeWallPenaltySum;
    private float episodeReversePenaltySum;
    private float episodeCollisionPenaltySum;
    private float episodeGrabHoldRewardSum;
    private float episodeNearBallSpeedPenaltySum;
    private float episodeBallDisturbancePenaltySum;

    // Число шагов подряд, в течение которых клешня непрерывно удерживает мяч — обнуляется, как
    // только gripper.IsHoldingBall становится false. См. grabHoldRequiredTicks в CalculateRewards().
    private int grabHoldTicks;

    public override void Initialize()
    {
        rb = GetComponent<Rigidbody>();

        // Порядок первого обращения к Academy.Instance в сцене не важен — это лениво
        // инициализируемый синглтон (см. Academy.cs в пакете com.unity.ml-agents), хендшейк с
        // mlagents-learn синхронно отрабатывает при первом же обращении, кем бы он ни был вызван
        // (ArenaSpawner.Awake() тоже читает Academy.Instance.EnvironmentParameters, и это
        // безопасно — каждый читатель получает те же значения независимо от порядка). Причина,
        // по которой sensors/arenaGenerator не читают Academy.EnvironmentParameters сами в своих
        // Awake(), проще: Awake() строит их с разумными дефолтами (нужно для авто-тестирования и
        // превью в редакторе без RobotBrain), а актуальные значения из training_config.yaml
        // применяются здесь одним местом — ApplyEnvironmentParameters() — при инициализации
        // владеющего ими робота.
        LoadEnvironmentParameters();
        sensors.ApplyEnvironmentParameters();
        if (yoloCamera != null)
        {
            yoloCamera.ApplyEnvironmentParameters();
        }

        diagLogger = GetComponent<DiagnosticLogger>();
        if (diagLogger != null)
        {
            // Имя арены (Arena_R_C от ArenaSpawner) как идентификатор файла — иначе параллельные
            // арены при обучении писали бы CSV-телеметрию в один и тот же файл одновременно.
            string diagInstanceId = arenaGenerator != null ? arenaGenerator.gameObject.name : gameObject.name;
            diagLogger.Configure(diagLoggingEnabled, diagInstanceId, "sim");
        }

        robotGroundOffset = ComputeGroundOffset(gameObject);
        episodeStartPosition = transform.position;
        episodeStartRotation = transform.rotation;

        if (arenaGenerator == null)
        {
            arenaGenerator = GetComponentInParent<ArenaGenerator>();
        }

        // Намеренно НЕТ fallback на FindAnyObjectByType<ArenaGenerator>() здесь: при нескольких
        // параллельных аренах такой глобальный поиск вернул бы первую попавшуюся ArenaGenerator
        // в сцене — то есть, возможно, ЧУЖУЮ арену. FindOwnBall()/SimulatedYoloCamera и вся
        // рандомизация эпизода завязаны на arenaGenerator, так что ошибочная привязка тихо
        // подключила бы робота к чужому мячу/препятствиям/точке старта без единой ошибки в логе.
        // Раз в текущей иерархии префаба робот всегда является потомком своей арены — падаем
        // громко, если это когда-нибудь перестанет быть так, вместо того чтобы гадать.
        if (arenaGenerator == null)
        {
            Debug.LogError(
                "[RobotBrain] Не найден ArenaGenerator среди родителей робота. Робот должен быть " +
                "дочерним объектом своей арены (см. Prefabs/Arena.prefab) — без этого невозможно " +
                "корректно ограничить поиск мяча/препятствий своей ареной. Агент отключён.",
                this);
            enabled = false;
            return;
        }

        arenaGenerator.ApplyEnvironmentParameters();

        // Запоминаем исходный поворот сервопривода, заданный вручную в редакторе
        // (он компенсирует нестандартную ориентацию родительской кости модели).
        if (cameraServo != null)
        {
            cameraServoBaseRotation = cameraServo.localRotation;
        }

        if (targetBall == null)
        {
            // Ищем мяч только внутри своей арены (если она есть) — при нескольких
            // параллельных аренах глобальный GameObject.FindGameObjectWithTag() мог бы
            // найти чужой мяч из соседней комнаты.
            GameObject found = FindOwnBall();
            if (found != null)
            {
                targetBall = found.transform;
            }
        }

        // Запоминаем стартовое положение мяча, чтобы возвращать его туда же
        // при пересоздании эпизода, а не оставлять там, где он оказался в конце прошлого.
        if (targetBall != null)
        {
            ballStartPosition = targetBall.position;
            ballStartRotation = targetBall.rotation;
            ballRigidbody = targetBall.GetComponent<Rigidbody>();
            ballGroundOffset = ComputeGroundOffset(targetBall.gameObject);
            ballBaseMass = ballRigidbody != null ? ballRigidbody.mass : ballBaseMass;
            ballBaseScale = targetBall.localScale;
        }

        SubscribeToCollisions();
    }

    /// <summary>
    /// Unity шлёт OnCollisionEnter/Stay тому GameObject'у, на котором реально висит Collider —
    /// не обязательно тому, где Rigidbody, если коллайдеры импортированной модели раскиданы по
    /// дочерним объектам. Поэтому вешаем CollisionRelay на каждый некривой (не-триггер) коллайдер
    /// робота и подписываемся на его события, вместо того чтобы полагаться на собственный
    /// OnCollisionEnter этого компонента.
    /// </summary>
    private void SubscribeToCollisions()
    {
        foreach (Collider col in GetComponentsInChildren<Collider>(true))
        {
            if (col.isTrigger)
            {
                continue;
            }

            CollisionRelay relay = col.GetComponent<CollisionRelay>();
            if (relay == null)
            {
                relay = col.gameObject.AddComponent<CollisionRelay>();
            }

            relay.Entered += HandleObstacleCollisionEnter;
            relay.Exited += HandleObstacleCollisionExit;
        }
    }

    // Робот — составная модель с несколькими отдельными коллайдерами (корпус, гусеницы,
    // клешня), каждый со своим CollisionRelay. При ударе в стену "в лоб" сразу несколько из
    // них могут одновременно коснуться одного и того же препятствия — считаем это ОДНИМ
    // столкновением через счётчик активных контактов, а не штрафуем за каждый коллайдер отдельно.
    private int obstacleContactCount;

    private void HandleObstacleCollisionEnter(Collision collision)
    {
        if (!collision.collider.CompareTag(obstacleTag))
        {
            return;
        }

        if (obstacleContactCount == 0)
        {
            if (obstacleCollisionTerminates)
            {
                obstacleContactCount++;
                AddReward(obstacleTerminalPenalty);
                Academy.Instance.StatsRecorder.Add("Robot/SuccessRate", 0f, StatAggregationMethod.Average);
                RecordRewardBreakdownStats(obstacleTerminalPenalty);
                if (debugLogging)
                {
                    Debug.Log("[RobotBrain][Reward] TERMINAL obstacle collision " + obstacleTerminalPenalty.ToString("F2") +
                        " cumulative=" + GetCumulativeReward().ToString("F4"));
                }
                EndEpisode();
                return;
            }

            AddReward(obstacleCollisionEnterPenalty);
            episodeCollisionPenaltySum += obstacleCollisionEnterPenalty;
            if (debugLogging)
            {
                Debug.Log("[RobotBrain][Reward] obstacle collision enter " + obstacleCollisionEnterPenalty.ToString("F2") +
                    " cumulative=" + GetCumulativeReward().ToString("F4"));
            }
        }

        obstacleContactCount++;
    }

    private void HandleObstacleCollisionExit(Collision collision)
    {
        if (!collision.collider.CompareTag(obstacleTag))
        {
            return;
        }

        obstacleContactCount = Mathf.Max(0, obstacleContactCount - 1);
    }

    private SensorSnapshot SampleCurrentSensors()
    {
        // УЗ/ИК/клешня обновляются не каждый тик, а раз в currentSensorUpdatePeriodSeconds —
        // имитация реальной частоты /sensor/data (~10Гц), которая куда ниже физического тика
        // симуляции (50Гц). Камера/YOLO читается живьём каждый тик — это отдельный UDP-поток со
        // своей частотой (см. поле drSensorUpdateRateHzMin/Max).
        if (Time.time >= nextSensorRefreshTime)
        {
            // Ограниченная надёжная зона + спонтанные скачки в потолок (Domain Randomization,
            // калибровано по реальным замерам HC-SR04 на роботе: адекватно работает в ~2-3м, дальше
            // стабильно репортит потолок 5м, и изредка репортит тот же потолок даже вблизи —
            // пропущенное эхо). Применяется ТОЛЬКО к тому, что видит сеть (delayedSensors через
            // этот кэш) — CalculateRewards()/wallPenalty читает sensors.USNormalized напрямую,
            // без этой деградации, т.к. это ground-truth физическое состояние мира, а не то, что
            // реально способна измерить политика.
            float rawUs = sensors.USNormalized;
            bool beyondReliableRange = rawUs > currentUsReliableRangeNormalized;
            bool spuriousDropoutSpike = domainRandomizationEnabled && Random.value < drUsDropoutSpikeChance;
            cachedUsNormalized = (beyondReliableRange || spuriousDropoutSpike) ? 1f : rawUs;
            cachedLeftIr = sensors.LeftIRObstacle;
            cachedRightIr = sensors.RightIRObstacle;
            cachedGripperIr = sensors.GripperHasBall;
            nextSensorRefreshTime = Time.time + currentSensorUpdatePeriodSeconds;
        }

        return new SensorSnapshot
        {
            usNormalized = cachedUsNormalized,
            leftIr = cachedLeftIr,
            rightIr = cachedRightIr,
            gripperIr = cachedGripperIr,
            ballVisible = yoloCamera != null && yoloCamera.BallVisible,
            horizontalAngle = yoloCamera != null ? yoloCamera.HorizontalAngle : 0f,
            normalizedDistance = yoloCamera != null ? yoloCamera.NormalizedDistance : 1f
        };
    }

    private void FixedUpdate()
    {
        // Задержка входящих сенсорных данных (Domain Randomization) — см. комментарий у
        // observationBuffer. Сэмплируем "живые" показания каждый тик и, если задержка включена,
        // пропускаем их через FIFO — весь код ниже (и CollectObservations()) читает delayedSensors,
        // а не sensors.*/yoloCamera.* напрямую, чтобы накопители (lastKnownHorizontalAngle и т.д.)
        // не расходились с (тоже задержанным) наблюдением на одну и ту же величину.
        SensorSnapshot liveSnapshot = SampleCurrentSensors();
        if (currentObservationLatencyTicks > 0)
        {
            observationBuffer.Enqueue(liveSnapshot);
            delayedSensors = observationBuffer.Dequeue();
        }
        else
        {
            delayedSensors = liveSnapshot;
        }

        // Штраф за продолжающееся касание — один раз за физический тик независимо от того,
        // сколько коллайдеров робота сейчас касаются препятствия (см. obstacleContactCount выше).
        // В режиме obstacleCollisionTerminates эпизод уже завершён в момент касания (см.
        // HandleObstacleCollisionEnter) — здесь его дублировать не нужно.
        if (obstacleContactCount > 0 && !obstacleCollisionTerminates)
        {
            AddReward(obstacleCollisionStayPenalty);
            episodeCollisionPenaltySum += obstacleCollisionStayPenalty;
        }

        // Отслеживаем последнее известное направление на мяч и время с момента потери из вида.
        // Раньше жило в Update() — перенесено сюда, чтобы каденс совпадал с CollectObservations/
        // CalculateRewards (обе вызываются из OnActionReceived на FixedUpdate-шаге ML-Agents
        // Academy), а не отставал от него при ускоренном time_scale во время обучения.
        if (delayedSensors.ballVisible)
        {
            // Шум YOLO-детекции (Domain Randomization) — сэмплируется здесь, один раз за тик, и
            // используется как в CollectObservations() (obsCamAngle/obsCamDistance), так и в
            // аккумуляторе ниже, чтобы оба места отражали одну и ту же (зашумлённую) детекцию.
            float camAngleNoise = domainRandomizationEnabled ? Random.Range(-drCamAngleNoiseAmplitude, drCamAngleNoiseAmplitude) : 0f;
            float camDistanceNoise = domainRandomizationEnabled ? Random.Range(-drCamDistanceNoiseAmplitude, drCamDistanceNoiseAmplitude) : 0f;
            noisyCamAngle = Mathf.Clamp(delayedSensors.horizontalAngle + camAngleNoise, -1f, 1f);
            noisyCamDistance = Mathf.Clamp01(delayedSensors.normalizedDistance + camDistanceNoise);

            lastKnownHorizontalAngle = noisyCamAngle;
            timeSinceLastSeen = 0f;
            searchHeadingAccum = 0f;
        }
        else
        {
            timeSinceLastSeen += Time.deltaTime;
            searchHeadingAccum = NormalizeAngle(searchHeadingAccum + trackController.AngularSpeedDeg * Time.deltaTime);
        }

        // Сброс по таймауту по-прежнему делаем в CalculateRewards() (см. её вызов из
        // OnActionReceived), а не прямо здесь.
        episodeElapsedTime += Time.deltaTime;
    }

    private void LoadEnvironmentParameters()
    {
        var envParams = Academy.Instance.EnvironmentParameters;

        diagLoggingEnabled = envParams.GetWithDefault("diag_logging_enabled", diagLoggingEnabled ? 1f : 0f) > 0.5f;
        debugLogging = envParams.GetWithDefault("debug_logging_enabled", debugLogging ? 1f : 0f) > 0.5f;

        nearThreshold = envParams.GetWithDefault("reward_near_threshold", nearThreshold);
        distanceRewardNearWeight = envParams.GetWithDefault("reward_distance_near_weight", distanceRewardNearWeight);
        distanceRewardFarWeight = envParams.GetWithDefault("reward_distance_far_weight", distanceRewardFarWeight);
        nearBallSpeedPenaltyWeight = envParams.GetWithDefault("reward_near_ball_speed_penalty_weight", nearBallSpeedPenaltyWeight);
        ballDisturbanceSpeedThreshold = envParams.GetWithDefault("reward_ball_disturbance_speed_threshold", ballDisturbanceSpeedThreshold);
        ballDisturbancePenaltyWeight = envParams.GetWithDefault("reward_ball_disturbance_penalty_weight", ballDisturbancePenaltyWeight);
        stepPenalty = envParams.GetWithDefault("reward_step_penalty", stepPenalty);
        actionRatePenaltyWeight = envParams.GetWithDefault("reward_action_rate_penalty_weight", actionRatePenaltyWeight);
        facingRewardWeight = envParams.GetWithDefault("reward_facing_weight", facingRewardWeight);
        bodyFacingRewardWeight = envParams.GetWithDefault("reward_body_facing_weight", bodyFacingRewardWeight);
        wallProximityPenaltyWeight = envParams.GetWithDefault("reward_wall_proximity_penalty_weight", wallProximityPenaltyWeight);
        reversePenaltyWeight = envParams.GetWithDefault("reward_reverse_penalty_weight", reversePenaltyWeight);
        obstacleCollisionEnterPenalty = envParams.GetWithDefault("reward_obstacle_collision_enter_penalty", obstacleCollisionEnterPenalty);
        obstacleCollisionStayPenalty = envParams.GetWithDefault("reward_obstacle_collision_stay_penalty", obstacleCollisionStayPenalty);
        obstacleCollisionTerminates = envParams.GetWithDefault("reward_obstacle_collision_terminate", obstacleCollisionTerminates ? 1f : 0f) > 0.5f;
        obstacleTerminalPenalty = envParams.GetWithDefault("reward_obstacle_terminal_penalty", obstacleTerminalPenalty);
        grabSuccessReward = envParams.GetWithDefault("reward_grab_success", grabSuccessReward);
        grabHoldTickReward = envParams.GetWithDefault("reward_grab_hold_tick", grabHoldTickReward);
        grabHoldRequiredTicks = Mathf.RoundToInt(envParams.GetWithDefault("grab_hold_required_ticks", grabHoldRequiredTicks));
        grabSpeedBonusWeight = envParams.GetWithDefault("reward_grab_speed_bonus_weight", grabSpeedBonusWeight);
        fallPenalty = envParams.GetWithDefault("reward_fall_penalty", fallPenalty);
        ballLostPenalty = envParams.GetWithDefault("reward_ball_lost_penalty", ballLostPenalty);

        arenaFallHeight = envParams.GetWithDefault("episode_arena_fall_height", arenaFallHeight);
        maxArenaDistance = envParams.GetWithDefault("episode_max_arena_distance", maxArenaDistance);
        episodeTimeLimit = envParams.GetWithDefault("episode_time_limit", episodeTimeLimit);
        timeoutPenalty = envParams.GetWithDefault("episode_timeout_penalty", timeoutPenalty);

        domainRandomizationEnabled = envParams.GetWithDefault("dr_enabled", domainRandomizationEnabled ? 1f : 0f) > 0.5f;
        drRobotMassMin = envParams.GetWithDefault("dr_robot_mass_min", drRobotMassMin);
        drRobotMassMax = envParams.GetWithDefault("dr_robot_mass_max", drRobotMassMax);
        drMoveSpeedMin = envParams.GetWithDefault("dr_move_speed_min", drMoveSpeedMin);
        drMoveSpeedMax = envParams.GetWithDefault("dr_move_speed_max", drMoveSpeedMax);
        drTurnSpeedMin = envParams.GetWithDefault("dr_turn_speed_min", drTurnSpeedMin);
        drTurnSpeedMax = envParams.GetWithDefault("dr_turn_speed_max", drTurnSpeedMax);
        drMaxLinearCmdMin = envParams.GetWithDefault("dr_max_linear_cmd_min", drMaxLinearCmdMin);
        drMaxLinearCmdMax = envParams.GetWithDefault("dr_max_linear_cmd_max", drMaxLinearCmdMax);
        drDriveSmoothingMin = envParams.GetWithDefault("dr_drive_smoothing_min", drDriveSmoothingMin);
        drDriveSmoothingMax = envParams.GetWithDefault("dr_drive_smoothing_max", drDriveSmoothingMax);
        drMotorPwmGainMin = envParams.GetWithDefault("dr_motor_pwm_gain_min", drMotorPwmGainMin);
        drMotorPwmGainMax = envParams.GetWithDefault("dr_motor_pwm_gain_max", drMotorPwmGainMax);
        drTrackFrictionMin = envParams.GetWithDefault("dr_track_friction_min", drTrackFrictionMin);
        drTrackFrictionMax = envParams.GetWithDefault("dr_track_friction_max", drTrackFrictionMax);
        drIrThresholdAsymmetry = envParams.GetWithDefault("dr_ir_threshold_asymmetry", drIrThresholdAsymmetry);
        drBallMassScaleMin = envParams.GetWithDefault("dr_ball_mass_scale_min", drBallMassScaleMin);
        drBallMassScaleMax = envParams.GetWithDefault("dr_ball_mass_scale_max", drBallMassScaleMax);
        drBallScaleMin = envParams.GetWithDefault("dr_ball_scale_min", drBallScaleMin);
        drBallScaleMax = envParams.GetWithDefault("dr_ball_scale_max", drBallScaleMax);
        drUsNoiseAmplitude = envParams.GetWithDefault("dr_us_noise_amplitude", drUsNoiseAmplitude);
        usMaxDistanceMeters = envParams.GetWithDefault("sensor_us_max_distance", usMaxDistanceMeters);
        drUsReliableRangeMinMeters = envParams.GetWithDefault("dr_us_reliable_range_min", drUsReliableRangeMinMeters);
        drUsReliableRangeMaxMeters = envParams.GetWithDefault("dr_us_reliable_range_max", drUsReliableRangeMaxMeters);
        drUsDropoutSpikeChance = envParams.GetWithDefault("dr_us_dropout_spike_chance", drUsDropoutSpikeChance);
        drCamAngleNoiseAmplitude = envParams.GetWithDefault("dr_cam_angle_noise_amplitude", drCamAngleNoiseAmplitude);
        drCamDistanceNoiseAmplitude = envParams.GetWithDefault("dr_cam_distance_noise_amplitude", drCamDistanceNoiseAmplitude);
        drCamHorizontalFovMin = envParams.GetWithDefault("dr_cam_horizontal_fov_min", drCamHorizontalFovMin);
        drCamHorizontalFovMax = envParams.GetWithDefault("dr_cam_horizontal_fov_max", drCamHorizontalFovMax);
        drCamVerticalFovMin = envParams.GetWithDefault("dr_cam_vertical_fov_min", drCamVerticalFovMin);
        drCamVerticalFovMax = envParams.GetWithDefault("dr_cam_vertical_fov_max", drCamVerticalFovMax);
        drCamDetectionRangeMin = envParams.GetWithDefault("dr_cam_detection_range_min", drCamDetectionRangeMin);
        drCamDetectionRangeMax = envParams.GetWithDefault("dr_cam_detection_range_max", drCamDetectionRangeMax);
        drCamTiltMin = envParams.GetWithDefault("dr_cam_tilt_min", drCamTiltMin);
        drCamTiltMax = envParams.GetWithDefault("dr_cam_tilt_max", drCamTiltMax);
        drDropoutAngularSpeedThreshold = envParams.GetWithDefault("dr_dropout_angular_speed_threshold", drDropoutAngularSpeedThreshold);
        drDropoutChance = envParams.GetWithDefault("dr_dropout_chance", drDropoutChance);
        drDropoutMinSteps = Mathf.RoundToInt(envParams.GetWithDefault("dr_dropout_min_steps", drDropoutMinSteps));
        drDropoutMaxSteps = Mathf.RoundToInt(envParams.GetWithDefault("dr_dropout_max_steps", drDropoutMaxSteps));
        drActionLatencyMinSteps = Mathf.RoundToInt(envParams.GetWithDefault("dr_action_latency_min_steps", drActionLatencyMinSteps));
        drActionLatencyMaxSteps = Mathf.RoundToInt(envParams.GetWithDefault("dr_action_latency_max_steps", drActionLatencyMaxSteps));
        drObservationLatencyMinSteps = Mathf.RoundToInt(envParams.GetWithDefault("dr_observation_latency_min_steps", drObservationLatencyMinSteps));
        drObservationLatencyMaxSteps = Mathf.RoundToInt(envParams.GetWithDefault("dr_observation_latency_max_steps", drObservationLatencyMaxSteps));
        drSensorUpdateRateHzMin = envParams.GetWithDefault("dr_sensor_update_rate_hz_min", drSensorUpdateRateHzMin);
        drSensorUpdateRateHzMax = envParams.GetWithDefault("dr_sensor_update_rate_hz_max", drSensorUpdateRateHzMax);
    }

    /// <summary>
    /// Расстояние по Y от pivot объекта до нижней точки его коллайдеров. ArenaGenerator знает
    /// только высоту верхней грани пола, а не то, где относительно pivot модели находится её
    /// "подошва" — без этой поправки объект при спавне может оказаться вкопан в пол (если
    /// коллайдеры уходят ниже pivot) и тут же вытолкнут физикой при следующем шаге.
    /// </summary>
    private static float ComputeGroundOffset(GameObject target)
    {
        Collider[] colliders = target.GetComponentsInChildren<Collider>();
        if (colliders.Length == 0)
        {
            return 0f;
        }

        float minY = float.MaxValue;
        foreach (Collider collider in colliders)
        {
            minY = Mathf.Min(minY, collider.bounds.min.y);
        }

        return target.transform.position.y - minY;
    }

    /// <summary>
    /// Ищет свой мяч (по ballTag) — если робот принадлежит арене (ArenaGenerator в родителях),
    /// поиск ограничен её иерархией, иначе — обычный глобальный поиск по тегу (одна арена без
    /// генератора, например ручное тестирование).
    /// </summary>
    private GameObject FindOwnBall()
    {
        return arenaGenerator != null
            ? FindTaggedInHierarchy(arenaGenerator.transform, ballTag)
            : GameObject.FindGameObjectWithTag(ballTag);
    }


    private static GameObject FindTaggedInHierarchy(Transform root, string tag)
    {
        foreach (Transform candidate in root.GetComponentsInChildren<Transform>(true))
        {
            if (candidate.CompareTag(tag))
            {
                return candidate.gameObject;
            }
        }

        return null;
    }

    public override void OnEpisodeBegin()
    {
        // Перечитываем environment parameters на каждый эпизод, а не только в Initialize() —
        // иначе ML-Agents curriculum (Adaptive Domain Randomization, см. training_config.yaml)
        // никогда бы не подхватился: EnvironmentParametersChannel хранит текущее значение по
        // каждому ключу, а lesson-переходы трейнера меняют его в фоне между эпизодами. Дешёвая
        // операция (пара сотен словарных чтений), можно звать безусловно каждый эпизод.
        LoadEnvironmentParameters();

        // Сначала безусловно отпускаем мяч из клешни (если эпизод закончился с захваченным
        // мячом) — иначе GripperController.FixedUpdate продолжит "тащить" его в HoldPoint
        // поверх любой позиции, которую мы ниже назначим.
        gripper.ForceRelease();
        trackController.ResetMotors();

        ApplyDomainRandomization();

        // Если в сцене есть генератор арены — переопределяем точку отсчёта эпизода случайной
        // раскладкой (спавн робота/мяча + препятствия). Дальше код ниже использует
        // episodeStartPosition/ballStartPosition как и раньше, без дополнительных изменений:
        // это и есть "точка отсчёта эпизода" для проверок дистанции в CalculateRewards.
        if (arenaGenerator != null)
        {
            arenaGenerator.RandomizeEpisode(out episodeStartPosition, out episodeStartRotation, out ballStartPosition);
            episodeStartPosition.y += robotGroundOffset;
            ballStartPosition.y += ballGroundOffset;
        }

        if (targetBall != null)
        {
            if (ballRigidbody != null)
            {
                ballRigidbody.linearVelocity = Vector3.zero;
                ballRigidbody.angularVelocity = Vector3.zero;
            }

            targetBall.SetPositionAndRotation(ballStartPosition, ballStartRotation);
        }

        rb.linearVelocity = Vector3.zero;
        rb.angularVelocity = Vector3.zero;
        transform.SetPositionAndRotation(episodeStartPosition, episodeStartRotation);

        // Камера зафиксирована — серва не поворачивается вообще (нет соответствующего действия у
        // сети, см. OnActionReceived()), поэтому здесь просто безусловно возвращаем её к базовой
        // ориентации на случай, если что-то физически сдвинуло Transform (например, при ручном
        // тестировании через Heuristic() в предыдущем прогоне).
        if (cameraServo != null)
        {
            cameraServo.localRotation = cameraServoBaseRotation;
        }

        cachedUsNormalized = 1f;
        cachedLeftIr = false;
        cachedRightIr = false;
        cachedGripperIr = false;
        nextSensorRefreshTime = 0f;

        previousGas = 0f;
        previousSteer = 0f;
        lastKnownHorizontalAngle = 0f;
        noisyCamAngle = 0f;
        noisyCamDistance = 1f;
        timeSinceLastSeen = 0f;
        episodeElapsedTime = 0f;
        previousDistanceToBall = GetDistanceToBall();
        smoothedUsDistance = sensors.USNormalized;
        previousSmoothedUsDistance = smoothedUsDistance;
        searchHeadingAccum = 0f;

        // Препятствия пересоздаются каждый эпизод — на случай, если OnCollisionExit не долетел
        // для уничтоженного коллайдера (редкий edge case), начинаем эпизод с чистого счётчика.
        obstacleContactCount = 0;

        episodeStepPenaltySum = 0f;
        episodeDistanceRewardSum = 0f;
        episodeActionPenaltySum = 0f;
        episodeFacingRewardSum = 0f;
        episodeBodyFacingRewardSum = 0f;
        episodeWallPenaltySum = 0f;
        episodeReversePenaltySum = 0f;
        episodeCollisionPenaltySum = 0f;
        episodeGrabHoldRewardSum = 0f;
        episodeNearBallSpeedPenaltySum = 0f;
        episodeBallDisturbancePenaltySum = 0f;
        grabHoldTicks = 0;
    }

    /// <summary>
    /// Domain Randomization (см. Третий день 15.07/P5_Domain_Randomization_Guide.md), вызывается
    /// один раз в начале каждого эпизода. Рандомизирует физику робота/мяча (включая асимметрию
    /// моторов), задаёт амплитуду джиттера порога ИК-датчиков и переинициализирует буфер задержки
    /// команд движения. Сенсорный шум УЗ-дальномера, пачечные потери YOLO и сам ИК-джиттер (по
    /// заданной здесь амплитуде) рандомизируются отдельно, по ходу эпизода — см.
    /// CollectObservations() и VirtualSensors.Sense().
    /// </summary>
    private void ApplyDomainRandomization()
    {
        burstDropoutRemaining = 0;

        // Амплитуда джиттера порога срабатывания ИК-датчиков — обновляем независимо от ветки
        // ниже, чтобы при выключенном DR джиттер гарантированно обнулялся, а не оставался от
        // предыдущего эпизода. Сам случайный джиттер каждый раз новый — семплируется внутри
        // Sense() на каждом считывании (см. VirtualSensors.SetIrThresholdAsymmetry()).
        sensors.SetIrThresholdAsymmetry(domainRandomizationEnabled ? drIrThresholdAsymmetry : 0f);

        // Граница надёжной зоны УЗ — структурное ограничение реального датчика (как FOV камеры),
        // а не шум, поэтому применяется даже при выключенном DR (с номинальным значением —
        // серединой эмпирически замеренного диапазона, а не полным disable). DR лишь добавляет
        // разброс вокруг него. Спонтанные скачки в потолок (drUsDropoutSpikeChance, ниже) — это
        // именно шум и, как остальной шум в этом методе, при выключенном DR не применяется вообще
        // (см. usNoise в CollectObservations()).
        float reliableRangeMeters = domainRandomizationEnabled
            ? Random.Range(drUsReliableRangeMinMeters, drUsReliableRangeMaxMeters)
            : (drUsReliableRangeMinMeters + drUsReliableRangeMaxMeters) / 2f;
        currentUsReliableRangeNormalized = Mathf.Clamp01(reliableRangeMeters / Mathf.Max(0.01f, usMaxDistanceMeters));

        if (!domainRandomizationEnabled)
        {
            currentActionLatency = 0;
            actionBuffer.Clear();
            currentObservationLatencyTicks = 0;
            observationBuffer.Clear();
            // При выключенном DR — без искусственной частоты обновления сенсоров (свежее значение
            // каждый тик, currentSensorUpdatePeriodSeconds=0).
            currentSensorUpdatePeriodSeconds = 0f;
            // Намеренно НЕ сбрасываем здесь LeftPwmGain/RightPwmGain, yoloCamera.HorizontalFov/
            // VerticalFov/VerticalTiltOffsetDegrees/MaxViewDistance: domainRandomizationEnabled
            // читается один раз в LoadEnvironmentParameters() (Initialize()) и не меняется в течение
            // жизни агента — если DR выключен, эти свойства НИКОГДА не отклоняются от инженерных/
            // префабных значений по умолчанию (gain=1, FOV=40°/30°, смещение наклона=0, дальность
            // детекции=2м), заданных в TrackController/SimulatedYoloCamera, так что явный сброс
            // здесь был бы мёртвым кодом.
            return;
        }

        // Масса робота и параметры моторов — имитируют разброс АКБ/крепления/состояния
        // редукторов между экземплярами реального робота.
        rb.mass = Random.Range(drRobotMassMin, drRobotMassMax);
        trackController.MoveSpeed = Random.Range(drMoveSpeedMin, drMoveSpeedMax);
        trackController.TurnSpeed = Random.Range(drTurnSpeedMin, drTurnSpeedMax);
        trackController.MaxLinearCmd = Random.Range(drMaxLinearCmdMin, drMaxLinearCmdMax);
        trackController.Smoothing = Random.Range(drDriveSmoothingMin, drDriveSmoothingMax);

        // Асимметрия моторов: независимый коэффициент усиления ШИМ каждого борта — на реальном
        // роботе левый и правый мотор-драйвер никогда не откалиброваны идеально одинаково, из-за
        // этого один и тот же командный ШИМ превращается в чуть разный фактический ШИМ на клеммах
        // мотора. Сэмплируется один раз за эпизод (не на каждый тик) и применяется в домене ШИМ,
        // ДО мёртвой зоны/порога старта/ограничения темпа (см. TrackController.LeftPwmGain/
        // RightPwmGain и комментарий на этапе 3 её FixedUpdate()) — именно поэтому это больше не
        // постфактум-множитель эффективной скорости. Каждый борт сэмплируется независимо, чтобы
        // политика не привыкала к фиксированному знаку/величине увода.
        trackController.LeftPwmGain = Random.Range(drMotorPwmGainMin, drMotorPwmGainMax);
        trackController.RightPwmGain = Random.Range(drMotorPwmGainMin, drMotorPwmGainMax);

        // Трение гусениц о пол — реальное покрытие арены (плитка/линолеум/ковролин) заранее не
        // известно и не измеримо (нет энкодеров хода), поэтому сэмплируем на каждый эпизод.
        trackController.TrackFriction = Random.Range(drTrackFrictionMin, drTrackFrictionMax);

        // Угол обзора и наклон камеры — имитируют разброс объектива/прошивки YOLO и механического
        // крепления камеры между экземплярами робота. HorizontalFov синхронно обновляет и
        // horizontalFov (конус видимости DetectBall()), и fieldOfView настоящего Camera-компонента
        // (см. комментарий у SimulatedYoloCamera.HorizontalFov); VerticalFov трогает только конус
        // видимости. VerticalTiltOffsetDegrees — смещение ОТНОСИТЕЛЬНО baked-in наклона в 10 град,
        // а не абсолютный угол (см. SimulatedYoloCamera.Awake()/VerticalTiltOffsetDegrees).
        if (yoloCamera != null)
        {
            yoloCamera.HorizontalFov = Random.Range(drCamHorizontalFovMin, drCamHorizontalFovMax);
            yoloCamera.VerticalFov = Random.Range(drCamVerticalFovMin, drCamVerticalFovMax);
            yoloCamera.VerticalTiltOffsetDegrees = Random.Range(drCamTiltMin, drCamTiltMax);
            // Дальность детекции — отдельная ось DR от FOV/наклона: имитирует разброс надёжности
            // YOLO (освещение/контраст/порог уверенности), а не геометрию объектива. НЕ влияет на
            // NormalizedDistance — тот считается через фиксированный distanceNormalizationReference
            // (см. SimulatedYoloCamera), иначе одно и то же нормированное значение значило бы разную
            // физическую дистанцию от эпизода к эпизоду.
            yoloCamera.MaxViewDistance = Random.Range(drCamDetectionRangeMin, drCamDetectionRangeMax);
        }

        // Масса и масштаб мяча — относительно базовых значений, снятых один раз в Initialize().
        if (ballRigidbody != null)
        {
            ballRigidbody.mass = ballBaseMass * Random.Range(drBallMassScaleMin, drBallMassScaleMax);
        }

        if (targetBall != null)
        {
            targetBall.localScale = ballBaseScale * Random.Range(drBallScaleMin, drBallScaleMax);
            // Пересчитываем смещение до пола под НОВЫЙ масштаб — иначе после рандомизации размера
            // мяч спавнится слегка вкопанным в пол/в воздухе (offset из Initialize() посчитан для
            // исходного масштаба, до первой рандомизации), и физика/гравитация даёт ему реальную
            // стартовую скорость.
            ballGroundOffset = ComputeGroundOffset(targetBall.gameObject);
        }

        // Очередь задержек команд движения (имитация пинга Wi-Fi/ROS): заполняем буфер нулевыми
        // командами, как будто первые currentActionLatency шагов эпизода команды от нейросети
        // ещё физически не дошли до робота.
        currentActionLatency = Random.Range(drActionLatencyMinSteps, drActionLatencyMaxSteps + 1);
        actionBuffer.Clear();
        for (int i = 0; i < currentActionLatency; i++)
        {
            actionBuffer.Enqueue(new float[] { 0f, 0f });
        }

        // Буфер задержки ВХОДЯЩИХ сенсорных данных — шаги здесь считаются точно так же, как в
        // drActionLatency*Steps (см. комментарий у поля): один шаг = один физический тик, буфер
        // наполняется в FixedUpdate() каждый тик (см. SampleCurrentSensors()). Заполняем нейтральным
        // "данных ещё нет" снимком (US=1/"чисто", остальное по умолчанию false/0), а не живым
        // чтением сенсоров: на этом этапе OnEpisodeBegin() робот/арена ещё не телепортированы на
        // новую стартовую точку (это происходит позже), так что живое чтение сейчас дало бы
        // сенсорику со старой позиции прошлого эпизода.
        currentObservationLatencyTicks = Random.Range(drObservationLatencyMinSteps, drObservationLatencyMaxSteps + 1);
        observationBuffer.Clear();
        SensorSnapshot neutralSnapshot = new SensorSnapshot { usNormalized = 1f, normalizedDistance = 1f };
        for (int i = 0; i < currentObservationLatencyTicks; i++)
        {
            observationBuffer.Enqueue(neutralSnapshot);
        }
        delayedSensors = neutralSnapshot;

        // Частота обновления УЗ/ИК/клешни — сэмплируется один раз за эпизод (см. комментарий у
        // поля). nextSensorRefreshTime уже сброшен в OnEpisodeBegin() — первый же тик после этого
        // возьмёт свежее (уже пост-телепортационное) показание.
        currentSensorUpdatePeriodSeconds = 1f / Random.Range(drSensorUpdateRateHzMin, drSensorUpdateRateHzMax);
    }

    public override void CollectObservations(VectorSensor sensor)
    {
        // 1. УЗ-ДАЛЬНОМЕР С ШУМОМ (Domain Randomization). Подмешиваем случайную погрешность
        // +-drUsNoiseAmplitude к нормализованной дистанции — реальный HC-SR04 "дрожит" на
        // несколько сантиметров из-за отражения звука от неровных стен.
        float usNoise = domainRandomizationEnabled ? Random.Range(-drUsNoiseAmplitude, drUsNoiseAmplitude) : 0f;
        float obsUS = Mathf.Clamp01(delayedSensors.usNormalized + usNoise); // 1. УЗ-дальномер (с шумом)

        // 13. СКОРОСТЬ СБЛИЖЕНИЯ С ПРЕПЯТСТВИЕМ (ΔUS). EMA-сглаживание перед дифференцированием —
        // сырая 1-шаговая разница УЗ утроила бы шум от dr_us_noise_amplitude. Знак: положительное
        // значение = дистанция сокращается (опасность), отрицательное = удаляемся.
        previousSmoothedUsDistance = smoothedUsDistance;
        smoothedUsDistance = Mathf.Lerp(smoothedUsDistance, obsUS, UsSmoothingAlpha);
        float obsUsClosingRate = Mathf.Clamp(previousSmoothedUsDistance - smoothedUsDistance, -1f, 1f); // 13. Скорость сближения с препятствием

        float obsLeftIR = delayedSensors.leftIr ? 1f : 0f;                // 2. Левый ИК
        float obsRightIR = delayedSensors.rightIr ? 1f : 0f;              // 3. Правый ИК
        float obsGripperIR = delayedSensors.gripperIr ? 1f : 0f;          // 4. ИК клешни

        // 2. ПАЧЕЧНЫЕ ПОТЕРИ YOLO (Burst Dropout, Domain Randomization). При быстрых поворотах
        // камера смазывает изображение и YOLO теряет мяч на несколько шагов подряд — если счётчик
        // уже активен, просто отсчитываем его; иначе, при резком развороте, с шансом
        // drDropoutChance запускаем новую слепую зону на drDropoutMinSteps..drDropoutMaxSteps шагов.
        if (burstDropoutRemaining > 0)
        {
            burstDropoutRemaining--;
        }
        else if (domainRandomizationEnabled && Mathf.Abs(trackController.AngularSpeedDeg) > drDropoutAngularSpeedThreshold)
        {
            if (Random.value < drDropoutChance)
            {
                burstDropoutRemaining = Random.Range(drDropoutMinSteps, drDropoutMaxSteps + 1);
            }
        }

        bool ballVisible = delayedSensors.ballVisible && burstDropoutRemaining == 0;

        float obsCamAngle = ballVisible ? noisyCamAngle : 0f;       // 5. Угол на мяч по камере (с шумом)
        float obsCamDistance = ballVisible ? noisyCamDistance : 1f; // 6. Расстояние до мяча по камере (с шумом)
        float obsLastKnownAngle = lastKnownHorizontalAngle;               // 7. Последнее известное направление
        float obsBallVisible = ballVisible ? 1f : 0f;                     // 8. Флаг видимости мяча
        float obsHasBall = gripper.IsHoldingBall ? 1f : 0f;               // 9. Статус захвата мяча

        // 10-11. Последняя применённая команда газа/руля (proprioceptive) — робот всегда знает,
        // что сам скомандовал, в отличие от абсолютной позиции/heading/скорости, которые
        // физически нечем измерить (нет GPS/IMU/энкодеров на реальном роботе). Команды серву среди
        // действий больше нет вообще — камера зафиксирована, см. OnEpisodeBegin()/OnActionReceived().
        float obsLastGas = previousGas;                                   // 10. Последняя команда газа
        float obsLastSteer = previousSteer;                               // 11. Последняя команда руля

        float obsTimeSinceLastSeen = timeSinceLastSeen;                   // 12. Время с последней детекции

        // 14. НАКОПЛЕННЫЙ УГОЛ ПОИСКА — сколько градусов робот повернул с момента, когда в
        // последний раз реально видел мяч (см. Update(), обнуляется по сырой yoloCamera.BallVisible,
        // копится по trackController.AngularSpeedDeg — это proprioceptive, а не ground-truth heading).
        // Помогает не крутиться по кругу в одном секторе при поиске.
        float obsSearchHeading = searchHeadingAccum / 180f; // 14. Поисковый угол, -1..1

        sensor.AddObservation(obsUS);
        sensor.AddObservation(obsLeftIR);
        sensor.AddObservation(obsRightIR);
        sensor.AddObservation(obsGripperIR);
        sensor.AddObservation(obsCamAngle);
        sensor.AddObservation(obsCamDistance);
        sensor.AddObservation(obsLastKnownAngle);
        sensor.AddObservation(obsBallVisible);
        sensor.AddObservation(obsHasBall);
        sensor.AddObservation(obsLastGas);
        sensor.AddObservation(obsLastSteer);
        sensor.AddObservation(obsTimeSinceLastSeen);
        sensor.AddObservation(obsUsClosingRate);
        sensor.AddObservation(obsSearchHeading);

        logUS = obsUS;
        logIrL = obsLeftIR >= 0.5f;
        logIrR = obsRightIR >= 0.5f;
        logGripIR = obsGripperIR >= 0.5f;
        logBallAngle = obsCamAngle;
        logBallDist = obsCamDistance;
        logLastKnownAngle = obsLastKnownAngle;
        logBallSeen = obsBallVisible >= 0.5f;
        logCamYaw = 0f; // телеметрия угла камеры — камера зафиксирована и никогда не поворачивается, всегда 0 (см. OnEpisodeBegin())
        logHasBall = obsHasBall >= 0.5f;
        logLastGas = obsLastGas;
        logLastSteer = obsLastSteer;
        logTimeSinceLastSeen = obsTimeSinceLastSeen;
        logUsClosingRate = obsUsClosingRate;
        logSearchHeading = obsSearchHeading;

        if (debugLogging)
        {
            Debug.Log(
                "[RobotBrain][Obs] US=" + obsUS.ToString("F2") +
                " L_IR=" + obsLeftIR +
                " R_IR=" + obsRightIR +
                " Grip_IR=" + obsGripperIR +
                " CamAngle=" + obsCamAngle.ToString("F2") +
                " CamDist=" + obsCamDistance.ToString("F2") +
                " LastAngle=" + obsLastKnownAngle.ToString("F2") +
                " Visible=" + obsBallVisible +
                " HasBall=" + obsHasBall +
                " LastGas=" + obsLastGas.ToString("F2") +
                " LastSteer=" + obsLastSteer.ToString("F2") +
                " TimeSinceSeen=" + obsTimeSinceLastSeen.ToString("F2") +
                " ClosingRate=" + obsUsClosingRate.ToString("F2") +
                " SearchHeading=" + obsSearchHeading.ToString("F2") +
                " CamYaw(telemetry)=" + logCamYaw.ToString("F2"));
        }
    }

    public override void OnActionReceived(ActionBuffers actions)
    {
        float rawGas = Mathf.Clamp(actions.ContinuousActions[0], -1f, 1f);
        float rawSteer = Mathf.Clamp(actions.ContinuousActions[1], -1f, 1f);

        float gas, steer;

        // ОЧЕРЕДЬ ЗАДЕРЖКИ КОМАНД (Latency Queue, Domain Randomization). Команда скорости идёт по
        // Wi-Fi/ROS до робота с пингом ~40..150мс — пропускаем свежее действие через FIFO-буфер и
        // физически применяем то, что было принято currentActionLatency шагов назад, чтобы агент
        // научился подруливать плавно, а не вилять зигзагами из-за опоздания.
        if (currentActionLatency > 0)
        {
            actionBuffer.Enqueue(new float[] { rawGas, rawSteer });
            float[] delayed = actionBuffer.Dequeue();
            gas = delayed[0];
            steer = delayed[1];
        }
        else
        {
            gas = rawGas;
            steer = rawSteer;
        }

        trackController.SetInputs(gas, steer);

        // Захват мяча больше не решение политики — GripperController сам закрывает клешню по ИК
        // в клешне (см. GripperController.FixedUpdate), в точности как независимый ROS-узел
        // unity_gripper_ir_team2.py делает на реальном роботе. Камера серво тоже больше не
        // управляется политикой — зафиксирована (см. OnEpisodeBegin()).

        CalculateRewards(gas, steer);

        previousGas = gas;
        previousSteer = steer;

        if (diagLogger != null)
        {
            diagLogger.LogStep(
                StepCount,
                logUS, logIrL, logIrR, logGripIR,
                logBallAngle, logBallDist, logLastKnownAngle, logBallSeen,
                logCamYaw, logHasBall,
                logLastGas, logLastSteer, logTimeSinceLastSeen, logUsClosingRate, logSearchHeading,
                gas, steer,
                GetDistanceToBall(), grabHoldTicks,
                transform.position.x - episodeStartPosition.x, transform.position.z - episodeStartPosition.z,
                transform.eulerAngles.y / 360f, rb.linearVelocity.magnitude);
        }
    }

    public override void Heuristic(in ActionBuffers actionsOut)
    {
        var continuousActions = actionsOut.ContinuousActions;

        float gas = 0f;
        float steer = 0f;

        if (Keyboard.current != null)
        {
            if (Keyboard.current.wKey.isPressed) gas += 1f;
            if (Keyboard.current.sKey.isPressed) gas -= 1f;
            if (Keyboard.current.dKey.isPressed) steer += 1f;
            if (Keyboard.current.aKey.isPressed) steer -= 1f;
        }

        continuousActions[0] = gas;
        continuousActions[1] = steer;
    }

    private void CalculateRewards(float gas, float steer)
    {
        // 0. Небольшой штраф за каждый шаг — побуждает не тянуть время и действовать быстрее.
        AddReward(stepPenalty);
        episodeStepPenaltySum += stepPenalty;

        // 1. Награда за сближение с мячом (сильнее вблизи, слабее вдали)
        float currentDistance = GetDistanceToBall();
        float distanceDelta = previousDistanceToBall - currentDistance;
        float proximityWeight = currentDistance < nearThreshold ? distanceRewardNearWeight : distanceRewardFarWeight;
        float distanceReward = distanceDelta * proximityWeight;
        AddReward(distanceReward);
        episodeDistanceRewardSum += distanceReward;
        previousDistanceToBall = currentDistance;

        // 2. Штраф за газ ВПЕРЁД на подъезде к мячу — растёт по мере приближения (0 на границе
        // nearThreshold, максимум вплотную). Без него distanceReward выгоднее всего максимизировать
        // на полном газу, из-за чего робот таранит мяч корпусом вместо аккуратного позиционирования
        // клешни рядом с ним. Только положительный gas (Max(0, gas)), а не Abs — корректирующий
        // задний ход после перелёта не должен штрафоваться так же, как таран.
        float nearBallSpeedPenalty = 0f;
        if (currentDistance < nearThreshold)
        {
            float approachFactor = 1f - Mathf.Clamp01(currentDistance / nearThreshold);
            nearBallSpeedPenalty = -Mathf.Max(0f, gas) * approachFactor * nearBallSpeedPenaltyWeight;
            AddReward(nearBallSpeedPenalty);
            episodeNearBallSpeedPenaltySum += nearBallSpeedPenalty;
        }

        // 3. Штраф за "спугнутый" мяч — если клешня его не держит, а он при этом быстро движется,
        // значит робот только что толкнул его корпусом, а не покоится/катится сам по себе.
        float ballDisturbancePenalty = 0f;
        if (!gripper.IsHoldingBall && ballRigidbody != null)
        {
            float ballSpeed = ballRigidbody.linearVelocity.magnitude;
            if (ballSpeed > ballDisturbanceSpeedThreshold)
            {
                ballDisturbancePenalty = -(ballSpeed - ballDisturbanceSpeedThreshold) * ballDisturbancePenaltyWeight;
                AddReward(ballDisturbancePenalty);
                episodeBallDisturbancePenaltySum += ballDisturbancePenalty;
            }
        }

        // 4. Штраф за резкость управления
        float actionRate = Mathf.Abs(gas - previousGas) + Mathf.Abs(steer - previousSteer);
        float actionPenalty = -actionRate * actionRatePenaltyWeight;
        AddReward(actionPenalty);
        episodeActionPenaltySum += actionPenalty;

        // 5. Бонус за центрирование на мяче в кадре. Намеренно ground-truth (yoloCamera.BallVisible/
        // HorizontalAngle напрямую, а не logBallSeen/logBallAngle из (задержанного/dropout-нутого)
        // наблюдения): Domain Randomization имитирует задержку/шум только на входе в сеть и на
        // выходе из неё (actuator latency), а reward оценивает реальный результат в истинном
        // состоянии мира. Если бы reward тоже "отставал" вслед за восприятием, у политики пропал бы
        // стимул учиться действовать с упреждением из-за собственной задержки восприятия — а это и
        // есть весь смысл этой DR-фичи.
        float facingReward = 0f;
        if (yoloCamera.BallVisible)
        {
            float facing = 1f - Mathf.Abs(yoloCamera.HorizontalAngle);
            facingReward = facing * facingRewardWeight;
            AddReward(facingReward);
            episodeFacingRewardSum += facingReward;
        }

        // 5b. Бонус за центрирование КОРПУСА (не камеры) на мяче — только на подъезде
        // (внутри nearThreshold, тот же порог, что и у nearBallSpeedPenalty выше). Камера
        // вращается на собственном сервоприводе независимо от шасси, так что facingReward выше
        // не гарантирует, что клешня (жёстко закреплённая на корпусе) на самом деле смотрит на
        // мяч к моменту захвата — этот терм явно поощряет разворот корпуса, а не только камеры.
        // Ground-truth (transform.forward/targetBall.position) — по той же причине, что и
        // facingReward/wallPenalty (см. комментарий у facingReward).
        float bodyFacingReward = 0f;
        if (targetBall != null && currentDistance < nearThreshold)
        {
            Vector3 toBall = targetBall.position - transform.position;
            toBall.y = 0f;
            if (toBall.sqrMagnitude > 0.0001f)
            {
                // Сплющиваем forward в горизонталь так же, как toBall — иначе крен/тангаж корпуса
                // (наезд на бортик препятствия, физический джиттер) подмешивается в Vector3.Angle
                // как паразитная ошибка, не имеющая отношения к развороту по курсу (yaw).
                Vector3 flatForward = transform.forward;
                flatForward.y = 0f;
                float bodyAngleError = Vector3.Angle(flatForward.normalized, toBall.normalized) / 180f; // 0..1
                float approachFactor = 1f - Mathf.Clamp01(currentDistance / nearThreshold);
                bodyFacingReward = (1f - bodyAngleError) * approachFactor * bodyFacingRewardWeight;
                AddReward(bodyFacingReward);
                episodeBodyFacingRewardSum += bodyFacingReward;
            }
        }

        // 6. Штраф за критическое сближение со стенами. УЗ-дальномер закреплён на том же
        // сервоприводе, что и камера (см. CenterPoint в Arena.prefab) — но с тех пор как серва
        // зафиксирована и никогда не поворачивается (см. OnEpisodeBegin()), луч УЗ всегда смотрит
        // строго по курсу корпуса, и поправка на угол сервы больше не нужна (раньше — умножение на
        // cos(servoAngle)). ИК-датчики жёстко закреплены на корпусе и такой поправки никогда не
        // требовали. Ground-truth (sensors.* напрямую, а не delayedSensors/log*) по той же причине,
        // что и facingReward выше — см. комментарий там.
        float wallPressure = (sensors.LeftIRObstacle ? 1f : 0f) + (sensors.RightIRObstacle ? 1f : 0f) + (1f - sensors.USNormalized);
        float wallPenalty = -wallPressure * wallProximityPenaltyWeight;
        AddReward(wallPenalty);
        episodeWallPenaltySum += wallPenalty;

        // 7. Небольшой штраф за движение задом — пропорционален газу в минус, лёгкий подруливающий
        // задний ход почти не наказывается, а постоянная езда задом — заметно.
        float reverseAmount = Mathf.Max(0f, -gas);
        float reversePenalty = -reverseAmount * reversePenaltyWeight;
        AddReward(reversePenalty);
        episodeReversePenaltySum += reversePenalty;

        float stepReward = stepPenalty + distanceReward + nearBallSpeedPenalty + ballDisturbancePenalty +
            actionPenalty + facingReward + bodyFacingReward + wallPenalty + reversePenalty;

        if (debugLogging)
        {
            Debug.Log(
                "[RobotBrain][Reward] step_penalty=" + stepPenalty.ToString("F4") +
                " dist=" + distanceReward.ToString("F4") +
                " nearBallSpeed=" + nearBallSpeedPenalty.ToString("F4") +
                " ballDisturbance=" + ballDisturbancePenalty.ToString("F4") +
                " actionPenalty=" + actionPenalty.ToString("F4") +
                " facing=" + facingReward.ToString("F4") +
                " bodyFacing=" + bodyFacingReward.ToString("F4") +
                " wall=" + wallPenalty.ToString("F4") +
                " reverse=" + reversePenalty.ToString("F4") +
                " total=" + stepReward.ToString("F4") +
                " cumulative=" + GetCumulativeReward().ToString("F4"));
        }

        // 8. Терминальные условия. Удержание мяча засчитывается не мгновенно при первом касании
        // клешни (иначе случайное касание/отскок в захвате давал бы терминальный успех) — только
        // после grabHoldRequiredTicks шагов ПОДРЯД непрерывного удержания. Пока порог не достигнут,
        // каждый такой шаг даёт небольшую grabHoldTickReward, поощряя не разжимать клешню раньше
        // времени; как только мяч выпадает, счётчик обнуляется и отсчёт начинается заново.
        if (gripper.IsHoldingBall)
        {
            grabHoldTicks++;

            if (grabHoldTicks >= grabHoldRequiredTicks)
            {
                float speedBonus = grabSpeedBonusWeight * Mathf.Clamp01(1f - episodeElapsedTime / episodeTimeLimit);
                float terminalReward = grabSuccessReward + speedBonus;
                AddReward(terminalReward);
                Academy.Instance.StatsRecorder.Add("Robot/SuccessRate", 1f, StatAggregationMethod.Average);
                RecordRewardBreakdownStats(terminalReward, speedBonus);
                if (debugLogging)
                {
                    Debug.Log("[RobotBrain][Reward] TERMINAL success +" + grabSuccessReward.ToString("F2") +
                        " speedBonus=+" + speedBonus.ToString("F2") +
                        " cumulative=" + GetCumulativeReward().ToString("F4"));
                }
                EndEpisode();
                return;
            }

            AddReward(grabHoldTickReward);
            episodeGrabHoldRewardSum += grabHoldTickReward;
        }
        else
        {
            grabHoldTicks = 0;
        }

        // Предел по времени на эпизод: если за отведённое время робот не успел схватить мяч,
        // эпизод принудительно завершается с небольшим штрафом. Проверяется здесь (а не в
        // Update()), чтобы EndEpisode() вызывался в рамках FixedUpdate-шага ML-Agents Academy —
        // иначе OnEpisodeBegin() мог не отработать как положено, и робот/мяч не переставлялись.
        if (episodeElapsedTime >= episodeTimeLimit)
        {
            AddReward(timeoutPenalty);
            Academy.Instance.StatsRecorder.Add("Robot/SuccessRate", 0f, StatAggregationMethod.Average);
            RecordRewardBreakdownStats(timeoutPenalty);
            if (debugLogging)
            {
                Debug.Log("[RobotBrain][Reward] TERMINAL timeout " + timeoutPenalty.ToString("F2") +
                    " cumulative=" + GetCumulativeReward().ToString("F4"));
            }
            EndEpisode();
            return;
        }

        // Штраф за то, что мяч (не удерживаемый клешнёй) упал/укатился с поля —
        // либо провалился по высоте, либо укатился слишком далеко от точки старта.
        if (targetBall != null)
        {
            bool ballFellOff = targetBall.position.y < arenaFallHeight;
            bool ballTooFar = Vector3.Distance(targetBall.position, ballStartPosition) > maxArenaDistance;
            if (ballFellOff || ballTooFar)
            {
                AddReward(ballLostPenalty);
                Academy.Instance.StatsRecorder.Add("Robot/SuccessRate", 0f, StatAggregationMethod.Average);
                RecordRewardBreakdownStats(ballLostPenalty);
                if (debugLogging)
                {
                    Debug.Log("[RobotBrain][Reward] TERMINAL ball lost " + ballLostPenalty.ToString("F2") +
                        " cumulative=" + GetCumulativeReward().ToString("F4"));
                }
                EndEpisode();
                return;
            }
        }

        bool fellOffArena = transform.position.y < arenaFallHeight;
        bool tooFarFromStart = Vector3.Distance(transform.position, episodeStartPosition) > maxArenaDistance;
        if (fellOffArena || tooFarFromStart)
        {
            AddReward(fallPenalty);
            Academy.Instance.StatsRecorder.Add("Robot/SuccessRate", 0f, StatAggregationMethod.Average);
            RecordRewardBreakdownStats(fallPenalty);
            if (debugLogging)
            {
                Debug.Log("[RobotBrain][Reward] TERMINAL fail " + fallPenalty.ToString("F2") +
                    " cumulative=" + GetCumulativeReward().ToString("F4"));
            }
            EndEpisode();
        }
    }

    /// <summary>
    /// Публикует в TensorBoard (через StatsRecorder, категория "Robot/Reward/*") суммарный вклад
    /// каждой компоненты награды за только что завершившийся эпизод — усредняется трейнером за
    /// окно summary_freq так же, как обычный "Environment/Cumulative Reward". Позволяет увидеть,
    /// какая именно компонента (сближение, штраф за стены, столкновения и т.д.) доминирует в
    /// итоговой средней награде, а не только её суммарное значение.
    /// </summary>
    private void RecordRewardBreakdownStats(float terminalReward, float grabSpeedBonus = 0f)
    {
        var stats = Academy.Instance.StatsRecorder;
        stats.Add("Robot/Reward/StepPenalty", episodeStepPenaltySum, StatAggregationMethod.Average);
        stats.Add("Robot/Reward/Distance", episodeDistanceRewardSum, StatAggregationMethod.Average);
        stats.Add("Robot/Reward/NearBallSpeed", episodeNearBallSpeedPenaltySum, StatAggregationMethod.Average);
        stats.Add("Robot/Reward/BallDisturbance", episodeBallDisturbancePenaltySum, StatAggregationMethod.Average);
        stats.Add("Robot/Reward/ActionPenalty", episodeActionPenaltySum, StatAggregationMethod.Average);
        stats.Add("Robot/Reward/Facing", episodeFacingRewardSum, StatAggregationMethod.Average);
        stats.Add("Robot/Reward/BodyFacing", episodeBodyFacingRewardSum, StatAggregationMethod.Average);
        stats.Add("Robot/Reward/WallProximity", episodeWallPenaltySum, StatAggregationMethod.Average);
        stats.Add("Robot/Reward/Reverse", episodeReversePenaltySum, StatAggregationMethod.Average);
        stats.Add("Robot/Reward/Collision", episodeCollisionPenaltySum, StatAggregationMethod.Average);
        stats.Add("Robot/Reward/GrabHold", episodeGrabHoldRewardSum, StatAggregationMethod.Average);
        stats.Add("Robot/Reward/GrabSpeedBonus", grabSpeedBonus, StatAggregationMethod.Average);
        stats.Add("Robot/Reward/Terminal", terminalReward, StatAggregationMethod.Average);
    }

    private float GetDistanceToBall()
    {
        if (targetBall == null)
        {
            GameObject found = FindOwnBall();
            if (found != null)
            {
                targetBall = found.transform;
            }
        }

        return targetBall != null ? Vector3.Distance(transform.position, targetBall.position) : 0f;
    }

    private static float NormalizeAngle(float eulerY)
    {
        float angle = eulerY % 360f;
        if (angle > 180f)
        {
            angle -= 360f;
        }

        return angle;
    }
}
