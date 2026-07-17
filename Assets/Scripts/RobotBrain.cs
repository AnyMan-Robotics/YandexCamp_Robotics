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

    private Rigidbody rb;

    // Числовые параметры ниже читаются через Academy.EnvironmentParameters (пробрасываются из
    // environment_parameters в training_config.yaml для mlagents-learn) в LoadEnvironmentParameters().
    // Значения по умолчанию используются, если конкретный ключ не передан (например, при ручном
    // тестировании в Editor без запущенного mlagents-learn).

    // Camera Servo Settings
    private float servoRotationSpeed = 90f; // градусов в секунду
    private float servoMaxAngle = 60f;      // ограничение поворота от центра

    // Reward Shaping. Терминальный успех (grabSuccessReward) должен чётко доминировать над
    // накопленным за эпизод shaping-сигналом (distance/facing/wall/action/reverse) — иначе
    // "аккуратное блуждание" может конкурировать по итоговой награде с реальным захватом.
    private float nearThreshold = 1f;
    private float distanceRewardNearWeight = 6f;
    private float distanceRewardFarWeight = 3f;
    private float stepPenalty = -0.01f;
    private float actionRatePenaltyWeight = 0.02f;
    private float facingRewardWeight = 0.03f;
    private float wallProximityPenaltyWeight = 0.02f;
    private float reversePenaltyWeight = 0.1f;          // штраф за движение задом, пропорционально газу в минус
    private float obstacleCollisionEnterPenalty = -0.3f; // разовый штраф в момент касания стены/препятствия
    private float obstacleCollisionStayPenalty = -0.002f; // штраф за каждый физический тик, пока касание продолжается
    private float grabSuccessReward = 40.0f;
    private float grabHoldTickReward = 0.05f;   // небольшая награда за каждый шаг непрерывного удержания мяча
    private int grabHoldRequiredTicks = 25;     // сколько шагов подряд нужно удержать мяч, чтобы засчитать успех
    private float fallPenalty = -2.0f;
    private float ballLostPenalty = -3.0f;

    // Episode / Arena Settings
    private float arenaFallHeight = -1f;
    private float maxArenaDistance = 20f;
    private float episodeTimeLimit = 40f;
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
    private float drDriveSmoothingMin = 5f;
    private float drDriveSmoothingMax = 30f;
    private float drMotorAsymmetry = 0.1f;
    private float drIrThresholdAsymmetry = 0.15f;
    private float drBallMassScaleMin = 0.5f;
    private float drBallMassScaleMax = 2.0f;
    private float drBallScaleMin = 0.8f;
    private float drBallScaleMax = 1.2f;
    private float drUsNoiseAmplitude = 0.05f;
    private float drDropoutAngularSpeedThreshold = 30f; // град/с
    private float drDropoutChance = 0.15f;
    private int drDropoutMinSteps = 5;
    private int drDropoutMaxSteps = 15;
    private int drActionLatencyMinSteps = 8;
    private int drActionLatencyMaxSteps = 13;

    // Оставшееся число шагов симулированной потери мяча из вида YOLO (Burst Dropout).
    private int burstDropoutRemaining;

    // FIFO-буфер задержки команд (имитация пинга Wi-Fi/ROS) — см. ApplyDomainRandomization()/
    // OnActionReceived(). Каждый элемент — [gas, steer, servoInput].
    private readonly Queue<float[]> actionBuffer = new Queue<float[]>();
    private int currentActionLatency;

    // Базовые масса/масштаб мяча, снятые один раз в Initialize() — рандомизация в OnEpisodeBegin
    // масштабирует относительно них, а не относительно результата предыдущего эпизода.
    private float ballBaseMass = 1f;
    private Vector3 ballBaseScale = Vector3.one;

    [Header("Debug")]
    [SerializeField] private bool debugLogging = true;

    private Vector3 episodeStartPosition;
    private Quaternion episodeStartRotation;
    private float previousDistanceToBall;
    private float previousGas;
    private float previousSteer;
    private float servoAngle;
    private float lastKnownHorizontalAngle;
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
    private float episodeWallPenaltySum;
    private float episodeReversePenaltySum;
    private float episodeCollisionPenaltySum;
    private float episodeGrabHoldRewardSum;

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

    private void FixedUpdate()
    {
        // Штраф за продолжающееся касание — один раз за физический тик независимо от того,
        // сколько коллайдеров робота сейчас касаются препятствия (см. obstacleContactCount выше).
        if (obstacleContactCount > 0)
        {
            AddReward(obstacleCollisionStayPenalty);
            episodeCollisionPenaltySum += obstacleCollisionStayPenalty;
        }
    }

    private void LoadEnvironmentParameters()
    {
        var envParams = Academy.Instance.EnvironmentParameters;

        servoRotationSpeed = envParams.GetWithDefault("servo_rotation_speed", servoRotationSpeed);
        servoMaxAngle = envParams.GetWithDefault("servo_max_angle", servoMaxAngle);

        nearThreshold = envParams.GetWithDefault("reward_near_threshold", nearThreshold);
        distanceRewardNearWeight = envParams.GetWithDefault("reward_distance_near_weight", distanceRewardNearWeight);
        distanceRewardFarWeight = envParams.GetWithDefault("reward_distance_far_weight", distanceRewardFarWeight);
        stepPenalty = envParams.GetWithDefault("reward_step_penalty", stepPenalty);
        actionRatePenaltyWeight = envParams.GetWithDefault("reward_action_rate_penalty_weight", actionRatePenaltyWeight);
        facingRewardWeight = envParams.GetWithDefault("reward_facing_weight", facingRewardWeight);
        wallProximityPenaltyWeight = envParams.GetWithDefault("reward_wall_proximity_penalty_weight", wallProximityPenaltyWeight);
        reversePenaltyWeight = envParams.GetWithDefault("reward_reverse_penalty_weight", reversePenaltyWeight);
        obstacleCollisionEnterPenalty = envParams.GetWithDefault("reward_obstacle_collision_enter_penalty", obstacleCollisionEnterPenalty);
        obstacleCollisionStayPenalty = envParams.GetWithDefault("reward_obstacle_collision_stay_penalty", obstacleCollisionStayPenalty);
        grabSuccessReward = envParams.GetWithDefault("reward_grab_success", grabSuccessReward);
        grabHoldTickReward = envParams.GetWithDefault("reward_grab_hold_tick", grabHoldTickReward);
        grabHoldRequiredTicks = Mathf.RoundToInt(envParams.GetWithDefault("grab_hold_required_ticks", grabHoldRequiredTicks));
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
        drDriveSmoothingMin = envParams.GetWithDefault("dr_drive_smoothing_min", drDriveSmoothingMin);
        drDriveSmoothingMax = envParams.GetWithDefault("dr_drive_smoothing_max", drDriveSmoothingMax);
        drMotorAsymmetry = envParams.GetWithDefault("dr_motor_asymmetry", drMotorAsymmetry);
        drIrThresholdAsymmetry = envParams.GetWithDefault("dr_ir_threshold_asymmetry", drIrThresholdAsymmetry);
        drBallMassScaleMin = envParams.GetWithDefault("dr_ball_mass_scale_min", drBallMassScaleMin);
        drBallMassScaleMax = envParams.GetWithDefault("dr_ball_mass_scale_max", drBallMassScaleMax);
        drBallScaleMin = envParams.GetWithDefault("dr_ball_scale_min", drBallScaleMin);
        drBallScaleMax = envParams.GetWithDefault("dr_ball_scale_max", drBallScaleMax);
        drUsNoiseAmplitude = envParams.GetWithDefault("dr_us_noise_amplitude", drUsNoiseAmplitude);
        drDropoutAngularSpeedThreshold = envParams.GetWithDefault("dr_dropout_angular_speed_threshold", drDropoutAngularSpeedThreshold);
        drDropoutChance = envParams.GetWithDefault("dr_dropout_chance", drDropoutChance);
        drDropoutMinSteps = Mathf.RoundToInt(envParams.GetWithDefault("dr_dropout_min_steps", drDropoutMinSteps));
        drDropoutMaxSteps = Mathf.RoundToInt(envParams.GetWithDefault("dr_dropout_max_steps", drDropoutMaxSteps));
        drActionLatencyMinSteps = Mathf.RoundToInt(envParams.GetWithDefault("dr_action_latency_min_steps", drActionLatencyMinSteps));
        drActionLatencyMaxSteps = Mathf.RoundToInt(envParams.GetWithDefault("dr_action_latency_max_steps", drActionLatencyMaxSteps));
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
        // Сначала безусловно отпускаем мяч из клешни (если эпизод закончился с захваченным
        // мячом) — иначе GripperController.FixedUpdate продолжит "тащить" его в HoldPoint
        // поверх любой позиции, которую мы ниже назначим.
        gripper.SetGripCommand(0);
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

        servoAngle = 0f;
        if (cameraServo != null)
        {
            cameraServo.localRotation = cameraServoBaseRotation;
        }

        previousGas = 0f;
        previousSteer = 0f;
        lastKnownHorizontalAngle = 0f;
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
        episodeWallPenaltySum = 0f;
        episodeReversePenaltySum = 0f;
        episodeCollisionPenaltySum = 0f;
        episodeGrabHoldRewardSum = 0f;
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

        if (!domainRandomizationEnabled)
        {
            currentActionLatency = 0;
            actionBuffer.Clear();
            return;
        }

        // Масса робота и параметры моторов — имитируют разброс АКБ/крепления/состояния
        // редукторов между экземплярами реального робота.
        rb.mass = Random.Range(drRobotMassMin, drRobotMassMax);
        trackController.MoveSpeed = Random.Range(drMoveSpeedMin, drMoveSpeedMax);
        trackController.TurnSpeed = Random.Range(drTurnSpeedMin, drTurnSpeedMax);
        trackController.Smoothing = Random.Range(drDriveSmoothingMin, drDriveSmoothingMax);

        // Асимметрия моторов: при одном и том же ШИМ левый и правый борт реального робота крутятся
        // с чуть разной скоростью (разброс редукторов/трения/износа щёток) — из-за этого робот
        // уводит в сторону даже на "прямой" команде газа без поворота. Каждый борт сэмплируется
        // независимо, чтобы политика не привыкала к фиксированному знаку/величине увода.
        trackController.LeftMotorScale = 1f + Random.Range(-drMotorAsymmetry, drMotorAsymmetry);
        trackController.RightMotorScale = 1f + Random.Range(-drMotorAsymmetry, drMotorAsymmetry);

        // Масса и масштаб мяча — относительно базовых значений, снятых один раз в Initialize().
        if (ballRigidbody != null)
        {
            ballRigidbody.mass = ballBaseMass * Random.Range(drBallMassScaleMin, drBallMassScaleMax);
        }

        if (targetBall != null)
        {
            targetBall.localScale = ballBaseScale * Random.Range(drBallScaleMin, drBallScaleMax);
        }

        // Очередь задержек команд движения (имитация пинга Wi-Fi/ROS): заполняем буфер нулевыми
        // командами, как будто первые currentActionLatency шагов эпизода команды от нейросети
        // ещё физически не дошли до робота.
        currentActionLatency = Random.Range(drActionLatencyMinSteps, drActionLatencyMaxSteps + 1);
        actionBuffer.Clear();
        for (int i = 0; i < currentActionLatency; i++)
        {
            actionBuffer.Enqueue(new float[] { 0f, 0f, 0f });
        }
    }

    private void Update()
    {
        // Отслеживаем последнее известное направление на мяч и время с момента потери из вида,
        // даже в кадрах между запросами решений у нейросети.
        if (yoloCamera != null && yoloCamera.BallVisible)
        {
            lastKnownHorizontalAngle = yoloCamera.HorizontalAngle;
            timeSinceLastSeen = 0f;
            searchHeadingAccum = 0f;
        }
        else
        {
            timeSinceLastSeen += Time.deltaTime;
            searchHeadingAccum = NormalizeAngle(searchHeadingAccum + trackController.AngularSpeedDeg * Time.deltaTime);
        }

        // Копим время эпизода здесь для точности (Update вызывается каждый кадр), но сам сброс
        // по таймауту делаем в CalculateRewards() — она вызывается из OnActionReceived(), то
        // есть в рамках FixedUpdate-шага, которым управляет ML-Agents Academy. Если дёргать
        // EndEpisode() прямо из Update() (вне академического шага), OnEpisodeBegin() может не
        // отработать как положено — эпизод формально завершается, но робот/мяч не переставляются.
        episodeElapsedTime += Time.deltaTime;
    }

    public override void CollectObservations(VectorSensor sensor)
    {
        // 1. УЗ-ДАЛЬНОМЕР С ШУМОМ (Domain Randomization). Подмешиваем случайную погрешность
        // +-drUsNoiseAmplitude к нормализованной дистанции — реальный HC-SR04 "дрожит" на
        // несколько сантиметров из-за отражения звука от неровных стен.
        float usNoise = domainRandomizationEnabled ? Random.Range(-drUsNoiseAmplitude, drUsNoiseAmplitude) : 0f;
        float obsUS = Mathf.Clamp01(sensors.USNormalized + usNoise);      // 1. УЗ-дальномер (с шумом)

        // 14. СКОРОСТЬ СБЛИЖЕНИЯ С ПРЕПЯТСТВИЕМ (ΔUS). EMA-сглаживание перед дифференцированием —
        // сырая 1-шаговая разница УЗ утроила бы шум от dr_us_noise_amplitude. Знак: положительное
        // значение = дистанция сокращается (опасность), отрицательное = удаляемся.
        previousSmoothedUsDistance = smoothedUsDistance;
        smoothedUsDistance = Mathf.Lerp(smoothedUsDistance, obsUS, UsSmoothingAlpha);
        float obsUsClosingRate = Mathf.Clamp(previousSmoothedUsDistance - smoothedUsDistance, -1f, 1f); // 14. Скорость сближения с препятствием

        float obsLeftIR = sensors.LeftIRObstacle ? 1f : 0f;               // 2. Левый ИК
        float obsRightIR = sensors.RightIRObstacle ? 1f : 0f;             // 3. Правый ИК
        float obsGripperIR = sensors.GripperHasBall ? 1f : 0f;            // 4. ИК клешни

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

        bool ballVisible = yoloCamera.BallVisible && burstDropoutRemaining == 0;

        float obsCamAngle = ballVisible ? yoloCamera.HorizontalAngle : 0f;       // 5. Угол на мяч по камере
        float obsCamDistance = ballVisible ? yoloCamera.NormalizedDistance : 1f; // 6. Расстояние до мяча по камере
        float obsLastKnownAngle = lastKnownHorizontalAngle;               // 7. Последнее известное направление
        float obsBallVisible = ballVisible ? 1f : 0f;                     // 8. Флаг видимости мяча
        float obsServoAngle = servoAngle / servoMaxAngle;                 // 9. Поворот сервопривода камеры
        float obsHasBall = gripper.IsHoldingBall ? 1f : 0f;               // 10. Статус захвата мяча

        // 11-12. Последняя применённая команда газа/руля (proprioceptive) — робот всегда знает,
        // что сам скомандовал, в отличие от абсолютной позиции/heading/скорости, которые
        // физически нечем измерить (нет GPS/IMU/энкодеров на реальном роботе).
        float obsLastGas = previousGas;                                   // 11. Последняя команда газа
        float obsLastSteer = previousSteer;                               // 12. Последняя команда руля

        float obsTimeSinceLastSeen = timeSinceLastSeen;                   // 13. Время с последней детекции

        // 15. НАКОПЛЕННЫЙ УГОЛ ПОИСКА — сколько градусов робот повернул с момента, когда в
        // последний раз реально видел мяч (см. Update(), обнуляется по сырой yoloCamera.BallVisible,
        // копится по trackController.AngularSpeedDeg — это proprioceptive, а не ground-truth heading).
        // Помогает не крутиться по кругу в одном секторе при поиске.
        float obsSearchHeading = searchHeadingAccum / 180f; // 15. Поисковый угол, -1..1

        sensor.AddObservation(obsUS);
        sensor.AddObservation(obsLeftIR);
        sensor.AddObservation(obsRightIR);
        sensor.AddObservation(obsGripperIR);
        sensor.AddObservation(obsCamAngle);
        sensor.AddObservation(obsCamDistance);
        sensor.AddObservation(obsLastKnownAngle);
        sensor.AddObservation(obsBallVisible);
        sensor.AddObservation(obsServoAngle);
        sensor.AddObservation(obsHasBall);
        sensor.AddObservation(obsLastGas);
        sensor.AddObservation(obsLastSteer);
        sensor.AddObservation(obsTimeSinceLastSeen);
        sensor.AddObservation(obsUsClosingRate);
        sensor.AddObservation(obsSearchHeading);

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
                " ServoAngle=" + obsServoAngle.ToString("F2") +
                " HasBall=" + obsHasBall +
                " LastGas=" + obsLastGas.ToString("F2") +
                " LastSteer=" + obsLastSteer.ToString("F2") +
                " TimeSinceSeen=" + obsTimeSinceLastSeen.ToString("F2") +
                " ClosingRate=" + obsUsClosingRate.ToString("F2") +
                " SearchHeading=" + obsSearchHeading.ToString("F2"));
        }
    }

    public override void OnActionReceived(ActionBuffers actions)
    {
        float rawGas = Mathf.Clamp(actions.ContinuousActions[0], -1f, 1f);
        float rawSteer = Mathf.Clamp(actions.ContinuousActions[1], -1f, 1f);
        float rawServoInput = Mathf.Clamp(actions.ContinuousActions[2], -1f, 1f);

        float gas, steer, servoInput;

        // ОЧЕРЕДЬ ЗАДЕРЖКИ КОМАНД (Latency Queue, Domain Randomization). Команда скорости идёт по
        // Wi-Fi/ROS до робота с пингом ~40..150мс — пропускаем свежее действие через FIFO-буфер и
        // физически применяем то, что было принято currentActionLatency шагов назад, чтобы агент
        // научился подруливать плавно, а не вилять зигзагами из-за опоздания.
        if (currentActionLatency > 0)
        {
            actionBuffer.Enqueue(new float[] { rawGas, rawSteer, rawServoInput });
            float[] delayed = actionBuffer.Dequeue();
            gas = delayed[0];
            steer = delayed[1];
            servoInput = delayed[2];
        }
        else
        {
            gas = rawGas;
            steer = rawSteer;
            servoInput = rawServoInput;
        }

        trackController.SetInputs(gas, steer);
        RotateCameraServo(servoInput);

        int gripCommand = actions.DiscreteActions[0]; // 0 стоять, 1 закрыть, 2 открыть
        gripper.SetGripCommand(gripCommand);

        CalculateRewards(gas, steer);

        previousGas = gas;
        previousSteer = steer;
    }

    public override void Heuristic(in ActionBuffers actionsOut)
    {
        var continuousActions = actionsOut.ContinuousActions;
        var discreteActions = actionsOut.DiscreteActions;

        float gas = 0f;
        float steer = 0f;
        float servo = 0f;
        int grip = 0;

        if (Keyboard.current != null)
        {
            if (Keyboard.current.wKey.isPressed) gas += 1f;
            if (Keyboard.current.sKey.isPressed) gas -= 1f;
            if (Keyboard.current.dKey.isPressed) steer += 1f;
            if (Keyboard.current.aKey.isPressed) steer -= 1f;
            if (Keyboard.current.eKey.isPressed) servo += 1f;
            if (Keyboard.current.qKey.isPressed) servo -= 1f;

            if (Keyboard.current.spaceKey.isPressed) grip = 1;
            else if (Keyboard.current.leftShiftKey.isPressed) grip = 2;
        }

        continuousActions[0] = gas;
        continuousActions[1] = steer;
        continuousActions[2] = servo;
        discreteActions[0] = grip;
    }

    private void RotateCameraServo(float input)
    {
        if (cameraServo == null)
        {
            return;
        }

        servoAngle = Mathf.Clamp(servoAngle + input * servoRotationSpeed * Time.fixedDeltaTime, -servoMaxAngle, servoMaxAngle);
        // Поворот применяется ОТНОСИТЕЛЬНО исходной ориентации (cameraServoBaseRotation),
        // а не заменяет её — иначе камера "прыгает" в identity-поворот кривой родительской кости.
        cameraServo.localRotation = cameraServoBaseRotation * Quaternion.Euler(0f, servoAngle, 0f);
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

        // 2. Штраф за резкость управления
        float actionRate = Mathf.Abs(gas - previousGas) + Mathf.Abs(steer - previousSteer);
        float actionPenalty = -actionRate * actionRatePenaltyWeight;
        AddReward(actionPenalty);
        episodeActionPenaltySum += actionPenalty;

        // 3. Бонус за центрирование на мяче в кадре
        float facingReward = 0f;
        if (yoloCamera.BallVisible)
        {
            float facing = 1f - Mathf.Abs(yoloCamera.HorizontalAngle);
            facingReward = facing * facingRewardWeight;
            AddReward(facingReward);
            episodeFacingRewardSum += facingReward;
        }

        // 4. Штраф за критическое сближение со стенами. УЗ-дальномер физически закреплён на
        // сервоприводе камеры (см. CenterPoint в Arena.prefab) и поворачивается вместе с ней,
        // догоняя мяч, — то есть его луч не всегда смотрит по курсу движения корпуса. Взвешиваем
        // вклад УЗ-показания косинусом текущего угла сервопривода: чем сильнее камера отвёрнута
        // от курса, тем меньше её "стена" относится к тому, что реально впереди по ходу робота.
        // ИК-датчики жёстко закреплены на корпусе и такой поправки не требуют.
        float usForwardAlignment = Mathf.Max(0f, Mathf.Cos(servoAngle * Mathf.Deg2Rad));
        float wallPressure = (sensors.LeftIRObstacle ? 1f : 0f) + (sensors.RightIRObstacle ? 1f : 0f) + (1f - sensors.USNormalized) * usForwardAlignment;
        float wallPenalty = -wallPressure * wallProximityPenaltyWeight;
        AddReward(wallPenalty);
        episodeWallPenaltySum += wallPenalty;

        // 5. Небольшой штраф за движение задом — пропорционален газу в минус, лёгкий подруливающий
        // задний ход почти не наказывается, а постоянная езда задом — заметно.
        float reverseAmount = Mathf.Max(0f, -gas);
        float reversePenalty = -reverseAmount * reversePenaltyWeight;
        AddReward(reversePenalty);
        episodeReversePenaltySum += reversePenalty;

        float stepReward = stepPenalty + distanceReward + actionPenalty + facingReward + wallPenalty + reversePenalty;

        if (debugLogging)
        {
            Debug.Log(
                "[RobotBrain][Reward] step_penalty=" + stepPenalty.ToString("F4") +
                " dist=" + distanceReward.ToString("F4") +
                " actionPenalty=" + actionPenalty.ToString("F4") +
                " facing=" + facingReward.ToString("F4") +
                " wall=" + wallPenalty.ToString("F4") +
                " reverse=" + reversePenalty.ToString("F4") +
                " total=" + stepReward.ToString("F4") +
                " cumulative=" + GetCumulativeReward().ToString("F4"));
        }

        // 6. Терминальные условия. Удержание мяча засчитывается не мгновенно при первом касании
        // клешни (иначе случайное касание/отскок в захвате давал бы терминальный успех) — только
        // после grabHoldRequiredTicks шагов ПОДРЯД непрерывного удержания. Пока порог не достигнут,
        // каждый такой шаг даёт небольшую grabHoldTickReward, поощряя не разжимать клешню раньше
        // времени; как только мяч выпадает, счётчик обнуляется и отсчёт начинается заново.
        if (gripper.IsHoldingBall)
        {
            grabHoldTicks++;

            if (grabHoldTicks >= grabHoldRequiredTicks)
            {
                AddReward(grabSuccessReward);
                Academy.Instance.StatsRecorder.Add("Robot/SuccessRate", 1f, StatAggregationMethod.Average);
                RecordRewardBreakdownStats(grabSuccessReward);
                if (debugLogging)
                {
                    Debug.Log("[RobotBrain][Reward] TERMINAL success +" + grabSuccessReward.ToString("F2") +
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
    private void RecordRewardBreakdownStats(float terminalReward)
    {
        var stats = Academy.Instance.StatsRecorder;
        stats.Add("Robot/Reward/StepPenalty", episodeStepPenaltySum, StatAggregationMethod.Average);
        stats.Add("Robot/Reward/Distance", episodeDistanceRewardSum, StatAggregationMethod.Average);
        stats.Add("Robot/Reward/ActionPenalty", episodeActionPenaltySum, StatAggregationMethod.Average);
        stats.Add("Robot/Reward/Facing", episodeFacingRewardSum, StatAggregationMethod.Average);
        stats.Add("Robot/Reward/WallProximity", episodeWallPenaltySum, StatAggregationMethod.Average);
        stats.Add("Robot/Reward/Reverse", episodeReversePenaltySum, StatAggregationMethod.Average);
        stats.Add("Robot/Reward/Collision", episodeCollisionPenaltySum, StatAggregationMethod.Average);
        stats.Add("Robot/Reward/GrabHold", episodeGrabHoldRewardSum, StatAggregationMethod.Average);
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
