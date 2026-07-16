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
    private float fallPenalty = -2.0f;
    private float ballLostPenalty = -3.0f;

    // Episode / Arena Settings
    private float arenaFallHeight = -1f;
    private float maxArenaDistance = 20f;
    private float episodeTimeLimit = 40f;
    private float timeoutPenalty = -1.0f;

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
        fallPenalty = envParams.GetWithDefault("reward_fall_penalty", fallPenalty);
        ballLostPenalty = envParams.GetWithDefault("reward_ball_lost_penalty", ballLostPenalty);

        arenaFallHeight = envParams.GetWithDefault("episode_arena_fall_height", arenaFallHeight);
        maxArenaDistance = envParams.GetWithDefault("episode_max_arena_distance", maxArenaDistance);
        episodeTimeLimit = envParams.GetWithDefault("episode_time_limit", episodeTimeLimit);
        timeoutPenalty = envParams.GetWithDefault("episode_timeout_penalty", timeoutPenalty);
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
    }

    private void Update()
    {
        // Отслеживаем последнее известное направление на мяч и время с момента потери из вида,
        // даже в кадрах между запросами решений у нейросети.
        if (yoloCamera != null && yoloCamera.BallVisible)
        {
            lastKnownHorizontalAngle = yoloCamera.HorizontalAngle;
            timeSinceLastSeen = 0f;
        }
        else
        {
            timeSinceLastSeen += Time.deltaTime;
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
        float obsUS = sensors.USNormalized;                              // 1. УЗ-дальномер
        float obsLeftIR = sensors.LeftIRObstacle ? 1f : 0f;               // 2. Левый ИК
        float obsRightIR = sensors.RightIRObstacle ? 1f : 0f;             // 3. Правый ИК
        float obsGripperIR = sensors.GripperHasBall ? 1f : 0f;            // 4. ИК клешни
        float obsCamAngle = yoloCamera.HorizontalAngle;                   // 5. Угол на мяч по камере
        float obsCamDistance = yoloCamera.NormalizedDistance;             // 6. Расстояние до мяча по камере
        float obsLastKnownAngle = lastKnownHorizontalAngle;               // 7. Последнее известное направление
        float obsBallVisible = yoloCamera.BallVisible ? 1f : 0f;          // 8. Флаг видимости мяча
        float obsServoAngle = servoAngle / servoMaxAngle;                 // 9. Поворот сервопривода камеры
        float obsHasBall = gripper.IsHoldingBall ? 1f : 0f;               // 10. Статус захвата мяча

        Vector3 offset = transform.position - episodeStartPosition;
        float obsOffsetX = offset.x;                                     // 11. Смещение по X от старта
        float obsOffsetZ = offset.z;                                     // 12. Смещение по Z от старта

        float obsHeading = NormalizeAngle(transform.eulerAngles.y) / 180f; // 13. Heading
        float obsSpeed = rb.linearVelocity.magnitude;                     // 14. Скорость движения
        float obsTimeSinceLastSeen = timeSinceLastSeen;                   // 15. Время с последней детекции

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
        sensor.AddObservation(obsOffsetX);
        sensor.AddObservation(obsOffsetZ);
        sensor.AddObservation(obsHeading);
        sensor.AddObservation(obsSpeed);
        sensor.AddObservation(obsTimeSinceLastSeen);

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
                " OffsetX=" + obsOffsetX.ToString("F2") +
                " OffsetZ=" + obsOffsetZ.ToString("F2") +
                " Heading=" + obsHeading.ToString("F2") +
                " Speed=" + obsSpeed.ToString("F2") +
                " TimeSinceSeen=" + obsTimeSinceLastSeen.ToString("F2"));
        }
    }

    public override void OnActionReceived(ActionBuffers actions)
    {
        float gas = Mathf.Clamp(actions.ContinuousActions[0], -1f, 1f);
        float steer = Mathf.Clamp(actions.ContinuousActions[1], -1f, 1f);
        float servoInput = Mathf.Clamp(actions.ContinuousActions[2], -1f, 1f);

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

        // 4. Штраф за критическое сближение со стенами
        float wallPressure = (sensors.LeftIRObstacle ? 1f : 0f) + (sensors.RightIRObstacle ? 1f : 0f) + (1f - sensors.USNormalized);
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

        // 6. Терминальные условия
        if (gripper.IsHoldingBall)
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
