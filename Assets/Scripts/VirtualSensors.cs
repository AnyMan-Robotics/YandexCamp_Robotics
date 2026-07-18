using Unity.MLAgents;
using UnityEngine;

/// <summary>
/// Агрегирует показания физических сенсоров робота (реализация каждого — в Scripts/Sensors/).
/// Публичный API и сериализованные поля привязок не менялись, чтобы существующие ссылки в
/// сцене/инспекторе и GetComponent&lt;VirtualSensors&gt;() в других скриптах продолжали работать
/// без изменений. Числовые параметры сенсоров читаются через Academy.EnvironmentParameters
/// (пробрасываются из environment_parameters в training_config.yaml для mlagents-learn), но не
/// в Awake() этого компонента: Awake() строит сенсоры с разумными дефолтами (нужно для
/// изолированного ручного тестирования без RobotBrain), а актуальные значения из
/// training_config.yaml применяются позже, одним местом — RobotBrain.Initialize() вызывает
/// ApplyEnvironmentParameters() при инициализации владеющего сенсорами робота. Порядок первого
/// обращения к Academy.Instance в сцене при этом не важен — это лениво инициализируемый
/// синглтон, безопасный для обращения из любого места (см. комментарий в RobotBrain.Initialize()).
/// </summary>
public class VirtualSensors : MonoBehaviour
{
    [Header("Sensor Anchor Points")]
    [Tooltip("Точка впереди робота для УЗ-датчика")]
    [SerializeField] private Transform centerPoint;
    [Tooltip("Точка слева для ИК-датчика")]
    [SerializeField] private Transform leftIRPoint;
    [Tooltip("Точка справа для ИК-датчика")]
    [SerializeField] private Transform rightIRPoint;
    [Tooltip("Точка внутри клешни для ИК-датчика мяча")]
    [SerializeField] private Transform gripperIRPoint;
    [SerializeField] private string ballTag = "TargetBall"; // Тег мяча, который УЗ должен игнорировать

    // Дефолты — используются, если environment_parameters не передал соответствующий ключ
    // (например, при ручном тестировании в Editor без mlagents-learn).
    private float usMaxDistance = 3.0f;
    private int usRayCount = 5;
    private float usConeAngle = 30f;
    private float irObstacleDistance = 0.15f;
    private float irGripperDistance = 0.08f;
    // Амплитуда +-джиттера порога срабатывания ИК-датчиков (Domain Randomization) — сама амплитуда
    // задаётся раз за эпизод (RobotBrain.ApplyDomainRandomization()), но случайное отклонение от
    // номинала пересэмплируется заново на каждом отдельном считывании внутри InfraredObstacleSensor/
    // GripperInfraredSensor.Sense(), а не один раз при пересборке сенсоров.
    private float irThresholdAsymmetry;

    // Безопасные дефолты на случай обращения к свойствам до Awake (напр. из Awake другого компонента) —
    // сохраняет то же поведение, что раньше давали инициализаторы автосвойств.
    private UltrasonicSensor ultrasonicSensor = new UltrasonicSensor();
    private InfraredObstacleSensor leftIRSensor = new InfraredObstacleSensor();
    private InfraredObstacleSensor rightIRSensor = new InfraredObstacleSensor();
    private GripperInfraredSensor gripperIRSensor = new GripperInfraredSensor();

    private GripperController gripper;

    // Текущие нормализованные и сырые значения датчиков для чтения из других скриптов/ИИ
    public float USNormalized => ultrasonicSensor.Normalized;
    public bool LeftIRObstacle => leftIRSensor.ObstacleDetected;
    public bool RightIRObstacle => rightIRSensor.ObstacleDetected;
    // GripperController отключает коллайдер мяча, пока клешня его держит (чтобы удерживаемый мяч
    // физически не толкался/не дрожал от коллизии с клешнёй) — из-за этого Physics.Raycast внутри
    // gripperIRSensor больше не видит мяч. Комбинируем с IsHoldingBall, чтобы наблюдение оставалось
    // правдоподобным прокси реального ИК-датчика: тот продолжал бы видеть мяч, лежащий в клешне.
    public bool GripperHasBall => gripperIRSensor.HasBall || (gripper != null && gripper.IsHoldingBall);

    private void Awake()
    {
        gripper = GetComponent<GripperController>();

        // Строим сенсоры с дефолтами, БЕЗ обращения к Academy — на случай, если робот
        // используется без RobotBrain/ArenaGenerator (например, изолированный ручной тест).
        RebuildSensors();
    }

    /// <summary>
    /// Подтягивает актуальные значения из Academy.EnvironmentParameters и пересоздаёт сенсоры.
    /// Вызывается RobotBrain.Initialize() — то есть уже после того, как Agent.OnEnable() этого
    /// же робота штатно инициализировал Academy.
    /// </summary>
    public void ApplyEnvironmentParameters()
    {
        var envParams = Academy.Instance.EnvironmentParameters;
        usMaxDistance = envParams.GetWithDefault("sensor_us_max_distance", usMaxDistance);
        usRayCount = Mathf.RoundToInt(envParams.GetWithDefault("sensor_us_ray_count", usRayCount));
        usConeAngle = envParams.GetWithDefault("sensor_us_cone_angle", usConeAngle);
        irObstacleDistance = envParams.GetWithDefault("sensor_ir_obstacle_distance", irObstacleDistance);
        irGripperDistance = envParams.GetWithDefault("sensor_ir_gripper_distance", irGripperDistance);

        RebuildSensors();
    }

    private void RebuildSensors()
    {
        ultrasonicSensor = new UltrasonicSensor(usMaxDistance, usRayCount, usConeAngle, ballTag);
        leftIRSensor = new InfraredObstacleSensor(irObstacleDistance, irThresholdAsymmetry);
        rightIRSensor = new InfraredObstacleSensor(irObstacleDistance, irThresholdAsymmetry);
        gripperIRSensor = new GripperInfraredSensor(irGripperDistance, ballTag, irThresholdAsymmetry);
    }

    /// <summary>
    /// Задаёт амплитуду +-джиттера порога срабатывания ИК-датчиков (Domain Randomization) и
    /// пересобирает сенсоры с новым значением. Сам случайный джиттер каждый раз новый — семплируется
    /// внутри Sense() на каждом считывании (см. InfraredObstacleSensor/GripperInfraredSensor), а не
    /// фиксируется на весь эпизод. Вызывается RobotBrain.ApplyDomainRandomization() раз в эпизод —
    /// не потому что джиттер должен быть фиксирован, а потому что сама амплитуда не меняется чаще.
    /// </summary>
    public void SetIrThresholdAsymmetry(float thresholdAsymmetry)
    {
        irThresholdAsymmetry = thresholdAsymmetry;
        RebuildSensors();
    }

    private void FixedUpdate()
    {
        // Обновляем показания датчиков на каждом физическом шаге — синхронно с шагом принятия
        // решений ML-Agents (Academy привязан к FixedUpdate). Раньше это было в Update(), из-за
        // чего при ускоренном time_scale обучения несколько FixedUpdate подряд использовали одно
        // и то же устаревшее показание сенсора (см. обсуждение с пользователем).
        ultrasonicSensor.Sense(centerPoint);
        leftIRSensor.Sense(leftIRPoint);
        rightIRSensor.Sense(rightIRPoint);
        gripperIRSensor.Sense(gripperIRPoint);
    }
}
