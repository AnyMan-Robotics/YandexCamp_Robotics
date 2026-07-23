using UnityEngine;

[RequireComponent(typeof(Rigidbody))]
public class TrackController : MonoBehaviour
{
    [Header("Movement Settings")]
    [SerializeField] private float moveSpeed = 0.57f;          // Базовая линейная скорость (м/с)
    [SerializeField] private float turnSpeed = 120f;          // Базовая скорость поворота (град/с)
    [SerializeField] private float turnK = 0.30f;              // Коэффициент влияния разворота на скорость

    [Header("Constraints & Limits")]
    [SerializeField] private float maxLinearCmd = 0.25f;       // Лимит поступательной скорости (м/с)
    [SerializeField] private float motorDeadzone = 10f;        // Порог мертвой зоны (% PWM)
    [SerializeField] private float minMotorPwm = 35f;          // Минимальный порог старта моторов (% PWM)
    [SerializeField] private float maxPwmStep = 15f;           // Лимит изменения PWM за тик (для плавности)

    [Header("Hardware Calibration")]
    [SerializeField] private float speedToPwmCoeff = 200f;     // Коэффициент перевода из м/с в % PWM

    private Rigidbody rb;

    // Входные команды (сохраняются для FixedUpdate)
    private float inputGas = 0f;
    private float inputSteer = 0f;

    // Текущие сглаженные значения PWM моторов (0 - 100%)
    private float currentLeftPwm = 0f;
    private float currentRightPwm = 0f;

    // Асимметрия моторов (Domain Randomization) — независимый коэффициент усиления ШИМ каждого
    // борта (применяется на этапе 3 FixedUpdate(), ДО мёртвой зоны/порога старта/ограничения
    // темпа) — на реальном моторе-драйвере разброс усиления проявляется именно на уровне сигнала
    // ШИМ, а не как чистый постфактум-множитель скорости. 1 = моторы/драйверы откалиброваны
    // одинаково.
    private float leftPwmGain = 1f;
    private float rightPwmGain = 1f;

    // Публичные сеттеры для Domain Randomization (RobotBrain.OnEpisodeBegin, см.
    // Третий день 15.07/P5_Domain_Randomization_Guide.md) — перед каждым эпизодом обучения
    // рандомизируют скорость/поворот/инерцию привода, имитируя разброс характеристик реальных
    // моторов и редукторов между экземплярами робота (левый борт может ехать чуть быстрее правого).
    public float MoveSpeed { get => moveSpeed; set => moveSpeed = value; }
    public float TurnSpeed { get => turnSpeed; set => turnSpeed = value; }
    // maxPwmStep ограничивает темп изменения ШИМ за тик — чем он меньше, тем "инертнее" привод
    // реагирует на команды. Domain Randomization использует его как аналог сглаживания/инерции.
    public float Smoothing { get => maxPwmStep; set => maxPwmStep = value; }
    // Жёсткий лимит поступательной скорости (м/с) — база 0.25 откалибрована под софтверный клэмп
    // MAX_LINEAR=0.25 в gfsx-started/unity_master_team2.py:179 (см. project-real-robot-bridge-state).
    // Domain Randomization варьирует его, т.к. точная величина реального клэмпа может измениться
    // при перекалибровке прошивки — политика не должна привыкать к ровно одному значению.
    public float MaxLinearCmd { get => maxLinearCmd; set => maxLinearCmd = value; }
    // Асимметрия моторов: независимый коэффициент усиления сигнала ШИМ каждого борта. На реальном
    // роботе левый и правый мотор-драйвер никогда не откалиброваны идеально одинаково (разброс
    // характеристик драйвера/щёток/трения) — из-за этого один и тот же командный ШИМ превращается
    // в чуть разный фактический ШИМ на клеммах мотора. Коэффициент применяется В ДОМЕНЕ ШИМ (этап 3
    // FixedUpdate(), до мёртвой зоны/порога старта/ограничения темпа), а не как постфактум-
    // множитель скорости — так асимметрия реалистично взаимодействует с нелинейностями мёртвой
    // зоны/разгона, как и на настоящем моторе. 1 = нет асимметрии (значение по умолчанию).
    public float LeftPwmGain { get => leftPwmGain; set => leftPwmGain = value; }
    public float RightPwmGain { get => rightPwmGain; set => rightPwmGain = value; }

    // Трение гусениц о пол (Domain Randomization). Покрытие арены на реальном роботе заранее не
    // известно и не измеримо (нет энкодеров хода) — этот коэффициент моделирует долю команды ШИМ,
    // которая реально превращается в перемещение, а не теряется на проскальзывание. 1 = полное
    // сцепление без проскальзывания (базовое значение), меньше 1 = скользкий пол (гусеницы буксуют).
    private float trackFriction = 1f;
    public float TrackFriction { get => trackFriction; set => trackFriction = value; }

    // Угловая скорость поворота робота (град/с) после сглаживания ШИМ за текущий физический тик.
    // Используется RobotBrain для симуляции пачечных потерь YOLO (Burst Dropout) при резких
    // разворотах — сырой rb.angularVelocity не подходит, т.к. движение задаётся через
    // MoveRotation, а не через физические силы/торки.
    public float AngularSpeedDeg { get; private set; }

    private void Awake()
    {
        rb = GetComponent<Rigidbody>();
        
        // Настройки физики для стабильного перемещения скриптом
        rb.isKinematic = false;
        rb.useGravity = true;
        rb.mass = 2.5f;
        rb.interpolation = RigidbodyInterpolation.Interpolate;
        rb.collisionDetectionMode = CollisionDetectionMode.Continuous;
        rb.linearDamping = 8f;
        rb.angularDamping = 8f;
        rb.constraints = RigidbodyConstraints.FreezeRotationX | RigidbodyConstraints.FreezeRotationZ;
    }

    /// <summary>
    /// Метод для передачи команд управления (например, из Input или ИИ).
    /// </summary>
    public void SetInputs(float gas, float steer)
    {
        inputGas = Mathf.Clamp(gas, -1f, 1f);
        inputSteer = Mathf.Clamp(steer, -1f, 1f);
    }

    private void FixedUpdate()
    {
        // 1. Рассчитываем целевые физические скорости (м/с и рад/с)
        float linearTargetSpeed = Mathf.Clamp(inputGas * moveSpeed, -maxLinearCmd, maxLinearCmd);
        
        // Переводим угловую скорость из градусов в радианы для физических расчетов
        float angularTargetSpeed = inputSteer * turnSpeed * turnK * Mathf.Deg2Rad;

        // 2. Дифференциальное смешивание: получаем целевые физические скорости бортов (м/с)
        float targetLeftSpeed = linearTargetSpeed + angularTargetSpeed;
        float targetRightSpeed = linearTargetSpeed - angularTargetSpeed;

        // 3. Перевод физической скорости в сырой сигнал ШИМ (PWM). Коэффициент усиления ШИМ
        // (leftPwmGain/rightPwmGain, Domain Randomization) применяется именно здесь, ДО клампа/
        // мёртвой зоны/порога старта/ограничения темпа (см. ProcessMotorPwm() и MoveTowards ниже) —
        // так имитируется реальная асимметрия драйвера мотора на уровне сигнала ШИМ, взаимодействуя
        // с этими нелинейностями так же, как на настоящем железе.
        float targetLeftPwm = targetLeftSpeed * speedToPwmCoeff * leftPwmGain;
        float targetRightPwm = targetRightSpeed * speedToPwmCoeff * rightPwmGain;

        // Ограничиваем аппаратные рамки ШИМ до [-100%, 100%]
        targetLeftPwm = Mathf.Clamp(targetLeftPwm, -100f, 100f);
        targetRightPwm = Mathf.Clamp(targetRightPwm, -100f, 100f);

        // 4. Фильтрация через мертвую зону и стартовый порог моторов
        targetLeftPwm = ProcessMotorPwm(targetLeftPwm);
        targetRightPwm = ProcessMotorPwm(targetRightPwm);

        // 5. Ограничение темпа изменения ШИМ (плавный разгон / защита от рывков)
        currentLeftPwm = Mathf.MoveTowards(currentLeftPwm, targetLeftPwm, maxPwmStep);
        currentRightPwm = Mathf.MoveTowards(currentRightPwm, targetRightPwm, maxPwmStep);

        // 6. ОБРАТНЫЙ ПЕРЕВОД: получаем эффективную скорость из сглаженного ШИМ. Асимметрия
        // моторов уже учтена выше, на этапе 3, в домене ШИМ (см. leftPwmGain/rightPwmGain) —
        // speedToPwmCoeff здесь один и тот же на оба борта, остаётся только трение гусениц о пол
        // (общее для обоих бортов).
        float effLeftSpeed = (currentLeftPwm / speedToPwmCoeff) * trackFriction;
        float effRightSpeed = (currentRightPwm / speedToPwmCoeff) * trackFriction;

        // Пересчитываем результирующую линейную и угловую скорость робота
        float effLinearSpeed = (effLeftSpeed + effRightSpeed) / 2f;
        float effAngularSpeed = (effLeftSpeed - effRightSpeed) / 2f; 
        
        // Переводим угловую скорость обратно в градусы для MoveRotation
        float effAngularDegSpeed = effAngularSpeed * Mathf.Rad2Deg;
        AngularSpeedDeg = effAngularDegSpeed;

        // 7. Перемещение робота через Rigidbody
        MoveRobotPhysics(effLinearSpeed, effAngularDegSpeed);
    }

    /// <summary>
    /// Логика мертвой зоны и стартового порога реальных двигателей.
    /// </summary>
    private float ProcessMotorPwm(float rawPwm)
    {
        float absPwm = Mathf.Abs(rawPwm);

        // Если сигнал ниже мертвой зоны — мотор физически стоит
        if (absPwm < motorDeadzone)
        {
            return 0f;
        }

        // Если выше — масштабируем диапазон от minMotorPwm до 100%
        float sign = Mathf.Sign(rawPwm);
        float scaledPwm = minMotorPwm + ((absPwm - motorDeadzone) / (100f - motorDeadzone)) * (100f - minMotorPwm);

        return scaledPwm * sign;
    }

    /// <summary>
    /// Применение перемещения и поворота к Rigidbody с учетом FixedUpdate дельты.
    /// </summary>
    private void MoveRobotPhysics(float linearSpeed, float angularSpeedDeg)
    {
        // Вычисляем вектор смещения вперед в локальных координатах робота
        Vector3 distanceThisTick = transform.right * linearSpeed * Time.fixedDeltaTime;
        rb.MovePosition(rb.position + distanceThisTick);

        // Вычисляем шаг поворота вокруг вертикальной оси Y
        float angleThisTick = angularSpeedDeg * Time.fixedDeltaTime;
        Quaternion rotationThisTick = Quaternion.Euler(0f, angleThisTick, 0f);
        rb.MoveRotation(rb.rotation * rotationThisTick);
    }

    // Публичные геттеры на случай, если нейросети или UI понадобятся чистые данные ШИМ
    public float GetLeftTrackPwm() => currentLeftPwm;
    public float GetRightTrackPwm() => currentRightPwm;

    /// <summary>
    /// Сбрасывает входные команды и сглаженный ШИМ моторов.
    /// Используется при пересоздании эпизода, чтобы новый эпизод не наследовал
    /// инерцию разгона/торможения от предыдущего.
    /// </summary>
    public void ResetMotors()
    {
        inputGas = 0f;
        inputSteer = 0f;
        currentLeftPwm = 0f;
        currentRightPwm = 0f;
        AngularSpeedDeg = 0f;
    }
}
