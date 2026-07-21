using UnityEngine;

[RequireComponent(typeof(Camera))]
public class SimulatedYoloCamera : MonoBehaviour
{
    [Header("Target")]
    [Tooltip("Мяч, который камера ищет. Если не назначен, будет найден автоматически по тегу.")]
    [SerializeField] private Transform targetBall;
    [SerializeField] private string ballTag = "TargetBall";

    [Header("Camera Simulation Settings")]
    [SerializeField] private float maxViewDistance = 2.0f;
    [SerializeField] private float horizontalFov = 40f;
    [SerializeField] private float verticalFov = 30f;

    private Camera cam;
    private Rigidbody ownRigidbody;
    private ArenaGenerator arenaGenerator;

    // Базовый (заданный в префабе) локальный поворот камеры, снятый один раз в Awake() — Domain
    // Randomization (VerticalTiltOffsetDegrees) применяет смещение относительно него, а не заменяет
    // его целиком (аналогично тому, как RobotBrain.RotateCameraServo() поворачивает сервопривод
    // относительно cameraServoBaseRotation).
    private Quaternion cameraBaseLocalRotation;
    private float verticalTiltOffsetDegrees = 0f;

    public bool BallVisible { get; private set; }
    public float HorizontalAngle { get; private set; }          // -1 (слева) .. 0 (центр) .. +1 (справа)
    public float NormalizedDistance { get; private set; } = 1f; // 0 (вплотную) .. 1 (далеко / не видно)

    // Публичные свойства для Domain Randomization (RobotBrain.ApplyDomainRandomization()) —
    // рандомизируют угол обзора камеры раз в эпизод, имитируя разброс реального объектива/прошивки
    // YOLO между экземплярами робота. horizontalFov — конус видимости для ручной проверки
    // BallVisible (см. DetectBall()); её сеттер синхронно обновляет и fieldOfView настоящего
    // (рендер выключен) Camera-компонента этого же GameObject, т.к. её FOVAxisMode — Horizontal, и
    // именно из её WorldToViewportPoint()/viewport.x считается HorizontalAngle (см. DetectBall()):
    // если бы конус видимости расширился/сузился без синхронного изменения проекции реальной
    // камеры, HorizontalAngle мог бы упираться в границу (-1/+1) раньше или позже, чем мяч реально
    // покидает (теперь рандомизированный) конус видимости. verticalFov трогает только конус
    // видимости — viewport.y нигде не используется (NormalizedDistance считается по сырой
    // дистанции, а не по проекции), поэтому синхронизировать вертикальный FOV настоящей камеры
    // не нужно.
    public float HorizontalFov
    {
        get => horizontalFov;
        set
        {
            horizontalFov = value;
            if (cam != null)
            {
                cam.fieldOfView = value;
            }
        }
    }

    public float VerticalFov { get => verticalFov; set => verticalFov = value; }

    // Вертикальный наклон камеры относительно сервопривода (Domain Randomization) — имитирует
    // разброс механического крепления камеры между экземплярами робота (плата/держатель
    // прикручены не идеально одинаково). Значение — СМЕЩЕНИЕ в градусах относительно baked-in
    // наклона в 10 град (cameraBaseLocalRotation), а не абсолютный угол; 0 = нет смещения (базовый
    // наклон из префаба).
    public float VerticalTiltOffsetDegrees
    {
        get => verticalTiltOffsetDegrees;
        set
        {
            verticalTiltOffsetDegrees = value;
            transform.localRotation = cameraBaseLocalRotation * Quaternion.Euler(value, 0f, 0f);
        }
    }

    private void Awake()
    {
        cam = GetComponent<Camera>();
        // Камера закреплена на теле робота, поэтому её собственные коллайдеры
        // (корпус, бампер, клешня) не должны считаться "стеной" между камерой и мячом.
        ownRigidbody = GetComponentInParent<Rigidbody>();
        arenaGenerator = GetComponentInParent<ArenaGenerator>();

        // Запоминаем исходный наклон камеры, заданный вручную в префабе (10 град по локальному X,
        // см. Arena.prefab) — VerticalTiltOffsetDegrees выше применяет смещение ОТНОСИТЕЛЬНО него.
        cameraBaseLocalRotation = transform.localRotation;
    }

    private void FixedUpdate()
    {
        if (targetBall == null)
        {
            // Ищем мяч только внутри своей арены (если она есть) — при нескольких параллельных
            // аренах глобальный GameObject.FindGameObjectWithTag() мог бы найти чужой мяч.
            GameObject found = arenaGenerator != null
                ? FindTaggedInHierarchy(arenaGenerator.transform, ballTag)
                : GameObject.FindGameObjectWithTag(ballTag);
            if (found != null)
            {
                targetBall = found.transform;
            }
        }

        if (targetBall == null)
        {
            ResetReadings();
            return;
        }

        DetectBall();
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

    private void DetectBall()
    {
        Vector3 toBall = targetBall.position - transform.position;
        float distance = toBall.magnitude;
        
        // 1. Проекция мяча на экран через Viewport (0..1 по X)
        Vector3 viewportPoint = cam.WorldToViewportPoint(targetBall.position);
        bool inFrontOfCamera = viewportPoint.z > 0f;
        float rawHorizontalAngle = (viewportPoint.x - 0.5f) * 2f; // -1 слева .. +1 справа

        // 2. Проверка конуса обзора отдельно по горизонтали (hFOV) и вертикали (vFOV) — раньше
        // проверялась только горизонтальная проекция (Vector3.ProjectOnPlane(toBall, transform.up)),
        // из-за чего вертикальная составляющая направления на мяч отбрасывалась ещё до расчёта
        // угла: мяч, оказавшийся прямо под камерой (например, вплотную к роботу, у самых гусениц),
        // проходил горизонтальную проверку и считался видимым, хотя физически он ниже поля зрения.
        Vector3 flatToBall = Vector3.ProjectOnPlane(toBall, transform.up);
        float horizontalAngleFromForward = Vector3.Angle(transform.forward, flatToBall);

        Vector3 verticalToBall = Vector3.ProjectOnPlane(toBall, transform.right);
        float verticalAngleFromForward = Vector3.Angle(transform.forward, verticalToBall);

        bool inFov = inFrontOfCamera
            && horizontalAngleFromForward <= horizontalFov / 2f
            && verticalAngleFromForward <= verticalFov / 2f;

        // 3. Проверка дальности
        bool inRange = distance <= maxViewDistance;

        // 4. Проверка препятствий между камерой и мячом (свои же коллайдеры робота не считаем стеной)
        bool hitSomething = Physics.Raycast(transform.position, toBall.normalized, out RaycastHit hit, distance);
        bool hitIsSelf = hitSomething && ownRigidbody != null && hit.rigidbody == ownRigidbody;
        bool wallBetween = hitSomething && !hitIsSelf && !hit.collider.CompareTag(ballTag);

        BallVisible = inFov && inRange && !wallBetween;

        if (BallVisible)
        {
            HorizontalAngle = Mathf.Clamp(rawHorizontalAngle, -1f, 1f);
            NormalizedDistance = Mathf.Clamp01(distance / maxViewDistance);
        }
        else
        {
            HorizontalAngle = 0f;
            NormalizedDistance = 1f;
        }

        Debug.DrawRay(transform.position, toBall, BallVisible ? Color.green : Color.red);
    }

    private void ResetReadings()
    {
        BallVisible = false;
        HorizontalAngle = 0f;
        NormalizedDistance = 1f;
    }
}
