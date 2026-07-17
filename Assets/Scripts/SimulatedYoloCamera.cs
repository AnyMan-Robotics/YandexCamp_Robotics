using System.Collections.Generic;
using UnityEngine;

[DisallowMultipleComponent]
[RequireComponent(typeof(Camera))]
public sealed class SimulatedYoloCamera : MonoBehaviour
{
    [Header("Scene references")]
    [SerializeField] private Camera attachedCamera;
    [SerializeField] private Transform targetBall;
    [SerializeField] private Transform robotRoot;
    [SerializeField] private RotatingSensorHead sensorHead;

    [Header("Robot Eyes Gen 1 / YOLO contract")]
    [SerializeField] private int imageWidth = 640;
    [SerializeField] private int imageHeight = 480;
    [Range(1f, 179f)] [SerializeField] private float horizontalFieldOfView = 40f;
    [Min(1f)] [SerializeField] private float frameRateHz = 30f;
    [Min(1f)] [SerializeField] private float inferenceRateHz = 15f;
    [Min(0f)] [SerializeField] private float inferenceLatencySeconds = 0.08f;
    [Min(0.01f)] [SerializeField] private float maxViewDistanceMeters = 4f;
    [Min(0.01f)] [SerializeField] private float maxMemoryTimeSeconds = 5f;
    [SerializeField] private string targetClass = "red_ball";
    [SerializeField] private LayerMask visibilityMask = ~0;
    [SerializeField] private bool drawDebugRay = true;

    [Header("Measured-error placeholders")]
    [Min(0f)] [SerializeField] private float horizontalNoiseStdDev = 0.01f;
    [Min(0f)] [SerializeField] private float verticalNoiseStdDev = 0.01f;
    [Min(0f)] [SerializeField] private float bboxNoiseStdDev = 0.01f;
    [Min(0f)] [SerializeField] private float detectionLossRatePerSecond = 0.05f;
    [SerializeField] private Vector2 detectionLossDurationRange = new Vector2(0.1f, 0.4f);

    public YoloDetection LatestDetection { get; private set; }
    public bool IsVisible => LatestDetection.visible;
    public float HorizontalOffset => LatestDetection.visible
        ? LatestDetection.horizontalOffset
        : 0f;
    public float VerticalOffset => LatestDetection.visible
        ? LatestDetection.verticalOffset
        : 0f;
    public float Confidence => LatestDetection.visible
        ? LatestDetection.confidence
        : 0f;
    public float BboxWidth => LatestDetection.bboxWidth;
    public float BboxHeight => LatestDetection.bboxHeight;
    public float LastKnownDirection { get; private set; }
    public float TimeSinceLastDetection { get; private set; }
    public float NormalizedTimeSinceLastDetection =>
        Mathf.Clamp01(TimeSinceLastDetection / Mathf.Max(0.01f, maxMemoryTimeSeconds));
    public float CurrentYawDegrees => sensorHead != null ? sensorHead.CurrentYawDegrees : 0f;
    public float NormalizedYaw => sensorHead != null ? sensorHead.NormalizedYaw : 0f;
    public float CurrentDistanceMeters { get; private set; }
    public float CurrentDistance => CurrentDistanceMeters;
    public float NormalizedDistance => Mathf.Clamp01(
        CurrentDistanceMeters / Mathf.Max(0.01f, maxViewDistanceMeters));
    public float RawHorizontalOffset { get; private set; }
    public float RawNormalizedDistance => NormalizedDistance;
    public float HorizontalAngleDegrees { get; private set; }
    public float HorizontalNoiseStdDev => horizontalNoiseStdDev;
    public float DistanceNoiseStdDev => bboxNoiseStdDev;
    public float DetectionLossRatePerSecond => detectionLossRatePerSecond;
    public Vector2 DetectionLossDurationRange => detectionLossDurationRange;
    public float DetectionLossTimeRemaining { get; private set; }

    private readonly Queue<QueuedDetection> pendingDetections = new Queue<QueuedDetection>();
    private float nextInferenceTime;
    private float nextFrameTime;

    private readonly struct QueuedDetection
    {
        public readonly float publishAt;
        public readonly YoloDetection detection;

        public QueuedDetection(float publishAt, YoloDetection detection)
        {
            this.publishAt = publishAt;
            this.detection = detection;
        }
    }

    private void Reset()
    {
        ResolveReferences();
        ApplyCameraIntrinsics();
    }

    private void Awake()
    {
        ResolveReferences();
        ApplyCameraIntrinsics();
        ResetSensor();
    }

    private void FixedUpdate()
    {
        float elapsed = Time.fixedDeltaTime;
        DetectionLossTimeRemaining = Mathf.Max(0f, DetectionLossTimeRemaining - elapsed);

        if (Time.time + 0.0001f >= nextFrameTime)
        {
            nextFrameTime = Time.time + 1f / Mathf.Max(1f, frameRateHz);
        }

        if (Time.time + 0.0001f >= nextInferenceTime)
        {
            nextInferenceTime = Time.time + 1f / Mathf.Max(1f, inferenceRateHz);
            CaptureDetection();
        }

        PublishDueDetections();
        if (!LatestDetection.visible)
        {
            TimeSinceLastDetection = Mathf.Min(
                maxMemoryTimeSeconds,
                TimeSinceLastDetection + elapsed);
        }
    }

    public void SetYawCommand(float command)
    {
        sensorHead?.SetYawCommand(command);
    }

    public void SetTarget(Transform newTarget)
    {
        targetBall = newTarget;
        CaptureDetection();
        PublishDueDetections(force: true);
    }

    public void RefreshObservation()
    {
        CaptureDetection();
        PublishDueDetections(force: true);
    }

    public void ResetSensor()
    {
        pendingDetections.Clear();
        nextFrameTime = 0f;
        nextInferenceTime = 0f;
        DetectionLossTimeRemaining = 0f;
        LastKnownDirection = 0f;
        TimeSinceLastDetection = maxMemoryTimeSeconds;
        CurrentDistanceMeters = maxViewDistanceMeters;
        HorizontalAngleDegrees = 0f;
        RawHorizontalOffset = 0f;
        LatestDetection = YoloDetection.Missing(Time.realtimeSinceStartupAsDouble);
        sensorHead?.ResetHead();
        RefreshObservation();
    }

    public void ConfigureDetectionNoise(
        float horizontalStdDev,
        float distanceOrBboxStdDev,
        float lossRatePerSecond,
        Vector2 lossDurationRange)
    {
        horizontalNoiseStdDev = Mathf.Max(0f, horizontalStdDev);
        bboxNoiseStdDev = Mathf.Max(0f, distanceOrBboxStdDev);
        detectionLossRatePerSecond = Mathf.Max(0f, lossRatePerSecond);
        detectionLossDurationRange = new Vector2(
            Mathf.Max(0f, Mathf.Min(lossDurationRange.x, lossDurationRange.y)),
            Mathf.Max(0f, Mathf.Max(lossDurationRange.x, lossDurationRange.y)));
    }

    public bool HasRecentTargetLock(float maximumAgeSeconds)
    {
        return LatestDetection.visible ||
               TimeSinceLastDetection <= Mathf.Max(0.01f, maximumAgeSeconds);
    }

    private void CaptureDetection()
    {
        ResolveReferences();
        double captureTime = Time.realtimeSinceStartupAsDouble;
        YoloDetection detection = YoloDetection.Missing(captureTime);

        if (attachedCamera == null || targetBall == null)
        {
            EnqueueDetection(detection);
            return;
        }

        Vector3 toTarget = targetBall.position - attachedCamera.transform.position;
        float distanceUnity = toTarget.magnitude;
        CurrentDistanceMeters = SimulationScale.ToMeters(distanceUnity);

        if (distanceUnity <= Mathf.Epsilon)
        {
            detection = CreateDetection(captureTime, Vector3.one * 0.5f, 1f, 1f, 1f);
            EnqueueDetection(detection);
            return;
        }

        Vector3 direction = toTarget / distanceUnity;
        Vector3 localDirection = attachedCamera.transform.InverseTransformDirection(direction);
        HorizontalAngleDegrees = Mathf.Atan2(localDirection.x, localDirection.z) * Mathf.Rad2Deg;

        bool inRange = CurrentDistanceMeters <= maxViewDistanceMeters;
        bool inFront = localDirection.z > 0f;
        bool lineOfSight = inRange && inFront && CheckLineOfSight(direction, distanceUnity);
        bool temporaryLoss = IsDetectionTemporarilyLost(1f / Mathf.Max(1f, inferenceRateHz));

        if (drawDebugRay)
        {
            Debug.DrawRay(
                attachedCamera.transform.position,
                direction * Mathf.Min(distanceUnity, SimulationScale.ToUnity(maxViewDistanceMeters)),
                lineOfSight && !temporaryLoss ? Color.green : Color.red);
        }

        if (!lineOfSight || temporaryLoss || !TryProjectBounds(out Rect viewportBounds))
        {
            EnqueueDetection(detection);
            return;
        }

        Vector3 viewportCenter = viewportBounds.center;
        float confidence = Mathf.Clamp01(
            0.98f -
            0.18f * Mathf.Clamp01(CurrentDistanceMeters / maxViewDistanceMeters));
        detection = CreateDetection(
            captureTime,
            viewportCenter,
            viewportBounds.width,
            viewportBounds.height,
            confidence);
        EnqueueDetection(detection);
    }

    private YoloDetection CreateDetection(
        double captureTime,
        Vector3 viewportCenter,
        float width,
        float height,
        float confidence)
    {
        float rawOffsetX = 2f * viewportCenter.x - 1f;
        float rawOffsetY = 2f * viewportCenter.y - 1f;
        RawHorizontalOffset = Mathf.Clamp(rawOffsetX, -1f, 1f);

        return new YoloDetection
        {
            captureTimestampSeconds = captureTime,
            publishTimestampSeconds = captureTime + inferenceLatencySeconds,
            visible = true,
            targetClass = targetClass,
            confidence = Mathf.Clamp01(confidence + SampleGaussian() * 0.01f),
            horizontalOffset = Mathf.Clamp(
                rawOffsetX + SampleGaussian() * horizontalNoiseStdDev,
                -1f,
                1f),
            verticalOffset = Mathf.Clamp(
                rawOffsetY + SampleGaussian() * verticalNoiseStdDev,
                -1f,
                1f),
            bboxWidth = Mathf.Clamp01(width + SampleGaussian() * bboxNoiseStdDev),
            bboxHeight = Mathf.Clamp01(height + SampleGaussian() * bboxNoiseStdDev)
        };
    }

    private void EnqueueDetection(YoloDetection detection)
    {
        pendingDetections.Enqueue(new QueuedDetection(
            Time.time + inferenceLatencySeconds,
            detection));
        while (pendingDetections.Count > 128)
        {
            pendingDetections.Dequeue();
        }
    }

    private void PublishDueDetections(bool force = false)
    {
        while (pendingDetections.Count > 0 &&
               (force || pendingDetections.Peek().publishAt <= Time.time))
        {
            YoloDetection published = pendingDetections.Dequeue().detection;
            LatestDetection = published.Clamped();
            if (LatestDetection.visible)
            {
                LastKnownDirection = LatestDetection.horizontalOffset;
                TimeSinceLastDetection = 0f;
            }
        }
    }

    private bool TryProjectBounds(out Rect viewportBounds)
    {
        viewportBounds = default;
        Bounds worldBounds = new Bounds(targetBall.position, Vector3.zero);
        Renderer[] renderers = targetBall.GetComponentsInChildren<Renderer>(true);
        foreach (Renderer renderer in renderers)
        {
            worldBounds.Encapsulate(renderer.bounds);
        }

        Vector3 min = worldBounds.min;
        Vector3 max = worldBounds.max;
        Vector3[] corners =
        {
            new Vector3(min.x, min.y, min.z), new Vector3(min.x, min.y, max.z),
            new Vector3(min.x, max.y, min.z), new Vector3(min.x, max.y, max.z),
            new Vector3(max.x, min.y, min.z), new Vector3(max.x, min.y, max.z),
            new Vector3(max.x, max.y, min.z), new Vector3(max.x, max.y, max.z)
        };

        float minX = 1f;
        float minY = 1f;
        float maxX = 0f;
        float maxY = 0f;
        bool anyInFront = false;

        foreach (Vector3 corner in corners)
        {
            Vector3 viewport = attachedCamera.WorldToViewportPoint(corner);
            if (viewport.z <= 0f)
            {
                continue;
            }

            anyInFront = true;
            minX = Mathf.Min(minX, viewport.x);
            minY = Mathf.Min(minY, viewport.y);
            maxX = Mathf.Max(maxX, viewport.x);
            maxY = Mathf.Max(maxY, viewport.y);
        }

        if (!anyInFront || maxX < 0f || minX > 1f || maxY < 0f || minY > 1f)
        {
            return false;
        }

        minX = Mathf.Clamp01(minX);
        minY = Mathf.Clamp01(minY);
        maxX = Mathf.Clamp01(maxX);
        maxY = Mathf.Clamp01(maxY);
        viewportBounds = Rect.MinMaxRect(minX, minY, maxX, maxY);
        return viewportBounds.width > 0f && viewportBounds.height > 0f;
    }

    private bool CheckLineOfSight(Vector3 direction, float distanceUnity)
    {
        int mask = visibilityMask.value;
        if (robotRoot != null)
        {
            mask &= ~(1 << robotRoot.gameObject.layer);
        }

        if (!Physics.Raycast(
                attachedCamera.transform.position,
                direction,
                out RaycastHit hit,
                distanceUnity + SimulationScale.ToUnity(0.02f),
                mask,
                QueryTriggerInteraction.Ignore))
        {
            return false;
        }

        Rigidbody hitBody = hit.collider != null ? hit.collider.attachedRigidbody : null;
        Transform hitTransform = hitBody != null
            ? hitBody.transform
            : hit.transform;
        return hitTransform == targetBall ||
               hitTransform.IsChildOf(targetBall) ||
               targetBall.IsChildOf(hitTransform);
    }

    private bool IsDetectionTemporarilyLost(float elapsedTime)
    {
        if (DetectionLossTimeRemaining > 0f)
        {
            return true;
        }

        float probability = 1f - Mathf.Exp(-detectionLossRatePerSecond * elapsedTime);
        if (Random.value >= probability)
        {
            return false;
        }

        DetectionLossTimeRemaining = Random.Range(
            detectionLossDurationRange.x,
            detectionLossDurationRange.y);
        return true;
    }

    private void ResolveReferences()
    {
        attachedCamera ??= GetComponent<Camera>();
        robotRoot ??= transform.root;
        sensorHead ??= GetComponent<RotatingSensorHead>();

        if (targetBall == null)
        {
            GameObject target = GameObject.FindGameObjectWithTag("TargetBall");
            targetBall = target != null ? target.transform : null;
        }
    }

    private void ApplyCameraIntrinsics()
    {
        if (attachedCamera == null)
        {
            return;
        }

        attachedCamera.aspect = imageWidth / (float)Mathf.Max(1, imageHeight);
        float verticalFov = Camera.HorizontalToVerticalFieldOfView(
            horizontalFieldOfView,
            attachedCamera.aspect);
        attachedCamera.fieldOfView = verticalFov;
        attachedCamera.nearClipPlane = Mathf.Min(
            attachedCamera.nearClipPlane,
            SimulationScale.ToUnity(0.01f));
    }

    private void OnValidate()
    {
        imageWidth = Mathf.Max(1, imageWidth);
        imageHeight = Mathf.Max(1, imageHeight);
        horizontalFieldOfView = Mathf.Clamp(horizontalFieldOfView, 1f, 179f);
        frameRateHz = Mathf.Max(1f, frameRateHz);
        inferenceRateHz = Mathf.Clamp(inferenceRateHz, 1f, frameRateHz);
        inferenceLatencySeconds = Mathf.Max(0f, inferenceLatencySeconds);
        maxViewDistanceMeters = Mathf.Max(0.01f, maxViewDistanceMeters);
        maxMemoryTimeSeconds = Mathf.Max(0.01f, maxMemoryTimeSeconds);
        horizontalNoiseStdDev = Mathf.Max(0f, horizontalNoiseStdDev);
        verticalNoiseStdDev = Mathf.Max(0f, verticalNoiseStdDev);
        bboxNoiseStdDev = Mathf.Max(0f, bboxNoiseStdDev);
        detectionLossRatePerSecond = Mathf.Max(0f, detectionLossRatePerSecond);
    }

    private static float SampleGaussian()
    {
        float u1 = Mathf.Max(0.000001f, Random.value);
        float u2 = Random.value;
        return Mathf.Sqrt(-2f * Mathf.Log(u1)) *
               Mathf.Cos(2f * Mathf.PI * u2);
    }
}

