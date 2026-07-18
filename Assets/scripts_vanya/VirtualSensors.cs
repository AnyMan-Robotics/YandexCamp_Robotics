using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Serialization;

[Serializable]
public sealed class IrChannelSettings
{
    [Min(0.01f)] public float rangeMeters = 0.20f;
    [Range(1, 15)] public int rayCount = 3;
    [Range(0f, 60f)] public float coneAngleDegrees = 20f;
    [Min(1f)] public float updateRateHz = 20f;
    [Min(0f)] public float latencySeconds = 0.05f;
    [Min(0f)] public float normalizedNoiseStdDev = 0.01f;
    [Range(0f, 1f)] public float dropoutProbability = 0.01f;

    public float RangeUnity => SimulationScale.ToUnity(rangeMeters);

    public void Clamp()
    {
        rangeMeters = Mathf.Max(0.01f, rangeMeters);
        rayCount = Mathf.Clamp(rayCount, 1, 15);
        coneAngleDegrees = Mathf.Clamp(coneAngleDegrees, 0f, 60f);
        updateRateHz = Mathf.Max(1f, updateRateHz);
        latencySeconds = Mathf.Max(0f, latencySeconds);
        normalizedNoiseStdDev = Mathf.Max(0f, normalizedNoiseStdDev);
        dropoutProbability = Mathf.Clamp01(dropoutProbability);
    }
}

[DisallowMultipleComponent]
public sealed class VirtualSensors : MonoBehaviour
{
    [Header("Sensor anchors")]
    [FormerlySerializedAs("leftIRPoint")] public Transform obstacleIrLeftPoint;
    [FormerlySerializedAs("centerPoint")] public Transform obstacleIrCenterPoint;
    [FormerlySerializedAs("rightIRPoint")] public Transform obstacleIrRightPoint;
    public Transform rotatingLongRangeIrPoint;
    [FormerlySerializedAs("gripperIRPoint")] public Transform targetIrInClawPoint;

    [Obsolete("Use obstacleIrCenterPoint.")]
    public Transform centerPoint
    {
        get => obstacleIrCenterPoint;
        set => obstacleIrCenterPoint = value;
    }
    [Obsolete("Use obstacleIrLeftPoint.")]
    public Transform leftIRPoint
    {
        get => obstacleIrLeftPoint;
        set => obstacleIrLeftPoint = value;
    }
    [Obsolete("Use obstacleIrRightPoint.")]
    public Transform rightIRPoint
    {
        get => obstacleIrRightPoint;
        set => obstacleIrRightPoint = value;
    }
    [Obsolete("Use targetIrInClawPoint.")]
    public Transform gripperIRPoint
    {
        get => targetIrInClawPoint;
        set => targetIrInClawPoint = value;
    }

    [Header("Short-range obstacle IR")]
    [SerializeField] private IrChannelSettings obstacleIrLeft = new IrChannelSettings();
    [SerializeField] private IrChannelSettings obstacleIrCenter = new IrChannelSettings();
    [SerializeField] private IrChannelSettings obstacleIrRight = new IrChannelSettings();

    [Header("Rotating long-range IR")]
    [SerializeField] private IrChannelSettings rotatingLongRangeIr = new IrChannelSettings
    {
        rangeMeters = 2f,
        rayCount = 7,
        coneAngleDegrees = 30f,
        updateRateHz = 15f,
        latencySeconds = 0.08f,
        normalizedNoiseStdDev = 0.015f,
        dropoutProbability = 0.02f
    };

    [Header("Target IR in lowered claw")]
    [SerializeField] private IrChannelSettings targetIrInClaw = new IrChannelSettings
    {
        rangeMeters = 0.08f,
        rayCount = 3,
        coneAngleDegrees = 12f,
        updateRateHz = 20f,
        latencySeconds = 0.05f,
        normalizedNoiseStdDev = 0f,
        dropoutProbability = 0.01f
    };

    [Header("Filtering")]
    [SerializeField] private LayerMask sensorMask = ~0;
    [SerializeField] private string targetBallTag = "TargetBall";
    [SerializeField] private bool drawDebugRays = true;

    public RangeSensorPacket LatestPacket { get; private set; } = RangeSensorPacket.Missing(0d);
    public float ObstacleIrLeftClearance => LatestPacket.obstacleIrLeftClearance;
    public float ObstacleIrCenterClearance => LatestPacket.obstacleIrCenterClearance;
    public float ObstacleIrRightClearance => LatestPacket.obstacleIrRightClearance;
    public float RotatingLongRangeIrClearance => LatestPacket.rotatingLongRangeIrClearance;
    public int TargetIrInClaw => LatestPacket.targetIrInClaw ? 1 : 0;
    public GameObject DetectedGripperBall { get; private set; }

    [Obsolete("Use RotatingLongRangeIrClearance.")]
    public float UltrasonicNormalized => RotatingLongRangeIrClearance;
    [Obsolete("Use ObstacleIrLeftClearance.")]
    public int LeftIR => ObstacleIrLeftClearance < 0.999f ? 1 : 0;
    [Obsolete("Use ObstacleIrRightClearance.")]
    public int RightIR => ObstacleIrRightClearance < 0.999f ? 1 : 0;
    [Obsolete("Use TargetIrInClaw.")]
    public int GripperIR => TargetIrInClaw;

    public float RawObstacleIrLeftClearance { get; private set; } = 1f;
    public float RawObstacleIrCenterClearance { get; private set; } = 1f;
    public float RawObstacleIrRightClearance { get; private set; } = 1f;
    public float RawRotatingLongRangeIrClearance { get; private set; } = 1f;

    private readonly HashSet<Collider> selfColliders = new HashSet<Collider>();
    private readonly ChannelState leftState = new ChannelState();
    private readonly ChannelState centerState = new ChannelState();
    private readonly ChannelState rightState = new ChannelState();
    private readonly ChannelState longState = new ChannelState();
    private readonly ContactChannelState clawState = new ContactChannelState();

    private sealed class ChannelState
    {
        public float nextSampleTime;
        public float published = 1f;
        public double publishedTimestamp;
        public readonly Queue<TimedFloat> queue = new Queue<TimedFloat>();
    }

    private sealed class ContactChannelState
    {
        public float nextSampleTime;
        public bool publishedActive;
        public bool publishedTarget;
        public GameObject publishedTargetObject;
        public double publishedTimestamp;
        public readonly Queue<TimedContact> queue = new Queue<TimedContact>();
    }

    private readonly struct TimedFloat
    {
        public readonly float publishAt;
        public readonly float value;
        public readonly double capturedAt;

        public TimedFloat(float publishAt, float value, double capturedAt)
        {
            this.publishAt = publishAt;
            this.value = value;
            this.capturedAt = capturedAt;
        }
    }

    private readonly struct TimedContact
    {
        public readonly float publishAt;
        public readonly bool active;
        public readonly bool targetIsNearest;
        public readonly GameObject targetObject;
        public readonly double capturedAt;

        public TimedContact(
            float publishAt,
            bool active,
            bool targetIsNearest,
            GameObject targetObject,
            double capturedAt)
        {
            this.publishAt = publishAt;
            this.active = active;
            this.targetIsNearest = targetIsNearest;
            this.targetObject = targetObject;
            this.capturedAt = capturedAt;
        }
    }

    private void Reset()
    {
        ResolveAnchors();
        ApplyPhysicalDefaults();
    }

    private void Awake()
    {
        ResolveAnchors();
        ApplyPhysicalDefaults();
        CacheSelfColliders();
        ResetSensors();
    }

    private void FixedUpdate()
    {
        SampleSensors();
    }

    public void ResetSensors()
    {
        ResetState(leftState);
        ResetState(centerState);
        ResetState(rightState);
        ResetState(longState);
        clawState.queue.Clear();
        clawState.nextSampleTime = 0f;
        clawState.publishedActive = false;
        clawState.publishedTarget = false;
        clawState.publishedTargetObject = null;
        clawState.publishedTimestamp = Time.realtimeSinceStartupAsDouble;
        DetectedGripperBall = null;
        LatestPacket = RangeSensorPacket.Missing(Time.realtimeSinceStartupAsDouble);
        SampleSensors();
    }

    public void SampleSensors()
    {
        ResolveAnchors();
        double now = Time.realtimeSinceStartupAsDouble;

        RawObstacleIrLeftClearance = SampleChannel(
            obstacleIrLeftPoint, obstacleIrLeft, leftState, RawObstacleIrLeftClearance);
        RawObstacleIrCenterClearance = SampleChannel(
            obstacleIrCenterPoint, obstacleIrCenter, centerState, RawObstacleIrCenterClearance);
        RawObstacleIrRightClearance = SampleChannel(
            obstacleIrRightPoint, obstacleIrRight, rightState, RawObstacleIrRightClearance);
        RawRotatingLongRangeIrClearance = SampleChannel(
            rotatingLongRangeIrPoint, rotatingLongRangeIr, longState, RawRotatingLongRangeIrClearance);
        SampleContactChannel();
        PublishDueValues(leftState);
        PublishDueValues(centerState);
        PublishDueValues(rightState);
        PublishDueValues(longState);
        PublishDueContacts();

        double oldestTimestamp = Math.Min(
            Math.Min(leftState.publishedTimestamp, centerState.publishedTimestamp),
            Math.Min(
                Math.Min(rightState.publishedTimestamp, longState.publishedTimestamp),
                clawState.publishedTimestamp));

        LatestPacket = new RangeSensorPacket
        {
            timestampSeconds = oldestTimestamp > 0d ? oldestTimestamp : now,
            obstacleIrLeftClearance = leftState.published,
            obstacleIrCenterClearance = centerState.published,
            obstacleIrRightClearance = rightState.published,
            rotatingLongRangeIrClearance = longState.published,
            targetIrInClaw = clawState.publishedActive,
            targetBallIsNearestClawObject = clawState.publishedTarget,
            valid = oldestTimestamp > 0d
        }.Clamped();

        DetectedGripperBall = clawState.publishedTarget
            ? clawState.publishedTargetObject
            : null;
    }

    public void ConfigureNoise(
        float shortRangeNoiseStdDev,
        float longRangeNoiseStdDev,
        float dropoutProbability)
    {
        obstacleIrLeft.normalizedNoiseStdDev = Mathf.Max(0f, shortRangeNoiseStdDev);
        obstacleIrCenter.normalizedNoiseStdDev = Mathf.Max(0f, shortRangeNoiseStdDev);
        obstacleIrRight.normalizedNoiseStdDev = Mathf.Max(0f, shortRangeNoiseStdDev);
        rotatingLongRangeIr.normalizedNoiseStdDev = Mathf.Max(0f, longRangeNoiseStdDev);

        float dropout = Mathf.Clamp01(dropoutProbability);
        obstacleIrLeft.dropoutProbability = dropout;
        obstacleIrCenter.dropoutProbability = dropout;
        obstacleIrRight.dropoutProbability = dropout;
        rotatingLongRangeIr.dropoutProbability = dropout;
        targetIrInClaw.dropoutProbability = dropout;
    }

    public void ConfigureAnchors(
        Transform left,
        Transform center,
        Transform right,
        Transform rotatingLongRange,
        Transform claw)
    {
        obstacleIrLeftPoint = left;
        obstacleIrCenterPoint = center;
        obstacleIrRightPoint = right;
        rotatingLongRangeIrPoint = rotatingLongRange;
        targetIrInClawPoint = claw;
        CacheSelfColliders();
    }

    [Obsolete("Use ConfigureNoise.")]
    public void ConfigureObservationNoise(float noiseStdDev, float dropoutProbability)
    {
        ConfigureNoise(noiseStdDev, noiseStdDev, dropoutProbability);
    }

    public bool IsFresh(float maximumAgeSeconds)
    {
        return LatestPacket.valid &&
               Time.realtimeSinceStartupAsDouble - LatestPacket.timestampSeconds <=
               Mathf.Max(0.01f, maximumAgeSeconds);
    }

    private static void ResetState(ChannelState state)
    {
        state.queue.Clear();
        state.nextSampleTime = 0f;
        state.published = 1f;
        state.publishedTimestamp = Time.realtimeSinceStartupAsDouble;
    }

    private float SampleChannel(
        Transform anchor,
        IrChannelSettings settings,
        ChannelState state,
        float rawValue)
    {
        if (Time.time + 0.0001f < state.nextSampleTime)
        {
            return rawValue;
        }

        state.nextSampleTime = Time.time + 1f / settings.updateRateHz;
        double capturedAt = Time.realtimeSinceStartupAsDouble;
        rawValue = SampleClearance(anchor, settings, out bool hitTarget);
        float measured = rawValue;

        if (UnityEngine.Random.value < settings.dropoutProbability)
        {
            measured = 1f;
        }
        else if (settings.normalizedNoiseStdDev > 0f)
        {
            measured = Mathf.Clamp01(
                measured + SampleGaussian() * settings.normalizedNoiseStdDev);
        }

        state.queue.Enqueue(new TimedFloat(
            Time.time + settings.latencySeconds,
            measured,
            capturedAt));

        if (drawDebugRays && anchor != null && hitTarget)
        {
            Debug.DrawRay(anchor.position, anchor.forward * settings.RangeUnity, Color.magenta);
        }

        return rawValue;
    }

    private void SampleContactChannel()
    {
        if (Time.time + 0.0001f < clawState.nextSampleTime)
        {
            return;
        }

        clawState.nextSampleTime = Time.time + 1f / targetIrInClaw.updateRateHz;
        double capturedAt = Time.realtimeSinceStartupAsDouble;
        bool active = SampleNearestHit(
            targetIrInClawPoint,
            targetIrInClaw,
            out RaycastHit hit,
            out _);
        bool targetNearest = active && HasTargetBallTag(hit.collider);
        GameObject targetObject = targetNearest
            ? (hit.rigidbody != null ? hit.rigidbody.gameObject : hit.collider.gameObject)
            : null;

        if (UnityEngine.Random.value < targetIrInClaw.dropoutProbability)
        {
            active = false;
            targetNearest = false;
            targetObject = null;
        }

        clawState.queue.Enqueue(new TimedContact(
            Time.time + targetIrInClaw.latencySeconds,
            active,
            targetNearest,
            targetObject,
            capturedAt));
    }

    private void PublishDueValues(ChannelState state)
    {
        while (state.queue.Count > 0 && state.queue.Peek().publishAt <= Time.time)
        {
            TimedFloat value = state.queue.Dequeue();
            state.published = value.value;
            state.publishedTimestamp = value.capturedAt;
        }
    }

    private void PublishDueContacts()
    {
        while (clawState.queue.Count > 0 && clawState.queue.Peek().publishAt <= Time.time)
        {
            TimedContact value = clawState.queue.Dequeue();
            clawState.publishedActive = value.active;
            clawState.publishedTarget = value.targetIsNearest;
            clawState.publishedTargetObject = value.targetObject;
            clawState.publishedTimestamp = value.capturedAt;
        }
    }

    private float SampleClearance(
        Transform anchor,
        IrChannelSettings settings,
        out bool hitTarget)
    {
        hitTarget = false;
        if (!SampleNearestHit(anchor, settings, out RaycastHit hit, out float range))
        {
            return 1f;
        }

        hitTarget = HasTargetBallTag(hit.collider);
        return Mathf.Clamp01(hit.distance / Mathf.Max(0.001f, range));
    }

    private bool SampleNearestHit(
        Transform anchor,
        IrChannelSettings settings,
        out RaycastHit nearestHit,
        out float range)
    {
        nearestHit = default;
        range = settings.RangeUnity;
        if (anchor == null)
        {
            return false;
        }

        bool found = false;
        float nearestDistance = float.PositiveInfinity;
        int rayCount = Mathf.Max(1, settings.rayCount);

        for (int i = 0; i < rayCount; i++)
        {
            float t = rayCount == 1 ? 0.5f : i / (float)(rayCount - 1);
            float yaw = Mathf.Lerp(
                -settings.coneAngleDegrees * 0.5f,
                settings.coneAngleDegrees * 0.5f,
                t);
            Vector3 direction =
                Quaternion.AngleAxis(yaw, anchor.up) * anchor.forward;
            RaycastHit[] hits = Physics.RaycastAll(
                anchor.position,
                direction,
                range,
                sensorMask,
                QueryTriggerInteraction.Ignore);

            bool rayDetected = false;
            foreach (RaycastHit hit in hits)
            {
                if (IsSelf(hit.collider) || hit.distance >= nearestDistance)
                {
                    continue;
                }

                nearestDistance = hit.distance;
                nearestHit = hit;
                found = true;
                rayDetected = true;
            }

            if (drawDebugRays)
            {
                Debug.DrawRay(
                    anchor.position,
                    direction * range,
                    rayDetected ? Color.red : Color.green);
            }
        }

        return found;
    }

    private bool IsSelf(Collider candidate)
    {
        if (candidate == null)
        {
            return false;
        }

        return selfColliders.Contains(candidate) ||
               candidate.transform == transform ||
               candidate.transform.IsChildOf(transform);
    }

    private bool HasTargetBallTag(Collider candidate)
    {
        if (candidate == null)
        {
            return false;
        }

        Transform candidateTransform = candidate.attachedRigidbody != null
            ? candidate.attachedRigidbody.transform
            : candidate.transform;
        return candidateTransform.CompareTag(targetBallTag) ||
               candidateTransform.root.CompareTag(targetBallTag);
    }

    private void ResolveAnchors()
    {
        obstacleIrLeftPoint ??= transform.Find("ObstacleIrLeftPoint");
        obstacleIrLeftPoint ??= transform.Find("LeftIRPoint");
        obstacleIrCenterPoint ??= transform.Find("ObstacleIrCenterPoint");
        obstacleIrCenterPoint ??= transform.Find("CenterPoint");
        obstacleIrRightPoint ??= transform.Find("ObstacleIrRightPoint");
        obstacleIrRightPoint ??= transform.Find("RightIRPoint");
        targetIrInClawPoint ??= transform.Find("TargetIrInClawPoint");
        targetIrInClawPoint ??= transform.Find("GripperIRPoint");

        if (rotatingLongRangeIrPoint == null)
        {
            RotatingSensorHead head = GetComponentInChildren<RotatingSensorHead>(true);
            rotatingLongRangeIrPoint = head != null ? head.transform : null;
        }
    }

    private void ApplyPhysicalDefaults()
    {
        obstacleIrLeft.rangeMeters = 0.20f;
        obstacleIrCenter.rangeMeters = 0.20f;
        obstacleIrRight.rangeMeters = 0.20f;

        obstacleIrLeft.rayCount = 1;
        obstacleIrLeft.coneAngleDegrees = 0f;
        obstacleIrCenter.rayCount = 1;
        obstacleIrCenter.coneAngleDegrees = 0f;
        obstacleIrRight.rayCount = 1;
        obstacleIrRight.coneAngleDegrees = 0f;
        targetIrInClaw.rayCount = 1;
        targetIrInClaw.coneAngleDegrees = 0f;

        rotatingLongRangeIr.rangeMeters = 2f;
        rotatingLongRangeIr.rayCount = 7;
        rotatingLongRangeIr.coneAngleDegrees = 30f;
        targetIrInClaw.rangeMeters = Mathf.Max(0.05f, targetIrInClaw.rangeMeters);
        ValidateSettings();
    }

    private void CacheSelfColliders()
    {
        selfColliders.Clear();
        foreach (Collider candidate in GetComponentsInChildren<Collider>(true))
        {
            selfColliders.Add(candidate);
        }
    }

    private void ValidateSettings()
    {
        obstacleIrLeft.Clamp();
        obstacleIrCenter.Clamp();
        obstacleIrRight.Clamp();
        rotatingLongRangeIr.Clamp();
        targetIrInClaw.Clamp();
    }

    private void OnValidate()
    {
        ApplyPhysicalDefaults();
    }

    private void OnDrawGizmos()
    {
        if (!drawDebugRays)
        {
            return;
        }

        ResolveAnchors();
        ValidateSettings();
        CacheSelfColliders();

        DrawIrGizmo(obstacleIrLeftPoint, obstacleIrLeft, new Color(0f, 0.85f, 1f));
        DrawIrGizmo(obstacleIrCenterPoint, obstacleIrCenter, Color.yellow);
        DrawIrGizmo(obstacleIrRightPoint, obstacleIrRight, Color.magenta);
        DrawIrGizmo(rotatingLongRangeIrPoint, rotatingLongRangeIr, new Color(0.2f, 0.55f, 1f));
        DrawIrGizmo(targetIrInClawPoint, targetIrInClaw, new Color(0.2f, 1f, 0.25f));
    }

    private void DrawIrGizmo(
        Transform anchor,
        IrChannelSettings settings,
        Color clearColor)
    {
        if (anchor == null)
        {
            return;
        }

        float range = settings.RangeUnity;
        int rayCount = Mathf.Max(1, settings.rayCount);
        Vector3 previousEnd = Vector3.zero;

        Gizmos.color = clearColor;
        Gizmos.DrawWireSphere(anchor.position, SimulationScale.ToUnity(0.008f));

        for (int i = 0; i < rayCount; i++)
        {
            float t = rayCount == 1 ? 0.5f : i / (float)(rayCount - 1);
            float yaw = Mathf.Lerp(
                -settings.coneAngleDegrees * 0.5f,
                settings.coneAngleDegrees * 0.5f,
                t);
            Vector3 direction =
                Quaternion.AngleAxis(yaw, anchor.up) * anchor.forward;
            float drawnDistance = range;
            bool found = false;

            RaycastHit[] hits = Physics.RaycastAll(
                anchor.position,
                direction,
                range,
                sensorMask,
                QueryTriggerInteraction.Ignore);
            foreach (RaycastHit hit in hits)
            {
                if (!IsSelf(hit.collider) && hit.distance < drawnDistance)
                {
                    drawnDistance = hit.distance;
                    found = true;
                }
            }

            Vector3 end = anchor.position + direction * drawnDistance;
            Gizmos.color = found ? Color.red : clearColor;
            Gizmos.DrawLine(anchor.position, end);
            if (found)
            {
                Gizmos.DrawWireSphere(end, SimulationScale.ToUnity(0.012f));
            }

            if (i > 0 && settings.coneAngleDegrees > 0f)
            {
                Gizmos.color = new Color(clearColor.r, clearColor.g, clearColor.b, 0.55f);
                Gizmos.DrawLine(previousEnd, end);
            }

            previousEnd = end;
        }
    }

    private static float SampleGaussian()
    {
        float u1 = Mathf.Max(0.000001f, UnityEngine.Random.value);
        float u2 = UnityEngine.Random.value;
        return Mathf.Sqrt(-2f * Mathf.Log(u1)) *
               Mathf.Cos(2f * Mathf.PI * u2);
    }
}
