using UnityEngine;

[DisallowMultipleComponent]
public sealed class ExternalRobotInterface : MonoBehaviour, IRobotRuntime
{
    [Min(0.05f)] [SerializeField] private float maximumSensorAgeSeconds = 0.35f;
    [Min(0.05f)] [SerializeField] private float maximumTargetLockAgeSeconds = 0.5f;

    public YoloDetection LatestDetection { get; private set; }
    public RangeSensorPacket LatestRanges { get; private set; }
    public float LastKnownTargetDirection { get; private set; }
    public float NormalizedTimeSinceTargetSeen { get; private set; } = 1f;
    public bool TargetContactActive => LatestRanges.targetIrInClaw;
    public bool TargetBallIsNearestContact =>
        LatestRanges.targetBallIsNearestClawObject;
    public RobotAction LastAppliedAction { get; private set; } = RobotAction.Zero;
    public event System.Action<RobotAction> SafeActionReady;

    private double lastTargetSeenTimestamp;

    private void Awake()
    {
        double now = Time.realtimeSinceStartupAsDouble;
        LatestDetection = YoloDetection.Missing(now);
        LatestRanges = RangeSensorPacket.Missing(now);
        lastTargetSeenTimestamp = now - maximumTargetLockAgeSeconds;
    }

    private void Update()
    {
        double age = Time.realtimeSinceStartupAsDouble - lastTargetSeenTimestamp;
        NormalizedTimeSinceTargetSeen = Mathf.Clamp01(
            (float)(age / Mathf.Max(0.05f, maximumTargetLockAgeSeconds)));
    }

    public void PushYoloDetection(YoloDetection detection)
    {
        LatestDetection = detection.Clamped();
        if (LatestDetection.visible &&
            string.Equals(LatestDetection.targetClass, "red_ball",
                System.StringComparison.OrdinalIgnoreCase))
        {
            LastKnownTargetDirection = LatestDetection.horizontalOffset;
            lastTargetSeenTimestamp = LatestDetection.publishTimestampSeconds;
            NormalizedTimeSinceTargetSeen = 0f;
        }
    }

    public void PushRanges(RangeSensorPacket ranges) =>
        LatestRanges = ranges.Clamped();

    public RobotObservation BuildObservation(RobotAction previousAction)
    {
        bool visible = LatestDetection.visible &&
            string.Equals(LatestDetection.targetClass, "red_ball",
                System.StringComparison.OrdinalIgnoreCase);
        return new RobotObservation
        {
            obstacleIrLeftClearance = LatestRanges.obstacleIrLeftClearance,
            obstacleIrCenterClearance = LatestRanges.obstacleIrCenterClearance,
            obstacleIrRightClearance = LatestRanges.obstacleIrRightClearance,
            rotatingLongRangeIrClearance =
                LatestRanges.rotatingLongRangeIrClearance,
            targetIrInClaw = LatestRanges.targetIrInClaw ? 1f : 0f,
            ballOffsetX = visible ? LatestDetection.horizontalOffset : 0f,
            ballConfidence = visible ? LatestDetection.confidence : 0f,
            ballVisible = visible ? 1f : 0f,
            lastBallDirection = LastKnownTargetDirection,
            timeSinceBallSeen = NormalizedTimeSinceTargetSeen,
            sensorHeadYaw = 0f,
            previousThrottle = previousAction.throttle,
            previousSteering = previousAction.bodySteering,
            previousHeadCommand = previousAction.sensorHeadYaw
        };
    }

    public void ApplyAction(RobotAction action)
    {
        LastAppliedAction = new RobotAction(
            action.throttle, action.bodySteering, action.sensorHeadYaw);
        SafeActionReady?.Invoke(LastAppliedAction);
    }

    public void Stop()
    {
        LastAppliedAction = RobotAction.Zero;
        SafeActionReady?.Invoke(LastAppliedAction);
    }

    public bool HasRecentTargetLock(float maximumAgeSeconds) =>
        Time.realtimeSinceStartupAsDouble - lastTargetSeenTimestamp <=
        Mathf.Max(0.05f, maximumAgeSeconds);

    public bool RangesAreFresh(float maximumAgeSeconds) =>
        LatestRanges.valid &&
        Time.realtimeSinceStartupAsDouble - LatestRanges.timestampSeconds <=
        Mathf.Max(0.05f, maximumAgeSeconds);

    public void ResetRuntime()
    {
        double now = Time.realtimeSinceStartupAsDouble;
        LatestDetection = YoloDetection.Missing(now);
        LatestRanges = RangeSensorPacket.Missing(now);
        LastKnownTargetDirection = 0f;
        NormalizedTimeSinceTargetSeen = 1f;
        lastTargetSeenTimestamp = now - maximumTargetLockAgeSeconds;
        Stop();
    }

    public bool ReadyForInference =>
        RangesAreFresh(maximumSensorAgeSeconds) &&
        HasRecentTargetLock(maximumTargetLockAgeSeconds);
}
