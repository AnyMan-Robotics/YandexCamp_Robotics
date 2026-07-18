using UnityEngine;

[DisallowMultipleComponent]
[RequireComponent(typeof(VirtualSensors))]
[RequireComponent(typeof(TrackController))]
[RequireComponent(typeof(RobotSafetyLimiter))]
public sealed class UnityRobotInterface : MonoBehaviour, IRobotRuntime
{
    [SerializeField] private VirtualSensors sensors;
    [SerializeField] private SimulatedYoloCamera perception;
    [SerializeField] private RotatingSensorHead sensorHead;
    [SerializeField] private TrackController tracks;
    [SerializeField] private RobotSafetyLimiter safetyLimiter;
    [Min(0.05f)] [SerializeField] private float sensorFreshnessSeconds = 0.35f;
    [Min(0.05f)] [SerializeField] private float targetLockMaximumAgeSeconds = 0.5f;

    public YoloDetection LatestDetection =>
        perception != null ? perception.LatestDetection :
        YoloDetection.Missing(Time.realtimeSinceStartupAsDouble);
    public float LastKnownTargetDirection =>
        perception != null ? perception.LastKnownDirection : 0f;
    public float NormalizedTimeSinceTargetSeen =>
        perception != null ? perception.NormalizedTimeSinceLastDetection : 1f;
    public RangeSensorPacket LatestRanges =>
        sensors != null ? sensors.LatestPacket :
        RangeSensorPacket.Missing(Time.realtimeSinceStartupAsDouble);
    public bool TargetContactActive => LatestRanges.targetIrInClaw;
    public bool TargetBallIsNearestContact =>
        LatestRanges.targetBallIsNearestClawObject;
    public RobotAction LastAppliedAction { get; private set; } = RobotAction.Zero;

    private void Awake() => ResolveReferences();

    public RobotObservation BuildObservation(RobotAction previousAction)
    {
        RangeSensorPacket ranges = LatestRanges.Clamped();
        YoloDetection detection = LatestDetection.Clamped();
        bool visible = detection.visible &&
            string.Equals(detection.targetClass, "red_ball",
                System.StringComparison.OrdinalIgnoreCase);

        return new RobotObservation
        {
            obstacleIrLeftClearance = ranges.obstacleIrLeftClearance,
            obstacleIrCenterClearance = ranges.obstacleIrCenterClearance,
            obstacleIrRightClearance = ranges.obstacleIrRightClearance,
            rotatingLongRangeIrClearance = ranges.rotatingLongRangeIrClearance,
            targetIrInClaw = ranges.targetIrInClaw ? 1f : 0f,
            ballOffsetX = visible ? detection.horizontalOffset : 0f,
            ballConfidence = visible ? detection.confidence : 0f,
            ballVisible = visible ? 1f : 0f,
            lastBallDirection = LastKnownTargetDirection,
            timeSinceBallSeen = NormalizedTimeSinceTargetSeen,
            sensorHeadYaw = sensorHead != null ? sensorHead.NormalizedYaw : 0f,
            previousThrottle = previousAction.throttle,
            previousSteering = previousAction.bodySteering,
            previousHeadCommand = previousAction.sensorHeadYaw
        };
    }

    public void ApplyAction(RobotAction action)
    {
        ResolveReferences();
        RobotAction safeAction = safetyLimiter != null
            ? safetyLimiter.Filter(
                action, LatestRanges, RangesAreFresh(sensorFreshnessSeconds),
                Time.fixedDeltaTime)
            : action;
        LastAppliedAction = safeAction;
        tracks?.SetCommand(safeAction.throttle, safeAction.bodySteering);
        sensorHead?.SetYawCommand(safeAction.sensorHeadYaw);
    }

    public void Stop()
    {
        LastAppliedAction = RobotAction.Zero;
        tracks?.Stop();
        sensorHead?.Stop();
    }

    public bool HasRecentTargetLock(float maximumAgeSeconds)
    {
        return perception != null &&
               perception.HasRecentTargetLock(maximumAgeSeconds) &&
               string.Equals(perception.LatestDetection.targetClass, "red_ball",
                   System.StringComparison.OrdinalIgnoreCase);
    }

    public bool HasRecentTargetLock() =>
        HasRecentTargetLock(targetLockMaximumAgeSeconds);

    public bool RangesAreFresh(float maximumAgeSeconds) =>
        sensors != null && sensors.IsFresh(maximumAgeSeconds);

    public void ResetRuntime()
    {
        Stop();
        sensors?.ResetSensors();
        perception?.ResetSensor();
        safetyLimiter?.ResetLimiter();
    }

    private void ResolveReferences()
    {
        sensors ??= GetComponent<VirtualSensors>();
        tracks ??= GetComponent<TrackController>();
        safetyLimiter ??= GetComponent<RobotSafetyLimiter>();
        perception ??= GetComponentInChildren<SimulatedYoloCamera>(true);
        sensorHead ??= GetComponentInChildren<RotatingSensorHead>(true);
    }

    private void OnValidate()
    {
        sensorFreshnessSeconds = Mathf.Max(0.05f, sensorFreshnessSeconds);
        targetLockMaximumAgeSeconds = Mathf.Max(0.05f, targetLockMaximumAgeSeconds);
    }
}
