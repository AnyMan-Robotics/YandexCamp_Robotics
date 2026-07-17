using UnityEngine;

[DisallowMultipleComponent]
public sealed class RobotSafetyLimiter : MonoBehaviour
{
    [Header("Independent safety limits")]
    [Range(0f, 1f)] [SerializeField] private float maximumThrottle = 1f;
    [Range(0f, 1f)] [SerializeField] private float maximumSteering = 1f;
    [Range(0f, 1f)] [SerializeField] private float maximumHeadCommand = 1f;
    [Min(0.1f)] [SerializeField] private float maximumActionRatePerSecond = 4f;
    [Range(0f, 1f)] [SerializeField] private float obstacleStopClearance = 0.12f;
    [Range(0f, 1f)] [SerializeField] private float obstacleSlowClearance = 0.45f;
    [Range(0f, 1f)] [SerializeField] private float nearObjectThrottleLimit = 0.25f;

    public bool EmergencyStop { get; set; }
    public bool InferenceAlive { get; set; } = true;
    public bool ManualOverrideActive { get; set; }
    public RobotAction LastSafeAction { get; private set; } = RobotAction.Zero;
    public string LastStopReason { get; private set; } = "None";

    public RobotAction Filter(
        RobotAction requested,
        RangeSensorPacket ranges,
        bool rangesFresh,
        float deltaTime)
    {
        if (EmergencyStop) return StopWithReason("EmergencyStop");
        if (ManualOverrideActive) return StopWithReason("ManualOverride");
        if (!InferenceAlive) return StopWithReason("InferenceWatchdog");
        if (!rangesFresh) return StopWithReason("StaleObstacleSensors");

        RobotAction safe = new RobotAction(
            requested.throttle * maximumThrottle,
            requested.bodySteering * maximumSteering,
            requested.sensorHeadYaw * maximumHeadCommand);

        float nearestObstacle = Mathf.Min(
            ranges.obstacleIrLeftClearance,
            Mathf.Min(ranges.obstacleIrCenterClearance, ranges.obstacleIrRightClearance));

        if (safe.throttle > 0f && nearestObstacle <= obstacleStopClearance)
        {
            safe.throttle = 0f;
            LastStopReason = "ObstacleStop";
        }
        else if (safe.throttle > 0f && nearestObstacle < obstacleSlowClearance)
        {
            safe.throttle *= Mathf.InverseLerp(
                obstacleStopClearance, obstacleSlowClearance, nearestObstacle);
            LastStopReason = "ObstacleSlowdown";
        }
        else
        {
            LastStopReason = "None";
        }

        if (safe.throttle > nearObjectThrottleLimit &&
            ranges.rotatingLongRangeIrClearance < 0.18f)
        {
            safe.throttle = nearObjectThrottleLimit;
            LastStopReason = "NearObjectSpeedLimit";
        }

        float maxDelta = maximumActionRatePerSecond * Mathf.Max(0.001f, deltaTime);
        safe.throttle = Mathf.MoveTowards(LastSafeAction.throttle, safe.throttle, maxDelta);
        safe.bodySteering = Mathf.MoveTowards(
            LastSafeAction.bodySteering, safe.bodySteering, maxDelta);
        safe.sensorHeadYaw = Mathf.MoveTowards(
            LastSafeAction.sensorHeadYaw, safe.sensorHeadYaw, maxDelta);
        LastSafeAction = safe;
        return safe;
    }

    public void ResetLimiter()
    {
        LastSafeAction = RobotAction.Zero;
        LastStopReason = "None";
        InferenceAlive = true;
    }

    private RobotAction StopWithReason(string reason)
    {
        LastStopReason = reason;
        LastSafeAction = RobotAction.Zero;
        return RobotAction.Zero;
    }

    private void OnValidate()
    {
        maximumThrottle = Mathf.Clamp01(maximumThrottle);
        maximumSteering = Mathf.Clamp01(maximumSteering);
        maximumHeadCommand = Mathf.Clamp01(maximumHeadCommand);
        maximumActionRatePerSecond = Mathf.Max(0.1f, maximumActionRatePerSecond);
        obstacleStopClearance = Mathf.Clamp01(obstacleStopClearance);
        obstacleSlowClearance = Mathf.Clamp(
            obstacleSlowClearance, obstacleStopClearance + 0.01f, 1f);
        nearObjectThrottleLimit = Mathf.Clamp01(nearObjectThrottleLimit);
    }
}
