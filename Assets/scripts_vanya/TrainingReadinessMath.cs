using UnityEngine;

public static class TrainingReadinessMath
{
    public static float NormalizeSignedAngle(float angleDegrees, float limitDegrees)
    {
        if (limitDegrees <= 0f)
        {
            return 0f;
        }

        return Mathf.Clamp(angleDegrees / limitDegrees, -1f, 1f);
    }

    public static float BrakingThrottle(float normalizedClearance)
    {
        return Mathf.Lerp(0.15f, 0.8f, Mathf.Clamp01(normalizedClearance));
    }

    public static float ActionChangeMagnitude(RobotAction previous, RobotAction current)
    {
        return Mathf.Abs(current.throttle - previous.throttle) +
               Mathf.Abs(current.bodySteering - previous.bodySteering) +
               0.5f * Mathf.Abs(current.sensorHeadYaw - previous.sensorHeadYaw);
    }

    public static float ActionChangePenalty(
        RobotAction previous,
        RobotAction current,
        float penaltyPerUnit)
    {
        return -Mathf.Max(0f, penaltyPerUnit) *
               ActionChangeMagnitude(previous, current);
    }

    public static float VelocityChangePenalty(
        float previousMetersPerSecond,
        float currentMetersPerSecond,
        float penaltyPerMeterPerSecond)
    {
        return -Mathf.Max(0f, penaltyPerMeterPerSecond) *
               Mathf.Abs(currentMetersPerSecond - previousMetersPerSecond);
    }

    public static float CollisionPenalty(
        float impactMetersPerSecond,
        float hardCollisionThresholdMetersPerSecond,
        float softPenalty,
        float hardPenalty)
    {
        bool hard = IsHardCollision(
            impactMetersPerSecond,
            hardCollisionThresholdMetersPerSecond);
        return -(hard ? Mathf.Max(0f, hardPenalty) : Mathf.Max(0f, softPenalty));
    }

    public static bool IsHardCollision(
        float impactMetersPerSecond,
        float hardCollisionThresholdMetersPerSecond)
    {
        return impactMetersPerSecond >=
               Mathf.Max(0f, hardCollisionThresholdMetersPerSecond);
    }

    public static bool IsValidTargetContact(
        bool rawContact,
        bool targetIsNearest,
        bool recentTargetLock,
        bool targetInFrontSector)
    {
        return rawContact &&
               targetIsNearest &&
               recentTargetLock &&
               targetInFrontSector;
    }

    public static float UpdateStableTargetContact(
        float currentSeconds,
        bool validContact,
        float deltaTime,
        float requiredSeconds,
        out bool confirmed)
    {
        float updated = validContact
            ? Mathf.Max(0f, currentSeconds) + Mathf.Max(0f, deltaTime)
            : 0f;
        confirmed = validContact &&
                    updated + 0.000001f >= Mathf.Max(0f, requiredSeconds);
        return updated;
    }

    public static void ResetRigidbody(
        Rigidbody body,
        Vector3 position,
        Quaternion rotation)
    {
        if (body == null)
        {
            return;
        }

        body.position = position;
        body.rotation = rotation;
        body.linearVelocity = Vector3.zero;
        body.angularVelocity = Vector3.zero;
    }

    public static float ConsumeMilestone(ref bool alreadyAwarded, float reward)
    {
        if (alreadyAwarded)
        {
            return 0f;
        }

        alreadyAwarded = true;
        return Mathf.Max(0f, reward);
    }
}
