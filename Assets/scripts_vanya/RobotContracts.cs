using System;
using UnityEngine;

public static class SimulationScale
{
    public const float UnitsPerMeter = 4f;

    public const float RobotWidthMeters = 0.15f;
    public const float RobotLengthMeters = 0.265f;
    public const float RobotBodyHeightMeters = 0.15f;
    public const float CameraExtraHeightMeters = 0.08f;
    public const float GripperLengthMeters = 0.20f;
    public const float TargetBallDiameterMeters = 0.05f;
    public const float TrainingRoomWidthMeters = 5f;
    public const float TrainingRoomLengthMeters = 6f;

    public static float ToUnity(float meters) => meters * UnitsPerMeter;
    public static float ToMeters(float unityUnits) => unityUnits / UnitsPerMeter;

    public static Vector3 ToUnity(Vector3 meters) => meters * UnitsPerMeter;
    public static Vector3 ToMeters(Vector3 unityUnits) => unityUnits / UnitsPerMeter;
}

public static class PerceptionPreprocessing
{
    public static float NormalizeHorizontalOffset(
        float bboxCenterPixels,
        float imageWidthPixels)
    {
        if (imageWidthPixels <= 0f)
        {
            return 0f;
        }

        return Mathf.Clamp(
            2f * bboxCenterPixels / imageWidthPixels - 1f,
            -1f,
            1f);
    }

    public static float NormalizeClearance(
        float measuredDistanceMeters,
        float maximumRangeMeters)
    {
        if (maximumRangeMeters <= 0f)
        {
            return 1f;
        }

        return Mathf.Clamp01(measuredDistanceMeters / maximumRangeMeters);
    }
}

public enum ObservationField
{
    ObstacleIrLeftClearance = 0,
    ObstacleIrCenterClearance = 1,
    ObstacleIrRightClearance = 2,
    RotatingLongRangeIrClearance = 3,
    TargetIrInClaw = 4,
    BallOffsetX = 5,
    BallConfidence = 6,
    BallVisible = 7,
    LastBallDirection = 8,
    TimeSinceBallSeen = 9,
    SensorHeadYaw = 10,
    PreviousThrottle = 11,
    PreviousSteering = 12,
    PreviousHeadCommand = 13
}

[Serializable]
public struct RobotAction
{
    public float throttle;
    public float bodySteering;
    public float sensorHeadYaw;

    public RobotAction(float throttle, float bodySteering, float sensorHeadYaw)
    {
        this.throttle = Mathf.Clamp(throttle, -1f, 1f);
        this.bodySteering = Mathf.Clamp(bodySteering, -1f, 1f);
        this.sensorHeadYaw = Mathf.Clamp(sensorHeadYaw, -1f, 1f);
    }

    public static RobotAction Zero => new RobotAction(0f, 0f, 0f);
}

[Serializable]
public struct RangeSensorPacket
{
    public double timestampSeconds;
    public float obstacleIrLeftClearance;
    public float obstacleIrCenterClearance;
    public float obstacleIrRightClearance;
    public float rotatingLongRangeIrClearance;
    public bool targetIrInClaw;
    public bool targetBallIsNearestClawObject;
    public bool valid;

    public static RangeSensorPacket Missing(double timestampSeconds)
    {
        return new RangeSensorPacket
        {
            timestampSeconds = timestampSeconds,
            obstacleIrLeftClearance = 1f,
            obstacleIrCenterClearance = 1f,
            obstacleIrRightClearance = 1f,
            rotatingLongRangeIrClearance = 1f,
            targetIrInClaw = false,
            targetBallIsNearestClawObject = false,
            valid = false
        };
    }

    public RangeSensorPacket Clamped()
    {
        RangeSensorPacket value = this;
        value.obstacleIrLeftClearance = Mathf.Clamp01(obstacleIrLeftClearance);
        value.obstacleIrCenterClearance = Mathf.Clamp01(obstacleIrCenterClearance);
        value.obstacleIrRightClearance = Mathf.Clamp01(obstacleIrRightClearance);
        value.rotatingLongRangeIrClearance = Mathf.Clamp01(rotatingLongRangeIrClearance);
        return value;
    }
}

[Serializable]
public struct YoloDetection
{
    public double captureTimestampSeconds;
    public double publishTimestampSeconds;
    public bool visible;
    public string targetClass;
    public float confidence;
    public float horizontalOffset;
    public float verticalOffset;
    public float bboxWidth;
    public float bboxHeight;

    public static YoloDetection Missing(double timestampSeconds)
    {
        return new YoloDetection
        {
            captureTimestampSeconds = timestampSeconds,
            publishTimestampSeconds = timestampSeconds,
            visible = false,
            targetClass = "red_ball",
            confidence = 0f,
            horizontalOffset = 0f,
            verticalOffset = 0f,
            bboxWidth = 0f,
            bboxHeight = 0f
        };
    }

    public YoloDetection Clamped()
    {
        YoloDetection value = this;
        value.confidence = Mathf.Clamp01(confidence);
        value.horizontalOffset = Mathf.Clamp(horizontalOffset, -1f, 1f);
        value.verticalOffset = Mathf.Clamp(verticalOffset, -1f, 1f);
        value.bboxWidth = Mathf.Clamp01(bboxWidth);
        value.bboxHeight = Mathf.Clamp01(bboxHeight);
        return value;
    }
}

[Serializable]
public struct RobotObservation
{
    public const int Size = 14;
    public const int ContractVersion = 1;

    public float obstacleIrLeftClearance;
    public float obstacleIrCenterClearance;
    public float obstacleIrRightClearance;
    public float rotatingLongRangeIrClearance;
    public float targetIrInClaw;
    public float ballOffsetX;
    public float ballConfidence;
    public float ballVisible;
    public float lastBallDirection;
    public float timeSinceBallSeen;
    public float sensorHeadYaw;
    public float previousThrottle;
    public float previousSteering;
    public float previousHeadCommand;

    public static RobotObservation Missing => new RobotObservation
    {
        obstacleIrLeftClearance = 1f,
        obstacleIrCenterClearance = 1f,
        obstacleIrRightClearance = 1f,
        rotatingLongRangeIrClearance = 1f,
        targetIrInClaw = 0f,
        ballOffsetX = 0f,
        ballConfidence = 0f,
        ballVisible = 0f,
        lastBallDirection = 0f,
        timeSinceBallSeen = 1f,
        sensorHeadYaw = 0f,
        previousThrottle = 0f,
        previousSteering = 0f,
        previousHeadCommand = 0f
    };

    public void WriteTo(float[] destination)
    {
        if (destination == null || destination.Length < Size)
        {
            throw new ArgumentException($"Observation destination must contain at least {Size} values.");
        }

        destination[(int)ObservationField.ObstacleIrLeftClearance] = Mathf.Clamp01(obstacleIrLeftClearance);
        destination[(int)ObservationField.ObstacleIrCenterClearance] = Mathf.Clamp01(obstacleIrCenterClearance);
        destination[(int)ObservationField.ObstacleIrRightClearance] = Mathf.Clamp01(obstacleIrRightClearance);
        destination[(int)ObservationField.RotatingLongRangeIrClearance] = Mathf.Clamp01(rotatingLongRangeIrClearance);
        destination[(int)ObservationField.TargetIrInClaw] = Mathf.Clamp01(targetIrInClaw);
        destination[(int)ObservationField.BallOffsetX] = Mathf.Clamp(ballOffsetX, -1f, 1f);
        destination[(int)ObservationField.BallConfidence] = Mathf.Clamp01(ballConfidence);
        destination[(int)ObservationField.BallVisible] = Mathf.Clamp01(ballVisible);
        destination[(int)ObservationField.LastBallDirection] = Mathf.Clamp(lastBallDirection, -1f, 1f);
        destination[(int)ObservationField.TimeSinceBallSeen] = Mathf.Clamp01(timeSinceBallSeen);
        destination[(int)ObservationField.SensorHeadYaw] = Mathf.Clamp(sensorHeadYaw, -1f, 1f);
        destination[(int)ObservationField.PreviousThrottle] = Mathf.Clamp(previousThrottle, -1f, 1f);
        destination[(int)ObservationField.PreviousSteering] = Mathf.Clamp(previousSteering, -1f, 1f);
        destination[(int)ObservationField.PreviousHeadCommand] = Mathf.Clamp(previousHeadCommand, -1f, 1f);
    }
}

public interface IPerceptionProvider
{
    YoloDetection LatestDetection { get; }
    float LastKnownTargetDirection { get; }
    float NormalizedTimeSinceTargetSeen { get; }
    bool HasRecentTargetLock(float maximumAgeSeconds);
}

public interface IRangeSensorProvider
{
    RangeSensorPacket LatestRanges { get; }
    bool RangesAreFresh(float maximumAgeSeconds);
}

public interface ITargetContactSensorProvider
{
    bool TargetContactActive { get; }
    bool TargetBallIsNearestContact { get; }
}

public interface IOdometryProvider
{
    bool IsAvailable { get; }
}

public interface IRobotActuator
{
    RobotAction LastAppliedAction { get; }
    void ApplyAction(RobotAction action);
    void Stop();
}

public interface IRobotObservationProvider
{
    RobotObservation BuildObservation(RobotAction previousAction);
}

public interface IRobotRuntime :
    IPerceptionProvider,
    IRangeSensorProvider,
    ITargetContactSensorProvider,
    IRobotActuator,
    IRobotObservationProvider
{
    void ResetRuntime();
}
