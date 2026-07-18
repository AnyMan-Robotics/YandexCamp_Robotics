using System.Collections.Generic;
using UnityEngine;

[DisallowMultipleComponent]
public sealed class RotatingSensorHead : MonoBehaviour
{
    [Header("Physical calibration")]
    [Range(0f, 180f)] [SerializeField] private float yawLimitDegrees = 180f;
    [Min(1f)] [SerializeField] private float maxYawSpeedDegreesPerSecond = 90f;
    [Min(1f)] [SerializeField] private float yawAccelerationDegreesPerSecondSquared = 360f;
    [Min(0f)] [SerializeField] private float commandLatencySeconds = 0.05f;
    [Min(0f)] [SerializeField] private float backlashDegrees = 1.5f;
    [SerializeField] private float fixedPitchDegrees = 0f;

    public float CurrentYawDegrees { get; private set; }
    public float CurrentYawSpeedDegreesPerSecond { get; private set; }
    public float NormalizedYaw => TrainingReadinessMath.NormalizeSignedAngle(
        CurrentYawDegrees,
        yawLimitDegrees);
    public float LastCommand { get; private set; }
    public double OrientationTimestampSeconds { get; private set; }

    private const int MaxQueuedCommands = 64;
    private readonly Queue<TimedHeadCommand> pendingCommands = new Queue<TimedHeadCommand>();
    private Quaternion baseLocalRotation;
    private float activeCommand;
    private float previousCommandSign;

    private readonly struct TimedHeadCommand
    {
        public readonly float applyAt;
        public readonly float value;

        public TimedHeadCommand(float applyAt, float value)
        {
            this.applyAt = applyAt;
            this.value = value;
        }
    }

    private void Awake()
    {
        baseLocalRotation = transform.localRotation;
        ResetHead();
    }

    private void FixedUpdate()
    {
        ApplyDueCommands();
        StepHead(Time.fixedDeltaTime);
    }

    public void SetYawCommand(float command)
    {
        float clamped = Mathf.Clamp(command, -1f, 1f);
        LastCommand = clamped;

        if (commandLatencySeconds <= 0f)
        {
            activeCommand = clamped;
            return;
        }

        while (pendingCommands.Count >= MaxQueuedCommands)
        {
            pendingCommands.Dequeue();
        }

        pendingCommands.Enqueue(new TimedHeadCommand(
            Time.time + commandLatencySeconds,
            clamped));
    }

    public void Stop()
    {
        pendingCommands.Clear();
        activeCommand = 0f;
        LastCommand = 0f;
    }

    public void ResetHead()
    {
        pendingCommands.Clear();
        activeCommand = 0f;
        LastCommand = 0f;
        previousCommandSign = 0f;
        CurrentYawDegrees = 0f;
        CurrentYawSpeedDegreesPerSecond = 0f;
        transform.localRotation = baseLocalRotation * Quaternion.Euler(fixedPitchDegrees, 0f, 0f);
        OrientationTimestampSeconds = Time.realtimeSinceStartupAsDouble;
    }

    public void ConfigureCalibration(
        float speedDegreesPerSecond,
        float accelerationDegreesPerSecondSquared,
        float latencySeconds,
        float backlash)
    {
        maxYawSpeedDegreesPerSecond = Mathf.Max(1f, speedDegreesPerSecond);
        yawAccelerationDegreesPerSecondSquared = Mathf.Max(1f, accelerationDegreesPerSecondSquared);
        commandLatencySeconds = Mathf.Max(0f, latencySeconds);
        backlashDegrees = Mathf.Max(0f, backlash);
    }

    private void ApplyDueCommands()
    {
        while (pendingCommands.Count > 0 && pendingCommands.Peek().applyAt <= Time.time)
        {
            activeCommand = pendingCommands.Dequeue().value;
        }
    }

    private void StepHead(float deltaTime)
    {
        float desiredSpeed = activeCommand * maxYawSpeedDegreesPerSecond;
        CurrentYawSpeedDegreesPerSecond = Mathf.MoveTowards(
            CurrentYawSpeedDegreesPerSecond,
            desiredSpeed,
            yawAccelerationDegreesPerSecondSquared * deltaTime);

        float commandSign = Mathf.Sign(activeCommand);
        bool reversing = commandSign != 0f &&
                         previousCommandSign != 0f &&
                         !Mathf.Approximately(commandSign, previousCommandSign);
        float backlashOffset = reversing
            ? Mathf.Min(backlashDegrees, Mathf.Abs(CurrentYawSpeedDegreesPerSecond) * deltaTime)
            : 0f;

        float deltaYaw = CurrentYawSpeedDegreesPerSecond * deltaTime;
        deltaYaw -= Mathf.Sign(deltaYaw) * backlashOffset;
        float nextYaw = Mathf.Clamp(
            CurrentYawDegrees + deltaYaw,
            -yawLimitDegrees,
            yawLimitDegrees);

        if ((nextYaw <= -yawLimitDegrees && CurrentYawSpeedDegreesPerSecond < 0f) ||
            (nextYaw >= yawLimitDegrees && CurrentYawSpeedDegreesPerSecond > 0f))
        {
            CurrentYawSpeedDegreesPerSecond = 0f;
        }

        CurrentYawDegrees = nextYaw;
        if (commandSign != 0f)
        {
            previousCommandSign = commandSign;
        }

        transform.localRotation =
            baseLocalRotation *
            Quaternion.Euler(fixedPitchDegrees, CurrentYawDegrees, 0f);
        OrientationTimestampSeconds = Time.realtimeSinceStartupAsDouble;
    }

    private void OnValidate()
    {
        yawLimitDegrees = Mathf.Clamp(yawLimitDegrees, 0f, 180f);
        maxYawSpeedDegreesPerSecond = Mathf.Max(1f, maxYawSpeedDegreesPerSecond);
        yawAccelerationDegreesPerSecondSquared = Mathf.Max(1f, yawAccelerationDegreesPerSecondSquared);
        commandLatencySeconds = Mathf.Max(0f, commandLatencySeconds);
        backlashDegrees = Mathf.Max(0f, backlashDegrees);
        fixedPitchDegrees = Mathf.Clamp(fixedPitchDegrees, -60f, 60f);
    }
}
