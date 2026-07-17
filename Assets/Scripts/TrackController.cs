using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Serialization;

[RequireComponent(typeof(Rigidbody))]
public sealed class TrackController : MonoBehaviour
{
    [Header("Real GFS-X command contract")]
    [Min(0.01f)] [SerializeField] private float maxLinearSpeedMetersPerSecond = 0.25f;
    [Min(1f)] [SerializeField] private float maxAngularSpeedDegreesPerSecond = 90f;
    [Min(0.01f)] [SerializeField] private float trackSeparationMeters = 0.15f;

    [Header("Empirical motor model")]
    [Range(0f, 100f)] [SerializeField] private float motorDeadZonePwm = 10f;
    [Range(0f, 100f)] [SerializeField] private float minimumMovingPwm = 35f;
    [FormerlySerializedAs("maxPwmStep")]
    [Min(1f)] [SerializeField] private float maxPwmRatePerSecond = 750f;
    [Min(0.01f)] [SerializeField] private float motorResponseTimeSeconds = 0.18f;
    [Range(0.5f, 1.5f)] [SerializeField] private float leftMotorGain = 1f;
    [Range(0.5f, 1.5f)] [SerializeField] private float rightMotorGain = 0.98f;
    [Range(0f, 1f)] [SerializeField] private float skidSteerEfficiency = 0.82f;
    [Min(0f)] [SerializeField] private float commandLatencySeconds = 0.04f;

    [Header("Testing")]
    [Tooltip("W/S controls throttle and A/D controls steering.")]
    public bool useKeyboardInput = false;

    public float CommandDelaySeconds => commandLatencySeconds;
    public float GasCommand { get; private set; }
    public float SteerCommand { get; private set; }
    public float LeftPwm { get; private set; }
    public float RightPwm { get; private set; }
    public float LinearVelocity { get; private set; }
    public float AngularVelocityDegrees { get; private set; }
    public float MaxLinearSpeedMetersPerSecond => maxLinearSpeedMetersPerSecond;

    private const int MaxQueuedCommands = 64;
    private readonly Queue<TimedCommand> pendingCommands = new Queue<TimedCommand>();
    private Rigidbody body;
    private float currentLeftSpeed;
    private float currentRightSpeed;
    private float episodeSpeedMultiplier = 1f;
    private float episodeTurnMultiplier = 1f;

    private readonly struct TimedCommand
    {
        public readonly float applyAt;
        public readonly float throttle;
        public readonly float steering;

        public TimedCommand(float applyAt, float throttle, float steering)
        {
            this.applyAt = applyAt;
            this.throttle = throttle;
            this.steering = steering;
        }
    }

    private void Awake()
    {
        body = GetComponent<Rigidbody>();
        ConfigureRigidbody();
    }

    private void Update()
    {
        if (useKeyboardInput)
        {
            SetCommand(Input.GetAxisRaw("Vertical"), Input.GetAxisRaw("Horizontal"));
        }
    }

    private void FixedUpdate()
    {
        ApplyDueCommands();
        StepMotorModel(Time.fixedDeltaTime);
    }

    public void SetCommand(float throttle, float steering)
    {
        float clampedThrottle = Mathf.Clamp(throttle, -1f, 1f);
        float clampedSteering = Mathf.Clamp(steering, -1f, 1f);

        if (commandLatencySeconds <= 0f)
        {
            ApplyCommand(clampedThrottle, clampedSteering);
            return;
        }

        while (pendingCommands.Count >= MaxQueuedCommands)
        {
            pendingCommands.Dequeue();
        }

        pendingCommands.Enqueue(new TimedCommand(
            Time.time + commandLatencySeconds,
            clampedThrottle,
            clampedSteering));
    }

    public void Stop()
    {
        pendingCommands.Clear();
        ApplyCommand(0f, 0f);
        LeftPwm = 0f;
        RightPwm = 0f;
        currentLeftSpeed = 0f;
        currentRightSpeed = 0f;
        LinearVelocity = 0f;
        AngularVelocityDegrees = 0f;

        if (body != null)
        {
            body.linearVelocity = Vector3.zero;
            body.angularVelocity = Vector3.zero;
        }
    }

    public void ConfigureEpisode(
        float speedMultiplier,
        float turnMultiplier,
        float delaySeconds)
    {
        episodeSpeedMultiplier = Mathf.Clamp(speedMultiplier, 0.5f, 1.5f);
        episodeTurnMultiplier = Mathf.Clamp(turnMultiplier, 0.5f, 1.5f);
        commandLatencySeconds = Mathf.Max(0f, delaySeconds);
        Stop();
    }

    public void ConfigureCalibration(
        float maxLinearMetersPerSecond,
        float maxAngularDegreesPerSecond,
        float pwmRatePerSecond,
        float responseTimeSeconds)
    {
        maxLinearSpeedMetersPerSecond = Mathf.Max(0.01f, maxLinearMetersPerSecond);
        maxAngularSpeedDegreesPerSecond = Mathf.Max(1f, maxAngularDegreesPerSecond);
        maxPwmRatePerSecond = Mathf.Max(1f, pwmRatePerSecond);
        motorResponseTimeSeconds = Mathf.Max(0.01f, responseTimeSeconds);
    }

    private void ApplyDueCommands()
    {
        while (pendingCommands.Count > 0 && pendingCommands.Peek().applyAt <= Time.time)
        {
            TimedCommand command = pendingCommands.Dequeue();
            ApplyCommand(command.throttle, command.steering);
        }
    }

    private void ApplyCommand(float throttle, float steering)
    {
        GasCommand = throttle;
        SteerCommand = steering;
    }

    private void StepMotorModel(float deltaTime)
    {
        float linearTarget =
            GasCommand * maxLinearSpeedMetersPerSecond * episodeSpeedMultiplier;
        float angularTargetRadians =
            SteerCommand *
            maxAngularSpeedDegreesPerSecond *
            Mathf.Deg2Rad *
            episodeTurnMultiplier;

        float differential = angularTargetRadians * trackSeparationMeters * 0.5f;
        float desiredLeftSpeed = linearTarget + differential;
        float desiredRightSpeed = linearTarget - differential;

        float desiredLeftPwm = SpeedToPwm(desiredLeftSpeed, leftMotorGain);
        float desiredRightPwm = SpeedToPwm(desiredRightSpeed, rightMotorGain);
        float maximumPwmDelta = maxPwmRatePerSecond * deltaTime;

        LeftPwm = Mathf.MoveTowards(LeftPwm, desiredLeftPwm, maximumPwmDelta);
        RightPwm = Mathf.MoveTowards(RightPwm, desiredRightPwm, maximumPwmDelta);

        float leftTargetSpeed = PwmToSpeed(LeftPwm, leftMotorGain);
        float rightTargetSpeed = PwmToSpeed(RightPwm, rightMotorGain);
        float responseT = 1f - Mathf.Exp(-deltaTime / motorResponseTimeSeconds);

        currentLeftSpeed = Mathf.Lerp(currentLeftSpeed, leftTargetSpeed, responseT);
        currentRightSpeed = Mathf.Lerp(currentRightSpeed, rightTargetSpeed, responseT);

        LinearVelocity = (currentLeftSpeed + currentRightSpeed) * 0.5f;
        float angularRadians =
            (currentLeftSpeed - currentRightSpeed) /
            Mathf.Max(0.01f, trackSeparationMeters) *
            skidSteerEfficiency;
        AngularVelocityDegrees = Mathf.Clamp(
            angularRadians * Mathf.Rad2Deg,
            -maxAngularSpeedDegreesPerSecond * episodeTurnMultiplier,
            maxAngularSpeedDegreesPerSecond * episodeTurnMultiplier);

        float distanceUnity = SimulationScale.ToUnity(LinearVelocity * deltaTime);
        Vector3 nextPosition = body.position + transform.forward * distanceUnity;
        Quaternion yaw = Quaternion.AngleAxis(
            AngularVelocityDegrees * deltaTime,
            Vector3.up);

        body.MovePosition(nextPosition);
        body.MoveRotation(yaw * body.rotation);
    }

    private float SpeedToPwm(float speedMetersPerSecond, float motorGain)
    {
        float normalized = speedMetersPerSecond /
                           Mathf.Max(0.01f, maxLinearSpeedMetersPerSecond * motorGain);
        float rawPwm = Mathf.Clamp(normalized, -1f, 1f) * 100f;
        float magnitude = Mathf.Abs(rawPwm);

        if (magnitude < motorDeadZonePwm)
        {
            return 0f;
        }

        return Mathf.Sign(rawPwm) *
               Mathf.Clamp(Mathf.Max(magnitude, minimumMovingPwm), 0f, 100f);
    }

    private float PwmToSpeed(float pwm, float motorGain)
    {
        if (Mathf.Abs(pwm) < motorDeadZonePwm)
        {
            return 0f;
        }

        return Mathf.Clamp(pwm / 100f, -1f, 1f) *
               maxLinearSpeedMetersPerSecond *
               motorGain *
               episodeSpeedMultiplier;
    }

    private void ConfigureRigidbody()
    {
        body.mass = 2.5f;
        body.interpolation = RigidbodyInterpolation.Interpolate;
        body.collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;
        body.linearDamping = 8f;
        body.angularDamping = 10f;
        body.constraints |=
            RigidbodyConstraints.FreezeRotationX |
            RigidbodyConstraints.FreezeRotationZ;
        body.maxDepenetrationVelocity = SimulationScale.ToUnity(1.5f);
        body.sleepThreshold = 0.001f;
    }

    private void OnValidate()
    {
        maxLinearSpeedMetersPerSecond = Mathf.Max(0.01f, maxLinearSpeedMetersPerSecond);
        maxAngularSpeedDegreesPerSecond = Mathf.Max(1f, maxAngularSpeedDegreesPerSecond);
        trackSeparationMeters = Mathf.Max(0.01f, trackSeparationMeters);
        motorDeadZonePwm = Mathf.Clamp(motorDeadZonePwm, 0f, 100f);
        minimumMovingPwm = Mathf.Clamp(minimumMovingPwm, motorDeadZonePwm, 100f);
        maxPwmRatePerSecond = Mathf.Max(1f, maxPwmRatePerSecond);
        motorResponseTimeSeconds = Mathf.Max(0.01f, motorResponseTimeSeconds);
        leftMotorGain = Mathf.Clamp(leftMotorGain, 0.5f, 1.5f);
        rightMotorGain = Mathf.Clamp(rightMotorGain, 0.5f, 1.5f);
        skidSteerEfficiency = Mathf.Clamp01(skidSteerEfficiency);
        commandLatencySeconds = Mathf.Max(0f, commandLatencySeconds);
    }
}

