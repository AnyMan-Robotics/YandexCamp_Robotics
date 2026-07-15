using UnityEngine;

[RequireComponent(typeof(Rigidbody))]
public sealed class TrackController : MonoBehaviour
{
    [Header("Motion calibration")]
    [Min(0f)] public float moveSpeed = 0.8f;
    [Min(0f)] public float turnSpeed = 105f;
    [Range(0f, 1f)] public float turnK = 0.30f;
    [Min(0f)] public float maxLinearCmd = 0.8f;

    [Header("Motor model")]
    [Min(0f)] public float pwmPerMeterPerSecond = 125f;
    [Range(0f, 100f)] public float motorDeadzone = 10f;
    [Range(0f, 100f)] public float minMotorPwm = 35f;
    [Min(0f)] public float maxPwmStep = 15f;

    [Header("Testing")]
    [Tooltip("W/S controls throttle and A/D controls steering.")]
    public bool useKeyboardInput = true;

    public float GasCommand { get; private set; }
    public float SteerCommand { get; private set; }
    public float LeftPwm { get; private set; }
    public float RightPwm { get; private set; }
    public float LinearVelocity { get; private set; }
    public float AngularVelocityDegrees { get; private set; }

    private Rigidbody body;

    private void Awake()
    {
        body = GetComponent<Rigidbody>();
        ConfigureRigidbody();
    }

    private void Update()
    {
        if (!useKeyboardInput)
        {
            return;
        }

        SetCommand(Input.GetAxisRaw("Vertical"), Input.GetAxisRaw("Horizontal"));
    }

    private void FixedUpdate()
    {
        float linearCommand = Mathf.Clamp(GasCommand * moveSpeed, -maxLinearCmd, maxLinearCmd);
        float turnCommand = SteerCommand * moveSpeed * turnK;

        float leftVelocityCommand = linearCommand + turnCommand;
        float rightVelocityCommand = linearCommand - turnCommand;

        float desiredLeftPwm = VelocityToPwm(leftVelocityCommand);
        float desiredRightPwm = VelocityToPwm(rightVelocityCommand);

        LeftPwm = Mathf.MoveTowards(LeftPwm, desiredLeftPwm, maxPwmStep);
        RightPwm = Mathf.MoveTowards(RightPwm, desiredRightPwm, maxPwmStep);

        float leftVelocity = PwmToVelocity(LeftPwm);
        float rightVelocity = PwmToVelocity(RightPwm);

        LinearVelocity = (leftVelocity + rightVelocity) * 0.5f;

        float turnDenominator = 2f * Mathf.Max(0.001f, moveSpeed * turnK);
        float normalizedTurn = Mathf.Clamp((leftVelocity - rightVelocity) / turnDenominator, -1f, 1f);
        AngularVelocityDegrees = normalizedTurn * turnSpeed;

        float fixedDeltaTime = Time.fixedDeltaTime;
        Vector3 nextPosition = body.position + transform.forward * LinearVelocity * fixedDeltaTime;
        Quaternion yaw = Quaternion.AngleAxis(AngularVelocityDegrees * fixedDeltaTime, Vector3.up);

        body.MovePosition(nextPosition);
        body.MoveRotation(yaw * body.rotation);
    }

    public void SetCommand(float gas, float steer)
    {
        GasCommand = Mathf.Clamp(gas, -1f, 1f);
        SteerCommand = Mathf.Clamp(steer, -1f, 1f);
    }

    public void Stop()
    {
        SetCommand(0f, 0f);
    }

    private void ConfigureRigidbody()
    {
        body.mass = 2.5f;
        body.interpolation = RigidbodyInterpolation.Interpolate;
        body.collisionDetectionMode = CollisionDetectionMode.Continuous;
        body.linearDamping = 8f;
        body.angularDamping = 10f;
        body.constraints |= RigidbodyConstraints.FreezeRotationX | RigidbodyConstraints.FreezeRotationZ;
    }

    private float VelocityToPwm(float velocity)
    {
        float rawPwm = velocity * pwmPerMeterPerSecond;
        float magnitude = Mathf.Abs(rawPwm);

        if (magnitude < motorDeadzone)
        {
            return 0f;
        }

        magnitude = Mathf.Clamp(Mathf.Max(magnitude, minMotorPwm), 0f, 100f);
        return Mathf.Sign(rawPwm) * magnitude;
    }

    private float PwmToVelocity(float pwm)
    {
        return pwm / Mathf.Max(0.001f, pwmPerMeterPerSecond);
    }
}
