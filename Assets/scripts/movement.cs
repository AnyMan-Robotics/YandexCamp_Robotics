using UnityEngine;

[RequireComponent(typeof(Rigidbody))]
public class movement : MonoBehaviour
{
    [Header("Drive calibration")]
    [SerializeField] private float moveSpeed = 0.57f;
    [SerializeField] private float turnSpeed = 120f;
    [SerializeField, Range(0f, 1f)] private float turnK = 0.30f;
    [SerializeField] private float maxLinearCmd = 0.25f;

    [Header("Motor model")]
    [SerializeField] private float pwmPerMeterPerSecond = 200f;
    [SerializeField, Range(0f, 100f)] private float motorDeadzone = 10f;
    [SerializeField, Range(0f, 100f)] private float minMotorPwm = 35f;
    [SerializeField] private float maxPwmStep = 15f;

    [Header("Controls")]
    [Tooltip("Uses the legacy Horizontal/Vertical axes for quick scene testing.")]
    [SerializeField] private bool readKeyboardInput = true;

    private Rigidbody rb;
    private float gasCommand;
    private float steerCommand;
    private float currentLeftPwm;
    private float currentRightPwm;

    public float LeftPwm => currentLeftPwm;
    public float RightPwm => currentRightPwm;

    private void Awake()
    {
        rb = GetComponent<Rigidbody>();
        rb.interpolation = RigidbodyInterpolation.Interpolate;
        rb.collisionDetectionMode = CollisionDetectionMode.Continuous;
        rb.linearDamping = 9f;
        rb.angularDamping = 9f;
        rb.constraints |= RigidbodyConstraints.FreezeRotationX |
                          RigidbodyConstraints.FreezeRotationZ;
    }

    private void Update()
    {
        if (readKeyboardInput)
        {
            SetCommand(Input.GetAxisRaw("Vertical"), Input.GetAxisRaw("Horizontal"));
        }
    }

    private void FixedUpdate()
    {
        float linear = Mathf.Clamp(gasCommand * moveSpeed, -maxLinearCmd, maxLinearCmd);
        float differential = steerCommand * moveSpeed * turnK;

        float targetLeftPwm = SpeedToPwm(linear - differential);
        float targetRightPwm = SpeedToPwm(linear + differential);

        currentLeftPwm = Mathf.MoveTowards(currentLeftPwm, targetLeftPwm, maxPwmStep);
        currentRightPwm = Mathf.MoveTowards(currentRightPwm, targetRightPwm, maxPwmStep);

        float leftSpeed = currentLeftPwm / pwmPerMeterPerSecond;
        float rightSpeed = currentRightPwm / pwmPerMeterPerSecond;
        float linearSpeed = (leftSpeed + rightSpeed) * 0.5f;

        float turnDenominator = 2f * moveSpeed * Mathf.Max(turnK, 0.001f);
        float turnAmount = Mathf.Clamp((rightSpeed - leftSpeed) / turnDenominator, -1f, 1f);
        float angularSpeed = turnAmount * turnSpeed;

        // The imported robot model faces its local +X (red) axis.
        rb.MovePosition(rb.position + transform.right * (linearSpeed * Time.fixedDeltaTime));
        rb.MoveRotation(rb.rotation * Quaternion.Euler(0f, angularSpeed * Time.fixedDeltaTime, 0f));
    }

    public void SetCommand(float gas, float steer)
    {
        gasCommand = Mathf.Clamp(gas, -1f, 1f);
        steerCommand = Mathf.Clamp(steer, -1f, 1f);
    }

    public void Stop()
    {
        gasCommand = 0f;
        steerCommand = 0f;
    }

    private float SpeedToPwm(float speed)
    {
        float pwm = Mathf.Clamp(speed * pwmPerMeterPerSecond, -100f, 100f);
        float magnitude = Mathf.Abs(pwm);

        if (magnitude < motorDeadzone)
        {
            return 0f;
        }

        return Mathf.Sign(pwm) * Mathf.Max(magnitude, minMotorPwm);
    }

    private void OnValidate()
    {
        moveSpeed = Mathf.Max(0.001f, moveSpeed);
        turnSpeed = Mathf.Max(0f, turnSpeed);
        maxLinearCmd = Mathf.Max(0f, maxLinearCmd);
        pwmPerMeterPerSecond = Mathf.Max(0.001f, pwmPerMeterPerSecond);
        minMotorPwm = Mathf.Max(minMotorPwm, motorDeadzone);
        maxPwmStep = Mathf.Max(0f, maxPwmStep);
    }
}
