using UnityEngine;

[DisallowMultipleComponent]
[RequireComponent(typeof(ROSBridge))]
public sealed class ROSKeyboardDriveController : MonoBehaviour
{
    [Header("ROS bridge")]
    [SerializeField] private ROSBridge rosBridge;

    [Header("Drive keys")]
    [SerializeField] private KeyCode forwardKey = KeyCode.W;
    [SerializeField] private KeyCode backwardKey = KeyCode.S;
    [SerializeField] private KeyCode turnLeftKey = KeyCode.A;
    [SerializeField] private KeyCode turnRightKey = KeyCode.D;
    [Range(0.05f, 1f)] [SerializeField] private float throttleScale = 1f;
    [Range(0.05f, 1f)] [SerializeField] private float steeringScale = 1f;

    [Header("Camera keys")]
    [SerializeField] private KeyCode cameraLeftKey = KeyCode.Q;
    [SerializeField] private KeyCode cameraRightKey = KeyCode.E;
    [SerializeField] private KeyCode centerCameraKey = KeyCode.C;
    [Min(1f)] [SerializeField] private float cameraSpeedDegreesPerSecond = 60f;
    [Min(1f)] [SerializeField] private float cameraLimitDegrees = 90f;
    [Min(1f)] [SerializeField] private float cameraPublishRateHz = 20f;
    [SerializeField] private float initialCameraYawDegrees;

    [Header("Safety keys")]
    [SerializeField] private KeyCode emergencyStopKey = KeyCode.Space;
    [SerializeField] private KeyCode releaseEmergencyStopKey = KeyCode.R;
    [SerializeField] private bool stopWhenApplicationLosesFocus = true;

    public float CurrentThrottle { get; private set; }
    public float CurrentSteering { get; private set; }
    public float CurrentCameraYawDegrees { get; private set; }

    private float nextCameraPublishTime;

    private void Reset()
    {
        rosBridge = GetComponent<ROSBridge>();
    }

    private void Awake()
    {
        rosBridge ??= GetComponent<ROSBridge>();
        CurrentCameraYawDegrees = Mathf.Clamp(
            initialCameraYawDegrees,
            -cameraLimitDegrees,
            cameraLimitDegrees);
    }

    private void Update()
    {
        if (rosBridge == null)
        {
            return;
        }

        if (Input.GetKeyDown(emergencyStopKey))
        {
            CurrentThrottle = 0f;
            CurrentSteering = 0f;
            rosBridge.EmergencyStop();
            return;
        }

        if (Input.GetKeyDown(releaseEmergencyStopKey))
        {
            rosBridge.ReleaseEmergencyStop();
        }

        if (rosBridge.EmergencyStopActive)
        {
            CurrentThrottle = 0f;
            CurrentSteering = 0f;
            return;
        }

        CurrentThrottle = ReadPair(forwardKey, backwardKey) * throttleScale;
        CurrentSteering = ReadPair(turnRightKey, turnLeftKey) * steeringScale;
        rosBridge.PublishCommand(CurrentThrottle, CurrentSteering);

        float cameraInput = ReadPair(cameraRightKey, cameraLeftKey);
        bool cameraChanged = !Mathf.Approximately(cameraInput, 0f);
        if (cameraChanged)
        {
            CurrentCameraYawDegrees = Mathf.Clamp(
                CurrentCameraYawDegrees +
                cameraInput * cameraSpeedDegreesPerSecond * Time.unscaledDeltaTime,
                -cameraLimitDegrees,
                cameraLimitDegrees);
        }

        if (Input.GetKeyDown(centerCameraKey))
        {
            CurrentCameraYawDegrees = 0f;
            cameraChanged = true;
        }

        if (cameraChanged && Time.unscaledTime >= nextCameraPublishTime)
        {
            rosBridge.PublishCameraCmd(CurrentCameraYawDegrees);
            nextCameraPublishTime =
                Time.unscaledTime + 1f / cameraPublishRateHz;
        }
    }

    private void OnApplicationFocus(bool hasFocus)
    {
        if (!hasFocus && stopWhenApplicationLosesFocus)
        {
            StopDrive();
        }
    }

    private void OnDisable()
    {
        if (Application.isPlaying)
        {
            StopDrive();
        }
    }

    private void StopDrive()
    {
        CurrentThrottle = 0f;
        CurrentSteering = 0f;
        rosBridge?.PublishCommand(0f, 0f);
    }

    private static float ReadPair(KeyCode positive, KeyCode negative)
    {
        float value = 0f;
        if (Input.GetKey(positive))
        {
            value += 1f;
        }
        if (Input.GetKey(negative))
        {
            value -= 1f;
        }
        return value;
    }

    private void OnValidate()
    {
        throttleScale = Mathf.Clamp(throttleScale, 0.05f, 1f);
        steeringScale = Mathf.Clamp(steeringScale, 0.05f, 1f);
        cameraSpeedDegreesPerSecond =
            Mathf.Max(1f, cameraSpeedDegreesPerSecond);
        cameraLimitDegrees = Mathf.Max(1f, cameraLimitDegrees);
        cameraPublishRateHz = Mathf.Max(1f, cameraPublishRateHz);
        initialCameraYawDegrees = Mathf.Clamp(
            initialCameraYawDegrees,
            -cameraLimitDegrees,
            cameraLimitDegrees);
    }
}
