using UnityEngine;

[RequireComponent(typeof(ROSBridge))]
public class KeyboardRobotTeleop : MonoBehaviour
{
    [Header("References")]
    [SerializeField] private ROSBridge rosBridge;

    [Header("Keyboard safety")]
    [SerializeField] private bool keyboardControlEnabled = true;
    [SerializeField] private bool startArmed;
    [SerializeField] private bool requireDeadmanKey = true;
    [SerializeField] private KeyCode deadmanKey = KeyCode.LeftShift;

    [Header("Optional camera control")]
    [SerializeField] private bool cameraKeyboardControl;
    [SerializeField, Min(0.01f)] private float cameraCommandSpeed = 0.75f;
    [SerializeField] private bool invertCameraDirection;

    private bool emergencyStopLatched;
    private float cameraPanCommand;

    private void Awake()
    {
        if (rosBridge == null)
        {
            rosBridge = GetComponent<ROSBridge>();
        }

        emergencyStopLatched = !startArmed;
    }

    private void Start()
    {
        rosBridge.EmergencyStop();

        if (emergencyStopLatched)
        {
            Debug.Log("Keyboard teleop is disarmed. Press Enter with no movement keys held to arm it.", this);
        }
    }

    private void Update()
    {
        if (!keyboardControlEnabled)
        {
            rosBridge.SetDriveInput(0f, 0f);
            return;
        }

        if (Input.GetKeyDown(KeyCode.Escape))
        {
            emergencyStopLatched = true;
            rosBridge.EmergencyStop();
            Debug.LogWarning("Keyboard emergency stop latched. Release movement keys and press Enter to re-arm.", this);
            return;
        }

        if (emergencyStopLatched)
        {
            rosBridge.SetDriveInput(0f, 0f);

            if (Input.GetKeyDown(KeyCode.Return) && !AnyMovementKeyHeld())
            {
                emergencyStopLatched = false;
                Debug.Log("Keyboard teleop armed. Hold the deadman key while using WASD.", this);
            }
            return;
        }

        bool deadmanActive = !requireDeadmanKey || Input.GetKey(deadmanKey);
        if (!deadmanActive)
        {
            rosBridge.SetDriveInput(0f, 0f);
            return;
        }

        float gas = 0f;
        if (Input.GetKey(KeyCode.W)) gas += 1f;
        if (Input.GetKey(KeyCode.S)) gas -= 1f;

        // Positive angular.z is a left turn in ROS coordinates.
        float steering = 0f;
        if (Input.GetKey(KeyCode.A)) steering += 1f;
        if (Input.GetKey(KeyCode.D)) steering -= 1f;

        rosBridge.SetDriveInput(gas, steering);

        if (cameraKeyboardControl && rosBridge.CameraCommandsEnabled)
        {
            float cameraDirection = 0f;
            if (Input.GetKey(KeyCode.Q)) cameraDirection -= 1f;
            if (Input.GetKey(KeyCode.E)) cameraDirection += 1f;

            if (invertCameraDirection)
            {
                cameraDirection = -cameraDirection;
            }

            cameraPanCommand = Mathf.Clamp(
                cameraPanCommand + cameraDirection * cameraCommandSpeed * Time.unscaledDeltaTime,
                -1f,
                1f);

            rosBridge.SetCameraPanCommand(cameraPanCommand);
        }
    }

    public void Arm()
    {
        if (!AnyMovementKeyHeld())
        {
            emergencyStopLatched = false;
        }
    }

    public void Disarm()
    {
        emergencyStopLatched = true;
        rosBridge?.EmergencyStop();
    }

    private static bool AnyMovementKeyHeld()
    {
        return Input.GetKey(KeyCode.W) ||
               Input.GetKey(KeyCode.A) ||
               Input.GetKey(KeyCode.S) ||
               Input.GetKey(KeyCode.D);
    }

    private void OnDisable()
    {
        rosBridge?.EmergencyStop();
    }

    private void OnValidate()
    {
        cameraCommandSpeed = Mathf.Max(0.01f, cameraCommandSpeed);
    }
}
