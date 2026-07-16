using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

[DisallowMultipleComponent]
public class ROSBridge : MonoBehaviour
{
    [Header("ROS topics")]
    [SerializeField] private string velocityTopic = "/cmd_vel";
    [SerializeField] private string cameraPanTopic = "/cmd_camera_pan";

    [Header("Physical output safety")]
    [Tooltip("Must be enabled manually before Unity may move the physical robot.")]
    [SerializeField] private bool enableRealMotion;
    [SerializeField] private bool enableCameraCommands;
    [SerializeField, Min(0.01f)] private float maxLinearSpeed = 0.25f;
    [SerializeField, Min(0.01f)] private float maxAngularSpeed = 0.6f;
    [Tooltip("Enable when the robot-side bridge interprets linear.x as steering and angular.z as throttle.")]
    [SerializeField] private bool swapDriveMessageAxes = true;
    [SerializeField] private bool invertLinearCommand;
    [SerializeField] private bool invertAngularCommand;
    [SerializeField, Range(0.1f, 1f)] private float emaAlpha = 0.8f;
    [SerializeField, Range(1f, 50f)] private float publishRateHz = 20f;
    [SerializeField, Min(0.05f)] private float watchdogTimeout = 0.5f;

    private ROSConnection ros;
    private float targetGas;
    private float targetSteering;
    private float smoothGas;
    private float smoothSteering;
    private float cameraPanCommand;
    private float lastDriveInputTime;
    private float nextDrivePublishTime;
    private float nextCameraPublishTime;
    private bool hasReceivedDriveInput;
    private bool hasReceivedCameraInput;
    private bool watchdogStopped = true;
    private bool motionWasEnabled;

    public bool RealMotionEnabled => enableRealMotion;
    public bool CameraCommandsEnabled => enableCameraCommands;

    private void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<TwistMsg>(velocityTopic);
        ros.RegisterPublisher<Float32Msg>(cameraPanTopic);

        motionWasEnabled = enableRealMotion;
        lastDriveInputTime = Time.realtimeSinceStartup;

        if (enableRealMotion)
        {
            PublishZeroVelocity();
        }
    }

    private void Update()
    {
        float now = Time.realtimeSinceStartup;

        if (motionWasEnabled && !enableRealMotion)
        {
            EmergencyStop();
        }
        motionWasEnabled = enableRealMotion;

        if (enableRealMotion)
        {
            UpdateDrivePublisher(now);
        }

        if (enableCameraCommands && hasReceivedCameraInput && now >= nextCameraPublishTime)
        {
            ros.Publish(cameraPanTopic, new Float32Msg(cameraPanCommand));
            nextCameraPublishTime = now + 1f / publishRateHz;
        }
    }

    public void SetDriveInput(float gas, float steering)
    {
        gas = Mathf.Clamp(gas, -1f, 1f);
        steering = Mathf.Clamp(steering, -1f, 1f);

        bool requestedStop = Mathf.Approximately(gas, 0f) && Mathf.Approximately(steering, 0f);
        bool wasMoving = !Mathf.Approximately(targetGas, 0f) ||
                         !Mathf.Approximately(targetSteering, 0f) ||
                         !Mathf.Approximately(smoothGas, 0f) ||
                         !Mathf.Approximately(smoothSteering, 0f);

        targetGas = gas;
        targetSteering = steering;
        lastDriveInputTime = Time.realtimeSinceStartup;
        hasReceivedDriveInput = true;
        watchdogStopped = false;

        if (enableRealMotion && requestedStop && wasMoving)
        {
            smoothGas = 0f;
            smoothSteering = 0f;
            PublishZeroVelocity();
            nextDrivePublishTime = lastDriveInputTime + 1f / publishRateHz;
        }
    }

    public void SetCameraPanCommand(float normalizedPan)
    {
        cameraPanCommand = Mathf.Clamp(normalizedPan, -1f, 1f);
        hasReceivedCameraInput = true;
    }

    public void EmergencyStop()
    {
        targetGas = 0f;
        targetSteering = 0f;
        smoothGas = 0f;
        smoothSteering = 0f;
        hasReceivedDriveInput = false;
        watchdogStopped = true;

        if (ros != null)
        {
            PublishZeroVelocity();
        }
    }

    private void UpdateDrivePublisher(float now)
    {
        if (!hasReceivedDriveInput || now - lastDriveInputTime > watchdogTimeout)
        {
            if (!watchdogStopped)
            {
                EmergencyStop();
                Debug.LogWarning("ROSBridge watchdog stopped the robot because drive commands expired.", this);
            }
            return;
        }

        if (now < nextDrivePublishTime)
        {
            return;
        }

        PublishDriveCommand();
        nextDrivePublishTime = now + 1f / publishRateHz;
    }

    private void PublishDriveCommand()
    {
        if (Mathf.Approximately(targetGas, 0f) && Mathf.Approximately(targetSteering, 0f))
        {
            smoothGas = 0f;
            smoothSteering = 0f;
        }
        else
        {
            smoothGas = emaAlpha * targetGas + (1f - emaAlpha) * smoothGas;
            smoothSteering = emaAlpha * targetSteering + (1f - emaAlpha) * smoothSteering;
        }

        double linearCommand = smoothGas * maxLinearSpeed * (invertLinearCommand ? -1f : 1f);
        double angularCommand = smoothSteering * maxAngularSpeed * (invertAngularCommand ? -1f : 1f);

        TwistMsg command = new TwistMsg();
        if (swapDriveMessageAxes)
        {
            command.linear.x = angularCommand;
            command.angular.z = linearCommand;
        }
        else
        {
            command.linear.x = linearCommand;
            command.angular.z = angularCommand;
        }
        ros.Publish(velocityTopic, command);
    }

    private void PublishZeroVelocity()
    {
        ros.Publish(velocityTopic, new TwistMsg());
    }

    private void OnApplicationFocus(bool hasFocus)
    {
        if (!hasFocus)
        {
            EmergencyStop();
        }
    }

    private void OnApplicationPause(bool pauseStatus)
    {
        if (pauseStatus)
        {
            EmergencyStop();
        }
    }

    private void OnApplicationQuit()
    {
        EmergencyStop();
    }

    private void OnDisable()
    {
        EmergencyStop();
    }

    private void OnValidate()
    {
        maxLinearSpeed = Mathf.Max(0.01f, maxLinearSpeed);
        maxAngularSpeed = Mathf.Max(0.01f, maxAngularSpeed);
        publishRateHz = Mathf.Clamp(publishRateHz, 1f, 50f);
        watchdogTimeout = Mathf.Max(0.05f, watchdogTimeout);
    }
}
