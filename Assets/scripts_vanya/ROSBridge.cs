using System;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

[DisallowMultipleComponent]
public sealed class ROSBridge : MonoBehaviour
{
    public enum SensorValueMode
    {
        NormalizedClearance,
        DistanceMeters
    }

    [Serializable]
    public sealed class TopicSettings
    {
        public string velocity = "/cmd_vel";
        public string manipulator = "/cmd_gripper";
        public string cameraPan = "/cmd_camera_pan";
        [Tooltip("Optional extension for direct shoulder/elbow/wrist angles: [shoulder, elbow, wrist].")]
        public string armJoints = "/cmd_arm_joints";
        public string sensorData = "/sensor/data";
    }

    [Serializable]
    public sealed class ConnectionSettings
    {
        [Tooltip("Leave disabled to use Assets/Resources/ROSConnectionPrefab settings.")]
        public bool overridePrefabSettings;
        public string robotIpAddress = "192.168.2.160";
        [Min(1)] public int port = 10000;
        public bool connectOnStart = true;
        public bool showHud = true;
    }

    [Serializable]
    public sealed class DriveSettings
    {
        [Min(0.01f)] public float maxLinearSpeedMetersPerSecond = 0.25f;
        [Min(0.01f)] public float maxAngularSpeedRadiansPerSecond = 1f;
        [Range(0.05f, 1f)] public float turnSensitivity = 0.25f;
        [Range(0.01f, 1f)] public float emaAlpha = 0.8f;
        [Range(0f, 0.25f)] public float inputDeadZone = 0.02f;
        [Min(1f)] public float maximumPublishRateHz = 20f;
        [Min(0.05f)] public float commandTimeoutSeconds = 0.5f;
    }

    [Serializable]
    public sealed class ManipulatorSettings
    {
        [Tooltip("Must match unity_master_teamX.py.")]
        public int openCommand = 1;
        [Tooltip("The supplied course bridge uses command 2 for closing/pickup.")]
        public int closeCommand = 2;
        [Tooltip("Enable only when the robot-side Python node handles separate joint commands.")]
        public bool enableDirectJointTopic;
        public Vector2 shoulderLimitsDegrees = new Vector2(0f, 180f);
        public Vector2 elbowLimitsDegrees = new Vector2(0f, 180f);
        public Vector2 wristLimitsDegrees = new Vector2(0f, 180f);
    }

    [Serializable]
    public sealed class CameraSettings
    {
        [Min(1f)] public float maxPanDegrees = 90f;
        public bool invertDirection;
    }

    [Serializable]
    public sealed class SensorSettings
    {
        public bool subscribe = true;
        public SensorValueMode valueMode = SensorValueMode.NormalizedClearance;
        [Min(0.01f)] public float shortRangeMaximumMeters = 0.30f;
        [Min(0.01f)] public float longRangeMaximumMeters = 1.50f;
        [Min(0)] public int leftIndex = 0;
        [Min(0)] public int centerIndex = 1;
        [Min(0)] public int rightIndex = 2;
        [Min(0)] public int longRangeIndex = 3;
        [Min(0)] public int targetInClawIndex = 4;
        [Tooltip("-1 reuses targetInClaw, which suits packets without this simulation-only flag.")]
        [Min(-1)] public int targetIsNearestIndex = -1;
        [Range(0f, 1f)] public float booleanThreshold = 0.5f;
    }

    [Header("ROS")]
    [SerializeField] private ConnectionSettings connection = new ConnectionSettings();
    [SerializeField] private TopicSettings topics = new TopicSettings();

    [Header("Robot calibration")]
    [SerializeField] private DriveSettings drive = new DriveSettings();
    [SerializeField] private ManipulatorSettings manipulator = new ManipulatorSettings();
    [SerializeField] private CameraSettings cameraPan = new CameraSettings();
    [SerializeField] private SensorSettings sensors = new SensorSettings();

    [Header("Integration")]
    [Tooltip("When assigned, safe actions produced by ExternalRobotInterface are sent automatically.")]
    [SerializeField] private ExternalRobotInterface externalRuntime;
    [SerializeField] private bool publishExternalRuntimeActions = true;
    [SerializeField] private bool logSensorFormatWarnings = true;

    public bool EmergencyStopActive { get; private set; }
    public bool IsInitialized => ros != null;
    public bool HasConnectionThread => ros != null && ros.HasConnectionThread;
    public bool HasConnectionError => ros != null && ros.HasConnectionError;
    public bool DirectJointCommandsEnabled =>
        manipulator.enableDirectJointTopic;
    public float LastCommandAgeSeconds => hasDriveCommand
        ? Mathf.Max(0f, Time.unscaledTime - lastDriveCommandTime)
        : float.PositiveInfinity;
    public RobotAction LastRequestedAction { get; private set; } = RobotAction.Zero;

    private ROSConnection ros;
    private float smoothedThrottle;
    private float smoothedSteering;
    private float lastDriveCommandTime;
    private float nextDrivePublishTime;
    private bool hasDriveCommand;
    private bool watchdogStopPublished;
    private bool sensorWarningPublished;

    private void Awake()
    {
        externalRuntime ??= GetComponent<ExternalRobotInterface>();
    }

    private void OnEnable()
    {
        if (externalRuntime != null && publishExternalRuntimeActions)
        {
            externalRuntime.SafeActionReady += PublishAction;
        }
    }

    private void Start()
    {
        InitializeRos();
    }

    private void Update()
    {
        if (!hasDriveCommand || EmergencyStopActive || ros == null)
        {
            return;
        }

        if (LastCommandAgeSeconds > drive.commandTimeoutSeconds)
        {
            if (!watchdogStopPublished)
            {
                PublishStopNow();
                watchdogStopPublished = true;
            }
            return;
        }

        if (Time.unscaledTime >= nextDrivePublishTime)
        {
            PublishDriveNow(LastRequestedAction.throttle, LastRequestedAction.bodySteering);
        }
    }

    private void OnDisable()
    {
        if (externalRuntime != null)
        {
            externalRuntime.SafeActionReady -= PublishAction;
        }

        if (Application.isPlaying && ros != null)
        {
            PublishStopNow();
        }
    }

    public void InitializeRos()
    {
        if (ros != null)
        {
            return;
        }

        ros = ROSConnection.GetOrCreateInstance();
        ApplyConnectionSettings();

        ros.RegisterPublisher<TwistMsg>(topics.velocity);
        ros.RegisterPublisher<Int32Msg>(topics.manipulator);
        ros.RegisterPublisher<Float32Msg>(topics.cameraPan);
        ros.RegisterPublisher<Float32MultiArrayMsg>(topics.armJoints);

        if (sensors.subscribe && !string.IsNullOrWhiteSpace(topics.sensorData))
        {
            ros.Subscribe<Float32MultiArrayMsg>(topics.sensorData, OnSensorDataReceived);
        }
    }

    public void PublishAction(RobotAction action)
    {
        PublishCommand(action.throttle, action.bodySteering);
        PublishNormalizedCameraCmd(action.sensorHeadYaw);
    }

    public void PublishCommand(float gas, float steering)
    {
        EnsureInitialized();

        gas = ApplyDeadZone(Mathf.Clamp(gas, -1f, 1f));
        steering = ApplyDeadZone(Mathf.Clamp(steering, -1f, 1f));
        LastRequestedAction = new RobotAction(
            gas,
            steering,
            LastRequestedAction.sensorHeadYaw);
        lastDriveCommandTime = Time.unscaledTime;
        hasDriveCommand = true;
        watchdogStopPublished = false;

        if (EmergencyStopActive)
        {
            return;
        }

        // A zero command bypasses smoothing and rate limiting to prevent drift.
        if (Mathf.Approximately(gas, 0f) && Mathf.Approximately(steering, 0f))
        {
            PublishStopNow();
            return;
        }

        if (Time.unscaledTime >= nextDrivePublishTime)
        {
            PublishDriveNow(gas, steering);
        }
    }

    public void PublishGripperCmd(int command)
    {
        PublishManipulatorCommand(command);
    }

    public void PublishManipulatorCommand(int command)
    {
        EnsureInitialized();
        if (!EmergencyStopActive)
        {
            ros.Publish(topics.manipulator, new Int32Msg(command));
        }
    }

    public void OpenGripper()
    {
        PublishManipulatorCommand(manipulator.openCommand);
    }

    public void CloseGripper()
    {
        PublishManipulatorCommand(manipulator.closeCommand);
    }

    public void PublishArmJointAngles(
        float shoulderDegrees,
        float elbowDegrees,
        float wristDegrees)
    {
        EnsureInitialized();
        if (!manipulator.enableDirectJointTopic || EmergencyStopActive)
        {
            return;
        }

        float[] angles =
        {
            ClampToRange(shoulderDegrees, manipulator.shoulderLimitsDegrees),
            ClampToRange(elbowDegrees, manipulator.elbowLimitsDegrees),
            ClampToRange(wristDegrees, manipulator.wristLimitsDegrees)
        };
        ros.Publish(topics.armJoints, new Float32MultiArrayMsg
        {
            data = angles
        });
    }

    public void PublishCameraCmd(float yawDegrees)
    {
        EnsureInitialized();
        if (EmergencyStopActive)
        {
            return;
        }

        float direction = cameraPan.invertDirection ? -1f : 1f;
        float yaw = Mathf.Clamp(
            yawDegrees * direction,
            -cameraPan.maxPanDegrees,
            cameraPan.maxPanDegrees);
        ros.Publish(topics.cameraPan, new Float32Msg(yaw));
    }

    public void PublishNormalizedCameraCmd(float normalizedYaw)
    {
        normalizedYaw = Mathf.Clamp(normalizedYaw, -1f, 1f);
        LastRequestedAction = new RobotAction(
            LastRequestedAction.throttle,
            LastRequestedAction.bodySteering,
            normalizedYaw);
        PublishCameraCmd(normalizedYaw * cameraPan.maxPanDegrees);
    }

    public void SetEmergencyStop(bool active)
    {
        EnsureInitialized();
        EmergencyStopActive = active;
        if (active)
        {
            PublishStopNow();
            PublishCameraZeroNow();
        }
        else
        {
            hasDriveCommand = false;
            watchdogStopPublished = false;
        }
    }

    [ContextMenu("Emergency stop")]
    public void EmergencyStop()
    {
        SetEmergencyStop(true);
    }

    [ContextMenu("Release emergency stop")]
    public void ReleaseEmergencyStop()
    {
        SetEmergencyStop(false);
    }

    [ContextMenu("Reconnect ROS")]
    public void Reconnect()
    {
        EnsureInitialized();
        ros.Disconnect();
        string ipAddress = connection.overridePrefabSettings
            ? connection.robotIpAddress.Trim()
            : ros.RosIPAddress;
        int port = connection.overridePrefabSettings
            ? Mathf.Max(1, connection.port)
            : ros.RosPort;
        ros.Connect(ipAddress, port);
    }

    private void ApplyConnectionSettings()
    {
        if (!connection.overridePrefabSettings)
        {
            return;
        }

        ros.RosIPAddress = connection.robotIpAddress.Trim();
        ros.RosPort = Mathf.Max(1, connection.port);
        ros.ConnectOnStart = connection.connectOnStart;
        ros.ShowHud = connection.showHud;
    }

    private void PublishDriveNow(float gas, float steering)
    {
        if (ros == null || EmergencyStopActive)
        {
            return;
        }

        smoothedThrottle = Mathf.Lerp(smoothedThrottle, gas, drive.emaAlpha);
        smoothedSteering = Mathf.Lerp(smoothedSteering, steering, drive.emaAlpha);

        TwistMsg command = new TwistMsg();
        command.linear.x = smoothedThrottle * drive.maxLinearSpeedMetersPerSecond;
        command.angular.z = smoothedSteering *
                            drive.maxAngularSpeedRadiansPerSecond *
                            drive.turnSensitivity;
        ros.Publish(topics.velocity, command);
        nextDrivePublishTime = Time.unscaledTime + 1f / drive.maximumPublishRateHz;
    }

    private void PublishStopNow()
    {
        smoothedThrottle = 0f;
        smoothedSteering = 0f;
        LastRequestedAction = new RobotAction(
            0f,
            0f,
            LastRequestedAction.sensorHeadYaw);
        if (ros != null)
        {
            ros.Publish(topics.velocity, new TwistMsg());
        }
        nextDrivePublishTime = Time.unscaledTime + 1f / drive.maximumPublishRateHz;
    }

    private void PublishCameraZeroNow()
    {
        LastRequestedAction = new RobotAction(
            LastRequestedAction.throttle,
            LastRequestedAction.bodySteering,
            0f);
        ros?.Publish(topics.cameraPan, new Float32Msg(0f));
    }

    private void OnSensorDataReceived(Float32MultiArrayMsg message)
    {
        float[] data = message?.data;
        int largestIndex = Mathf.Max(
            Mathf.Max(sensors.leftIndex, sensors.centerIndex),
            Mathf.Max(
                Mathf.Max(sensors.rightIndex, sensors.longRangeIndex),
                Mathf.Max(sensors.targetInClawIndex, sensors.targetIsNearestIndex)));

        if (data == null || data.Length <= largestIndex)
        {
            if (logSensorFormatWarnings && !sensorWarningPublished)
            {
                Debug.LogWarning(
                    $"ROS sensor packet on '{topics.sensorData}' needs at least {largestIndex + 1} values.",
                    this);
                sensorWarningPublished = true;
            }
            return;
        }

        sensorWarningPublished = false;
        RangeSensorPacket packet = new RangeSensorPacket
        {
            timestampSeconds = Time.realtimeSinceStartupAsDouble,
            obstacleIrLeftClearance = ConvertClearance(
                data[sensors.leftIndex], sensors.shortRangeMaximumMeters),
            obstacleIrCenterClearance = ConvertClearance(
                data[sensors.centerIndex], sensors.shortRangeMaximumMeters),
            obstacleIrRightClearance = ConvertClearance(
                data[sensors.rightIndex], sensors.shortRangeMaximumMeters),
            rotatingLongRangeIrClearance = ConvertClearance(
                data[sensors.longRangeIndex], sensors.longRangeMaximumMeters),
            targetIrInClaw =
                data[sensors.targetInClawIndex] >= sensors.booleanThreshold,
            targetBallIsNearestClawObject = sensors.targetIsNearestIndex < 0
                ? data[sensors.targetInClawIndex] >= sensors.booleanThreshold
                : data[sensors.targetIsNearestIndex] >= sensors.booleanThreshold,
            valid = true
        }.Clamped();
        externalRuntime?.PushRanges(packet);
    }

    private float ConvertClearance(float value, float maximumMeters)
    {
        return sensors.valueMode == SensorValueMode.DistanceMeters
            ? Mathf.Clamp01(value / Mathf.Max(0.01f, maximumMeters))
            : Mathf.Clamp01(value);
    }

    private float ApplyDeadZone(float value)
    {
        return Mathf.Abs(value) <= drive.inputDeadZone ? 0f : value;
    }

    private static float ClampToRange(float value, Vector2 limits)
    {
        float minimum = Mathf.Min(limits.x, limits.y);
        float maximum = Mathf.Max(limits.x, limits.y);
        return Mathf.Clamp(value, minimum, maximum);
    }

    private void EnsureInitialized()
    {
        if (ros == null)
        {
            InitializeRos();
        }
    }

    private void OnValidate()
    {
        connection.port = Mathf.Max(1, connection.port);
        drive.maxLinearSpeedMetersPerSecond =
            Mathf.Max(0.01f, drive.maxLinearSpeedMetersPerSecond);
        drive.maxAngularSpeedRadiansPerSecond =
            Mathf.Max(0.01f, drive.maxAngularSpeedRadiansPerSecond);
        drive.maximumPublishRateHz = Mathf.Max(1f, drive.maximumPublishRateHz);
        drive.commandTimeoutSeconds = Mathf.Max(0.05f, drive.commandTimeoutSeconds);
        cameraPan.maxPanDegrees = Mathf.Max(1f, cameraPan.maxPanDegrees);
        sensors.shortRangeMaximumMeters =
            Mathf.Max(0.01f, sensors.shortRangeMaximumMeters);
        sensors.longRangeMaximumMeters =
            Mathf.Max(0.01f, sensors.longRangeMaximumMeters);
    }
}
