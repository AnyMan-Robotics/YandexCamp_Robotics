using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace YandexCamp.Robotics.RealRobot
{
    [DisallowMultipleComponent]
    public sealed class RealRobotRosGateway : MonoBehaviour
    {
        [Header("ROS topics")]
        [SerializeField] private string velocityTopic = "/cmd_vel";
        [SerializeField] private string armTopic = "/cmd_gripper";
        [SerializeField] private string cameraTopic = "/cmd_camera_pan";
        [SerializeField] private string sensorTopic = "/sensor/data";
        [SerializeField] private string motorPwmTopic = "/sensor/pwm";

        [Header("Optional connection override")]
        [SerializeField] private bool overrideConnectionSettings;
        [SerializeField] private string robotIpAddress = "192.168.2.160";
        [Min(1)] [SerializeField] private int rosPort = 10000;

        [Header("Drive calibration")]
        [Min(0.01f)] [SerializeField] private float maximumLinearMetersPerSecond = 0.25f;
        [Min(0.01f)] [SerializeField] private float maximumAngularRadiansPerSecond = 1f;
        [Tooltip("Empirically tuned to prevent one track from dropping into the motor dead zone while steering.")]
        [Range(0.05f, 1f)] [SerializeField] private float turnSensitivity = 0.25f;
        [SerializeField] private bool invertThrottle;
        [SerializeField] private bool invertSteering;
        [Range(0f, 0.25f)] [SerializeField] private float deadZone = 0.02f;
        [Min(1f)] [SerializeField] private float publishRateHz = 20f;

        [Header("Camera calibration")]
        [Tooltip("Camera is fixed for the trained policy (RobotBrain has no servo action at all, " +
                 "inference always submits cameraAngle=0, see RealRobotBrain.OnActionReceived()) — " +
                 "this calibration now only matters for the operator's manual Q/E camera control " +
                 "(RealRobotKeyboardController). Degrees from center that CameraYawNormalized=±1 " +
                 "represents. The robot-side node's /cmd_camera_pan handler always maps normalized " +
                 "±1 to a full ±90° (target = 90 - yaw*90), so the outgoing wire value is rescaled " +
                 "by servoMaxAngleDegrees/90 before publishing — CameraYawNormalized itself (kept " +
                 "for telemetry/debug HUD) is left untouched at full ±1 range.")]
        [Min(1f)] [SerializeField] private float servoMaxAngleDegrees = 60f;
        [SerializeField] private bool invertCamera;
        [Min(1f)] [SerializeField] private float cameraPublishRateHz = 20f;

        private const float RobotSideFullRangeDegrees = 90f;

        [Header("Telemetry")]
        [Tooltip("Physical limit reported by unity_master_team2.py.")]
        [Min(0.1f)] [SerializeField] private float ultrasonicHardwareMaximumMeters = 5f;
        [Tooltip("Must match sensor_us_max_distance used during training (5 metres) — this is also " +
                 "the real sensor's own reported ceiling value when it can't get a valid echo (see " +
                 "training_config.yaml's dr_us_reliable_range_*/dr_us_dropout_spike_chance comments: " +
                 "the HC-SR04 is only reliably accurate out to ~2-3m, beyond that — or on an " +
                 "occasional missed echo even within that range — it reports this exact ceiling, not " +
                 "a continuing linear reading).")]
        [Min(0.1f)] [SerializeField] private float ultrasonicNormalizationMeters = 5f;
        [Min(0.05f)] [SerializeField] private float telemetryFreshnessSeconds = 0.35f;
        [SerializeField] private bool logSensorsToConsole = true;
        [Min(0.2f)] [SerializeField] private float consoleLogIntervalSeconds = 0.5f;

        public RealSensorSnapshot LatestSensors { get; private set; }
        public RealRobotCommand DesiredCommand { get; private set; } = RealRobotCommand.Stop;
        public float CameraYawNormalized { get; private set; }
        public RobotArmCommand CurrentArmState { get; private set; } = RobotArmCommand.None;
        public bool IsInitialized => ros != null;
        public bool HasConnectionError => ros != null && ros.HasConnectionError;
        public bool HasConnectionThread => ros != null && ros.HasConnectionThread;
        public float MaximumAngularRadiansPerSecond => maximumAngularRadiansPerSecond;
        public float MaximumLinearMetersPerSecond => maximumLinearMetersPerSecond;
        public float TurnSensitivity => turnSensitivity;
        public float LastPublishedLinearMetersPerSecond { get; private set; }
        public float LastPublishedAngularRadiansPerSecond { get; private set; }
        public float LastLeftMotorPwm { get; private set; }
        public float LastRightMotorPwm { get; private set; }

        private ROSConnection ros;
        private float nextDrivePublishTime;
        private float nextCameraPublishTime;
        private float nextConsoleLogTime;

        private void Start()
        {
            InitializeRos();
        }

        private void Update()
        {
            // Абсолютный целевой угол — источник команды (инференс или клавиатура) уже прислал
            // готовое значение, здесь ничего не интегрируем (см. RealRobotCommand.cameraAngle).
            // Для клавиатуры сам rate-режим сохранён — RealRobotKeyboardController интегрирует
            // локально, читая текущий CameraYawNormalized как базу перед отправкой.
            CameraYawNormalized = Mathf.Clamp(DesiredCommand.cameraAngle, -1f, 1f);

            if (Time.unscaledTime >= nextDrivePublishTime)
            {
                PublishDrive();
            }

            if (Time.unscaledTime >= nextCameraPublishTime)
            {
                PublishCamera();
            }
        }

        public void InitializeRos()
        {
            if (ros != null)
            {
                return;
            }

            ros = ROSConnection.GetOrCreateInstance();
            if (overrideConnectionSettings)
            {
                ros.RosIPAddress = robotIpAddress.Trim();
                ros.RosPort = Mathf.Max(1, rosPort);
                ros.ConnectOnStart = true;
            }

            ros.RegisterPublisher<TwistMsg>(velocityTopic);
            ros.RegisterPublisher<Int32Msg>(armTopic);
            ros.RegisterPublisher<Float32Msg>(cameraTopic);
            ros.Subscribe<QuaternionMsg>(sensorTopic, OnSensorData);
            ros.Subscribe<Vector3Msg>(motorPwmTopic, OnMotorPwmData);
        }

        public void SetDesiredCommand(RealRobotCommand command)
        {
            DesiredCommand = new RealRobotCommand(
                command.throttle,
                command.steering,
                command.cameraAngle,
                command.armCommand);

            if (command.armCommand != RobotArmCommand.None)
            {
                SetArmState(command.armCommand);
            }
        }

        public void SetArmState(RobotArmCommand state)
        {
            if (state == RobotArmCommand.None || state == CurrentArmState)
            {
                return;
            }

            // Only reachable from the operator's manual O/P keys now (RealRobotBrain no longer
            // derives an armCommand from inference — the ball is grabbed autonomously by the
            // independent unity_gripper_ir_team2.py ROS node, same as sim's GripperController
            // auto-closing only when sensors.GripperHasBall is true). Kept as a safety gate
            // against a stray manual keypress driving the real servo with nothing in the claw
            // (close) or fighting the reflex node mid-grab (open).
            if (state == RobotArmCommand.CloseAndRaise && !LatestSensors.gripperIrActive)
            {
                return;
            }
            if (state == RobotArmCommand.OpenAndLower && CurrentArmState != RobotArmCommand.CloseAndRaise)
            {
                return;
            }

            EnsureInitialized();
            // Robot-side contract: 1 = open + lower, 2 = close + raise.
            ros.Publish(armTopic, new Int32Msg((int)state));
            CurrentArmState = state;
            Debug.Log($"[RealRobot][Arm] {state} -> {armTopic}={(int)state}", this);
        }

        public void CenterCamera()
        {
            CameraYawNormalized = 0f;
            PublishCamera(force: true);
        }

        public bool SensorsAreFresh(float maximumAgeSeconds = -1f)
        {
            float ageLimit = maximumAgeSeconds > 0f
                ? maximumAgeSeconds
                : telemetryFreshnessSeconds;
            return LatestSensors.valid &&
                   Time.realtimeSinceStartupAsDouble - LatestSensors.receivedAtSeconds <= ageLimit;
        }

        public void StopNow()
        {
            DesiredCommand = RealRobotCommand.Stop;
            if (ros == null)
            {
                return;
            }

            ros.Publish(velocityTopic, new TwistMsg());
            LastPublishedLinearMetersPerSecond = 0f;
            LastPublishedAngularRadiansPerSecond = 0f;
            nextDrivePublishTime = Time.unscaledTime + 1f / publishRateHz;
        }

        private void PublishDrive()
        {
            EnsureInitialized();
            float throttle = ApplyDeadZone(DesiredCommand.throttle);
            float steering = ApplyDeadZone(DesiredCommand.steering);
            if (invertThrottle) throttle = -throttle;
            if (invertSteering) steering = -steering;

            TwistMsg message = new TwistMsg();
            message.linear.x = throttle * maximumLinearMetersPerSecond;
            message.angular.z = steering *
                                maximumAngularRadiansPerSecond *
                                turnSensitivity;
            LastPublishedLinearMetersPerSecond = (float)message.linear.x;
            LastPublishedAngularRadiansPerSecond = (float)message.angular.z;
            ros.Publish(velocityTopic, message);
            nextDrivePublishTime = Time.unscaledTime + 1f / publishRateHz;
        }

        private void PublishCamera(bool force = false)
        {
            if (!force && Time.unscaledTime < nextCameraPublishTime)
            {
                return;
            }

            EnsureInitialized();
            float wireScale = servoMaxAngleDegrees / RobotSideFullRangeDegrees;
            float value = (invertCamera ? -CameraYawNormalized : CameraYawNormalized) * wireScale;
            ros.Publish(cameraTopic, new Float32Msg(value));
            nextCameraPublishTime = Time.unscaledTime + 1f / cameraPublishRateHz;
        }

        private void OnSensorData(QuaternionMsg message)
        {
            if (message == null)
            {
                return;
            }

            float distanceMeters = Mathf.Clamp(
                (float)message.x,
                0f,
                ultrasonicHardwareMaximumMeters);
            LatestSensors = new RealSensorSnapshot
            {
                receivedAtSeconds = Time.realtimeSinceStartupAsDouble,
                ultrasonicMeters = distanceMeters,
                ultrasonicNormalized = Mathf.Clamp01(
                    distanceMeters / ultrasonicNormalizationMeters),
                leftIrObstacle = message.y >= 0.5,
                rightIrObstacle = message.z >= 0.5,
                gripperIrActive = message.w >= 0.5,
                valid = true
            };

            LogSensorSnapshot(LatestSensors);
        }

        private void OnMotorPwmData(Vector3Msg message)
        {
            if (message == null)
            {
                return;
            }

            // The Python node restores the logical sign of the left track.
            LastLeftMotorPwm = (float)message.x;
            LastRightMotorPwm = (float)message.y;
        }

        private void LogSensorSnapshot(RealSensorSnapshot value)
        {
            if (logSensorsToConsole && Time.unscaledTime >= nextConsoleLogTime)
            {
                Debug.Log(
                    $"[RealRobot][Sensors] US={value.ultrasonicMeters:F2}m " +
                    $"norm={value.ultrasonicNormalized:F3} " +
                    $"left={(value.leftIrObstacle ? 1 : 0)} " +
                    $"right={(value.rightIrObstacle ? 1 : 0)} " +
                    $"gripper={(value.gripperIrActive ? 1 : 0)}",
                    this);
                nextConsoleLogTime = Time.unscaledTime + consoleLogIntervalSeconds;
            }
        }

        private float ApplyDeadZone(float value) =>
            Mathf.Abs(value) <= deadZone ? 0f : Mathf.Clamp(value, -1f, 1f);

        private void EnsureInitialized()
        {
            if (ros == null)
            {
                InitializeRos();
            }
        }

        [ContextMenu("Reconnect ROS")]
        public void Reconnect()
        {
            EnsureInitialized();
            ros.Disconnect();
            string ipAddress = overrideConnectionSettings
                ? robotIpAddress.Trim()
                : ros.RosIPAddress;
            int port = overrideConnectionSettings
                ? Mathf.Max(1, rosPort)
                : ros.RosPort;
            ros.Connect(ipAddress, port);
        }

        private void OnDisable()
        {
            if (Application.isPlaying)
            {
                StopNow();
            }
        }

        private void OnValidate()
        {
            rosPort = Mathf.Max(1, rosPort);
            maximumLinearMetersPerSecond = Mathf.Max(0.01f, maximumLinearMetersPerSecond);
            maximumAngularRadiansPerSecond = Mathf.Max(0.01f, maximumAngularRadiansPerSecond);
            turnSensitivity = Mathf.Clamp(turnSensitivity, 0.05f, 1f);
            publishRateHz = Mathf.Max(1f, publishRateHz);
            servoMaxAngleDegrees = Mathf.Max(1f, servoMaxAngleDegrees);
            cameraPublishRateHz = Mathf.Max(1f, cameraPublishRateHz);
            ultrasonicHardwareMaximumMeters =
                Mathf.Max(0.1f, ultrasonicHardwareMaximumMeters);
            ultrasonicNormalizationMeters =
                Mathf.Clamp(
                    ultrasonicNormalizationMeters,
                    0.1f,
                    ultrasonicHardwareMaximumMeters);
            telemetryFreshnessSeconds = Mathf.Max(0.05f, telemetryFreshnessSeconds);
            consoleLogIntervalSeconds = Mathf.Max(0.2f, consoleLogIntervalSeconds);
        }
    }
}
