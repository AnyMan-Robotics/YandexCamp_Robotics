using UnityEngine;

namespace YandexCamp.Robotics.RealRobot
{
    [DisallowMultipleComponent]
    [RequireComponent(typeof(RealRobotRosGateway))]
    public sealed class RealRobotControlHub : MonoBehaviour
    {
        [SerializeField] private RealRobotRosGateway gateway;
        [SerializeField] private RobotControlMode initialMode = RobotControlMode.Stopped;

        [Header("Safety")]
        [Min(0.05f)] [SerializeField] private float sourceCommandTimeoutSeconds = 0.30f;
        [SerializeField] private bool requireFreshTelemetryForDrive = true;
        [Min(0.02f)] [SerializeField] private float emergencyUltrasonicDistanceMeters = 0.15f;
        [SerializeField] private bool stopForwardMotionOnEitherIr = true;

        public RobotControlMode Mode { get; private set; }
        public bool EmergencyStopActive { get; private set; }
        public RealRobotCommand LastAppliedCommand { get; private set; } = RealRobotCommand.Stop;
        public RealRobotRosGateway Gateway => gateway;

        private RealRobotCommand manualCommand = RealRobotCommand.Stop;
        private RealRobotCommand inferenceCommand = RealRobotCommand.Stop;
        private float lastManualCommandTime = float.NegativeInfinity;
        private float lastInferenceCommandTime = float.NegativeInfinity;

        private void Awake()
        {
            gateway ??= GetComponent<RealRobotRosGateway>();
            Mode = initialMode;
        }

        private void FixedUpdate()
        {
            RealRobotCommand requested = SelectCurrentCommand();
            RealRobotCommand safe = ApplySafety(requested);
            LastAppliedCommand = safe;
            gateway?.SetDesiredCommand(safe);
        }

        public void SubmitManual(RealRobotCommand command)
        {
            manualCommand = command;
            lastManualCommandTime = Time.unscaledTime;
        }

        public void SubmitInference(RealRobotCommand command)
        {
            inferenceCommand = command;
            lastInferenceCommandTime = Time.unscaledTime;
        }

        public void SetMode(RobotControlMode mode)
        {
            if (Mode == mode)
            {
                return;
            }

            StopAll();
            Mode = mode;
            Debug.Log($"[RealRobot][Mode] {Mode}", this);
        }

        public void SetEmergencyStop(bool active)
        {
            EmergencyStopActive = active;
            if (active)
            {
                StopAll();
            }
            Debug.Log($"[RealRobot][EmergencyStop] {(active ? "ACTIVE" : "released")}", this);
        }

        public void StopAll()
        {
            manualCommand = RealRobotCommand.Stop;
            inferenceCommand = RealRobotCommand.Stop;
            LastAppliedCommand = RealRobotCommand.Stop;
            gateway?.StopNow();
        }

        private RealRobotCommand SelectCurrentCommand()
        {
            if (EmergencyStopActive || Mode == RobotControlMode.Stopped)
            {
                return RealRobotCommand.Stop;
            }

            if (Mode == RobotControlMode.Manual)
            {
                return Time.unscaledTime - lastManualCommandTime <= sourceCommandTimeoutSeconds
                    ? manualCommand
                    : RealRobotCommand.Stop;
            }

            return Time.unscaledTime - lastInferenceCommandTime <= sourceCommandTimeoutSeconds
                ? inferenceCommand
                : RealRobotCommand.Stop;
        }

        private RealRobotCommand ApplySafety(RealRobotCommand command)
        {
            if (gateway == null || EmergencyStopActive)
            {
                return RealRobotCommand.Stop;
            }

            RealSensorSnapshot sensors = gateway.LatestSensors;
            if (requireFreshTelemetryForDrive && !gateway.SensorsAreFresh())
            {
                command.throttle = 0f;
                command.steering = 0f;
            }

            if (command.throttle > 0f && sensors.valid)
            {
                bool ultrasonicStop =
                    sensors.ultrasonicMeters <= emergencyUltrasonicDistanceMeters;
                bool irStop = stopForwardMotionOnEitherIr &&
                              (sensors.leftIrObstacle || sensors.rightIrObstacle);
                if (ultrasonicStop || irStop)
                {
                    command.throttle = 0f;
                }
            }

            return command;
        }

        private void OnApplicationFocus(bool hasFocus)
        {
            if (!hasFocus)
            {
                StopAll();
            }
        }

        private void OnDisable()
        {
            if (Application.isPlaying)
            {
                StopAll();
            }
        }

        private void OnValidate()
        {
            sourceCommandTimeoutSeconds = Mathf.Max(0.05f, sourceCommandTimeoutSeconds);
            emergencyUltrasonicDistanceMeters =
                Mathf.Max(0.02f, emergencyUltrasonicDistanceMeters);
        }
    }
}
