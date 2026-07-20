using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Policies;
using Unity.MLAgents.Sensors;
using UnityEngine;

namespace YandexCamp.Robotics.RealRobot
{
    [DisallowMultipleComponent]
    [RequireComponent(typeof(BehaviorParameters))]
    public sealed class RealRobotAgent : Agent
    {
        public const int ObservationCount = 15;

        [SerializeField] private RealRobotControlHub controlHub;
        [SerializeField] private RealRobotRosGateway gateway;
        [SerializeField] private RealYoloReceiver yolo;
        [Min(1f)] [SerializeField] private float estimatedMaximumTurnDegreesPerSecond = 90f;
        [Range(0.01f, 1f)] [SerializeField] private float ultrasonicEmaAlpha = 0.3f;
        [SerializeField] private bool logObservationVector;
        [Min(0.2f)] [SerializeField] private float observationLogIntervalSeconds = 0.5f;

        private float lastKnownAngle;
        private float timeSinceLastSeen;
        private float searchHeadingDegrees;
        private float smoothedUltrasonic = 1f;
        private float previousSmoothedUltrasonic = 1f;
        private float nextObservationLogTime;
        private float lastEmittedThrottle;
        private float lastEmittedSteering;

        public override void Initialize()
        {
            ResolveReferences();
            ResetObservationState();
        }

        public override void OnEpisodeBegin()
        {
            ResetObservationState();
        }

        private void Update()
        {
            bool visible = yolo != null && yolo.BallVisible;
            if (visible)
            {
                lastKnownAngle = yolo.HorizontalAngle;
                timeSinceLastSeen = 0f;
                searchHeadingDegrees = 0f;
            }
            else
            {
                timeSinceLastSeen += Time.deltaTime;
                float steering = controlHub != null
                    ? controlHub.LastAppliedCommand.steering
                    : 0f;
                searchHeadingDegrees = NormalizeDegrees(
                    searchHeadingDegrees +
                    steering * estimatedMaximumTurnDegreesPerSecond * Time.deltaTime);
            }
        }

        public override void CollectObservations(VectorSensor sensor)
        {
            RealSensorSnapshot ranges = gateway != null
                ? gateway.LatestSensors
                : default;
            bool rangesFresh = gateway != null && gateway.SensorsAreFresh();
            bool visible = yolo != null && yolo.BallVisible;

            float ultrasonic = rangesFresh ? ranges.ultrasonicNormalized : 1f;
            previousSmoothedUltrasonic = smoothedUltrasonic;
            smoothedUltrasonic = Mathf.Lerp(
                smoothedUltrasonic,
                ultrasonic,
                ultrasonicEmaAlpha);
            float ultrasonicClosingRate = Mathf.Clamp(
                previousSmoothedUltrasonic - smoothedUltrasonic,
                -1f,
                1f);

            float[] observations =
            {
                ultrasonic,
                rangesFresh && ranges.leftIrObstacle ? 1f : 0f,
                rangesFresh && ranges.rightIrObstacle ? 1f : 0f,
                rangesFresh && ranges.gripperIrActive ? 1f : 0f,
                visible ? yolo.HorizontalAngle : 0f,
                visible ? yolo.NormalizedDistance : 1f,
                lastKnownAngle,
                visible ? 1f : 0f,
                gateway != null ? gateway.CameraYawNormalized : 0f,
                HasCapturedBall(rangesFresh, ranges) ? 1f : 0f,
                // Proprioceptive: команда, которую сама политика скомандовала в прошлом шаге
                // (как RobotBrain.previousGas/previousSteer в симуляции) — а не
                // controlHub.LastAppliedCommand, который может быть переопределён
                // арбитражем режима/протухшей телеметрией и не отражает решение политики.
                lastEmittedThrottle,
                lastEmittedSteering,
                timeSinceLastSeen,
                ultrasonicClosingRate,
                searchHeadingDegrees / 180f
            };

            for (int i = 0; i < observations.Length; i++)
            {
                sensor.AddObservation(observations[i]);
            }

            if (logObservationVector && Time.unscaledTime >= nextObservationLogTime)
            {
                Debug.Log($"[RealRobot][Observations] [{string.Join(", ", observations)}]", this);
                nextObservationLogTime = Time.unscaledTime + observationLogIntervalSeconds;
            }
        }

        public override void OnActionReceived(ActionBuffers actions)
        {
            float throttle = actions.ContinuousActions.Length > 0
                ? actions.ContinuousActions[0]
                : 0f;
            float steering = actions.ContinuousActions.Length > 1
                ? actions.ContinuousActions[1]
                : 0f;
            float cameraVelocity = actions.ContinuousActions.Length > 2
                ? actions.ContinuousActions[2]
                : 0f;

            lastEmittedThrottle = throttle;
            lastEmittedSteering = steering;

            RobotArmCommand arm = RobotArmCommand.None;
            if (actions.DiscreteActions.Length > 0)
            {
                // Training contract: 0 = no change, 1 = close, 2 = open.
                arm = actions.DiscreteActions[0] switch
                {
                    1 => RobotArmCommand.CloseAndRaise,
                    2 => RobotArmCommand.OpenAndLower,
                    _ => RobotArmCommand.None
                };
            }

            controlHub?.SubmitInference(new RealRobotCommand(
                throttle,
                steering,
                cameraVelocity,
                arm));
        }

        public override void Heuristic(in ActionBuffers actionsOut)
        {
            ActionSegment<float> continuousActions = actionsOut.ContinuousActions;
            ActionSegment<int> discreteActions = actionsOut.DiscreteActions;

            for (int i = 0; i < continuousActions.Length; i++)
            {
                continuousActions[i] = 0f;
            }
            for (int i = 0; i < discreteActions.Length; i++)
            {
                discreteActions[i] = 0;
            }
        }

        private bool HasCapturedBall(bool rangesFresh, RealSensorSnapshot ranges) =>
            rangesFresh && ranges.gripperIrActive && gateway != null &&
            gateway.CurrentArmState == RobotArmCommand.CloseAndRaise;

        private void ResolveReferences()
        {
            controlHub ??= GetComponent<RealRobotControlHub>();
            gateway ??= GetComponent<RealRobotRosGateway>();
            yolo ??= GetComponent<RealYoloReceiver>();

            if (controlHub == null || gateway == null || yolo == null)
            {
                Debug.LogError(
                    "[RealRobot] RealRobotAgent is missing a required component " +
                    $"(controlHub={controlHub != null}, gateway={gateway != null}, " +
                    $"yolo={yolo != null}) — disabling to avoid driving on default/empty " +
                    "observations.",
                    this);
                enabled = false;
            }
        }

        private void ResetObservationState()
        {
            lastKnownAngle = 0f;
            timeSinceLastSeen = 0f;
            searchHeadingDegrees = 0f;
            lastEmittedThrottle = 0f;
            lastEmittedSteering = 0f;
            smoothedUltrasonic = gateway != null && gateway.SensorsAreFresh()
                ? gateway.LatestSensors.ultrasonicNormalized
                : 1f;
            previousSmoothedUltrasonic = smoothedUltrasonic;
        }

        private static float NormalizeDegrees(float angle)
        {
            angle %= 360f;
            if (angle > 180f) angle -= 360f;
            if (angle < -180f) angle += 360f;
            return angle;
        }

        private void OnValidate()
        {
            estimatedMaximumTurnDegreesPerSecond =
                Mathf.Max(1f, estimatedMaximumTurnDegreesPerSecond);
            ultrasonicEmaAlpha = Mathf.Clamp(ultrasonicEmaAlpha, 0.01f, 1f);
            observationLogIntervalSeconds = Mathf.Max(0.2f, observationLogIntervalSeconds);
        }
    }
}
