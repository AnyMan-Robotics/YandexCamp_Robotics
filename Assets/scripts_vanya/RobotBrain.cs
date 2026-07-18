using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Policies;
using Unity.MLAgents.Sensors;
using UnityEngine;

[DisallowMultipleComponent]
[RequireComponent(typeof(BehaviorParameters))]
[RequireComponent(typeof(UnityRobotInterface))]
public sealed class RobotBrain : Agent
{
    public const int ObservationSize = RobotObservation.Size;

    [Header("Shared robot contract")]
    [SerializeField] private MonoBehaviour runtimeComponent;
    [SerializeField] private UnityRobotInterface unityRuntime;
    [SerializeField] private GripperController gripper;
    [SerializeField] private DomainRandomizationController domainRandomization;
    [SerializeField] private TrainingRoomRandomizer roomRandomizer;
    [SerializeField] private Rigidbody robotBody;
    [SerializeField] private Transform targetBall;

    [Header("Success validation")]
    [Min(0.1f)] [SerializeField] private float requiredStableTargetIrSeconds = 0.30f;
    [Min(0.05f)] [SerializeField] private float maximumTargetLockAgeSeconds = 0.50f;
    [Range(5f, 80f)] [SerializeField] private float targetFrontSectorHalfAngle = 35f;

    [Header("Time-normalized reward rates")]
    [Min(0f)] [SerializeField] private float livingPenaltyPerSecond = 0.002f;
    [Min(0f)] [SerializeField] private float searchPenaltyPerSecond = 0.004f;
    [Min(0f)] [SerializeField] private float progressRewardPerMeter = 1.25f;
    [Min(0f)] [SerializeField] private float alignmentRewardPerSecond = 0.02f;
    [Min(0f)] [SerializeField] private float speedTrackingRewardPerSecond = 0.012f;
    [Min(0f)] [SerializeField] private float actionChangePenalty = 0.008f;
    [Min(0f)] [SerializeField] private float velocityChangePenalty = 0.004f;
    [Min(0f)] [SerializeField] private float obstaclePenaltyPerSecond = 0.08f;
    [Min(0f)] [SerializeField] private float longRangeAlignmentRewardPerSecond = 0.012f;
    [Min(0f)] [SerializeField] private float firstDetectionReward = 0.05f;
    [Min(0f)] [SerializeField] private float firstTargetIrReward = 0.15f;
    [Min(0f)] [SerializeField] private float collisionPenalty = 0.20f;
    [Min(0f)] [SerializeField] private float hardCollisionPenalty = 1f;
    [Min(0.01f)] [SerializeField] private float hardCollisionSpeedMetersPerSecond = 0.35f;
    [Min(0f)] [SerializeField] private float successReward = 5f;
    [Min(0f)] [SerializeField] private float failurePenalty = 1f;

    [Header("Episode")]
    [Min(0.1f)] [SerializeField] private float fallDistanceMeters = 0.5f;
    [SerializeField] private bool enableKeyboardHeuristic = true;

    public float LastMoveAction { get; private set; }
    public float LastTurnAction { get; private set; }
    public float LastCameraAction { get; private set; }
    public float LastStepReward { get; private set; }
    public string LastEpisodeResult { get; private set; } = "None";
    public string LastCompletedEpisodeResult { get; private set; } = "None";
    public float StableTargetIrSeconds { get; private set; }
    public float CurrentTargetDistanceMeters { get; private set; }

    private IRobotRuntime runtime;
    private RobotAction previousRequestedAction = RobotAction.Zero;
    private Vector3 initialRobotPosition;
    private Quaternion initialRobotRotation;
    private Vector3 initialTargetPosition;
    private Quaternion initialTargetRotation;
    private Transform initialTargetParent;
    private float previousTargetDistanceMeters;
    private float previousForwardSpeedMetersPerSecond;
    private bool initialStateCaptured;
    private bool firstDetectionAwarded;
    private bool firstTargetIrAwarded;
    private bool episodeEnded;
    private float episodeStartTime;

    public override void Initialize()
    {
        ResolveReferences();
        CaptureInitialState();
    }

    public override void OnEpisodeBegin()
    {
        ResolveReferences();
        if (!initialStateCaptured)
        {
            CaptureInitialState();
        }

        episodeEnded = false;
        firstDetectionAwarded = false;
        firstTargetIrAwarded = false;
        StableTargetIrSeconds = 0f;
        LastStepReward = 0f;
        LastEpisodeResult = "Running";
        previousRequestedAction = RobotAction.Zero;
        LastMoveAction = 0f;
        LastTurnAction = 0f;
        LastCameraAction = 0f;
        episodeStartTime = Time.time;

        runtime?.Stop();
        gripper?.OpenGripper();
        TrainingReadinessMath.ResetRigidbody(
            robotBody,
            initialRobotPosition,
            initialRobotRotation);

        if (targetBall != null)
        {
            targetBall.SetParent(initialTargetParent, true);
            Rigidbody targetBody = targetBall.GetComponent<Rigidbody>();
            TrainingReadinessMath.ResetRigidbody(
                targetBody,
                initialTargetPosition,
                initialTargetRotation);
        }

        float curriculumStage = Academy.Instance.EnvironmentParameters
            .GetWithDefault("curriculum_stage", 9f);
        roomRandomizer?.RandomizeEpisode(transform, targetBall, curriculumStage);
        domainRandomization?.ApplyEpisodeRandomization();
        runtime?.ResetRuntime();

        previousTargetDistanceMeters = MeasureTargetDistanceMeters();
        previousForwardSpeedMetersPerSecond = MeasureForwardSpeedMetersPerSecond();
        Academy.Instance.StatsRecorder.Add(
            "environment/curriculum_stage", curriculumStage,
            StatAggregationMethod.MostRecent);
    }

    public override void CollectObservations(VectorSensor sensor)
    {
        ResolveReferences();
        RobotObservation observation = runtime != null
            ? runtime.BuildObservation(previousRequestedAction)
            : RobotObservation.Missing;

        float[] values = new float[RobotObservation.Size];
        observation.WriteTo(values);
        for (int i = 0; i < values.Length; i++)
        {
            sensor.AddObservation(values[i]);
        }
    }

    public override void OnActionReceived(ActionBuffers actions)
    {
        if (episodeEnded)
        {
            return;
        }

        LastStepReward = 0f;
        ActionSegment<float> continuous = actions.ContinuousActions;
        RobotAction requested = new RobotAction(
            continuous.Length > 0 ? continuous[0] : 0f,
            continuous.Length > 1 ? continuous[1] : 0f,
            continuous.Length > 2 ? continuous[2] : 0f);

        LastMoveAction = requested.throttle;
        LastTurnAction = requested.bodySteering;
        LastCameraAction = requested.sensorHeadYaw;

        runtime?.ApplyAction(requested);
        EvaluateReward(requested, Time.fixedDeltaTime);
        previousRequestedAction = requested;
    }

    public override void Heuristic(in ActionBuffers actionsOut)
    {
        ActionSegment<float> continuous = actionsOut.ContinuousActions;
        for (int i = 0; i < continuous.Length; i++)
        {
            continuous[i] = 0f;
        }

        if (!enableKeyboardHeuristic)
        {
            return;
        }

        if (continuous.Length > 0) continuous[0] = Input.GetAxisRaw("Vertical");
        if (continuous.Length > 1) continuous[1] = Input.GetAxisRaw("Horizontal");
        if (continuous.Length > 2)
        {
            continuous[2] =
                (Input.GetKey(KeyCode.E) ? 1f : 0f) -
                (Input.GetKey(KeyCode.Q) ? 1f : 0f);
        }
    }

    protected override void OnDisable()
    {
        runtime?.Stop();
        base.OnDisable();
    }

    private void EvaluateReward(RobotAction requested, float deltaTime)
    {
        if (runtime == null)
        {
            FinishEpisode("MissingRuntime", -failurePenalty);
            return;
        }

        RobotObservation observation = runtime.BuildObservation(previousRequestedAction);
        bool visible = observation.ballVisible > 0.5f;
        float nearestShortIr = Mathf.Min(
            observation.obstacleIrLeftClearance,
            Mathf.Min(
                observation.obstacleIrCenterClearance,
                observation.obstacleIrRightClearance));

        RecordReward("living", -livingPenaltyPerSecond * deltaTime);
        if (!visible)
        {
            RecordReward("search", -searchPenaltyPerSecond * deltaTime);
        }
        else
        {
            if (!firstDetectionAwarded)
            {
                RecordReward(
                    "detection",
                    TrainingReadinessMath.ConsumeMilestone(
                        ref firstDetectionAwarded,
                        firstDetectionReward));
                Academy.Instance.StatsRecorder.Add(
                    "metrics/time_to_first_detection_seconds",
                    Time.time - episodeStartTime);
            }

            float alignment = 1f - Mathf.Abs(observation.ballOffsetX);
            RecordReward(
                "alignment",
                alignmentRewardPerSecond * alignment * deltaTime);

            float desiredThrottle = TrainingReadinessMath.BrakingThrottle(
                observation.rotatingLongRangeIrClearance);
            float speedTracking = 1f - Mathf.Abs(
                Mathf.Max(0f, requested.throttle) - desiredThrottle);
            RecordReward(
                "speed_tracking",
                speedTrackingRewardPerSecond * Mathf.Clamp01(speedTracking) *
                alignment * deltaTime);

            if (Mathf.Abs(observation.ballOffsetX) <= 0.25f &&
                observation.rotatingLongRangeIrClearance < 0.98f)
            {
                RecordReward(
                    "long_range_ir_alignment",
                    longRangeAlignmentRewardPerSecond *
                    (1f - observation.rotatingLongRangeIrClearance) *
                    deltaTime);
            }
        }

        CurrentTargetDistanceMeters = MeasureTargetDistanceMeters();
        if (float.IsFinite(CurrentTargetDistanceMeters) &&
            float.IsFinite(previousTargetDistanceMeters))
        {
            float progress = Mathf.Clamp(
                previousTargetDistanceMeters - CurrentTargetDistanceMeters,
                -0.08f, 0.08f);
            RecordReward("progress", progress * progressRewardPerMeter);
            previousTargetDistanceMeters = CurrentTargetDistanceMeters;
        }

        RecordReward(
            "action_smoothness",
            TrainingReadinessMath.ActionChangePenalty(
                previousRequestedAction,
                requested,
                actionChangePenalty));

        float currentSpeed = MeasureForwardSpeedMetersPerSecond();
        RecordReward(
            "physical_smoothness",
            TrainingReadinessMath.VelocityChangePenalty(
                previousForwardSpeedMetersPerSecond,
                currentSpeed,
                velocityChangePenalty));
        previousForwardSpeedMetersPerSecond = currentSpeed;

        if (requested.throttle > 0f && nearestShortIr < 0.5f)
        {
            RecordReward(
                "obstacle",
                -obstaclePenaltyPerSecond *
                (1f - nearestShortIr / 0.5f) *
                requested.throttle * deltaTime);
        }

        bool rawContact = runtime.TargetContactActive;
        bool validContact = TrainingReadinessMath.IsValidTargetContact(
            rawContact,
            runtime.TargetBallIsNearestContact,
            runtime.HasRecentTargetLock(maximumTargetLockAgeSeconds),
            TargetIsInFrontSector());

        if (rawContact && !validContact)
        {
            Academy.Instance.StatsRecorder.Add(
                "metrics/false_target_ir_signal", 1f,
                StatAggregationMethod.Sum);
        }

        if (validContact)
        {
            StableTargetIrSeconds =
                TrainingReadinessMath.UpdateStableTargetContact(
                    StableTargetIrSeconds,
                    true,
                    deltaTime,
                    requiredStableTargetIrSeconds,
                    out bool targetContactConfirmed);
            if (!firstTargetIrAwarded)
            {
                RecordReward(
                    "target_ir_detection",
                    TrainingReadinessMath.ConsumeMilestone(
                        ref firstTargetIrAwarded,
                        firstTargetIrReward));
                Academy.Instance.StatsRecorder.Add(
                    "metrics/time_to_target_ir_seconds",
                    Time.time - episodeStartTime);
            }

            if (targetContactConfirmed)
            {
                gripper?.TryGrabDetectedBall();
                FinishEpisode("Success", successReward);
                return;
            }
        }
        else
        {
            StableTargetIrSeconds =
                TrainingReadinessMath.UpdateStableTargetContact(
                    StableTargetIrSeconds,
                    false,
                    deltaTime,
                    requiredStableTargetIrSeconds,
                    out _);
        }

        if (transform.position.y <
            initialRobotPosition.y - SimulationScale.ToUnity(fallDistanceMeters))
        {
            FinishEpisode("OutOfBounds", -failurePenalty);
        }
    }

    private void OnCollisionEnter(Collision collision)
    {
        if (episodeEnded || collision == null)
        {
            return;
        }

        if (targetBall != null &&
            (collision.transform == targetBall ||
             collision.transform.IsChildOf(targetBall)))
        {
            return;
        }

        float impactMetersPerSecond =
            SimulationScale.ToMeters(collision.relativeVelocity.magnitude);
        bool hard = TrainingReadinessMath.IsHardCollision(
            impactMetersPerSecond,
            hardCollisionSpeedMetersPerSecond);
        RecordReward(
            "collision",
            TrainingReadinessMath.CollisionPenalty(
                impactMetersPerSecond,
                hardCollisionSpeedMetersPerSecond,
                collisionPenalty,
                hardCollisionPenalty));
        Academy.Instance.StatsRecorder.Add(
            hard ? "metrics/hard_collision" : "metrics/collision",
            1f,
            StatAggregationMethod.Sum);

        if (hard)
        {
            FinishEpisode("HardCollision", 0f);
        }
    }

    private void FinishEpisode(string result, float terminalReward)
    {
        if (episodeEnded)
        {
            return;
        }

        episodeEnded = true;
        LastEpisodeResult = result;
        LastCompletedEpisodeResult = result;
        if (!Mathf.Approximately(terminalReward, 0f))
        {
            RecordReward(
                result == "Success" ? "success" : "failure",
                terminalReward);
        }

        Academy.Instance.StatsRecorder.Add(
            "metrics/success", result == "Success" ? 1f : 0f);
        Academy.Instance.StatsRecorder.Add(
            "metrics/episode_duration_seconds", Time.time - episodeStartTime);
        Academy.Instance.StatsRecorder.Add(
            "metrics/termination/" + result, 1f,
            StatAggregationMethod.Sum);
        runtime?.Stop();
        EndEpisode();
    }

    private void RecordReward(string channel, float value)
    {
        if (!float.IsFinite(value) || Mathf.Approximately(value, 0f))
        {
            return;
        }

        AddReward(value);
        LastStepReward += value;
        Academy.Instance.StatsRecorder.Add(
            "reward/" + channel, value,
            StatAggregationMethod.Sum);
    }

    private bool TargetIsInFrontSector()
    {
        if (targetBall == null)
        {
            return false;
        }

        Vector3 toTarget = targetBall.position - transform.position;
        toTarget.y = 0f;
        return toTarget.sqrMagnitude > 0.000001f &&
               Vector3.Angle(transform.forward, toTarget) <=
               targetFrontSectorHalfAngle;
    }

    private float MeasureTargetDistanceMeters()
    {
        if (targetBall == null)
        {
            return float.PositiveInfinity;
        }

        Vector3 delta = targetBall.position - transform.position;
        delta.y = 0f;
        return SimulationScale.ToMeters(delta.magnitude);
    }

    private float MeasureForwardSpeedMetersPerSecond()
    {
        if (robotBody == null)
        {
            return 0f;
        }

        return SimulationScale.ToMeters(
            Vector3.Dot(robotBody.linearVelocity, transform.forward));
    }

    private void ResolveReferences()
    {
        unityRuntime ??= GetComponent<UnityRobotInterface>();
        runtimeComponent ??= unityRuntime;
        runtime = runtimeComponent as IRobotRuntime;
        if (runtime == null && unityRuntime != null)
        {
            runtime = unityRuntime;
        }

        gripper ??= GetComponent<GripperController>();
        domainRandomization ??= GetComponent<DomainRandomizationController>();
        roomRandomizer ??= Object.FindAnyObjectByType<TrainingRoomRandomizer>();
        robotBody ??= GetComponent<Rigidbody>();

        if (targetBall == null)
        {
            GameObject target = GameObject.FindGameObjectWithTag("TargetBall");
            targetBall = target != null ? target.transform : null;
        }
    }

    private void CaptureInitialState()
    {
        initialRobotPosition = transform.position;
        initialRobotRotation = transform.rotation;
        if (targetBall != null)
        {
            initialTargetPosition = targetBall.position;
            initialTargetRotation = targetBall.rotation;
            initialTargetParent = targetBall.parent;
        }

        initialStateCaptured = true;
    }

    private void OnValidate()
    {
        requiredStableTargetIrSeconds =
            Mathf.Max(0.1f, requiredStableTargetIrSeconds);
        maximumTargetLockAgeSeconds =
            Mathf.Max(0.05f, maximumTargetLockAgeSeconds);
        fallDistanceMeters = Mathf.Max(0.1f, fallDistanceMeters);
    }
}
