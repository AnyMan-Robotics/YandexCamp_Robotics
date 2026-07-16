using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Sensors;
using UnityEngine;

[RequireComponent(typeof(Rigidbody))]
public class RobotBrain : Agent
{
    [Header("Robot references")]
    [SerializeField] private movement trackController;
    [SerializeField] private VirtualSensors virtualSensors;
    [SerializeField] private SimulatedYoloCamera yoloCamera;
    [SerializeField] private GripperController gripper;
    [SerializeField] private Transform cameraPivot;
    [SerializeField] private Transform targetBall;

    [Header("Camera servo")]
    [SerializeField, Min(0f)] private float cameraPanSpeed = 90f;
    [SerializeField, Range(1f, 180f)] private float cameraYawLimit = 60f;

    [Header("Observation normalization")]
    [SerializeField, Min(0.01f)] private float maxArenaDisplacement = 5f;
    [SerializeField, Min(0.01f)] private float maxRobotSpeed = 0.5f;
    [SerializeField, Min(0.01f)] private float maxTimeSinceDetection = 5f;

    [Header("Episode reset")]
    [SerializeField] private bool resetRobotOnEpisodeBegin = true;
    [SerializeField] private bool resetBallOnEpisodeBegin = true;

    private Rigidbody robotRigidbody;
    private Rigidbody ballRigidbody;

    private Vector3 robotStartPosition;
    private Quaternion robotStartRotation;
    private Vector3 ballStartPosition;
    private Quaternion ballStartRotation;
    private Quaternion cameraStartLocalRotation;

    private float cameraYaw;
    private float lastKnownBallDirection;
    private float lastBallDetectionTime;
    private bool configurationErrorLogged;

    public float LastGasCommand { get; private set; }
    public float LastSteeringCommand { get; private set; }
    public float LastCameraCommand { get; private set; }

    public override void Initialize()
    {
        robotRigidbody = GetComponent<Rigidbody>();

        if (trackController == null)
        {
            trackController = GetComponent<movement>();
        }

        if (virtualSensors == null)
        {
            virtualSensors = GetComponent<VirtualSensors>();
        }

        if (yoloCamera == null)
        {
            yoloCamera = GetComponentInChildren<SimulatedYoloCamera>(true);
        }

        if (gripper == null)
        {
            gripper = GetComponentInChildren<GripperController>(true);
        }

        if (cameraPivot == null && yoloCamera != null)
        {
            cameraPivot = yoloCamera.transform;
        }

        if (targetBall == null && yoloCamera != null)
        {
            targetBall = yoloCamera.TargetBall;
        }

        robotStartPosition = robotRigidbody.position;
        robotStartRotation = robotRigidbody.rotation;

        if (cameraPivot != null)
        {
            cameraStartLocalRotation = cameraPivot.localRotation;
        }

        if (targetBall != null)
        {
            ballStartPosition = targetBall.position;
            ballStartRotation = targetBall.rotation;
            ballRigidbody = targetBall.GetComponent<Rigidbody>();
        }

        ResetObservationMemory();
        ValidateReferences();
    }

    public override void OnEpisodeBegin()
    {
        trackController?.Stop();
        gripper?.Open();

        if (resetRobotOnEpisodeBegin)
        {
            robotRigidbody.linearVelocity = Vector3.zero;
            robotRigidbody.angularVelocity = Vector3.zero;
            robotRigidbody.position = robotStartPosition;
            robotRigidbody.rotation = robotStartRotation;
        }

        if (resetBallOnEpisodeBegin && targetBall != null)
        {
            if (ballRigidbody != null)
            {
                ballRigidbody.linearVelocity = Vector3.zero;
                ballRigidbody.angularVelocity = Vector3.zero;
                ballRigidbody.position = ballStartPosition;
                ballRigidbody.rotation = ballStartRotation;
            }
            else
            {
                targetBall.SetPositionAndRotation(ballStartPosition, ballStartRotation);
            }
        }

        cameraYaw = 0f;
        if (cameraPivot != null)
        {
            cameraPivot.localRotation = cameraStartLocalRotation;
        }

        LastGasCommand = 0f;
        LastSteeringCommand = 0f;
        LastCameraCommand = 0f;
        ResetObservationMemory();

        Physics.SyncTransforms();
        virtualSensors?.RefreshSensors();
        yoloCamera?.RefreshDetection();
    }

    public override void CollectObservations(VectorSensor sensor)
    {
        virtualSensors?.RefreshSensors();
        yoloCamera?.RefreshDetection();

        bool ballVisible = yoloCamera != null && yoloCamera.BallVisible;
        float horizontalOffset = ballVisible ? yoloCamera.HorizontalOffset : 0f;
        float normalizedBallDistance = ballVisible ? yoloCamera.NormalizedDistance : 1f;

        if (ballVisible)
        {
            lastKnownBallDirection = horizontalOffset;
            lastBallDetectionTime = Time.time;
        }

        float normalizedCameraYaw = cameraYawLimit > 0f
            ? Mathf.Clamp(cameraYaw / cameraYawLimit, -1f, 1f)
            : 0f;

        Vector3 worldDisplacement = robotRigidbody.position - robotStartPosition;
        Vector3 egoDisplacement = Quaternion.Inverse(robotStartRotation) * worldDisplacement;
        float displacementX = Mathf.Clamp(egoDisplacement.x / maxArenaDisplacement, -1f, 1f);
        float displacementZ = Mathf.Clamp(egoDisplacement.z / maxArenaDisplacement, -1f, 1f);

        float heading = Mathf.DeltaAngle(
            robotStartRotation.eulerAngles.y,
            robotRigidbody.rotation.eulerAngles.y) / 180f;

        float signedForwardSpeed = Vector3.Dot(robotRigidbody.linearVelocity, transform.right);
        float normalizedSpeed = Mathf.Clamp(signedForwardSpeed / maxRobotSpeed, -1f, 1f);
        float normalizedTimeSinceDetection = Mathf.Clamp01(
            (Time.time - lastBallDetectionTime) / maxTimeSinceDetection);

        sensor.AddObservation(virtualSensors != null ? virtualSensors.Ultrasonic : 1f);       // 1
        sensor.AddObservation(virtualSensors != null ? virtualSensors.LeftIR : 0f);          // 2
        sensor.AddObservation(virtualSensors != null ? virtualSensors.RightIR : 0f);         // 3
        sensor.AddObservation(virtualSensors != null ? virtualSensors.GripperIR : 0f);       // 4
        sensor.AddObservation(horizontalOffset);                                               // 5
        sensor.AddObservation(normalizedBallDistance);                                         // 6
        sensor.AddObservation(lastKnownBallDirection);                                         // 7
        sensor.AddObservation(ballVisible ? 1f : 0f);                                          // 8
        sensor.AddObservation(normalizedCameraYaw);                                             // 9
        sensor.AddObservation(gripper != null && gripper.HeldBall != null ? 1f : 0f);          // 10
        sensor.AddObservation(displacementX);                                                   // 11
        sensor.AddObservation(displacementZ);                                                   // 12
        sensor.AddObservation(heading);                                                         // 13
        sensor.AddObservation(normalizedSpeed);                                                 // 14
        sensor.AddObservation(normalizedTimeSinceDetection);                                    // 15
    }

    public override void OnActionReceived(ActionBuffers actions)
    {
        if (actions.ContinuousActions.Length < 3 || actions.DiscreteActions.Length < 1)
        {
            trackController?.Stop();
            LogConfigurationErrorOnce();
            return;
        }

        float gas = Mathf.Clamp(actions.ContinuousActions[0], -1f, 1f);
        float steering = Mathf.Clamp(actions.ContinuousActions[1], -1f, 1f);
        float cameraInput = Mathf.Clamp(actions.ContinuousActions[2], -1f, 1f);

        LastGasCommand = gas;
        LastSteeringCommand = steering;
        LastCameraCommand = cameraInput;

        trackController?.SetCommand(gas, steering);
        ApplyCameraAction(cameraInput);

        int gripperCommand = actions.DiscreteActions[0];
        switch (gripperCommand)
        {
            case 1:
                gripper?.Close();
                break;
            case 2:
                gripper?.Open();
                break;
        }
    }

    public override void Heuristic(in ActionBuffers actionsOut)
    {
        ActionSegment<float> continuousActions = actionsOut.ContinuousActions;
        ActionSegment<int> discreteActions = actionsOut.DiscreteActions;

        if (continuousActions.Length >= 3)
        {
            continuousActions[0] = Input.GetAxisRaw("Vertical");
            continuousActions[1] = Input.GetAxisRaw("Horizontal");

            float cameraInput = 0f;
            if (Input.GetKey(KeyCode.Q))
            {
                cameraInput -= 1f;
            }
            if (Input.GetKey(KeyCode.E))
            {
                cameraInput += 1f;
            }
            continuousActions[2] = cameraInput;
        }

        if (discreteActions.Length >= 1)
        {
            discreteActions[0] = Input.GetKey(KeyCode.Space)
                ? 1
                : Input.GetKey(KeyCode.R) ? 2 : 0;
        }
    }

    private void ApplyCameraAction(float cameraInput)
    {
        if (cameraPivot == null)
        {
            return;
        }

        cameraYaw = Mathf.Clamp(
            cameraYaw + cameraInput * cameraPanSpeed * Time.fixedDeltaTime,
            -cameraYawLimit,
            cameraYawLimit);

        cameraPivot.localRotation = cameraStartLocalRotation * Quaternion.Euler(0f, cameraYaw, 0f);
    }

    private void ResetObservationMemory()
    {
        lastKnownBallDirection = 0f;
        lastBallDetectionTime = Time.time;
    }

    private void ValidateReferences()
    {
        if (trackController == null)
        {
            Debug.LogError("RobotBrain requires the movement component on the robot root.", this);
        }
        if (virtualSensors == null)
        {
            Debug.LogError("RobotBrain requires a VirtualSensors component.", this);
        }
        if (yoloCamera == null)
        {
            Debug.LogError("RobotBrain requires a SimulatedYoloCamera component on a child camera.", this);
        }
        if (gripper == null)
        {
            Debug.LogError("RobotBrain requires a GripperController component.", this);
        }
        if (cameraPivot == null)
        {
            Debug.LogError("RobotBrain requires a camera pivot Transform.", this);
        }
    }

    private void LogConfigurationErrorOnce()
    {
        if (configurationErrorLogged)
        {
            return;
        }

        configurationErrorLogged = true;
        Debug.LogError(
            "RobotBrain expects 3 continuous actions and one discrete branch with size 3.",
            this);
    }

    protected override void OnDisable()
    {
        trackController?.Stop();
        base.OnDisable();
    }

    private void OnValidate()
    {
        cameraPanSpeed = Mathf.Max(0f, cameraPanSpeed);
        cameraYawLimit = Mathf.Clamp(cameraYawLimit, 1f, 180f);
        maxArenaDisplacement = Mathf.Max(0.01f, maxArenaDisplacement);
        maxRobotSpeed = Mathf.Max(0.01f, maxRobotSpeed);
        maxTimeSinceDetection = Mathf.Max(0.01f, maxTimeSinceDetection);
    }
}
