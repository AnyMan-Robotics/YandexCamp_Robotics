using System;
using UnityEngine;

[DisallowMultipleComponent]
[RequireComponent(typeof(ROSBridge))]
public sealed class ROSKeyboardManipulatorController : MonoBehaviour
{
    [Serializable]
    public struct ArmPose
    {
        public string name;
        public float shoulderDegrees;
        public float elbowDegrees;
        public float wristDegrees;

        public ArmPose(
            string name,
            float shoulderDegrees,
            float elbowDegrees,
            float wristDegrees)
        {
            this.name = name;
            this.shoulderDegrees = shoulderDegrees;
            this.elbowDegrees = elbowDegrees;
            this.wristDegrees = wristDegrees;
        }
    }

    [Header("ROS bridge")]
    [SerializeField] private ROSBridge rosBridge;

    [Header("Joint keys")]
    [Tooltip("U/J increase/decrease shoulder angle.")]
    [SerializeField] private KeyCode shoulderPositiveKey = KeyCode.U;
    [SerializeField] private KeyCode shoulderNegativeKey = KeyCode.J;
    [Tooltip("I/K increase/decrease elbow angle.")]
    [SerializeField] private KeyCode elbowPositiveKey = KeyCode.I;
    [SerializeField] private KeyCode elbowNegativeKey = KeyCode.K;
    [Tooltip("O/L increase/decrease optional wrist angle.")]
    [SerializeField] private KeyCode wristPositiveKey = KeyCode.O;
    [SerializeField] private KeyCode wristNegativeKey = KeyCode.L;

    [Header("Gripper keys")]
    [SerializeField] private KeyCode closeGripperKey = KeyCode.G;
    [SerializeField] private KeyCode openGripperKey = KeyCode.H;

    [Header("Joint calibration")]
    [Min(1f)] [SerializeField] private float jointSpeedDegreesPerSecond = 30f;
    [Min(1f)] [SerializeField] private float jointPublishRateHz = 15f;
    [SerializeField] private Vector2 shoulderLimitsDegrees = new Vector2(0f, 180f);
    [SerializeField] private Vector2 elbowLimitsDegrees = new Vector2(0f, 180f);
    [SerializeField] private Vector2 wristLimitsDegrees = new Vector2(0f, 180f);
    [SerializeField] private Vector3 initialJointAnglesDegrees =
        new Vector3(90f, 90f, 90f);
    [Tooltip("Disabled by default to avoid an unexpected servo jump when Play Mode starts.")]
    [SerializeField] private bool publishInitialPoseOnStart;

    [Header("Preset keys")]
    [SerializeField] private KeyCode pose1Key = KeyCode.Alpha1;
    [SerializeField] private KeyCode pose2Key = KeyCode.Alpha2;
    [SerializeField] private KeyCode pose3Key = KeyCode.Alpha3;
    [Tooltip("Add only poses calibrated for your physical robot. Empty by default for servo safety.")]
    [SerializeField] private ArmPose[] poses = Array.Empty<ArmPose>();

    public float ShoulderDegrees { get; private set; }
    public float ElbowDegrees { get; private set; }
    public float WristDegrees { get; private set; }

    private float nextJointPublishTime;
    private bool directJointWarningPublished;

    private void Reset()
    {
        rosBridge = GetComponent<ROSBridge>();
    }

    private void Awake()
    {
        rosBridge ??= GetComponent<ROSBridge>();
        SetLocalJointAngles(
            initialJointAnglesDegrees.x,
            initialJointAnglesDegrees.y,
            initialJointAnglesDegrees.z);
    }

    private void Start()
    {
        if (publishInitialPoseOnStart)
        {
            PublishJointAngles();
        }
    }

    private void Update()
    {
        if (rosBridge == null || rosBridge.EmergencyStopActive)
        {
            return;
        }

        if (Input.GetKeyDown(closeGripperKey))
        {
            rosBridge.CloseGripper();
        }
        if (Input.GetKeyDown(openGripperKey))
        {
            rosBridge.OpenGripper();
        }

        bool poseSelected = TrySelectPose();
        float shoulderInput = ReadPair(
            shoulderPositiveKey,
            shoulderNegativeKey);
        float elbowInput = ReadPair(elbowPositiveKey, elbowNegativeKey);
        float wristInput = ReadPair(wristPositiveKey, wristNegativeKey);
        bool jointInputActive =
            !Mathf.Approximately(shoulderInput, 0f) ||
            !Mathf.Approximately(elbowInput, 0f) ||
            !Mathf.Approximately(wristInput, 0f);

        if (jointInputActive)
        {
            float step = jointSpeedDegreesPerSecond * Time.unscaledDeltaTime;
            SetLocalJointAngles(
                ShoulderDegrees + shoulderInput * step,
                ElbowDegrees + elbowInput * step,
                WristDegrees + wristInput * step);
        }

        if ((poseSelected || jointInputActive) &&
            Time.unscaledTime >= nextJointPublishTime)
        {
            PublishJointAngles();
        }
    }

    [ContextMenu("Publish current joint angles")]
    public void PublishJointAngles()
    {
        if (rosBridge == null)
        {
            return;
        }

        if (!rosBridge.DirectJointCommandsEnabled)
        {
            if (!directJointWarningPublished)
            {
                Debug.LogWarning(
                    "Direct joint keys require ROSBridge > Manipulator > " +
                    "Enable Direct Joint Topic and a robot-side subscriber " +
                    "for /cmd_arm_joints.",
                    this);
                directJointWarningPublished = true;
            }
            return;
        }

        directJointWarningPublished = false;
        rosBridge.PublishArmJointAngles(
            ShoulderDegrees,
            ElbowDegrees,
            WristDegrees);
        nextJointPublishTime = Time.unscaledTime + 1f / jointPublishRateHz;
    }

    public void SelectPose(int index)
    {
        if (poses == null || index < 0 || index >= poses.Length)
        {
            return;
        }

        ArmPose pose = poses[index];
        SetLocalJointAngles(
            pose.shoulderDegrees,
            pose.elbowDegrees,
            pose.wristDegrees);
        PublishJointAngles();
    }

    private bool TrySelectPose()
    {
        if (Input.GetKeyDown(pose1Key))
        {
            SelectPose(0);
            return true;
        }
        if (Input.GetKeyDown(pose2Key))
        {
            SelectPose(1);
            return true;
        }
        if (Input.GetKeyDown(pose3Key))
        {
            SelectPose(2);
            return true;
        }
        return false;
    }

    private void SetLocalJointAngles(
        float shoulderDegrees,
        float elbowDegrees,
        float wristDegrees)
    {
        ShoulderDegrees = ClampToRange(
            shoulderDegrees,
            shoulderLimitsDegrees);
        ElbowDegrees = ClampToRange(elbowDegrees, elbowLimitsDegrees);
        WristDegrees = ClampToRange(wristDegrees, wristLimitsDegrees);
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

    private static float ClampToRange(float value, Vector2 limits)
    {
        return Mathf.Clamp(
            value,
            Mathf.Min(limits.x, limits.y),
            Mathf.Max(limits.x, limits.y));
    }

    private void OnValidate()
    {
        jointSpeedDegreesPerSecond =
            Mathf.Max(1f, jointSpeedDegreesPerSecond);
        jointPublishRateHz = Mathf.Max(1f, jointPublishRateHz);
        initialJointAnglesDegrees = new Vector3(
            ClampToRange(initialJointAnglesDegrees.x, shoulderLimitsDegrees),
            ClampToRange(initialJointAnglesDegrees.y, elbowLimitsDegrees),
            ClampToRange(initialJointAnglesDegrees.z, wristLimitsDegrees));
    }
}
