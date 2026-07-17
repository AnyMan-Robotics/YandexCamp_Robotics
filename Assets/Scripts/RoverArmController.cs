using System.Collections.Generic;
using UnityEngine;

[DefaultExecutionOrder(-50)]
public sealed class RoverArmController : MonoBehaviour
{
    [Header("Rig parts (resolved automatically by name)")]
    public Rigidbody chassisBody;
    public Transform shoulder;
    public Transform elbow;
    public Transform wrist;
    public Transform leftJaw;
    public Transform rightJaw;
    public Transform holdPoint;
    public Transform gripperSensorPoint;
    public GripperController gripperController;

    [Header("Arm position drives")]
    [Min(0f)] public float armSpring = 60f;
    [Min(0f)] public float armDamper = 18f;
    [Range(0f, 1f)] public float gravityCompensation = 0.95f;
    [Min(1f)] public float targetSpeedDegrees = 55f;
    public Vector2 shoulderLimits = new Vector2(-45f, 55f);
    public Vector2 elbowLimits = new Vector2(-70f, 75f);
    public Vector2 wristLimits = new Vector2(-45f, 45f);

    [Header("Gripper position drives")]
    [Min(0f)] public float jawSpring = 35f;
    [Min(0f)] public float jawDamper = 10f;
    [Range(0f, 35f)] public float jawCloseAngle = 20f;

    [Header("Fixed forward mount")]
    [Tooltip("Keeps the arm and open gripper rigidly attached to the rover. No arm physics or gravity is created.")]
    public bool fixedForwardMount = true;

    [Header("Keyboard test")]
    [Tooltip("U/J: shoulder, I/K: elbow, O/L: wrist. 1/2/3: presets. G/H: close/open gripper.")]
    public bool enableKeyboardTest = true;

    public float ShoulderTarget { get; private set; }
    public float ElbowTarget { get; private set; }
    public float WristTarget { get; private set; }
    public bool IsConfigured { get; private set; }

    private readonly HingeJoint[] armJoints = new HingeJoint[3];
    private readonly HingeJoint[] jawJoints = new HingeJoint[2];
    private bool gripperClosed;

    private void Awake()
    {
        ResolveReferences();
    }

    private void Start()
    {
        if (fixedForwardMount)
        {
            ConfigureFixedMount();
            return;
        }

        ConfigurePhysicalRig();
    }

    private void Update()
    {
        if (fixedForwardMount || !enableKeyboardTest || !IsConfigured)
        {
            return;
        }

        float step = targetSpeedDegrees * Time.deltaTime;
        ShoulderTarget += ReadPair(KeyCode.U, KeyCode.J) * step;
        ElbowTarget += ReadPair(KeyCode.I, KeyCode.K) * step;
        WristTarget += ReadPair(KeyCode.O, KeyCode.L) * step;
        ClampTargets();

        if (Input.GetKeyDown(KeyCode.Alpha1))
        {
            SetPreset(0);
        }
        else if (Input.GetKeyDown(KeyCode.Alpha2))
        {
            SetPreset(1);
        }
        else if (Input.GetKeyDown(KeyCode.Alpha3))
        {
            SetPreset(2);
        }

        if (Input.GetKeyDown(KeyCode.G))
        {
            SetGripperClosed(true);
        }
        else if (Input.GetKeyDown(KeyCode.H))
        {
            SetGripperClosed(false);
        }
    }

    private void FixedUpdate()
    {
        if (fixedForwardMount || !IsConfigured)
        {
            return;
        }

        for (int i = 0; i < armJoints.Length; i++)
        {
            ApplyGravityCompensation(armJoints[i], gravityCompensation);
        }
        for (int i = 0; i < jawJoints.Length; i++)
        {
            ApplyGravityCompensation(jawJoints[i], gravityCompensation);
        }

        ApplyPositionDrive(armJoints[0], ShoulderTarget, armSpring, armDamper);
        ApplyPositionDrive(armJoints[1], ElbowTarget, armSpring, armDamper);
        ApplyPositionDrive(armJoints[2], WristTarget, armSpring, armDamper);

        float jawTarget = gripperClosed ? jawCloseAngle : 0f;
        ApplyPositionDrive(jawJoints[0], jawTarget, jawSpring, jawDamper);
        ApplyPositionDrive(jawJoints[1], -jawTarget, jawSpring, jawDamper);
    }

    public void SetJointTargets(float shoulderDegrees, float elbowDegrees, float wristDegrees)
    {
        ShoulderTarget = shoulderDegrees;
        ElbowTarget = elbowDegrees;
        WristTarget = wristDegrees;
        ClampTargets();
    }

    public void SetPreset(int preset)
    {
        switch (preset)
        {
            case 0:
                // Raised inspection pose.
                SetJointTargets(-35f, 30f, 0f);
                break;
            case 1:
                // Stable middle pose.
                SetJointTargets(-15f, 10f, 0f);
                break;
            case 2:
                // Low forward reach.
                SetJointTargets(20f, -20f, 5f);
                break;
            default:
                Debug.LogWarning($"Unknown arm preset {preset}. Use 0, 1, or 2.", this);
                break;
        }
    }

    public void SetGripperClosed(bool closed)
    {
        if (fixedForwardMount)
        {
            gripperClosed = false;
            if (gripperController != null)
            {
                                gripperController.autoGrabWhenDetected = false;
                if (!closed)
                {
                    gripperController.OpenGripper();
                }
            }
            return;
        }

        gripperClosed = closed;
        if (gripperController != null)
        {
            gripperController.SetClosed(closed);
        }
    }

    private void ConfigureFixedMount()
    {
        ResolveReferences();
        if (shoulder == null || elbow == null || wrist == null ||
            leftJaw == null || rightJaw == null)
        {
            Debug.LogError("Fixed rover gripper could not be configured: one or more named parts are missing.", this);
            return;
        }

        Transform[] fixedParts = { shoulder, elbow, wrist, leftJaw, rightJaw };
        foreach (Transform part in fixedParts)
        {
            Rigidbody body = part.GetComponent<Rigidbody>();
            if (body != null)
            {
                body.linearVelocity = Vector3.zero;
                body.angularVelocity = Vector3.zero;
                body.useGravity = false;
                body.isKinematic = true;
                body.constraints = RigidbodyConstraints.FreezeAll;
            }

            Joint[] joints = part.GetComponents<Joint>();
            foreach (Joint joint in joints)
            {
                Destroy(joint);
            }
        }

        Transform gripperRoot = leftJaw.parent != null && leftJaw.parent == rightJaw.parent
            ? leftJaw.parent
            : wrist;
        if (holdPoint != null)
        {
            holdPoint.SetParent(gripperRoot, true);
        }
        if (gripperSensorPoint != null)
        {
            gripperSensorPoint.SetParent(gripperRoot, true);
        }

        SetJointTargets(0f, 0f, 0f);
        gripperClosed = false;
        if (gripperController != null)
        {
                        gripperController.autoGrabWhenDetected = false;
            gripperController.OpenGripper();
        }
        IsConfigured = true;
    }

    private void ConfigurePhysicalRig()
    {
        if (IsConfigured)
        {
            return;
        }

        ResolveReferences();
        if (chassisBody == null || shoulder == null || elbow == null || wrist == null ||
            leftJaw == null || rightJaw == null)
        {
            Debug.LogError("Rover arm rig could not be built: one or more named parts are missing.", this);
            return;
        }

        Collider[] chassisColliders = chassisBody.GetComponentsInChildren<Collider>(true);

        Renderer shoulderRenderer = shoulder.GetComponent<Renderer>();
        Renderer elbowRenderer = elbow.GetComponent<Renderer>();
        Renderer wristRenderer = wrist.GetComponent<Renderer>();
        Renderer handRenderer = FindDescendant(transform, "Circle.002")?.GetComponent<Renderer>();
        Renderer leftJawRenderer = leftJaw.GetComponent<Renderer>();
        Renderer rightJawRenderer = rightJaw.GetComponent<Renderer>();

        if (shoulderRenderer == null || elbowRenderer == null || wristRenderer == null ||
            leftJawRenderer == null || rightJawRenderer == null)
        {
            Debug.LogError("Rover arm rig requires renderers on every moving part.", this);
            return;
        }

        // Dynamic rigidbodies must not inherit the rover model's import scale.
        // Detaching preserves the exact world pose and lets joints, rather than parenting,
        // carry the weight of every link.
        DetachPreservingWorldPose(shoulder);
        DetachPreservingWorldPose(elbow);
        DetachPreservingWorldPose(wrist);
        DetachPreservingWorldPose(leftJaw);
        DetachPreservingWorldPose(rightJaw);

        Rigidbody shoulderBody = ConfigureBody(shoulder, 0.24f);
        Rigidbody elbowBody = ConfigureBody(elbow, 0.20f);
        Rigidbody wristBody = ConfigureBody(wrist, 0.14f);
        Rigidbody leftJawBody = ConfigureBody(leftJaw, 0.035f);
        Rigidbody rightJawBody = ConfigureBody(rightJaw, 0.035f);

        Vector3 shoulderCenter = shoulderRenderer.bounds.center;
        Vector3 elbowCenter = elbowRenderer.bounds.center;
        Vector3 wristCenter = wristRenderer.bounds.center;
        Vector3 chainDirection = (elbowCenter - shoulderCenter).normalized;
        float firstSpacing = Mathf.Max(0.02f, Vector3.Distance(shoulderCenter, elbowCenter));
        Vector3 shoulderAnchor = shoulderCenter - chainDirection * (firstSpacing * 0.55f);
        Vector3 elbowAnchor = (shoulderCenter + elbowCenter) * 0.5f;
        Vector3 wristAnchor = (elbowCenter + wristCenter) * 0.5f;
        Vector3 hingeWorldAxis = chassisBody.transform.right;

        armJoints[0] = ConfigureHinge(
            shoulder, chassisBody, shoulderAnchor, hingeWorldAxis, shoulderLimits);
        armJoints[1] = ConfigureHinge(
            elbow, shoulderBody, elbowAnchor, hingeWorldAxis, elbowLimits);
        armJoints[2] = ConfigureHinge(
            wrist, elbowBody, wristAnchor, hingeWorldAxis, wristLimits);

        Vector3 handCenter = handRenderer != null ? handRenderer.bounds.center : wristCenter;
        Vector3 leftAnchor = (handCenter + leftJawRenderer.bounds.center) * 0.5f;
        Vector3 rightAnchor = (handCenter + rightJawRenderer.bounds.center) * 0.5f;
        Vector2 jawLimits = new Vector2(-30f, 30f);

        jawJoints[0] = ConfigureHinge(
            leftJaw, wristBody, leftAnchor, hingeWorldAxis, jawLimits);
        jawJoints[1] = ConfigureHinge(
            rightJaw, wristBody, rightAnchor, hingeWorldAxis, jawLimits);

        Collider[] armColliders =
        {
            shoulder.GetComponent<Collider>(),
            elbow.GetComponent<Collider>(),
            wrist.GetComponent<Collider>(),
            leftJaw.GetComponent<Collider>(),
            rightJaw.GetComponent<Collider>()
        };
        IgnoreInternalCollisions(chassisColliders, armColliders);

        Vector3 gripCenter = (leftJawRenderer.bounds.center + rightJawRenderer.bounds.center) * 0.5f;
        if (holdPoint != null)
        {
            holdPoint.SetParent(wrist, true);
            holdPoint.position = gripCenter;
        }

        if (gripperSensorPoint != null)
        {
            gripperSensorPoint.SetParent(wrist, true);
            gripperSensorPoint.position = gripCenter;
        }

        SetJointTargets(0f, 0f, 0f);
        gripperClosed = false;
        IsConfigured = true;
    }

    private void ResolveReferences()
    {
        if (chassisBody == null)
        {
            chassisBody = GetComponent<Rigidbody>();
        }
        if (shoulder == null)
        {
            shoulder = FindDescendant(transform, "Circle.001");
        }
        if (elbow == null)
        {
            elbow = FindDescendant(transform, "Circle.005");
        }
        if (wrist == null)
        {
            wrist = FindDescendant(transform, "Cube.003");
        }
        if (leftJaw == null)
        {
            leftJaw = FindDescendant(transform, "Circle.003");
        }
        if (rightJaw == null)
        {
            rightJaw = FindDescendant(transform, "Circle.004");
        }
        if (holdPoint == null)
        {
            holdPoint = FindDescendant(transform, "HoldPoint");
        }
        if (gripperSensorPoint == null)
        {
            gripperSensorPoint = FindDescendant(transform, "TargetIrInClawPoint");
        }
        if (gripperController == null)
        {
            gripperController = GetComponent<GripperController>();
        }
    }

    private static Transform FindDescendant(Transform root, string objectName)
    {
        foreach (Transform child in root)
        {
            if (child.name == objectName)
            {
                return child;
            }

            Transform found = FindDescendant(child, objectName);
            if (found != null)
            {
                return found;
            }
        }

        return null;
    }

    private static void DetachPreservingWorldPose(Transform part)
    {
        part.SetParent(null, true);
    }

    private static Rigidbody ConfigureBody(Transform part, float mass)
    {
        Rigidbody body = part.GetComponent<Rigidbody>();
        if (body == null)
        {
            body = part.gameObject.AddComponent<Rigidbody>();
        }

        body.mass = mass;
        body.useGravity = true;
        body.isKinematic = false;
        body.interpolation = RigidbodyInterpolation.Interpolate;
        body.collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;
        body.linearDamping = 0.15f;
        body.angularDamping = 2.5f;
        body.maxAngularVelocity = 25f;
        body.solverIterations = 20;
        body.solverVelocityIterations = 8;
        body.sleepThreshold = 0f;

        if (part.GetComponent<Collider>() == null)
        {
            MeshFilter filter = part.GetComponent<MeshFilter>();
            BoxCollider collider = part.gameObject.AddComponent<BoxCollider>();
            if (filter != null && filter.sharedMesh != null)
            {
                collider.center = filter.sharedMesh.bounds.center;
                collider.size = filter.sharedMesh.bounds.size;
            }
        }

        return body;
    }

    private static HingeJoint ConfigureHinge(
        Transform part,
        Rigidbody connectedBody,
        Vector3 worldAnchor,
        Vector3 worldAxis,
        Vector2 limits)
    {
        HingeJoint joint = part.GetComponent<HingeJoint>();
        if (joint == null)
        {
            joint = part.gameObject.AddComponent<HingeJoint>();
        }

        joint.connectedBody = connectedBody;
        joint.autoConfigureConnectedAnchor = false;
        joint.anchor = part.InverseTransformPoint(worldAnchor);
        joint.connectedAnchor = connectedBody.transform.InverseTransformPoint(worldAnchor);
        joint.axis = part.InverseTransformDirection(worldAxis).normalized;
        joint.enableCollision = false;
        joint.enablePreprocessing = true;
        JointLimits jointLimits = joint.limits;
        jointLimits.min = limits.x;
        jointLimits.max = limits.y;
        joint.limits = jointLimits;
        joint.useLimits = true;
        joint.useSpring = false;
        joint.useMotor = false;
        return joint;
    }

    private static void ApplyPositionDrive(
        HingeJoint joint,
        float target,
        float springStrength,
        float damping)
    {
        if (joint == null)
        {
            return;
        }

        JointSpring drive = joint.spring;
        drive.targetPosition = target;
        drive.spring = springStrength;
        drive.damper = damping;
        joint.spring = drive;
        joint.useMotor = false;
        joint.useSpring = true;

        Rigidbody body = joint.GetComponent<Rigidbody>();
        if (body != null)
        {
            body.WakeUp();
        }
    }

    private static void ApplyGravityCompensation(HingeJoint joint, float compensation)
    {
        if (joint == null || compensation <= 0f)
        {
            return;
        }

        Rigidbody body = joint.GetComponent<Rigidbody>();
        if (body == null || !body.useGravity)
        {
            return;
        }

        body.AddForce(
            -Physics.gravity * body.mass * Mathf.Clamp01(compensation),
            ForceMode.Force);
    }


    private static void IgnoreInternalCollisions(Collider[] chassis, Collider[] arm)
    {
        foreach (Collider chassisCollider in chassis)
        {
            if (chassisCollider == null)
            {
                continue;
            }

            foreach (Collider armCollider in arm)
            {
                if (armCollider != null)
                {
                    Physics.IgnoreCollision(chassisCollider, armCollider, true);
                }
            }
        }

        for (int i = 0; i < arm.Length; i++)
        {
            if (arm[i] == null)
            {
                continue;
            }

            for (int j = i + 1; j < arm.Length; j++)
            {
                if (arm[j] != null)
                {
                    Physics.IgnoreCollision(arm[i], arm[j], true);
                }
            }
        }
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

    private void ClampTargets()
    {
        ShoulderTarget = Mathf.Clamp(ShoulderTarget, shoulderLimits.x, shoulderLimits.y);
        ElbowTarget = Mathf.Clamp(ElbowTarget, elbowLimits.x, elbowLimits.y);
        WristTarget = Mathf.Clamp(WristTarget, wristLimits.x, wristLimits.y);
    }
}
