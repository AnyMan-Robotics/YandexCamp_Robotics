using UnityEngine;

public sealed class GripperController : MonoBehaviour
{
    public VirtualSensors sensors;
    public Transform holdPoint;
    public string targetBallTag = "TargetBall";
    [Min(0.01f)] public float fallbackGrabRadius = 0.12f;
    public bool autoGrabWhenDetected = false;

    [Header("Stable hold confirmation")]
    [Min(0.05f)] public float requiredStableHoldTime = 0.5f;
    [Min(0.001f)] public float maxHoldPointError = 0.03f;

    [Header("Testing")]
    public bool enableKeyboardTest = false;

    public bool IsClosed { get; private set; }
    public GameObject HeldBall { get; private set; }
    public float StableHoldTime { get; private set; }
    public float StableHoldProgress => Mathf.Clamp01(
        StableHoldTime / Mathf.Max(0.05f, requiredStableHoldTime));
    public bool IsHoldingBallStable =>
        HeldBall != null &&
        StableHoldTime + 0.0001f >= requiredStableHoldTime;

    private Rigidbody heldRigidbody;
    private Collider[] heldColliders;
    private bool[] colliderEnabledStates;
    private Transform originalParent;
    private Vector3 originalLocalScale;
    private bool originalIsKinematic;
    private bool originalUseGravity;

    private void Awake()
    {
        sensors ??= GetComponent<VirtualSensors>();
        holdPoint ??= transform.Find("HoldPoint");
    }

    private void Update()
    {
        if (!enableKeyboardTest)
        {
            return;
        }

        if (Input.GetKeyDown(KeyCode.G))
        {
            CloseGripper();
        }
        else if (Input.GetKeyDown(KeyCode.H))
        {
            OpenGripper();
        }
    }

    private void FixedUpdate()
    {
        UpdateStableHoldTimer();
    }


    public void SetClosed(bool closed)
    {
        if (closed)
        {
            CloseGripper();
        }
        else
        {
            OpenGripper();
        }
    }

    public void CloseGripper()
    {
        IsClosed = true;
        TryGrabDetectedBall();
    }

    public void OpenGripper()
    {
        IsClosed = false;
        ReleaseBall();
    }

    public bool TryGrabDetectedBall()
    {
        if (HeldBall != null || holdPoint == null)
        {
            return false;
        }

        GameObject candidate = sensors != null ? sensors.DetectedGripperBall : null;
        candidate ??= FindNearestBall();

        if (candidate == null)
        {
            return false;
        }

        GrabBall(candidate);
        return true;
    }

    public void ReleaseBall()
    {
        StableHoldTime = 0f;

        if (HeldBall == null)
        {
            return;
        }

        HeldBall.transform.SetParent(originalParent, true);
        HeldBall.transform.localScale = originalLocalScale;

        if (heldRigidbody != null)
        {
            heldRigidbody.isKinematic = originalIsKinematic;
            heldRigidbody.useGravity = originalUseGravity;
            heldRigidbody.linearVelocity = Vector3.zero;
            heldRigidbody.angularVelocity = Vector3.zero;
        }

        for (int i = 0; i < heldColliders.Length; i++)
        {
            if (heldColliders[i] != null)
            {
                heldColliders[i].enabled = colliderEnabledStates[i];
            }
        }

        HeldBall = null;
        heldRigidbody = null;
        heldColliders = null;
        colliderEnabledStates = null;
        originalParent = null;
        originalLocalScale = Vector3.one;
    }

    private void GrabBall(GameObject ball)
    {
        HeldBall = ball;
        StableHoldTime = 0f;
        originalParent = ball.transform.parent;
        originalLocalScale = ball.transform.localScale;
        heldRigidbody = ball.GetComponent<Rigidbody>();
        heldColliders = ball.GetComponentsInChildren<Collider>(true);
        colliderEnabledStates = new bool[heldColliders.Length];

        for (int i = 0; i < heldColliders.Length; i++)
        {
            colliderEnabledStates[i] = heldColliders[i].enabled;
            heldColliders[i].enabled = false;
        }

        if (heldRigidbody != null)
        {
            originalIsKinematic = heldRigidbody.isKinematic;
            originalUseGravity = heldRigidbody.useGravity;
            heldRigidbody.linearVelocity = Vector3.zero;
            heldRigidbody.angularVelocity = Vector3.zero;
            heldRigidbody.isKinematic = true;
            heldRigidbody.useGravity = false;
        }

        // Preserve world scale under the rover's imported model scale.
        ball.transform.SetParent(holdPoint, true);
        ball.transform.SetPositionAndRotation(holdPoint.position, holdPoint.rotation);
    }

    private void OnValidate()
    {
        fallbackGrabRadius = Mathf.Max(0.01f, fallbackGrabRadius);
        requiredStableHoldTime = Mathf.Max(0.05f, requiredStableHoldTime);
        maxHoldPointError = Mathf.Max(0.001f, maxHoldPointError);
    }

    private void UpdateStableHoldTimer()
    {
        if (HeldBall == null || holdPoint == null)
        {
            StableHoldTime = 0f;
            return;
        }

        float holdError = Vector3.Distance(
            HeldBall.transform.position,
            holdPoint.position);
        if (holdError <= maxHoldPointError)
        {
            StableHoldTime += Time.fixedDeltaTime;
        }
        else
        {
            StableHoldTime = 0f;
        }
    }

    private GameObject FindNearestBall()
    {
        Vector3 center = holdPoint != null ? holdPoint.position : transform.position;
        Collider[] overlaps = Physics.OverlapSphere(
            center,
            fallbackGrabRadius,
            ~0,
            QueryTriggerInteraction.Collide);

        float nearestDistance = float.PositiveInfinity;
        GameObject nearestBall = null;

        foreach (Collider overlap in overlaps)
        {
            if (overlap.gameObject.tag != targetBallTag)
            {
                continue;
            }

            GameObject ball = overlap.attachedRigidbody != null
                ? overlap.attachedRigidbody.gameObject
                : overlap.gameObject;
            float distance = (overlap.ClosestPoint(center) - center).sqrMagnitude;

            if (distance < nearestDistance)
            {
                nearestDistance = distance;
                nearestBall = ball;
            }
        }

        return nearestBall;
    }
}
