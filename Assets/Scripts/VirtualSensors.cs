using UnityEngine;

public sealed class VirtualSensors : MonoBehaviour
{
    [Header("Sensor anchors")]
    public Transform centerPoint;
    public Transform leftIRPoint;
    public Transform rightIRPoint;
    public Transform gripperIRPoint;

    [Header("Ranges")]
    [Min(0.01f)] public float ultrasonicRange = 3f;
    [Range(1, 15)] public int ultrasonicRayCount = 5;
    [Range(0f, 60f)] public float ultrasonicConeAngle = 30f;
    [Min(0.01f)] public float obstacleIRRange = 0.15f;
    [Min(0.01f)] public float gripperIRRange = 0.08f;
    public LayerMask sensorMask = ~0;
    public string targetBallTag = "TargetBall";
    public bool drawDebugRays = true;

    public float UltrasonicNormalized { get; private set; } = 1f;
    public int LeftIR { get; private set; }
    public int RightIR { get; private set; }
    public int GripperIR { get; private set; }
    public GameObject DetectedGripperBall { get; private set; }

    private void Awake()
    {
        ResolveAnchors();
    }

    private void FixedUpdate()
    {
        SampleSensors();
    }

    public void SampleSensors()
    {
        ResolveAnchors();

        UltrasonicNormalized = SampleUltrasonic();
        LeftIR = SampleObstacleIR(leftIRPoint) ? 1 : 0;
        RightIR = SampleObstacleIR(rightIRPoint) ? 1 : 0;
        DetectedGripperBall = SampleGripperIR();
        GripperIR = DetectedGripperBall != null ? 1 : 0;
    }

    private float SampleUltrasonic()
    {
        if (centerPoint == null)
        {
            return 1f;
        }

        float shortestDistance = ultrasonicRange;
        int rayCount = Mathf.Max(1, ultrasonicRayCount);

        for (int i = 0; i < rayCount; i++)
        {
            float t = rayCount == 1 ? 0.5f : i / (float)(rayCount - 1);
            float angle = Mathf.Lerp(-ultrasonicConeAngle * 0.5f, ultrasonicConeAngle * 0.5f, t);
            Vector3 direction = Quaternion.AngleAxis(angle, centerPoint.up) * centerPoint.forward;

            if (TryGetNearestHit(centerPoint.position, direction, ultrasonicRange, true, out RaycastHit hit))
            {
                shortestDistance = Mathf.Min(shortestDistance, hit.distance);
            }

            DrawRay(centerPoint.position, direction, ultrasonicRange, shortestDistance < ultrasonicRange);
        }

        return Mathf.Clamp01(shortestDistance / ultrasonicRange);
    }

    private bool SampleObstacleIR(Transform anchor)
    {
        if (anchor == null)
        {
            return false;
        }

        bool detected = TryGetNearestHit(anchor.position, anchor.forward, obstacleIRRange, true, out _);
        DrawRay(anchor.position, anchor.forward, obstacleIRRange, detected);
        return detected;
    }

    private GameObject SampleGripperIR()
    {
        if (gripperIRPoint == null)
        {
            return null;
        }

        RaycastHit[] hits = Physics.RaycastAll(
            gripperIRPoint.position,
            gripperIRPoint.forward,
            gripperIRRange,
            sensorMask,
            QueryTriggerInteraction.Collide);

        float nearestDistance = float.PositiveInfinity;
        GameObject nearestBall = null;

        foreach (RaycastHit hit in hits)
        {
            if (IsSelf(hit.transform) || !HasTargetBallTag(hit.collider))
            {
                continue;
            }

            if (hit.distance < nearestDistance)
            {
                nearestDistance = hit.distance;
                nearestBall = hit.rigidbody != null ? hit.rigidbody.gameObject : hit.collider.gameObject;
            }
        }

        DrawRay(gripperIRPoint.position, gripperIRPoint.forward, gripperIRRange, nearestBall != null);
        return nearestBall;
    }

    private bool TryGetNearestHit(
        Vector3 origin,
        Vector3 direction,
        float range,
        bool ignoreTargetBall,
        out RaycastHit nearestHit)
    {
        RaycastHit[] hits = Physics.RaycastAll(
            origin,
            direction,
            range,
            sensorMask,
            QueryTriggerInteraction.Ignore);

        float nearestDistance = float.PositiveInfinity;
        nearestHit = default;
        bool found = false;

        foreach (RaycastHit hit in hits)
        {
            if (IsSelf(hit.transform) || (ignoreTargetBall && HasTargetBallTag(hit.collider)))
            {
                continue;
            }

            if (hit.distance < nearestDistance)
            {
                nearestDistance = hit.distance;
                nearestHit = hit;
                found = true;
            }
        }

        return found;
    }

    private bool IsSelf(Transform hitTransform)
    {
        return hitTransform == transform || hitTransform.IsChildOf(transform);
    }

    private bool HasTargetBallTag(Collider candidate)
    {
        return candidate != null && candidate.gameObject.tag == targetBallTag;
    }

    private void ResolveAnchors()
    {
        centerPoint ??= transform.Find("CenterPoint");
        leftIRPoint ??= transform.Find("LeftIRPoint");
        rightIRPoint ??= transform.Find("RightIRPoint");
        gripperIRPoint ??= transform.Find("GripperIRPoint");
    }

    private void DrawRay(Vector3 origin, Vector3 direction, float range, bool detected)
    {
        if (drawDebugRays)
        {
            Debug.DrawRay(origin, direction * range, detected ? Color.red : Color.green);
        }
    }
}
