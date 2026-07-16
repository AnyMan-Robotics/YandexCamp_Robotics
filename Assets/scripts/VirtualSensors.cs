using UnityEngine;

public class VirtualSensors : MonoBehaviour
{
    [Header("Sensor points")]
    [SerializeField] private Transform centerPoint;
    [SerializeField] private Transform leftIRPoint;
    [SerializeField] private Transform rightIRPoint;
    [SerializeField] private Transform gripperIRPoint;

    [Header("Ultrasonic sensor")]
    [SerializeField, Min(0.01f)] private float ultrasonicDistance = 2f;
    [SerializeField, Range(0f, 90f)] private float ultrasonicConeAngle = 30f;
    [SerializeField, Range(1, 15)] private int ultrasonicRayCount = 7;

    [Header("IR sensors")]
    [SerializeField, Min(0.01f)] private float obstacleIRDistance = 0.15f;
    [SerializeField, Min(0.01f)] private float gripperIRDistance = 0.08f;

    [Header("Filtering")]
    [SerializeField] private LayerMask sensorMask = ~0;
    [SerializeField] private string targetBallTag = "TargetBall";

    private readonly RaycastHit[] raycastHits = new RaycastHit[32];
    private Transform robotRoot;

    public float Ultrasonic { get; private set; } = 1f;
    public float LeftIR { get; private set; }
    public float RightIR { get; private set; }
    public float GripperIR { get; private set; }
    public GameObject DetectedBall { get; private set; }

    private void Awake()
    {
        EnsureRobotRoot();
    }

    private void FixedUpdate()
    {
        RefreshSensors();
    }

    public void RefreshSensors()
    {
        Ultrasonic = ReadUltrasonic();
        LeftIR = ReadObstacleIR(leftIRPoint) ? 1f : 0f;
        RightIR = ReadObstacleIR(rightIRPoint) ? 1f : 0f;
        DetectedBall = ReadGripperIR();
        GripperIR = DetectedBall != null ? 1f : 0f;
    }

    private float ReadUltrasonic()
    {
        if (centerPoint == null)
        {
            return 1f;
        }

        float nearestDistance = ultrasonicDistance;
        int rayCount = Mathf.Max(1, ultrasonicRayCount);

        for (int i = 0; i < rayCount; i++)
        {
            float t = rayCount == 1 ? 0.5f : i / (float)(rayCount - 1);
            float yaw = Mathf.Lerp(-ultrasonicConeAngle * 0.5f, ultrasonicConeAngle * 0.5f, t);
            Vector3 direction = Quaternion.AngleAxis(yaw, centerPoint.up) * centerPoint.forward;

            if (TryGetNearestHit(centerPoint.position, direction, ultrasonicDistance, false, out RaycastHit hit))
            {
                nearestDistance = Mathf.Min(nearestDistance, hit.distance);
            }
        }

        return Mathf.Clamp01(nearestDistance / ultrasonicDistance);
    }

    private bool ReadObstacleIR(Transform sensorPoint)
    {
        return sensorPoint != null &&
               TryGetNearestHit(sensorPoint.position, sensorPoint.forward, obstacleIRDistance, false, out _);
    }

    private GameObject ReadGripperIR()
    {
        return TryGetNearestTargetBallHit(out RaycastHit hit)
            ? GetTargetBall(hit.collider)
            : null;
    }

    private bool TryGetNearestTargetBallHit(out RaycastHit nearestHit)
    {
        nearestHit = default;
        if (gripperIRPoint == null)
        {
            return false;
        }

        int hitCount = Physics.RaycastNonAlloc(
            gripperIRPoint.position,
            gripperIRPoint.forward,
            raycastHits,
            gripperIRDistance,
            sensorMask,
            QueryTriggerInteraction.Collide);

        float nearestDistance = float.PositiveInfinity;

        for (int i = 0; i < hitCount; i++)
        {
            Collider hitCollider = raycastHits[i].collider;
            if (hitCollider == null || IsPartOfThisRobot(hitCollider.transform))
            {
                continue;
            }

            if (GetTargetBall(hitCollider) != null && raycastHits[i].distance < nearestDistance)
            {
                nearestDistance = raycastHits[i].distance;
                nearestHit = raycastHits[i];
            }
        }

        return nearestDistance < float.PositiveInfinity;
    }

    private bool TryGetNearestHit(
        Vector3 origin,
        Vector3 direction,
        float distance,
        bool includeTargetBall,
        out RaycastHit nearestHit)
    {
        int hitCount = Physics.RaycastNonAlloc(
            origin,
            direction,
            raycastHits,
            distance,
            sensorMask,
            QueryTriggerInteraction.Ignore);

        float nearestDistance = float.PositiveInfinity;
        nearestHit = default;

        for (int i = 0; i < hitCount; i++)
        {
            Collider hitCollider = raycastHits[i].collider;
            if (hitCollider == null || IsPartOfThisRobot(hitCollider.transform))
            {
                continue;
            }

            if (!includeTargetBall && GetTargetBall(hitCollider) != null)
            {
                continue;
            }

            if (raycastHits[i].distance < nearestDistance)
            {
                nearestDistance = raycastHits[i].distance;
                nearestHit = raycastHits[i];
            }
        }

        return nearestDistance < float.PositiveInfinity;
    }

    private bool IsPartOfThisRobot(Transform candidate)
    {
        EnsureRobotRoot();
        return candidate.IsChildOf(robotRoot);
    }

    private void EnsureRobotRoot()
    {
        if (robotRoot != null)
        {
            return;
        }

        Rigidbody robotRigidbody = GetComponentInParent<Rigidbody>();
        robotRoot = robotRigidbody != null ? robotRigidbody.transform : transform;
    }

    private GameObject GetTargetBall(Collider hitCollider)
    {
        Transform candidate = hitCollider.attachedRigidbody != null
            ? hitCollider.attachedRigidbody.transform
            : hitCollider.transform;

        while (candidate != null)
        {
            if (candidate.tag == targetBallTag)
            {
                return candidate.gameObject;
            }

            candidate = candidate.parent;
        }

        return null;
    }

    private void OnValidate()
    {
        ultrasonicDistance = Mathf.Max(0.01f, ultrasonicDistance);
        obstacleIRDistance = Mathf.Max(0.01f, obstacleIRDistance);
        gripperIRDistance = Mathf.Max(0.01f, gripperIRDistance);
        ultrasonicRayCount = Mathf.Max(1, ultrasonicRayCount);
    }

    private void OnDrawGizmos()
    {
        EnsureRobotRoot();
        DrawUltrasonicGizmos();
        DrawObstacleIRGizmo(leftIRPoint);
        DrawObstacleIRGizmo(rightIRPoint);
        DrawGripperIRGizmo();
    }

    private void DrawUltrasonicGizmos()
    {
        if (centerPoint == null)
        {
            return;
        }

        int rayCount = Mathf.Max(1, ultrasonicRayCount);
        for (int i = 0; i < rayCount; i++)
        {
            float t = rayCount == 1 ? 0.5f : i / (float)(rayCount - 1);
            float yaw = Mathf.Lerp(-ultrasonicConeAngle * 0.5f, ultrasonicConeAngle * 0.5f, t);
            Vector3 direction = Quaternion.AngleAxis(yaw, centerPoint.up) * centerPoint.forward;

            bool hasHit = TryGetNearestHit(
                centerPoint.position,
                direction,
                ultrasonicDistance,
                false,
                out RaycastHit hit);

            DrawSensorRay(centerPoint.position, direction, ultrasonicDistance, Color.yellow, hasHit, hit);
        }
    }

    private void DrawObstacleIRGizmo(Transform sensorPoint)
    {
        if (sensorPoint == null)
        {
            return;
        }

        bool hasHit = TryGetNearestHit(
            sensorPoint.position,
            sensorPoint.forward,
            obstacleIRDistance,
            false,
            out RaycastHit hit);

        DrawSensorRay(sensorPoint.position, sensorPoint.forward, obstacleIRDistance, Color.red, hasHit, hit);
    }

    private void DrawGripperIRGizmo()
    {
        if (gripperIRPoint == null)
        {
            return;
        }

        bool hasHit = TryGetNearestTargetBallHit(out RaycastHit hit);
        DrawSensorRay(
            gripperIRPoint.position,
            gripperIRPoint.forward,
            gripperIRDistance,
            Color.green,
            hasHit,
            hit);
    }

    private static void DrawSensorRay(
        Vector3 origin,
        Vector3 direction,
        float distance,
        Color clearColor,
        bool hasHit,
        RaycastHit hit)
    {
        Gizmos.color = hasHit ? Color.magenta : clearColor;
        Vector3 end = hasHit ? hit.point : origin + direction.normalized * distance;
        Gizmos.DrawLine(origin, end);

        if (hasHit)
        {
            Gizmos.DrawSphere(hit.point, Mathf.Max(0.005f, distance * 0.025f));
        }
    }
}
