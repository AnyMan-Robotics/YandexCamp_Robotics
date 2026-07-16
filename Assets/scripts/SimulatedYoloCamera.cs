using UnityEngine;

[RequireComponent(typeof(Camera))]
public class SimulatedYoloCamera : MonoBehaviour
{
    [Header("Target")]
    [SerializeField] private Transform targetBall;

    [Header("Detection")]
    [SerializeField, Min(0.01f)] private float maxVisibleDistance = 2f;
    [SerializeField, Range(1f, 179f)] private float horizontalFieldOfView = 40f;
    [SerializeField] private LayerMask obstructionMask = ~0;
    [SerializeField] private bool enforceHorizontalFieldOfView = true;

    private readonly RaycastHit[] raycastHits = new RaycastHit[32];
    private Camera robotCamera;
    private Transform robotRoot;

    public bool BallVisible { get; private set; }
    public float HorizontalOffset { get; private set; }
    public float NormalizedDistance { get; private set; } = 1f;
    public float DistanceMeters { get; private set; }
    public Transform TargetBall => targetBall;

    private void Awake()
    {
        InitializeReferences();
        ConfigureCameraFieldOfView();
    }

    private void FixedUpdate()
    {
        RefreshDetection();
    }

    public void RefreshDetection()
    {
        InitializeReferences();

        BallVisible = false;
        HorizontalOffset = 0f;
        NormalizedDistance = 1f;
        DistanceMeters = 0f;

        if (robotCamera == null || targetBall == null)
        {
            return;
        }

        Vector3 cameraPosition = robotCamera.transform.position;
        Vector3 toBall = targetBall.position - cameraPosition;
        DistanceMeters = toBall.magnitude;

        if (DistanceMeters <= Mathf.Epsilon || DistanceMeters > maxVisibleDistance)
        {
            return;
        }

        Vector3 viewportPoint = robotCamera.WorldToViewportPoint(targetBall.position);
        bool insideViewport = viewportPoint.z > 0f &&
                              viewportPoint.x >= 0f && viewportPoint.x <= 1f &&
                              viewportPoint.y >= 0f && viewportPoint.y <= 1f;

        if (!insideViewport || IsOccluded(cameraPosition, toBall.normalized, DistanceMeters))
        {
            return;
        }

        BallVisible = true;
        HorizontalOffset = Mathf.Clamp(viewportPoint.x * 2f - 1f, -1f, 1f);
        NormalizedDistance = Mathf.Clamp01(DistanceMeters / maxVisibleDistance);
    }

    public void SetTarget(Transform newTarget)
    {
        targetBall = newTarget;
        RefreshDetection();
    }

    private bool IsOccluded(Vector3 origin, Vector3 direction, float distance)
    {
        int hitCount = Physics.RaycastNonAlloc(
            origin,
            direction,
            raycastHits,
            distance,
            obstructionMask,
            QueryTriggerInteraction.Ignore);

        for (int i = 0; i < hitCount; i++)
        {
            Collider hitCollider = raycastHits[i].collider;
            if (hitCollider == null)
            {
                continue;
            }

            Transform hitTransform = hitCollider.transform;
            if (hitTransform.IsChildOf(robotRoot) || hitTransform.IsChildOf(targetBall))
            {
                continue;
            }

            return true;
        }

        return false;
    }

    private void InitializeReferences()
    {
        if (robotCamera == null)
        {
            robotCamera = GetComponent<Camera>();
        }

        if (robotRoot == null)
        {
            Rigidbody robotRigidbody = GetComponentInParent<Rigidbody>();
            robotRoot = robotRigidbody != null ? robotRigidbody.transform : transform;
        }
    }

    private void ConfigureCameraFieldOfView()
    {
        if (!enforceHorizontalFieldOfView || robotCamera == null)
        {
            return;
        }

        float aspect = Mathf.Max(robotCamera.aspect, 0.001f);
        float halfHorizontalRadians = horizontalFieldOfView * Mathf.Deg2Rad * 0.5f;
        float verticalRadians = 2f * Mathf.Atan(Mathf.Tan(halfHorizontalRadians) / aspect);
        robotCamera.fieldOfView = verticalRadians * Mathf.Rad2Deg;
    }

    private void OnValidate()
    {
        maxVisibleDistance = Mathf.Max(0.01f, maxVisibleDistance);
        robotCamera = GetComponent<Camera>();
        ConfigureCameraFieldOfView();
    }

    private void OnDrawGizmosSelected()
    {
        if (targetBall == null)
        {
            return;
        }

        InitializeReferences();
        RefreshDetection();

        Gizmos.color = BallVisible ? Color.green : Color.red;
        Gizmos.DrawLine(transform.position, targetBall.position);
    }
}
