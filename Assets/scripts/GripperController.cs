using UnityEngine;

public class GripperController : MonoBehaviour
{
    [Header("References")]
    [SerializeField] private VirtualSensors sensors;
    [SerializeField] private Transform holdPoint;

    private GameObject heldBall;
    private Rigidbody heldRigidbody;
    private Transform originalParent;
    private bool originalIsKinematic;
    private Collider[] heldColliders;
    private bool[] originalColliderStates;

    public bool IsClosed { get; private set; }
    public GameObject HeldBall => heldBall;

    public void Close()
    {
        IsClosed = true;

        if (heldBall != null || sensors == null || holdPoint == null)
        {
            return;
        }

        sensors.RefreshSensors();
        GameObject detectedBall = sensors.DetectedBall;
        if (detectedBall == null)
        {
            return;
        }

        Rigidbody ballRigidbody = detectedBall.GetComponent<Rigidbody>();
        if (ballRigidbody == null)
        {
            Debug.LogWarning("The detected TargetBall needs a Rigidbody to be held.", detectedBall);
            return;
        }

        AttachBall(detectedBall, ballRigidbody);
    }

    public void Open()
    {
        IsClosed = false;
        ReleaseBall();
    }

    public void SetClosed(bool closed)
    {
        if (closed)
        {
            Close();
        }
        else
        {
            Open();
        }
    }

    public void Toggle()
    {
        SetClosed(!IsClosed);
    }

    private void AttachBall(GameObject ball, Rigidbody ballRigidbody)
    {
        heldBall = ball;
        heldRigidbody = ballRigidbody;
        originalParent = ball.transform.parent;
        originalIsKinematic = ballRigidbody.isKinematic;

        heldColliders = ball.GetComponentsInChildren<Collider>(true);
        originalColliderStates = new bool[heldColliders.Length];

        for (int i = 0; i < heldColliders.Length; i++)
        {
            originalColliderStates[i] = heldColliders[i].enabled;
            heldColliders[i].enabled = false;
        }

        ballRigidbody.linearVelocity = Vector3.zero;
        ballRigidbody.angularVelocity = Vector3.zero;
        ballRigidbody.isKinematic = true;

        // Preserve the ball's world scale when the imported model hierarchy
        // contains scaled transforms, then place it at the hold point.
        ball.transform.SetParent(holdPoint, true);
        ball.transform.position = holdPoint.position;
        ball.transform.rotation = holdPoint.rotation;
    }

    private void ReleaseBall()
    {
        if (heldBall == null)
        {
            return;
        }

        heldBall.transform.SetParent(originalParent, true);

        if (heldRigidbody != null)
        {
            heldRigidbody.isKinematic = originalIsKinematic;
        }

        if (heldColliders != null && originalColliderStates != null)
        {
            int count = Mathf.Min(heldColliders.Length, originalColliderStates.Length);
            for (int i = 0; i < count; i++)
            {
                if (heldColliders[i] != null)
                {
                    heldColliders[i].enabled = originalColliderStates[i];
                }
            }
        }

        heldBall = null;
        heldRigidbody = null;
        originalParent = null;
        heldColliders = null;
        originalColliderStates = null;
    }
}
