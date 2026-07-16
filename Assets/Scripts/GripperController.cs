using UnityEngine;

[RequireComponent(typeof(VirtualSensors))]
public class GripperController : MonoBehaviour
{
    [Header("Gripper Setup")]
    [SerializeField] private Transform holdPoint;
    [SerializeField] private string ballTag = "TargetBall";

    private VirtualSensors sensors;
    private Rigidbody heldBallRigidbody;
    private Collider heldBallCollider;
    private bool isHoldingBall;
    private int pendingCommand; // 0 = стоять, 1 = закрыть/схватить, 2 = открыть/отпустить

    public bool IsHoldingBall => isHoldingBall;

    private void Awake()
    {
        sensors = GetComponent<VirtualSensors>();
    }

    /// <summary>
    /// Команда клешне от ИИ-агента (RobotBrain.OnActionReceived) или другого контроллера.
    /// 0 = стоять, 1 = попытаться схватить мяч, 2 = отпустить мяч.
    /// </summary>
    public void SetGripCommand(int command)
    {
        pendingCommand = command;
    }

    /// <summary>
    /// Безусловно отпускает мяч и сбрасывает состояние клешни.
    /// Используется при пересоздании сцены/эпизода (RobotBrain.OnEpisodeBegin),
    /// чтобы не унаследовать "удержание" мяча из предыдущего эпизода.
    /// </summary>
    public void ForceRelease()
    {
        if (heldBallRigidbody != null)
        {
            heldBallRigidbody.isKinematic = false;
        }

        if (heldBallCollider != null)
        {
            heldBallCollider.enabled = true;
        }

        heldBallRigidbody = null;
        heldBallCollider = null;
        isHoldingBall = false;
        pendingCommand = 0;
    }

    private void Update()
    {
        if (sensors == null)
        {
            return;
        }

        if (pendingCommand == 1 && !isHoldingBall && sensors.GripperHasBall)
        {
            TryGrabBall();
        }
        else if (pendingCommand == 2 && isHoldingBall)
        {
            ReleaseBall();
        }
    }

    private void FixedUpdate()
    {
        // Мяч НЕ делаем дочерним объектом робота: Rigidbody-ребёнок под Rigidbody-родителем
        // не поддерживается физикой Unity и вызывает дрожание. Вместо этого "ведём" мяч
        // вручную через MovePosition/MoveRotation, оставляя его top-level объектом.
        if (isHoldingBall && heldBallRigidbody != null && holdPoint != null)
        {
            heldBallRigidbody.MovePosition(holdPoint.position);
            heldBallRigidbody.MoveRotation(holdPoint.rotation);
        }
    }

    private void TryGrabBall()
    {
        if (holdPoint == null)
        {
            return;
        }

        Collider[] overlaps = Physics.OverlapSphere(holdPoint.position, 0.08f);
        foreach (var overlap in overlaps)
        {
            if (!overlap.CompareTag(ballTag))
            {
                continue;
            }
            
            heldBallRigidbody = overlap.attachedRigidbody;
            if (heldBallRigidbody == null)
            {
                continue;
            }

            heldBallCollider = overlap;
            heldBallRigidbody.isKinematic = true;
            heldBallCollider.enabled = false;
            heldBallRigidbody.MovePosition(holdPoint.position);
            heldBallRigidbody.MoveRotation(holdPoint.rotation);
            isHoldingBall = true;
            return;
        }
    }

    private void ReleaseBall()
    {
        if (heldBallRigidbody == null)
        {
            isHoldingBall = false;
            return;
        }

        heldBallRigidbody.isKinematic = false;
        if (heldBallCollider != null)
        {
            heldBallCollider.enabled = true;
        }

        heldBallRigidbody = null;
        heldBallCollider = null;
        isHoldingBall = false;
    }
}
