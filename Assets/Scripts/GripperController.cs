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

    public bool IsHoldingBall => isHoldingBall;

    private void Awake()
    {
        sensors = GetComponent<VirtualSensors>();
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
    }

    private void FixedUpdate()
    {
        // Захват — не решение политики, а автоматика клешни по ИК-датчику: закрывается сама,
        // как только в захвате появляется мяч. Точная копия независимого ROS-узла
        // unity_gripper_ir_team2.py, который на реальном роботе управляет клешнёй по IR_M в
        // обход всех решений политики. Обратного (авто-открытие) намеренно нет: мяч в захвате
        // кинематически прибит к holdPoint ниже, поэтому сенсор физически не может "отпустить"
        // сам — единственный путь разжать клешню в течение эпизода отсутствует, а нужен он и не
        // был: удержание мяча — это терминальное условие успеха (см. RobotBrain.CalculateRewards),
        // эпизод завершается раньше, чем мог бы понадобиться отпуск. Между эпизодами клешня
        // безусловно сбрасывается через ForceRelease() (RobotBrain.OnEpisodeBegin).
        if (sensors != null && !isHoldingBall && sensors.GripperHasBall)
        {
            TryGrabBall();
        }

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
}
