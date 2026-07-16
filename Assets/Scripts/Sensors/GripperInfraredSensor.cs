using UnityEngine;

/// <summary>
/// Симуляция ИК-датчика внутри клешни. Реагирует только на объект с targetTag (мяч).
/// </summary>
public class GripperInfraredSensor
{
    private readonly float distance;
    private readonly string targetTag;

    public bool HasBall { get; private set; }

    public GripperInfraredSensor() : this(0.08f, "TargetBall")
    {
    }

    public GripperInfraredSensor(float distance, string targetTag)
    {
        this.distance = distance;
        this.targetTag = targetTag;
    }

    public void Sense(Transform origin)
    {
        if (origin == null)
        {
            HasBall = false;
            return;
        }

        if (Physics.Raycast(origin.position, origin.forward, out RaycastHit hit, distance))
        {
            // Возвращает true только если перед датчиком на расстоянии distance находится мяч
            HasBall = hit.collider.CompareTag(targetTag);
        }
        else
        {
            HasBall = false;
        }

        Debug.DrawRay(origin.position, origin.forward * distance, HasBall ? Color.magenta : Color.yellow);
    }
}
