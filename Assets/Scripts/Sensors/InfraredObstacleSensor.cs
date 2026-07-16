using UnityEngine;

/// <summary>
/// Симуляция ИК-датчика препятствий (короткий одиночный луч).
/// Используется как для левого, так и для правого борта — по одному экземпляру на каждый.
/// </summary>
public class InfraredObstacleSensor
{
    private readonly float distance;

    public bool ObstacleDetected { get; private set; }

    public InfraredObstacleSensor() : this(0.15f)
    {
    }

    public InfraredObstacleSensor(float distance)
    {
        this.distance = distance;
    }

    public void Sense(Transform origin)
    {
        if (origin == null)
        {
            ObstacleDetected = false;
            return;
        }

        ObstacleDetected = Physics.Raycast(origin.position, origin.forward, distance);
        Debug.DrawRay(origin.position, origin.forward * distance, ObstacleDetected ? Color.red : Color.blue);
    }
}
