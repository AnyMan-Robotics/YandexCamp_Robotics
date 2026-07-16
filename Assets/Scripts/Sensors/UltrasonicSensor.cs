using UnityEngine;

/// <summary>
/// Симуляция ультразвукового датчика (конус лучей веером).
/// Игнорирует объекты с тегом, переданным в конструкторе (обычно тег мяча).
/// </summary>
public class UltrasonicSensor
{
    private readonly float maxDistance;
    private readonly int rayCount;
    private readonly float coneAngle;
    private readonly string ignoreTag;

    public float Normalized { get; private set; } = 1f;

    public UltrasonicSensor() : this(3.0f, 5, 30f, "TargetBall")
    {
    }

    public UltrasonicSensor(float maxDistance, int rayCount, float coneAngle, string ignoreTag)
    {
        this.maxDistance = maxDistance;
        this.rayCount = rayCount;
        this.coneAngle = coneAngle;
        this.ignoreTag = ignoreTag;
    }

    public void Sense(Transform origin)
    {
        if (origin == null)
        {
            return;
        }

        float minDistance = maxDistance;
        float startAngle = -coneAngle / 2f;
        float angleStep = rayCount > 1 ? coneAngle / (rayCount - 1) : 0f;

        for (int i = 0; i < rayCount; i++)
        {
            float currentAngle = startAngle + (angleStep * i);
            // Поворачиваем луч относительно направления origin по оси Y
            Quaternion rayRotation = Quaternion.Euler(0, currentAngle, 0);
            Vector3 rayDirection = rayRotation * origin.forward;

            float visualDist = maxDistance;
            if (Physics.Raycast(origin.position, rayDirection, out RaycastHit hitInfo, maxDistance))
            {
                // Если луч попал в мяч — игнорируем его и проверяем другие лучи
                if (hitInfo.collider.CompareTag(ignoreTag))
                {
                    continue;
                }

                // Находим самое близкое препятствие среди всех лучей веера
                if (hitInfo.distance < minDistance)
                {
                    minDistance = hitInfo.distance;
                }

                visualDist = hitInfo.distance;
            }

            // Визуализация лучей в окне Scene (зеленый — свободно, красный — попадание)
            Debug.DrawRay(origin.position, rayDirection * visualDist, visualDist < maxDistance ? Color.red : Color.green);
        }

        // Нормализация: 0 — препятствие вплотную (0м), 1 — чисто (maxDistance или дальше)
        Normalized = Mathf.Clamp01(minDistance / maxDistance);
    }
}
