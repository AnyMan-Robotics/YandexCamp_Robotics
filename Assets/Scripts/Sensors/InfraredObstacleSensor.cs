using UnityEngine;

/// <summary>
/// Симуляция ИК-датчика препятствий (короткий одиночный луч).
/// Используется как для левого, так и для правого борта — по одному экземпляру на каждый.
/// </summary>
public class InfraredObstacleSensor
{
    private readonly float distance;
    // Амплитуда +-джиттера порога срабатывания (Domain Randomization), 0 = джиттера нет.
    private readonly float thresholdAsymmetry;

    public bool ObstacleDetected { get; private set; }

    public InfraredObstacleSensor() : this(0.15f, 0f)
    {
    }

    public InfraredObstacleSensor(float distance, float thresholdAsymmetry = 0f)
    {
        this.distance = distance;
        this.thresholdAsymmetry = thresholdAsymmetry;
    }

    public void Sense(Transform origin)
    {
        if (origin == null)
        {
            ObstacleDetected = false;
            return;
        }

        // Порог срабатывания дрожит на +-thresholdAsymmetry заново на КАЖДОМ считывании — имитирует
        // электрический шум/чувствительность к отражающей поверхности реального ИК-датчика, а не
        // разброс калибровки между экземплярами (тот был бы фиксирован на весь эпизод).
        float effectiveDistance = thresholdAsymmetry > 0f
            ? distance * (1f + Random.Range(-thresholdAsymmetry, thresholdAsymmetry))
            : distance;

        ObstacleDetected = Physics.Raycast(origin.position, origin.forward, effectiveDistance);
        Debug.DrawRay(origin.position, origin.forward * effectiveDistance, ObstacleDetected ? Color.red : Color.blue);
    }
}
