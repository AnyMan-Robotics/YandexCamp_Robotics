using UnityEngine;

/// <summary>
/// Симуляция ИК-датчика внутри клешни. Реагирует только на объект с targetTag (мяч).
/// </summary>
public class GripperInfraredSensor
{
    private readonly float distance;
    private readonly string targetTag;
    // Амплитуда +-джиттера порога срабатывания (Domain Randomization), 0 = джиттера нет.
    private readonly float thresholdAsymmetry;

    public bool HasBall { get; private set; }

    public GripperInfraredSensor() : this(0.08f, "TargetBall", 0f)
    {
    }

    public GripperInfraredSensor(float distance, string targetTag, float thresholdAsymmetry = 0f)
    {
        this.distance = distance;
        this.targetTag = targetTag;
        this.thresholdAsymmetry = thresholdAsymmetry;
    }

    public void Sense(Transform origin)
    {
        if (origin == null)
        {
            HasBall = false;
            return;
        }

        // Порог срабатывания дрожит на +-thresholdAsymmetry заново на КАЖДОМ считывании — имитирует
        // электрический шум/чувствительность к отражающей поверхности реального ИК-датчика, а не
        // разброс калибровки между экземплярами (тот был бы фиксирован на весь эпизод).
        float effectiveDistance = thresholdAsymmetry > 0f
            ? distance * (1f + Random.Range(-thresholdAsymmetry, thresholdAsymmetry))
            : distance;

        if (Physics.Raycast(origin.position, origin.forward, out RaycastHit hit, effectiveDistance))
        {
            // Возвращает true только если перед датчиком на расстоянии effectiveDistance находится мяч
            HasBall = hit.collider.CompareTag(targetTag);
        }
        else
        {
            HasBall = false;
        }

        Debug.DrawRay(origin.position, origin.forward * effectiveDistance, HasBall ? Color.magenta : Color.yellow);
    }
}
