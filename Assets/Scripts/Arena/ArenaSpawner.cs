using Unity.MLAgents;
using UnityEngine;

/// <summary>
/// Раскладывает сеть из rows×columns копий префаба арены на сцене при старте — для
/// параллельного обучения нескольких роботов одновременно в одном инстансе Unity. Каждая
/// копия независима: ArenaGenerator внутри неё считает всё относительно собственного
/// Transform, а RobotBrain/SimulatedYoloCamera ищут мяч только внутри своей арены — так что
/// копии не мешают друг другу.
///
/// rows/columns/spacing читаются из Academy.EnvironmentParameters (с fallback на поля
/// инспектора), чтобы количество арен можно было задавать из training_config.yaml.
/// </summary>
public class ArenaSpawner : MonoBehaviour
{
    [Tooltip("Префаб одной арены (пол + стены + ArenaGenerator + робот + мяч).")]
    [SerializeField] private GameObject arenaPrefab;
    [SerializeField] private int rows = 5;
    [SerializeField] private int columns = 5;
    [Tooltip("Расстояние между центрами соседних арен по X и Z. Должно быть больше размера арены (ArenaGenerator.arenaSize), чтобы копии не пересекались.")]
    [SerializeField] private Vector2 spacing = new Vector2(8f, 9f);

    private void Awake()
    {
        if (arenaPrefab == null)
        {
            Debug.LogError("[ArenaSpawner] arenaPrefab не назначен.");
            return;
        }

        EnvironmentParameters envParams = Academy.Instance.EnvironmentParameters;
        rows = Mathf.Max(1, (int)envParams.GetWithDefault("arena_rows", rows));
        columns = Mathf.Max(1, (int)envParams.GetWithDefault("arena_columns", columns));
        spacing = new Vector2(
            envParams.GetWithDefault("arena_spacing_x", spacing.x),
            envParams.GetWithDefault("arena_spacing_z", spacing.y));

        // Арены не имеют собственного физического разделения (нет физических слоёв/границ
        // между копиями) — вся их изоляция держится на том, что спейсинг между центрами
        // больше, чем полный "footprint" одной арены (пол + периметр стен). Если это когда-то
        // нарушится (например, arena_size увеличили в training_config.yaml без синхронного
        // увеличения arena_spacing), соседние арены физически перекроются: сенсоры (обычные
        // Physics.Raycast) и хватание мяча (GripperController.TryGrabBall — Physics.OverlapSphere)
        // не скопированы по аренам и начнут видеть/хватать чужие объекты — тихая порча наград
        // сразу нескольким агентам без единой ошибки в логе. Поэтому отказываемся спавнить сетку
        // вместо того, чтобы молча создать пересекающиеся арены.
        float arenaSizeX = envParams.GetWithDefault("arena_size_x", 5f);
        float arenaSizeZ = envParams.GetWithDefault("arena_size_z", 6f);
        float wallThickness = envParams.GetWithDefault("arena_wall_thickness", 0.1f);
        float requiredSpacingX = arenaSizeX + 2f * wallThickness;
        float requiredSpacingZ = arenaSizeZ + 2f * wallThickness;

        if (spacing.x < requiredSpacingX || spacing.y < requiredSpacingZ)
        {
            Debug.LogError(
                $"[ArenaSpawner] arena_spacing_x/z ({spacing.x}, {spacing.y}) меньше полного размера " +
                $"арены со стенами ({requiredSpacingX}, {requiredSpacingZ}) — соседние арены будут " +
                "физически перекрываться. Отказываюсь спавнить сетку арен; поднимите arena_spacing_x/z " +
                "или уменьшите arena_size_x/z в training_config.yaml.");
            return;
        }

        for (int row = 0; row < rows; row++)
        {
            for (int column = 0; column < columns; column++)
            {
                Vector3 offset = new Vector3(column * spacing.x, 0f, row * spacing.y);
                GameObject instance = Instantiate(arenaPrefab, transform.position + offset, arenaPrefab.transform.rotation, transform);
                instance.name = $"Arena_{row}_{column}";
            }
        }
    }
}
