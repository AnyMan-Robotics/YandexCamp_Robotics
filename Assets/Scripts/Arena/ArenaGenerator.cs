using System.Collections.Generic;
using Unity.MLAgents;
using UnityEngine;

/// <summary>
/// Строит физическую тренировочную арену (пол + стены по периметру, ровно arenaSize) и
/// рандомизирует её раскладку перед каждым эпизодом. Арена — прямоугольник фиксированного
/// размера, поделённый по оси Z на две зоны: робот всегда спавнится в sideA (ближе к MinZ) с
/// фиксированным поворотом — 90° влево от направления строго на sideB, где спавнится мяч.
/// Между зонами оставлена нейтральная полоса, где гарантированно ставится минимум одна
/// коробка-разделитель. Пол и стены создаются кодом при старте (а не берутся из стороннего
/// меша сцены), поэтому всегда физически совпадают с arenaSize — независимо от того, что ещё
/// лежит на сцене. Все расчёты завязаны на собственный Transform, чтобы в будущем арену можно
/// было задублировать для параллельного обучения без переписывания логики.
/// </summary>
public class ArenaGenerator : MonoBehaviour
{
    // Все числовые параметры ниже читаются через Academy.EnvironmentParameters (пробрасываются
    // из environment_parameters в training_config.yaml для mlagents-learn) в ApplyEnvironmentParameters(),
    // которую вызывает RobotBrain.Initialize() — уже ПОСЛЕ того, как Agent.OnEnable() того же
    // робота штатно инициализировал Academy (обращение к Academy.Instance раньше первого
    // Agent.OnEnable() в сцене — не поддерживаемый ML-Agents порядок инициализации). Awake()
    // этого компонента строит арену дефолтами ниже — на случай работы без RobotBrain вообще
    // (например, ручное тестирование) и для превью через Gizmo в Edit mode.

    // Arena Bounds. Размер арены по осям X (ширина) и Z (глубина), в метрах. Верхняя грань
    // пола — на высоте transform.position.y.
    private Vector2 arenaSize = new Vector2(5.0f, 6.0f);
    private float floorThickness = 0.2f;
    private float edgeMargin = 0.5f; // отступ от стен, внутри которого спавнятся робот/мяч/препятствия
    private float spawnClearance = 0.05f;

    // Walls
    private float wallHeight = 0.4f;
    private float wallThickness = 0.1f;

    // Zone Split (робот / мяч): арена делится по оси Z на две равные зоны — робот всегда в
    // sideA (ближе к MinZ, без стены), мяч всегда в sideB; zoneBufferWidth — ширина нейтральной
    // полосы между ними, где гарантированно ставится разделяющая коробка.
    private float zoneBufferWidth = 1.4f;
    private float dividerJitter = 0.3f; // случайный сдвиг разделяющей коробки по X, для разнообразия

    // Робот спавнится в явной зоне у своего края арены (MinZ), а не по всей sideA —
    // robotZoneWidth/robotSpawnZoneDepth задают размеры этой зоны (по X и по Z от края
    // вглубь соответственно). Имитирует то, что в реальной комнате робот всегда включается у
    // входа, а не где-то в глубине своей половины комнаты. Эта зона тоже исключена из мест,
    // где могут появиться препятствия (см. RegenerateObstacles).
    private float robotZoneWidth = 2f;
    private float robotSpawnZoneDepth = 0.5f;

    // Мяч спавнится в явной зоне вдоль дальней стены (противоположной стене с окном), а не по
    // всей sideB — ballZoneWidth/ballZoneDepth задают размеры этой зоны (по X и по Z от стены
    // вглубь соответственно). Эта же зона исключена из мест, где могут появиться препятствия
    // (см. RegenerateObstacles) — иначе они могли бы перекрыть мяч сразу при спавне.
    private float ballZoneWidth = 2f;
    private float ballZoneDepth = 1f;

    // Robot / Ball Spawn. minRobotBallDistance — если случайная точка мяча оказалась ближе,
    // перевыбирается до maxSpawnAttempts раз.
    private float minRobotBallDistance = 3f;
    private int maxSpawnAttempts = 30;

    // Obstacles
    private int minObstacles = 6;
    private int maxObstacles = 10;
    private Vector3 obstacleMinSize = new Vector3(0.1f, 0.3f, 0.15f);
    private Vector3 obstacleMaxSize = new Vector3(0.4f, 0.3f, 0.4f);
    private float obstacleKeepClearRadius = 0.6f;
    private float obstacleMinSeparation = 0.4f;
    private int maxPlacementAttempts = 20;

    [Tooltip("Тег, которым помечаются стены и препятствия — RobotBrain по нему отличает столкновение со сценой от касания пола/мяча/себя.")]
    [SerializeField] private string obstacleTag = "Obstacle";

    private readonly List<GameObject> spawnedObstacles = new List<GameObject>();
    private GameObject floorObject;
    private readonly List<GameObject> wallObjects = new List<GameObject>();

    private struct ZoneBounds
    {
        public float MinX;
        public float MaxX;
        public float MinZ;
        public float MaxZ;
        public float FloorTopY;
    }

    private void Awake()
    {
        BuildFloor();
        BuildWalls();
    }

    /// <summary>
    /// Подтягивает актуальные значения из Academy.EnvironmentParameters и пересобирает пол/стены
    /// под них. Вызывается RobotBrain.Initialize() — см. комментарий у полей выше про порядок
    /// инициализации Academy.
    /// </summary>
    public void ApplyEnvironmentParameters()
    {
        LoadEnvironmentParameters();

        if (floorObject != null)
        {
            Destroy(floorObject);
        }

        foreach (GameObject wall in wallObjects)
        {
            if (wall != null)
            {
                Destroy(wall);
            }
        }

        wallObjects.Clear();

        BuildFloor();
        BuildWalls();
    }

    private void LoadEnvironmentParameters()
    {
        var envParams = Academy.Instance.EnvironmentParameters;

        arenaSize = new Vector2(
            envParams.GetWithDefault("arena_size_x", arenaSize.x),
            envParams.GetWithDefault("arena_size_z", arenaSize.y));
        floorThickness = envParams.GetWithDefault("arena_floor_thickness", floorThickness);
        edgeMargin = envParams.GetWithDefault("arena_edge_margin", edgeMargin);
        spawnClearance = envParams.GetWithDefault("arena_spawn_clearance", spawnClearance);

        wallHeight = envParams.GetWithDefault("arena_wall_height", wallHeight);
        wallThickness = envParams.GetWithDefault("arena_wall_thickness", wallThickness);

        zoneBufferWidth = envParams.GetWithDefault("arena_zone_buffer_width", zoneBufferWidth);
        dividerJitter = envParams.GetWithDefault("arena_divider_jitter", dividerJitter);
        robotZoneWidth = envParams.GetWithDefault("arena_robot_zone_width", robotZoneWidth);
        robotSpawnZoneDepth = envParams.GetWithDefault("arena_robot_spawn_zone_depth", robotSpawnZoneDepth);
        ballZoneWidth = envParams.GetWithDefault("arena_ball_zone_width", ballZoneWidth);
        ballZoneDepth = envParams.GetWithDefault("arena_ball_zone_depth", ballZoneDepth);

        minRobotBallDistance = envParams.GetWithDefault("arena_min_robot_ball_distance", minRobotBallDistance);
        maxSpawnAttempts = Mathf.RoundToInt(envParams.GetWithDefault("arena_max_spawn_attempts", maxSpawnAttempts));

        minObstacles = Mathf.RoundToInt(envParams.GetWithDefault("arena_min_obstacles", minObstacles));
        maxObstacles = Mathf.RoundToInt(envParams.GetWithDefault("arena_max_obstacles", maxObstacles));
        obstacleMinSize = new Vector3(
            envParams.GetWithDefault("arena_obstacle_min_size_x", obstacleMinSize.x),
            envParams.GetWithDefault("arena_obstacle_min_size_y", obstacleMinSize.y),
            envParams.GetWithDefault("arena_obstacle_min_size_z", obstacleMinSize.z));
        obstacleMaxSize = new Vector3(
            envParams.GetWithDefault("arena_obstacle_max_size_x", obstacleMaxSize.x),
            envParams.GetWithDefault("arena_obstacle_max_size_y", obstacleMaxSize.y),
            envParams.GetWithDefault("arena_obstacle_max_size_z", obstacleMaxSize.z));
        obstacleKeepClearRadius = envParams.GetWithDefault("arena_obstacle_keep_clear_radius", obstacleKeepClearRadius);
        obstacleMinSeparation = envParams.GetWithDefault("arena_obstacle_min_separation", obstacleMinSeparation);
        maxPlacementAttempts = Mathf.RoundToInt(envParams.GetWithDefault("arena_obstacle_max_placement_attempts", maxPlacementAttempts));
    }

    /// <summary>
    /// Считает новую случайную раскладку эпизода: позицию робота в sideA (сама зона и разворот
    /// к sideB зафиксированы, см. класс-комментарий), позицию мяча в sideB, и пересоздаёт
    /// препятствия (включая гарантированный разделитель между зонами). Вызывается один раз за
    /// OnEpisodeBegin.
    /// </summary>
    public void RandomizeEpisode(out Vector3 robotPosition, out Quaternion robotRotation, out Vector3 ballPosition)
    {
        ZoneBounds arena = GetArenaBounds();
        GetSplitZones(arena, out ZoneBounds sideA, out ZoneBounds sideB, out ZoneBounds dividerStrip);

        ZoneBounds robotZone = GetRobotSpawnZone(arena, sideA);
        ZoneBounds ballZone = GetBallSpawnZone(arena, sideB);

        robotPosition = RandomPointIn(robotZone, spawnClearance);
        // Фиксированный поворот при спавне, не случайный — 90° влево от направления строго в
        // полигон (к sideB).
        robotRotation = Quaternion.Euler(0f, -90f, 0f);

        ballPosition = RandomPointIn(ballZone, spawnClearance);
        for (int attempt = 0; attempt < maxSpawnAttempts && Vector3.Distance(ballPosition, robotPosition) < minRobotBallDistance; attempt++)
        {
            ballPosition = RandomPointIn(ballZone, spawnClearance);
        }

        RegenerateObstacles(arena, dividerStrip, robotZone, ballZone, robotPosition, ballPosition);
    }

    /// <summary>
    /// Явная зона спавна робота у своего края арены (см. поля robotZoneWidth/robotSpawnZoneDepth)
    /// — по X центрирована на арене, по Z прилегает к MinZ и ограничена сверху sideA.MaxZ, чтобы
    /// даже при завышенном robotSpawnZoneDepth зона не вылезла за нейтральную полосу в сторону мяча.
    /// </summary>
    private ZoneBounds GetRobotSpawnZone(ZoneBounds arena, ZoneBounds sideA)
    {
        float halfWidth = robotZoneWidth / 2f;
        float centerX = (arena.MinX + arena.MaxX) / 2f;

        return new ZoneBounds
        {
            MinX = Mathf.Max(arena.MinX, centerX - halfWidth),
            MaxX = Mathf.Min(arena.MaxX, centerX + halfWidth),
            MinZ = arena.MinZ,
            MaxZ = Mathf.Min(sideA.MaxZ, arena.MinZ + robotSpawnZoneDepth),
            FloorTopY = arena.FloorTopY
        };
    }

    /// <summary>
    /// Явная зона спавна мяча вдоль дальней стены (см. поля ballZoneWidth/ballZoneDepth) —
    /// по X центрирована на арене, по Z прилегает к MaxZ (дальняя стена, противоположная стене
    /// с окном) и ограничена снизу sideB.MinZ, чтобы даже при завышенном ballZoneDepth зона не
    /// вылезла за нейтральную полосу в сторону робота.
    /// </summary>
    private ZoneBounds GetBallSpawnZone(ZoneBounds arena, ZoneBounds sideB)
    {
        float halfWidth = ballZoneWidth / 2f;
        float centerX = (arena.MinX + arena.MaxX) / 2f;

        return new ZoneBounds
        {
            MinX = Mathf.Max(arena.MinX, centerX - halfWidth),
            MaxX = Mathf.Min(arena.MaxX, centerX + halfWidth),
            MinZ = Mathf.Max(sideB.MinZ, arena.MaxZ - ballZoneDepth),
            MaxZ = arena.MaxZ,
            FloorTopY = arena.FloorTopY
        };
    }

    private void BuildFloor()
    {
        GameObject floor = GameObject.CreatePrimitive(PrimitiveType.Cube);
        floor.name = "GeneratedFloor";
        floor.transform.SetParent(transform, worldPositionStays: false);
        floor.transform.localPosition = new Vector3(0f, -floorThickness / 2f, 0f);
        floor.transform.localRotation = Quaternion.identity;
        floor.transform.localScale = new Vector3(arenaSize.x, floorThickness, arenaSize.y);
        floorObject = floor;
    }

    private void BuildWalls()
    {
        float halfX = arenaSize.x / 2f;
        float halfZ = arenaSize.y / 2f;
        float wallCenterY = wallHeight / 2f;

        CreateWall("Wall_North", new Vector3(0f, wallCenterY, halfZ + wallThickness / 2f), new Vector3(arenaSize.x + wallThickness * 2f, wallHeight, wallThickness));
        CreateWall("Wall_South", new Vector3(0f, wallCenterY, -halfZ - wallThickness / 2f), new Vector3(arenaSize.x + wallThickness * 2f, wallHeight, wallThickness));
        CreateWall("Wall_East", new Vector3(halfX + wallThickness / 2f, wallCenterY, 0f), new Vector3(wallThickness, wallHeight, arenaSize.y));
        CreateWall("Wall_West", new Vector3(-halfX - wallThickness / 2f, wallCenterY, 0f), new Vector3(wallThickness, wallHeight, arenaSize.y));
    }

    private void CreateWall(string name, Vector3 localPosition, Vector3 localScale)
    {
        GameObject wall = GameObject.CreatePrimitive(PrimitiveType.Cube);
        wall.name = name;
        wall.tag = obstacleTag;
        wall.transform.SetParent(transform, worldPositionStays: false);
        wall.transform.localPosition = localPosition;
        wall.transform.localRotation = Quaternion.identity;
        wall.transform.localScale = localScale;
        wallObjects.Add(wall);
    }

    private void RegenerateObstacles(ZoneBounds arena, ZoneBounds dividerStrip, ZoneBounds robotSpawnZone, ZoneBounds ballSpawnZone, Vector3 robotPosition, Vector3 ballPosition)
    {
        foreach (GameObject obstacle in spawnedObstacles)
        {
            if (obstacle != null)
            {
                Destroy(obstacle);
            }
        }

        spawnedObstacles.Clear();

        // Гарантированная коробка-разделитель — ставим её не в случайную точку по всей ширине
        // полосы (тогда она часто оказывалась в стороне от реального пути робот-мяч), а на
        // пересечении отрезка робот-мяч с серединой нейтральной полосы: так она физически лежит
        // на прямом пути между ними, а не просто где-то рядом. Нейтральная полоса всегда лежит
        // между robotSpawnZone и ballSpawnZone (см. GetRobotSpawnZone/GetBallSpawnZone), так что
        // проверка на попадание в эти зоны ей не нужна.
        Vector3 dividerPoint = GetDividerPoint(dividerStrip, robotPosition, ballPosition);
        SpawnObstacle(arena, dividerPoint);

        int count = Random.Range(minObstacles, maxObstacles + 1);
        for (int i = 0; i < count; i++)
        {
            if (TryFindObstaclePoint(arena, robotSpawnZone, ballSpawnZone, robotPosition, ballPosition, out Vector3 point))
            {
                SpawnObstacle(arena, point);
            }
        }
    }

    private bool TryFindObstaclePoint(ZoneBounds zone, ZoneBounds excludedZoneA, ZoneBounds excludedZoneB, Vector3 keepClearA, Vector3 keepClearB, out Vector3 point)
    {
        for (int attempt = 0; attempt < maxPlacementAttempts; attempt++)
        {
            Vector3 candidate = RandomPointIn(zone, 0f);

            if (!IsInsideZone(candidate, excludedZoneA) && !IsInsideZone(candidate, excludedZoneB) && IsPointClear(candidate, keepClearA, keepClearB))
            {
                point = candidate;
                return true;
            }
        }

        point = default;
        return false;
    }

    private static bool IsInsideZone(Vector3 point, ZoneBounds zone)
    {
        return point.x >= zone.MinX && point.x <= zone.MaxX && point.z >= zone.MinZ && point.z <= zone.MaxZ;
    }

    /// <summary>
    /// Точка гарантированной коробки-разделителя: пересечение отрезка робот-мяч с серединой
    /// нейтральной полосы (по Z), плюс небольшой случайный сдвиг по X для разнообразия. Раз
    /// робот и мяч всегда в разных зонах по разные стороны полосы, эта Z всегда лежит строго
    /// между ними — а значит по построению (при zoneBufferWidth/2 больше obstacleKeepClearRadius)
    /// точка гарантированно не ближе obstacleKeepClearRadius ни к роботу, ни к мячу: расстояние
    /// по одной только Z уже не меньше половины ширины полосы.
    /// </summary>
    private Vector3 GetDividerPoint(ZoneBounds dividerStrip, Vector3 robotPosition, Vector3 ballPosition)
    {
        float targetZ = (dividerStrip.MinZ + dividerStrip.MaxZ) / 2f;
        float t = Mathf.InverseLerp(robotPosition.z, ballPosition.z, targetZ);
        float lineX = Mathf.Lerp(robotPosition.x, ballPosition.x, t);

        float jitter = Random.Range(-dividerJitter, dividerJitter);
        float x = Mathf.Clamp(lineX + jitter, dividerStrip.MinX, dividerStrip.MaxX);

        return new Vector3(x, dividerStrip.FloorTopY, targetZ);
    }

    private bool IsPointClear(Vector3 candidate, Vector3 keepClearA, Vector3 keepClearB)
    {
        return ConflictMargin(candidate, keepClearA, keepClearB) >= 0f;
    }

    /// <summary>
    /// Насколько свободна точка: минимальный запас (дистанция минус нужный порог) до робота/мяча
    /// (порог obstacleKeepClearRadius) и до уже размещённых препятствий (порог obstacleMinSeparation).
    /// Неотрицательное значение — точка полностью свободна; чем больше отрицательное — тем сильнее конфликт.
    /// </summary>
    private float ConflictMargin(Vector3 candidate, Vector3 keepClearA, Vector3 keepClearB)
    {
        float margin = Mathf.Min(
            Vector3.Distance(candidate, keepClearA) - obstacleKeepClearRadius,
            Vector3.Distance(candidate, keepClearB) - obstacleKeepClearRadius);

        foreach (GameObject existing in spawnedObstacles)
        {
            if (existing != null)
            {
                margin = Mathf.Min(margin, Vector3.Distance(existing.transform.position, candidate) - obstacleMinSeparation);
            }
        }

        return margin;
    }

    private void SpawnObstacle(ZoneBounds arena, Vector3 point)
    {
        GameObject obstacle = GameObject.CreatePrimitive(PrimitiveType.Cube);
        obstacle.name = "Obstacle";
        obstacle.tag = obstacleTag;
        obstacle.transform.SetParent(transform, worldPositionStays: true);

        Vector3 size = new Vector3(
            Random.Range(obstacleMinSize.x, obstacleMaxSize.x),
            Random.Range(obstacleMinSize.y, obstacleMaxSize.y),
            Random.Range(obstacleMinSize.z, obstacleMaxSize.z));

        obstacle.transform.position = new Vector3(point.x, arena.FloorTopY + size.y / 2f, point.z);
        obstacle.transform.rotation = Quaternion.Euler(0f, Random.Range(0f, 360f), 0f);
        obstacle.transform.localScale = size;

        spawnedObstacles.Add(obstacle);
    }

    private ZoneBounds GetArenaBounds()
    {
        Vector3 center = transform.position;

        return new ZoneBounds
        {
            MinX = center.x - arenaSize.x / 2f + edgeMargin,
            MaxX = center.x + arenaSize.x / 2f - edgeMargin,
            MinZ = center.z - arenaSize.y / 2f + edgeMargin,
            MaxZ = center.z + arenaSize.y / 2f - edgeMargin,
            FloorTopY = center.y
        };
    }

    /// <summary>
    /// Делит арену по оси Z на две равные зоны (sideA — ближе к MinZ, sideB — ближе к MaxZ)
    /// с нейтральной полосой шириной zoneBufferWidth между ними.
    /// </summary>
    private void GetSplitZones(ZoneBounds arena, out ZoneBounds sideA, out ZoneBounds sideB, out ZoneBounds dividerStrip)
    {
        float splitZ = (arena.MinZ + arena.MaxZ) / 2f;
        float half = zoneBufferWidth / 2f;

        sideA = arena;
        sideA.MaxZ = splitZ - half;

        sideB = arena;
        sideB.MinZ = splitZ + half;

        dividerStrip = arena;
        dividerStrip.MinZ = splitZ - half;
        dividerStrip.MaxZ = splitZ + half;
    }

    private static Vector3 RandomPointIn(ZoneBounds zone, float heightAboveFloor)
    {
        return new Vector3(
            Random.Range(zone.MinX, zone.MaxX),
            zone.FloorTopY + heightAboveFloor,
            Random.Range(zone.MinZ, zone.MaxZ));
    }

    private void OnDrawGizmosSelected()
    {
        ZoneBounds arena = GetArenaBounds();
        GetSplitZones(arena, out ZoneBounds sideA, out ZoneBounds sideB, out ZoneBounds dividerStrip);
        ZoneBounds robotSpawnZone = GetRobotSpawnZone(arena, sideA);
        ZoneBounds ballSpawnZone = GetBallSpawnZone(arena, sideB);

        DrawZoneGizmo(arena, Color.white);
        DrawZoneGizmo(sideA, new Color(0.2f, 0.6f, 1f));
        DrawZoneGizmo(sideB, new Color(1f, 0.6f, 0.2f));
        DrawZoneGizmo(dividerStrip, new Color(1f, 0.2f, 0.2f));
        DrawZoneGizmo(robotSpawnZone, new Color(0.1f, 1f, 0.5f));
        DrawZoneGizmo(ballSpawnZone, new Color(1f, 0.9f, 0.1f));
    }

    private static void DrawZoneGizmo(ZoneBounds zone, Color color)
    {
        Gizmos.color = color;
        Vector3 center = new Vector3((zone.MinX + zone.MaxX) / 2f, zone.FloorTopY, (zone.MinZ + zone.MaxZ) / 2f);
        Vector3 size = new Vector3(zone.MaxX - zone.MinX, 0.02f, zone.MaxZ - zone.MinZ);
        Gizmos.DrawWireCube(center, size);
    }
}
