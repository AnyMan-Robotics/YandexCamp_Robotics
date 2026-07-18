using System.Collections.Generic;
using UnityEngine;

public enum TrainingLayoutSet
{
    Training,
    Validation,
    Holdout
}

[DisallowMultipleComponent]
public sealed class TrainingRoomRandomizer : MonoBehaviour
{
    [SerializeField] private Transform randomizedObstacleRoot;
    [SerializeField] private bool randomizeEachEpisode = true;
    [SerializeField] private TrainingLayoutSet layoutSet = TrainingLayoutSet.Training;
    [SerializeField] private int validationSeed = 41000;
    [SerializeField] private int holdoutSeed = 91000;
    [Min(0.1f)] [SerializeField] private float wallClearanceMeters = 0.35f;
    [Min(0.1f)] [SerializeField] private float minimumPassageWidthMeters = 0.40f;
    [Range(1, 100)] [SerializeField] private int layoutAttempts = 32;

    public bool RandomizeEachEpisode => randomizeEachEpisode;
    public TrainingLayoutSet LayoutSet => layoutSet;
    public bool LastLayoutHasPath { get; private set; }
    public int LastSeed { get; private set; }
    public int LastActiveObstacleCount { get; private set; }

    private int episodeIndex;

    private void Reset() => ResolveReferences();

    public void RandomizeLayout()
    {
        GameObject robotObject = GameObject.Find("Xiao-r GFS-X_1");
        GameObject targetObject = GameObject.FindGameObjectWithTag("TargetBall");
        RandomizeEpisode(
            robotObject != null ? robotObject.transform : null,
            targetObject != null ? targetObject.transform : null,
            9f);
    }

    public void RandomizeEpisode(
        Transform robot,
        Transform target,
        float curriculumStage)
    {
        ResolveReferences();
        if (!randomizeEachEpisode || robot == null || target == null)
        {
            LastLayoutHasPath = true;
            return;
        }

        Random.State previousRandomState = Random.state;
        LastSeed = SelectSeed();
        Random.InitState(LastSeed);

        bool generated = false;
        for (int attempt = 0; attempt < layoutAttempts && !generated; attempt++)
        {
            PlaceRobot(robot, curriculumStage);
            PlaceObstacles(robot, curriculumStage);
            if (!TryPlaceTarget(robot, target, curriculumStage))
            {
                continue;
            }

            Physics.SyncTransforms();
            generated = HasNavigablePath(robot.position, target.position);
        }

        LastLayoutHasPath = generated;
        episodeIndex++;
        Random.state = previousRandomState;

        if (!generated)
        {
            Debug.LogWarning(
                "TrainingRoomRandomizer could not generate a validated path; " +
                "falling back to an empty room.");
            DisableAllObstacles();
            PlaceRobot(robot, 0f);
            TryPlaceTarget(robot, target, 0f);
            Physics.SyncTransforms();
            LastLayoutHasPath = true;
        }
    }

    public bool ValidateCurrentLayout(Transform robot, Transform target)
    {
        ResolveReferences();
        LastLayoutHasPath =
            robot != null && target != null &&
            HasNavigablePath(robot.position, target.position);
        return LastLayoutHasPath;
    }

    private int SelectSeed()
    {
        return layoutSet switch
        {
            TrainingLayoutSet.Validation => validationSeed + episodeIndex,
            TrainingLayoutSet.Holdout => holdoutSeed + episodeIndex,
            _ => Random.Range(1, int.MaxValue)
        };
    }

    private void PlaceRobot(Transform robot, float stage)
    {
        Vector3 center = transform.position;
        robot.SetPositionAndRotation(
            center + new Vector3(
                0f,
                SimulationScale.ToUnity(0.02f),
                ToRoomUnity(-2f)),
            transform.rotation * Quaternion.Euler(
                0f,
                stage >= 3f ? Random.Range(-180f, 180f) : 0f,
                0f));

        Rigidbody body = robot.GetComponent<Rigidbody>();
        if (body != null)
        {
            body.position = robot.position;
            body.rotation = robot.rotation;
            body.linearVelocity = Vector3.zero;
            body.angularVelocity = Vector3.zero;
        }
    }

    private void PlaceObstacles(Transform robot, float stage)
    {
        if (randomizedObstacleRoot == null)
        {
            LastActiveObstacleCount = 0;
            return;
        }

        List<Transform> obstacles = new List<Transform>();
        foreach (Transform child in randomizedObstacleRoot)
        {
            obstacles.Add(child);
            child.gameObject.SetActive(false);
        }

        int maximum = obstacles.Count;
        int count = stage < 5f ? 0 :
                    stage < 6f ? Mathf.Min(1, maximum) :
                    stage < 7f ? Mathf.Min(2, maximum) :
                    Random.Range(Mathf.Min(2, maximum), maximum + 1);
        LastActiveObstacleCount = count;

        float halfWidth = ToRoomUnity(
            SimulationScale.TrainingRoomWidthMeters * 0.5f);
        float halfLength = ToRoomUnity(
            SimulationScale.TrainingRoomLengthMeters * 0.5f);
        float wallClearance = ToRoomUnity(wallClearanceMeters);
        float robotClearance = ToRoomUnity(0.55f);
        float verticalRoomScale = Mathf.Max(
            0.0001f, Mathf.Abs(transform.lossyScale.y));

        for (int index = 0; index < count; index++)
        {
            Transform obstacle = obstacles[index];
            obstacle.gameObject.SetActive(true);

            float width = SimulationScale.ToUnity(Random.Range(0.18f, 0.65f));
            float length = SimulationScale.ToUnity(Random.Range(0.18f, 0.90f));
            float height = SimulationScale.ToUnity(Random.Range(0.25f, 0.75f));
            obstacle.localScale = new Vector3(width, height, length);
            obstacle.rotation = transform.rotation * Quaternion.Euler(
                0f, Random.Range(-180f, 180f), 0f);

            for (int attempt = 0; attempt < 24; attempt++)
            {
                Vector3 position = transform.position + new Vector3(
                    Random.Range(-halfWidth + wallClearance, halfWidth - wallClearance),
                    height * verticalRoomScale * 0.5f,
                    Random.Range(-halfLength + wallClearance, halfLength - wallClearance));
                obstacle.position = position;
                Physics.SyncTransforms();

                if (HorizontalDistance(position, robot.position) >= robotClearance &&
                    !OverlapsEarlierObstacle(obstacle, index))
                {
                    break;
                }
            }
        }
    }

    private bool TryPlaceTarget(
        Transform robot,
        Transform target,
        float curriculumStage)
    {
        float ballRadius = SimulationScale.ToUnity(
            SimulationScale.TargetBallDiameterMeters * 0.5f);
        float halfWidth = ToRoomUnity(
            SimulationScale.TrainingRoomWidthMeters * 0.5f - wallClearanceMeters);
        float halfLength = ToRoomUnity(
            SimulationScale.TrainingRoomLengthMeters * 0.5f - wallClearanceMeters);

        for (int attempt = 0; attempt < 48; attempt++)
        {
            Vector3 position;
            if (curriculumStage < 2f)
            {
                float distance = ToRoomUnity(Random.Range(0.7f, 1.5f));
                position = robot.position + robot.forward * distance;
            }
            else
            {
                position = transform.position + new Vector3(
                    Random.Range(-halfWidth, halfWidth),
                    0f,
                    Random.Range(-halfLength, halfLength));
            }

            position.y = transform.position.y + ballRadius;
            if (HorizontalDistance(position, robot.position) <
                ToRoomUnity(0.55f))
            {
                continue;
            }

            target.position = position;
            Rigidbody body = target.GetComponent<Rigidbody>();
            if (body != null)
            {
                body.position = position;
                body.linearVelocity = Vector3.zero;
                body.angularVelocity = Vector3.zero;
            }

            Physics.SyncTransforms();
            if (!PointBlocked(position, ToRoomUnity(0.10f)))
            {
                return true;
            }
        }

        return false;
    }

    private bool HasNavigablePath(Vector3 start, Vector3 goal)
    {
        const int widthCells = 40;
        const int lengthCells = 48;
        float roomWidth = ToRoomUnity(
            SimulationScale.TrainingRoomWidthMeters);
        float roomLength = ToRoomUnity(
            SimulationScale.TrainingRoomLengthMeters);
        float cellX = roomWidth / widthCells;
        float cellZ = roomLength / lengthCells;
        Vector3 corner = transform.position -
            new Vector3(roomWidth * 0.5f, 0f, roomLength * 0.5f);

        Vector2Int startCell = WorldToCell(
            start, corner, cellX, cellZ, widthCells, lengthCells);
        Vector2Int goalCell = WorldToCell(
            goal, corner, cellX, cellZ, widthCells, lengthCells);
        bool[,] visited = new bool[widthCells, lengthCells];
        Queue<Vector2Int> open = new Queue<Vector2Int>();
        open.Enqueue(startCell);
        visited[startCell.x, startCell.y] = true;
        float clearance = ToRoomUnity(
            minimumPassageWidthMeters * 0.5f);

        Vector2Int[] neighbours =
        {
            Vector2Int.left, Vector2Int.right,
            Vector2Int.up, Vector2Int.down
        };

        while (open.Count > 0)
        {
            Vector2Int cell = open.Dequeue();
            if (cell == goalCell)
            {
                return true;
            }

            foreach (Vector2Int offset in neighbours)
            {
                Vector2Int next = cell + offset;
                if (next.x < 0 || next.y < 0 ||
                    next.x >= widthCells || next.y >= lengthCells ||
                    visited[next.x, next.y])
                {
                    continue;
                }

                Vector3 point = corner + new Vector3(
                    (next.x + 0.5f) * cellX,
                    0f,
                    (next.y + 0.5f) * cellZ);
                if (PointBlocked(point, clearance))
                {
                    continue;
                }

                visited[next.x, next.y] = true;
                open.Enqueue(next);
            }
        }

        return false;
    }

    private bool PointBlocked(Vector3 point, float clearance)
    {
        if (randomizedObstacleRoot == null)
        {
            return false;
        }

        foreach (Transform obstacle in randomizedObstacleRoot)
        {
            if (!obstacle.gameObject.activeInHierarchy)
            {
                continue;
            }

            Renderer renderer = obstacle.GetComponent<Renderer>();
            if (renderer == null)
            {
                continue;
            }

            Bounds bounds = renderer.bounds;
            bounds.Expand(new Vector3(clearance * 2f, 0f, clearance * 2f));
            if (point.x >= bounds.min.x && point.x <= bounds.max.x &&
                point.z >= bounds.min.z && point.z <= bounds.max.z)
            {
                return true;
            }
        }

        return false;
    }

    private bool OverlapsEarlierObstacle(Transform obstacle, int currentIndex)
    {
        Renderer currentRenderer = obstacle.GetComponent<Renderer>();
        if (currentRenderer == null || randomizedObstacleRoot == null)
        {
            return false;
        }

        Bounds current = currentRenderer.bounds;
        current.Expand(ToRoomUnity(0.12f));
        int index = 0;
        foreach (Transform other in randomizedObstacleRoot)
        {
            if (index++ >= currentIndex)
            {
                break;
            }

            Renderer otherRenderer = other.GetComponent<Renderer>();
            if (other.gameObject.activeInHierarchy &&
                otherRenderer != null &&
                current.Intersects(otherRenderer.bounds))
            {
                return true;
            }
        }

        return false;
    }

    private void DisableAllObstacles()
    {
        if (randomizedObstacleRoot == null)
        {
            return;
        }

        foreach (Transform child in randomizedObstacleRoot)
        {
            child.gameObject.SetActive(false);
        }

        LastActiveObstacleCount = 0;
    }

    private void ResolveReferences()
    {
        if (randomizedObstacleRoot == null)
        {
            Transform candidate = transform.Find("Randomized Obstacles");
            randomizedObstacleRoot = candidate != null ? candidate : transform;
        }
    }

    private static Vector2Int WorldToCell(
        Vector3 point,
        Vector3 corner,
        float cellX,
        float cellZ,
        int width,
        int length)
    {
        return new Vector2Int(
            Mathf.Clamp(Mathf.FloorToInt((point.x - corner.x) / cellX), 0, width - 1),
            Mathf.Clamp(Mathf.FloorToInt((point.z - corner.z) / cellZ), 0, length - 1));
    }

    private static float HorizontalDistance(Vector3 a, Vector3 b)
    {
        a.y = 0f;
        b.y = 0f;
        return Vector3.Distance(a, b);
    }

    private float ToRoomUnity(float meters)
    {
        float scaleX = Mathf.Abs(transform.lossyScale.x);
        float scaleZ = Mathf.Abs(transform.lossyScale.z);
        float horizontalScale = Mathf.Max(
            0.0001f, Mathf.Min(scaleX, scaleZ));
        return SimulationScale.ToUnity(meters) * horizontalScale;
    }

    private void OnValidate()
    {
        wallClearanceMeters = Mathf.Max(0.1f, wallClearanceMeters);
        minimumPassageWidthMeters =
            Mathf.Max(SimulationScale.RobotWidthMeters + 0.10f,
                minimumPassageWidthMeters);
        layoutAttempts = Mathf.Clamp(layoutAttempts, 1, 100);
    }
}
