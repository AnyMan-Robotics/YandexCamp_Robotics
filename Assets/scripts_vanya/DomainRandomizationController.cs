using UnityEngine;

[DisallowMultipleComponent]
[RequireComponent(typeof(Rigidbody))]
[RequireComponent(typeof(TrackController))]
[RequireComponent(typeof(VirtualSensors))]
public sealed class DomainRandomizationController : MonoBehaviour
{
    [Header("References")]
    [SerializeField] private Rigidbody robotBody;
    [SerializeField] private TrackController trackController;
    [SerializeField] private VirtualSensors sensors;
    [SerializeField] private SimulatedYoloCamera yoloCamera;

    [Header("Episode randomization")]
    [SerializeField] private bool randomizeEveryEpisode = true;
    [SerializeField] private Vector2 speedMultiplierRange = new Vector2(0.85f, 1.15f);
    [SerializeField] private Vector2 turnMultiplierRange = new Vector2(0.85f, 1.15f);
    [SerializeField] private Vector2 robotMassRange = new Vector2(2.2f, 2.8f);
    [SerializeField] private Vector2 commandDelaySecondsRange = new Vector2(0f, 0.12f);

    [Header("Sensor randomization")]
    [SerializeField] private Vector2 ultrasonicNoiseStdDevRange = new Vector2(0f, 0.03f);
    [SerializeField] private Vector2 irFlipProbabilityRange = new Vector2(0f, 0.02f);
    [SerializeField] private Vector2 yoloHorizontalNoiseStdDevRange = new Vector2(0f, 0.03f);
    [SerializeField] private Vector2 yoloDistanceNoiseStdDevRange = new Vector2(0f, 0.02f);
    [SerializeField] private Vector2 detectionLossRatePerSecondRange = new Vector2(0f, 0.25f);
    [SerializeField] private Vector2 detectionLossDurationRange = new Vector2(0.1f, 0.4f);

    public bool RandomizationEnabled => randomizeEveryEpisode;
    public float CurrentSpeedMultiplier { get; private set; } = 1f;
    public float CurrentTurnMultiplier { get; private set; } = 1f;
    public float CurrentRobotMass { get; private set; }
    public float CurrentCommandDelay { get; private set; }
    public float CurrentUltrasonicNoiseStdDev { get; private set; }
    public float CurrentIrFlipProbability { get; private set; }
    public float CurrentYoloHorizontalNoiseStdDev { get; private set; }
    public float CurrentYoloDistanceNoiseStdDev { get; private set; }
    public float CurrentDetectionLossRate { get; private set; }

    private float nominalRobotMass = 2.5f;

    private void Awake()
    {
        ResolveReferences();
        if (robotBody != null)
        {
            nominalRobotMass = robotBody.mass;
        }
    }

    public void ApplyEpisodeRandomization()
    {
        ResolveReferences();

        CurrentSpeedMultiplier = randomizeEveryEpisode
            ? SampleRange(speedMultiplierRange)
            : 1f;
        CurrentTurnMultiplier = randomizeEveryEpisode
            ? SampleRange(turnMultiplierRange)
            : 1f;
        CurrentRobotMass = randomizeEveryEpisode
            ? SampleRange(robotMassRange)
            : nominalRobotMass;
        CurrentCommandDelay = randomizeEveryEpisode
            ? SampleRange(commandDelaySecondsRange)
            : 0f;
        CurrentUltrasonicNoiseStdDev = randomizeEveryEpisode
            ? SampleRange(ultrasonicNoiseStdDevRange)
            : 0f;
        CurrentIrFlipProbability = randomizeEveryEpisode
            ? SampleRange(irFlipProbabilityRange)
            : 0f;
        CurrentYoloHorizontalNoiseStdDev = randomizeEveryEpisode
            ? SampleRange(yoloHorizontalNoiseStdDevRange)
            : 0f;
        CurrentYoloDistanceNoiseStdDev = randomizeEveryEpisode
            ? SampleRange(yoloDistanceNoiseStdDevRange)
            : 0f;
        CurrentDetectionLossRate = randomizeEveryEpisode
            ? SampleRange(detectionLossRatePerSecondRange)
            : 0f;

        if (robotBody != null)
        {
            robotBody.mass = Mathf.Max(0.01f, CurrentRobotMass);
        }

        trackController?.ConfigureEpisode(
            CurrentSpeedMultiplier,
            CurrentTurnMultiplier,
            CurrentCommandDelay);
        sensors?.ConfigureNoise(
            CurrentUltrasonicNoiseStdDev,
            CurrentUltrasonicNoiseStdDev,
            CurrentIrFlipProbability);
        yoloCamera?.ConfigureDetectionNoise(
            CurrentYoloHorizontalNoiseStdDev,
            CurrentYoloDistanceNoiseStdDev,
            CurrentDetectionLossRate,
            detectionLossDurationRange);
    }

    private void ResolveReferences()
    {
        robotBody ??= GetComponent<Rigidbody>();
        trackController ??= GetComponent<TrackController>();
        sensors ??= GetComponent<VirtualSensors>();
        yoloCamera ??= GetComponentInChildren<SimulatedYoloCamera>(true);
    }

    private static float SampleRange(Vector2 range)
    {
        float minimum = Mathf.Min(range.x, range.y);
        float maximum = Mathf.Max(range.x, range.y);
        return Random.Range(minimum, maximum);
    }

    private void OnValidate()
    {
        speedMultiplierRange = ClampRange(speedMultiplierRange, 0.1f);
        turnMultiplierRange = ClampRange(turnMultiplierRange, 0.1f);
        robotMassRange = ClampRange(robotMassRange, 0.01f);
        commandDelaySecondsRange = ClampRange(commandDelaySecondsRange, 0f);
        ultrasonicNoiseStdDevRange = ClampRange(ultrasonicNoiseStdDevRange, 0f);
        irFlipProbabilityRange = ClampRange(irFlipProbabilityRange, 0f, 1f);
        yoloHorizontalNoiseStdDevRange = ClampRange(
            yoloHorizontalNoiseStdDevRange,
            0f);
        yoloDistanceNoiseStdDevRange = ClampRange(
            yoloDistanceNoiseStdDevRange,
            0f);
        detectionLossRatePerSecondRange = ClampRange(
            detectionLossRatePerSecondRange,
            0f);
        detectionLossDurationRange = ClampRange(
            detectionLossDurationRange,
            0f);
    }

    private static Vector2 ClampRange(
        Vector2 range,
        float minimum,
        float maximum = float.PositiveInfinity)
    {
        float first = Mathf.Clamp(range.x, minimum, maximum);
        float second = Mathf.Clamp(range.y, minimum, maximum);
        return new Vector2(
            Mathf.Min(first, second),
            Mathf.Max(first, second));
    }
}
