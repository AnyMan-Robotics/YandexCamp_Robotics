using System.Globalization;
using System.IO;
using System.Text;
using UnityEngine;

/// <summary>
/// Пишет построчную CSV-телеметрию заезда для офлайн-анализа sim-to-real расхождений
/// (см. Четвёртый день 16.07/P6_DR_Tuning_Guide.md). Включается/настраивается через
/// Configure() из RobotBrain.Initialize() — не своим Inspector-полем напрямую, т.к. при
/// обучении поднимается несколько параллельных копий арены (ArenaSpawner) и каждой нужны
/// собственные enableLogging/имя файла, приходящие из environment_parameters и имени
/// конкретной арены.
/// </summary>
public class DiagnosticLogger : MonoBehaviour
{
    [SerializeField] private bool enableLogging = false;
    [SerializeField] private int logEveryN = 1;
    [SerializeField] private int maxRows = 2000;

    private string instanceId = "";
    private StreamWriter writer;
    private int rowsWritten;
    private int stepsSeen;
    private float startTime;

    /// <summary>
    /// Вызывается RobotBrain.Initialize() до фазы Start() всех объектов — переопределяет
    /// enableLogging значением из environment_parameters и задаёт instanceId (имя арены/робота)
    /// для уникального имени файла, чтобы параллельные арены не писали в один и тот же файл.
    /// </summary>
    public void Configure(bool enabled, string instanceId)
    {
        enableLogging = enabled;
        this.instanceId = instanceId ?? "";
    }

    private void Start()
    {
        if (!enableLogging)
        {
            return;
        }

        string fileName = string.IsNullOrEmpty(instanceId)
            ? "diagnostic_log.csv"
            : $"diagnostic_log_{instanceId}.csv";
        string path = Path.Combine(Application.dataPath, "..", fileName);

        writer = new StreamWriter(path, false, Encoding.UTF8);
        writer.WriteLine("time,step,ballSeen,ballAngle,ballDist,uz,irL,irR,gripIR,camYaw,gas,steering,hasBall,holdTicks,displacementX,displacementZ,heading,speed");

        startTime = Time.time;
        Debug.Log($"[DiagnosticLogger] Запись лога запущена в: {path}");
    }

    private void OnDestroy()
    {
        writer?.Close();
    }

    public void LogStep(
        int step, bool ballSeen, float ballAngle, float ballDist,
        float uz, bool irL, bool irR, bool gripIR, float camYaw,
        float gas, float steering, bool hasBall, int holdTicks,
        float displacementX, float displacementZ, float heading, float speed)
    {
        if (!enableLogging || writer == null || rowsWritten >= maxRows)
        {
            return;
        }

        stepsSeen++;
        if (logEveryN > 1 && stepsSeen % logEveryN != 0)
        {
            return;
        }

        float elapsed = Time.time - startTime;

        string line = string.Format(CultureInfo.InvariantCulture,
            "{0:F3},{1},{2},{3:F4},{4:F4},{5:F4},{6},{7},{8},{9:F4},{10:F4},{11:F4},{12},{13},{14:F4},{15:F4},{16:F4},{17:F4}",
            elapsed, step, ballSeen ? 1 : 0, ballAngle, ballDist, uz,
            irL ? 1 : 0, irR ? 1 : 0, gripIR ? 1 : 0, camYaw,
            gas, steering, hasBall ? 1 : 0, holdTicks,
            displacementX, displacementZ, heading, speed);

        writer.WriteLine(line);
        writer.Flush();
        rowsWritten++;

        if (rowsWritten >= maxRows)
        {
            Debug.Log($"[DiagnosticLogger] Сбор лога завершён. Достигнут лимит {maxRows} строк.");
        }
    }
}
