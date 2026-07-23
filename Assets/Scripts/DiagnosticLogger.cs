using System.Globalization;
using System.IO;
using System.Text;
using UnityEngine;

/// <summary>
/// Единый CSV-логгер полного вектора наблюдений + действий агента — один и тот же формат
/// что в симуляции (RobotBrain), что на реальном роботе (RealRobotBrain), чтобы sim- и
/// real-логи можно было сравнивать построчно при анализе sim-to-real расхождений (см.
/// Четвёртый день 16.07/P6_DR_Tuning_Guide.md), а не сопоставлять несколько файлов с разными
/// колонками и частотой записи. Включается/настраивается через Configure() из
/// Agent.Initialize() — не своим Inspector-полем напрямую, т.к. при обучении поднимается
/// несколько параллельных копий арены (ArenaSpawner) и каждой нужны собственные
/// enableLogging/имя файла, приходящие из environment_parameters и имени конкретной арены.
/// </summary>
public class DiagnosticLogger : MonoBehaviour
{
    [SerializeField] private bool enableLogging = false;
    [SerializeField] private int logEveryN = 1;
    [SerializeField] private int maxRows = 2000;
    [Tooltip("Записывается в колонку source ( \"sim\" или \"real\" ), чтобы sim- и real-логи можно было слить в один анализ.")]
    [SerializeField] private string source = "sim";

    private string instanceId = "";
    private StreamWriter writer;
    private int rowsWritten;
    private int stepsSeen;
    private float startTime;

    // Порядок колонок 4..17 соответствует пронумерованным наблюдениям 1..14 в
    // RobotBrain.CollectObservations() / RealRobotBrain.CollectObservations() — так лог можно
    // построчно сверять с тем, что реально видела политика. Исключение: camYaw (телеметрия угла
    // камеры) — камера зафиксирована и никогда не поворачивается (нет соответствующего действия у
    // сети вообще, см. RobotBrain.OnEpisodeBegin()), колонка всегда 0, оставлена только для
    // единообразия схемы sim/real. ballDistCam — это obsCamDistance (нормализованная 0..1 оценка
    // по высоте bounding box, с шумом/DR в sim), НЕ метры; реальное расстояние может отличаться.
    // gripCommand-колонки нет: захват — не действие политики, а автоматика клешни по ИК (см.
    // GripperController), так что отдельной "команды" на захват в принципе не существует, hasBall
    // выше уже отражает фактическое состояние клешни. ballDistAbs/holdTicks/displacement*/heading/
    // speed — ground-truth поля, доступные только в симуляции; на реальном роботе LogStep получает
    // null и они остаются пустыми ячейками CSV.
    private const string Header =
        "source,time,step," +
        "us,irL,irR,gripIR,ballAngle,ballDistCam,lastKnownAngle,ballSeen,camYaw,hasBall," +
        "lastGas,lastSteer,timeSinceLastSeen,usClosingRate,searchHeading," +
        "gas,steering," +
        "ballDistAbs,holdTicks,displacementX,displacementZ,heading,speed";

    /// <summary>
    /// Вызывается Agent.Initialize() (RobotBrain или RealRobotBrain) до фазы Start() всех
    /// объектов — переопределяет enableLogging и задаёт instanceId (имя арены/робота) для
    /// уникального имени файла, чтобы параллельные арены не писали в один и тот же файл, и
    /// source ("sim"/"real") для колонки, по которой строки потом фильтруются/сравниваются.
    /// </summary>
    public void Configure(bool enabled, string instanceId = "", string source = null)
    {
        enableLogging = enabled;
        this.instanceId = instanceId ?? "";
        if (source != null)
        {
            this.source = source;
        }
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
        writer.WriteLine(Header);

        startTime = Time.time;
        Debug.Log($"[DiagnosticLogger] ({source}) Запись лога запущена в: {path}");
    }

    private void OnDestroy()
    {
        writer?.Close();
    }

    /// <summary>
    /// Полный шаг телеметрии: 14 значений вектора наблюдений в порядке CollectObservations() +
    /// 2 применённых действия (gas/steering) + опциональные ground-truth поля, известные только в
    /// симуляции. Захват мяча и поворот камеры — не действия политики (см. GripperController /
    /// RobotBrain.OnEpisodeBegin()), поэтому отдельных команд на них нет, только фактическое
    /// состояние hasBall/camYaw. ballDistCam — то, что видит камера/YOLO (нормализовано, с шумом),
    /// ballDistAbs — реальное евклидово расстояние до мяча (метры/юниты Unity), доступно только в
    /// sim — их специально не путать при анализе sim-to-real расхождения.
    /// </summary>
    public void LogStep(
        int step,
        float us, bool irL, bool irR, bool gripIR,
        float ballAngle, float ballDistCam, float lastKnownAngle, bool ballSeen,
        float camYaw, bool hasBall,
        float lastGas, float lastSteer, float timeSinceLastSeen, float usClosingRate, float searchHeading,
        float gas, float steering,
        float? ballDistAbs = null, int? holdTicks = null, float? displacementX = null,
        float? displacementZ = null, float? heading = null, float? speed = null)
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

        string line = string.Join(",",
            source,
            elapsed.ToString("F3", CultureInfo.InvariantCulture),
            step.ToString(CultureInfo.InvariantCulture),
            us.ToString("F4", CultureInfo.InvariantCulture),
            irL ? "1" : "0",
            irR ? "1" : "0",
            gripIR ? "1" : "0",
            ballAngle.ToString("F4", CultureInfo.InvariantCulture),
            ballDistCam.ToString("F4", CultureInfo.InvariantCulture),
            lastKnownAngle.ToString("F4", CultureInfo.InvariantCulture),
            ballSeen ? "1" : "0",
            camYaw.ToString("F4", CultureInfo.InvariantCulture),
            hasBall ? "1" : "0",
            lastGas.ToString("F4", CultureInfo.InvariantCulture),
            lastSteer.ToString("F4", CultureInfo.InvariantCulture),
            timeSinceLastSeen.ToString("F4", CultureInfo.InvariantCulture),
            usClosingRate.ToString("F4", CultureInfo.InvariantCulture),
            searchHeading.ToString("F4", CultureInfo.InvariantCulture),
            gas.ToString("F4", CultureInfo.InvariantCulture),
            steering.ToString("F4", CultureInfo.InvariantCulture),
            ballDistAbs?.ToString("F4", CultureInfo.InvariantCulture) ?? "",
            holdTicks?.ToString(CultureInfo.InvariantCulture) ?? "",
            displacementX?.ToString("F4", CultureInfo.InvariantCulture) ?? "",
            displacementZ?.ToString("F4", CultureInfo.InvariantCulture) ?? "",
            heading?.ToString("F4", CultureInfo.InvariantCulture) ?? "",
            speed?.ToString("F4", CultureInfo.InvariantCulture) ?? "");

        writer.WriteLine(line);
        writer.Flush();
        rowsWritten++;

        if (rowsWritten >= maxRows)
        {
            Debug.Log($"[DiagnosticLogger] Сбор лога завершён. Достигнут лимит {maxRows} строк.");
        }
    }
}
