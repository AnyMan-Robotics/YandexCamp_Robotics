using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Policies;
using Unity.MLAgents.Sensors;
using UnityEngine;

namespace YandexCamp.Robotics.RealRobot
{
    // Дисциплинированный клон Assets/Scripts/RobotBrain.cs для реального робота — поля и методы
    // называются так же, как в RobotBrain.cs, везде, где для реального робота есть смысловой
    // аналог, чтобы оба файла можно было построчно сверять и не дать им разойтись незаметно
    // (именно так разошёлся прежний RealRobotAgent.cs — независимо написанный с нуля).
    //
    // Чего здесь нет и почему: LoadEnvironmentParameters()/ApplyDomainRandomization() (веса
    // наград и диапазоны Domain Randomization нужны только на обучении), CalculateRewards() и
    // всё reward/termination-состояние (нет тренера — AddReward()/EndEpisode() здесь не имеют
    // смысла, реальный робот работает непрерывно, без понятия "эпизод"), обработчики физических
    // столкновений Unity (нет бамперного/контактного датчика на роботе), ArenaGenerator/targetBall
    // и телепортация в OnEpisodeBegin (нет процедурной арены/ground-truth позиции мяча на реале).
    [DisallowMultipleComponent]
    [RequireComponent(typeof(BehaviorParameters))]
    [RequireComponent(typeof(RealRobotControlHub))]
    [RequireComponent(typeof(RealSensors))]
    [RequireComponent(typeof(RealYoloReceiver))]
    public sealed class RealRobotBrain : Agent
    {
        [Header("Component References")]
        [SerializeField] private RealRobotControlHub controlHub;
        [SerializeField] private RealRobotRosGateway gateway;
        [SerializeField] private RealSensors sensors;
        [SerializeField] private RealYoloReceiver yoloCamera;

        [Tooltip("Оценка максимальной угловой скорости поворота (град/с) для поискового аккумулятора " +
                 "searchHeadingAccum — приближение по команде руля, точный аналог " +
                 "TrackController.AngularSpeedDeg из симуляции (учитывающий газ/мёртвую зону/асимметрию " +
                 "моторов) недоступен без калибровки конкретного шасси.")]
        [Min(1f)] [SerializeField] private float estimatedMaxTurnDegreesPerSecond = 90f;

        [Header("Gripper Auto-Close Fallback")]
        [Tooltip("Резервный автозахват на стороне Unity. Штатно клешнёй по ИК управляет независимый " +
                 "ROS-узел unity_gripper_ir_team2.py на роботе, в обход инференса целиком (см. " +
                 "IsHoldingBall() ниже) — этот переключатель НЕ заменяет его, а дублирует то же " +
                 "решение через gateway.SetArmState(), на случай если тот узел на роботе не " +
                 "запущен/отключён. SetArmState() сам гейтит close по реальному состоянию ИК " +
                 "(LatestSensors.gripperIrActive) и идемпотентен (не переотправляет уже применённое " +
                 "состояние) — если Python-узел работает штатно, дублирующая команда отсюда " +
                 "безвредна. Выключи, если нужно, чтобы клешнёй управлял исключительно этот " +
                 "ROS-узел (например, при отладке гонки команд между ними).")]
        [SerializeField] private bool autoGripFallbackEnabled = true;

        [Header("Debug")]
        [SerializeField] private bool logObservationVector;
        [Min(0.2f)] [SerializeField] private float observationLogIntervalSeconds = 0.5f;

        [Header("Recurrent memory")]
        [Tooltip("Политика рекуррентная (training_config.yaml: memory_size=256, sequence_length=64). " +
                 "На реальном роботе OnEpisodeBegin() штатно срабатывает только один раз при старте " +
                 "(см. комментарий в OnEpisodeBegin), поэтому скрытое состояние LSTM никогда не " +
                 "сбрасывается и копится дольше любого эпизода, который сеть видела на обучении — " +
                 "гипотеза, почему робот деградирует/останавливается спустя несколько минут " +
                 "непрерывной езды. Периодический EndEpisode() — эксперимент по проверке этой гипотезы: " +
                 "принудительно закрывает и сразу переоткрывает эпизод (OnEpisodeBegin вызывается " +
                 "синхронно изнутри EndEpisode()), что должно сбросить память модели. В sim это не нужно " +
                 "и не переносится в RobotBrain.cs — там эпизоды и так регулярно завершаются через " +
                 "CalculateRewards()/termination-логику.")]
        [Min(1f)] [SerializeField] private float memoryResetIntervalSeconds = 120f;
        private float timeSinceMemoryReset;

        [Header("Telemetry")]
        [Tooltip("Пишет тот же CSV-формат, что DiagnosticLogger в симуляции (RobotBrain), с колонкой source=\"real\" — " +
                 "чтобы sim- и real-заезды можно было сравнивать построчно для анализа sim-to-real расхождения.")]
        [SerializeField] private bool enableTelemetryLogging = false;

        // Снимок вектора наблюдений этого шага — заполняется в конце CollectObservations() и
        // читается в OnActionReceived() при вызове diagLogger.LogStep(), т.к. previousGas/
        // previousSteer к этому моменту уже перезаписаны текущим действием (см. аналогичный
        // комментарий в RobotBrain.cs).
        private float logUS, logCamAngle, logCamDistance, logLastKnownAngle, logServoAngle;
        private float logLastGas, logLastSteer, logTimeSinceLastSeen, logUsClosingRate, logSearchHeading;
        private bool logLeftIr, logRightIr, logGripperIr, logBallVisible, logHasBall;

        private DiagnosticLogger diagLogger;

        private float previousGas;
        private float previousSteer;
        private float lastKnownHorizontalAngle;
        private float timeSinceLastSeen;
        private float smoothedUsDistance = 1f;      // EMA сглаженная УЗ-дистанция (для расчёта производной)
        private float previousSmoothedUsDistance = 1f;
        private float searchHeadingAccum;           // накопленный угол поворота с момента последнего виденья мяча (град, wrapped -180..180)
        private const float UsSmoothingAlpha = 0.3f; // коэффициент EMA-сглаживания УЗ перед дифференцированием
        private float nextObservationLogTime;

        [Header("YOLO target sequencing")]
        [Tooltip("Сколько секунд свежий ИК-сигнал должен непрерывно подтверждать мяч после принятой " +
                 "команды CloseAndRaise. У робота нет обратного датчика положения сервопривода, поэтому " +
                 "это время даёт клешне физически закрыться и подняться до смены цели.")]
        [Min(0.1f)] [SerializeField] private float gripConfirmationSeconds = 0.8f;
        [Tooltip("Период повторной отправки текущей цели. Восстанавливает синхронизацию после перезапуска " +
                 "Python-ноды или потери UDP-пакета.")]
        [Min(0.2f)] [SerializeField] private float targetResendIntervalSeconds = 1f;

        private const string BallTargetClass = "ball";
        private const string CubeTargetClass = "cube";

        private RobotControlMode previousControlMode;
        private string desiredYoloTarget = BallTargetClass;
        private float gripConfirmationElapsed;
        private float targetResendElapsed;

        public override void Initialize()
        {
            controlHub ??= GetComponent<RealRobotControlHub>();
            gateway ??= GetComponent<RealRobotRosGateway>();
            sensors ??= GetComponent<RealSensors>();
            yoloCamera ??= GetComponent<RealYoloReceiver>();

            previousControlMode = controlHub != null
                ? controlHub.Mode
                : RobotControlMode.Stopped;
            desiredYoloTarget = BallTargetClass;
            gripConfirmationElapsed = 0f;
            targetResendElapsed = 0f;

            diagLogger = GetComponent<DiagnosticLogger>();
            if (diagLogger != null)
            {
                diagLogger.Configure(enableTelemetryLogging, gameObject.name, "real");
            }
        }

        public override void OnEpisodeBegin()
        {
            // На реальном роботе OnEpisodeBegin отрабатывает один раз при старте (EndEpisode()
            // здесь никогда не вызывается — нет тренера и нет смысла "перезапускать эпизод" во
            // время живой эксплуатации). Телепортации/рандомизации нет — только безопасный сброс
            // актуации и proprioceptive-состояния, как в RobotBrain.OnEpisodeBegin().
            controlHub?.StopAll();

            // Камера зафиксирована (см. OnActionReceived() — инференс всегда шлёт cameraAngle=0),
            // но физический сервопривод мог остаться отвёрнутым от предыдущей ручной сессии —
            // возвращаем его в центр сразу при старте, а не ждём, пока это неявно произойдёт от
            // первой же команды инференса.
            gateway?.CenterCamera();

            previousGas = 0f;
            previousSteer = 0f;
            lastKnownHorizontalAngle = 0f;
            timeSinceLastSeen = 0f;
            smoothedUsDistance = sensors.USNormalized;
            previousSmoothedUsDistance = smoothedUsDistance;
            searchHeadingAccum = 0f;
            timeSinceMemoryReset = 0f;
        }

        // Синхронизировано с RobotBrain.FixedUpdate() (там перенесено из Update() из-за ускоренного
        // time_scale обучения, при котором Update() отставал от такта решений Academy). На реальном
        // роботе time_scale всегда 1x, но тот же риск есть при просевшем render-FPS управляющего
        // ноутбука: FixedUpdate гарантированно тикает не реже такта решений ML-Agents (Academy на
        // нём и построена), а Update — только не реже кадра рендера, который может проседать ниже
        // физического такта. Time.deltaTime внутри FixedUpdate возвращает Time.fixedDeltaTime
        // автоматически — явно менять не нужно.
        private void FixedUpdate()
        {
            timeSinceMemoryReset += Time.deltaTime;
            if (timeSinceMemoryReset >= memoryResetIntervalSeconds)
            {
                EndEpisode(); // синхронно вызывает OnEpisodeBegin() ниже по стеку
                return;
            }

            RobotControlMode currentMode = controlHub.Mode;
            bool enteredInference =
                currentMode == RobotControlMode.Inference &&
                previousControlMode != RobotControlMode.Inference;

            if (enteredInference)
            {
                // Каждый новый запуск автономного движения начинает задачу с поиска мяча.
                SetYoloTarget(BallTargetClass, forceSend: true);
                gripConfirmationElapsed = 0f;
            }
            previousControlMode = currentMode;

            if (yoloCamera.BallVisible)
            {
                lastKnownHorizontalAngle = yoloCamera.HorizontalAngle;
                timeSinceLastSeen = 0f;
                searchHeadingAccum = 0f;
            }
            else
            {
                timeSinceLastSeen += Time.deltaTime;
                float steering = controlHub.LastAppliedCommand.steering;
                searchHeadingAccum = NormalizeAngle(
                    searchHeadingAccum + steering * estimatedMaxTurnDegreesPerSecond * Time.deltaTime);
            }

            bool holdingBall = IsHoldingBall();

            // Резервный путь закрытия остаётся прежним: свежий ИК-сигнал разрешает отправить
            // CloseAndRaise, а SetArmState идемпотентна.
            if (autoGripFallbackEnabled && holdingBall)
            {
                gateway.SetArmState(RobotArmCommand.CloseAndRaise);
            }

            if (currentMode != RobotControlMode.Inference)
            {
                gripConfirmationElapsed = 0f;
                targetResendElapsed = 0f;
                return;
            }

            bool closeCommandAccepted =
                gateway.CurrentArmState == RobotArmCommand.CloseAndRaise;
            bool gripIsConfirmed =
                sensors.AreFresh &&
                holdingBall &&
                closeCommandAccepted;

            if (desiredYoloTarget == BallTargetClass)
            {
                if (gripIsConfirmed)
                {
                    gripConfirmationElapsed += Time.deltaTime;
                    if (gripConfirmationElapsed >= gripConfirmationSeconds)
                    {
                        // YOLO меняет цель только после устойчивого захвата и времени,
                        // достаточного для физического закрытия/подъёма клешни.
                        SetYoloTarget(CubeTargetClass, forceSend: true);
                    }
                }
                else
                {
                    gripConfirmationElapsed = 0f;
                }
            }

            targetResendElapsed += Time.deltaTime;
            if (targetResendElapsed >= targetResendIntervalSeconds)
            {
                SetYoloTarget(desiredYoloTarget, forceSend: true);
            }
        }

        public override void CollectObservations(VectorSensor sensor)
        {
            float obsUS = sensors.USNormalized;                               // 1. УЗ-дальномер

            previousSmoothedUsDistance = smoothedUsDistance;
            smoothedUsDistance = Mathf.Lerp(smoothedUsDistance, obsUS, UsSmoothingAlpha);
            float obsUsClosingRate = Mathf.Clamp(
                previousSmoothedUsDistance - smoothedUsDistance, -1f, 1f);    // 13. Скорость сближения с препятствием

            float obsLeftIR = sensors.LeftIRObstacle ? 1f : 0f;               // 2. Левый ИК
            float obsRightIR = sensors.RightIRObstacle ? 1f : 0f;             // 3. Правый ИК

            // 4, 9. ИК клешни и статус захвата — сети НАМЕРЕННО всегда сообщается "мяч не в
            // клешне" (0), а не реальные sensors.GripperHasBall/IsHoldingBall(). Чекпоинт обучен
            // так, что оба этих наблюдения становятся 1 лишь в последние grab_hold_required_ticks
            // шагов эпизода перед его концом — сеть никогда не видела на обучении, как действовать,
            // продолжая ехать много шагов подряд с этой парой наблюдений равной 1 (а именно так и
            // было бы на реальном роботе без episode-границ). Переобучать модель под второй этап не
            // планируется — вместо этого второй этап держит сеть в уже знакомой ей области входов:
            // она продолжает делать то, что уже умеет — центрировать и приближаться к тому, что
            // показывает камера, теперь это кубик вместо мяча (см. FixedUpdate() — YOLO
            // переключается на кубик по тому же физическому событию). На реальный захват клешнёй
            // это никак не влияет — им управляет независимый ROS-узел unity_gripper_ir_team2.py в
            // обход инференса; настоящее значение IsHoldingBall() используется по-настоящему только
            // для триггера команды YOLO в FixedUpdate() выше и для CSV-телеметрии ниже
            // (logGripperIr/logHasBall) — туда попадает правда, а не эта заглушка.
            float obsGripperIR = 0f;                                          // 4. ИК клешни (заглушка, см. комментарий выше)

            bool ballVisible = yoloCamera.BallVisible;

            float obsCamAngle = ballVisible ? yoloCamera.HorizontalAngle : 0f;       // 5. Угол на мяч по камере
            float obsCamDistance = ballVisible ? yoloCamera.NormalizedDistance : 1f; // 6. Расстояние до мяча по камере
            float obsLastKnownAngle = lastKnownHorizontalAngle;               // 7. Последнее известное направление
            float obsBallVisible = ballVisible ? 1f : 0f;                     // 8. Флаг видимости мяча
            float obsHasBall = 0f;                                            // 9. Статус захвата мяча (заглушка, см. комментарий выше)

            // 10-11. Последняя применённая команда газа/руля (proprioceptive). Команда камеры
            // здесь намеренно НЕ дублируется — см. тот же комментарий в RobotBrain.CollectObservations().
            float obsLastGas = previousGas;                                   // 10. Последняя команда газа
            float obsLastSteer = previousSteer;                               // 11. Последняя команда руля

            float obsTimeSinceLastSeen = timeSinceLastSeen;                   // 12. Время с последней детекции

            float obsSearchHeading = searchHeadingAccum / 180f;               // 14. Поисковый угол, -1..1

            sensor.AddObservation(obsUS);
            sensor.AddObservation(obsLeftIR);
            sensor.AddObservation(obsRightIR);
            sensor.AddObservation(obsGripperIR);
            sensor.AddObservation(obsCamAngle);
            sensor.AddObservation(obsCamDistance);
            sensor.AddObservation(obsLastKnownAngle);
            sensor.AddObservation(obsBallVisible);
            sensor.AddObservation(obsHasBall);
            sensor.AddObservation(obsLastGas);
            sensor.AddObservation(obsLastSteer);
            sensor.AddObservation(obsTimeSinceLastSeen);
            sensor.AddObservation(obsUsClosingRate);
            sensor.AddObservation(obsSearchHeading);

            logUS = obsUS;
            logLeftIr = obsLeftIR >= 0.5f;
            logRightIr = obsRightIR >= 0.5f;
            logGripperIr = sensors.GripperHasBall; // реальное значение — obsGripperIR сети всегда 0, см. комментарий выше
            logCamAngle = obsCamAngle;
            logCamDistance = obsCamDistance;
            logLastKnownAngle = obsLastKnownAngle;
            logBallVisible = obsBallVisible >= 0.5f;
            logServoAngle = gateway.CameraYawNormalized; // телеметрия текущего угла камеры — больше не наблюдение сети, только для CSV/отладки
            logHasBall = IsHoldingBall(); // реальное значение — obsHasBall сети всегда 0, см. комментарий выше
            logLastGas = obsLastGas;
            logLastSteer = obsLastSteer;
            logTimeSinceLastSeen = obsTimeSinceLastSeen;
            logUsClosingRate = obsUsClosingRate;
            logSearchHeading = obsSearchHeading;

            if (logObservationVector && Time.unscaledTime >= nextObservationLogTime)
            {
                Debug.Log(
                    "[RealRobotBrain][Obs] US=" + obsUS.ToString("F2") +
                    " L_IR=" + obsLeftIR +
                    " R_IR=" + obsRightIR +
                    " Grip_IR=" + obsGripperIR +
                    " CamAngle=" + obsCamAngle.ToString("F2") +
                    " CamDist=" + obsCamDistance.ToString("F2") +
                    " LastAngle=" + obsLastKnownAngle.ToString("F2") +
                    " Visible=" + obsBallVisible +
                    " HasBall=" + obsHasBall +
                    " LastGas=" + obsLastGas.ToString("F2") +
                    " LastSteer=" + obsLastSteer.ToString("F2") +
                    " TimeSinceSeen=" + obsTimeSinceLastSeen.ToString("F2") +
                    " ClosingRate=" + obsUsClosingRate.ToString("F2") +
                    " SearchHeading=" + obsSearchHeading.ToString("F2") +
                    " CamYaw(telemetry)=" + logServoAngle.ToString("F2"));
                nextObservationLogTime = Time.unscaledTime + observationLogIntervalSeconds;
            }
        }

        public override void OnActionReceived(ActionBuffers actions)
        {
            float gas = Mathf.Clamp(actions.ContinuousActions[0], -1f, 1f);
            float steer = Mathf.Clamp(actions.ContinuousActions[1], -1f, 1f);

            // Захват мяча больше не решение политики — независимый ROS-узел
            // unity_gripper_ir_team2.py на роботе сам управляет клешнёй по ИК в обход Unity
            // целиком (публикует /cmd_gripper напрямую в unity_master_team2.py), поэтому отсюда
            // никакая arm-команда больше не отправляется. Камера серво тоже больше не действие
            // политики (сеть больше не выдаёт этот выход вообще) — зафиксирована, шлём
            // фиксированный cameraAngle=0, ручное управление камерой (Q/E) через
            // RealRobotKeyboardController по-прежнему доступно оператору независимо от инференса.
            controlHub.SubmitInference(new RealRobotCommand(gas, steer, 0f));

            previousGas = gas;
            previousSteer = steer;

            if (diagLogger != null)
            {
                diagLogger.LogStep(
                    StepCount,
                    logUS, logLeftIr, logRightIr, logGripperIr,
                    logCamAngle, logCamDistance, logLastKnownAngle, logBallVisible,
                    logServoAngle, logHasBall,
                    logLastGas, logLastSteer, logTimeSinceLastSeen, logUsClosingRate, logSearchHeading,
                    gas, steer);
                // holdTicks/displacement*/heading/speed остаются null — ground-truth недоступен
                // на реальном роботе (нет GPS/энкодеров, см. RealRobotBrain — "Чего здесь нет").
            }
        }

        public override void Heuristic(in ActionBuffers actionsOut)
        {
            // Ручное управление реальным роботом идёт через RealRobotKeyboardController → controlHub,
            // а не через ML-Agents Heuristic-режим — здесь только пустая заглушка на случай
            // случайного переключения BehaviorType в Heuristic Only.
            ActionSegment<float> continuousActions = actionsOut.ContinuousActions;

            for (int i = 0; i < continuousActions.Length; i++)
            {
                continuousActions[i] = 0f;
            }
        }

        // Захват — не решение политики (см. OnActionReceived, откуда arm-команда больше не
        // отправляется). IsHoldingBall() просто читает тот же ИК-сигнал, которым штатно
        // управляет независимый ROS-узел unity_gripper_ir_team2.py, а при autoGripFallbackEnabled
        // (см. FixedUpdate()) — опционально ещё и Unity-резерв на его случай отказа. Точное
        // соответствие GripperController.IsHoldingBall в sim (после того как захват там тоже стал
        // IR-триггерным, см. GripperController.cs).
        private bool IsHoldingBall() => sensors.GripperHasBall;

        private static float NormalizeAngle(float eulerY)
        {
            float angle = eulerY % 360f;
            if (angle > 180f)
            {
                angle -= 360f;
            }

            return angle;
        }

        private void OnValidate()
        {
            estimatedMaxTurnDegreesPerSecond = Mathf.Max(1f, estimatedMaxTurnDegreesPerSecond);
            observationLogIntervalSeconds = Mathf.Max(0.2f, observationLogIntervalSeconds);
            memoryResetIntervalSeconds = Mathf.Max(1f, memoryResetIntervalSeconds);
            gripConfirmationSeconds = Mathf.Max(0.1f, gripConfirmationSeconds);
            targetResendIntervalSeconds = Mathf.Max(0.2f, targetResendIntervalSeconds);
        }

        private void SetYoloTarget(string className, bool forceSend)
        {
            bool changed = desiredYoloTarget != className;
            desiredYoloTarget = className;

            if (!changed && !forceSend)
            {
                return;
            }

            yoloCamera?.SendTargetClassCommand(className);
            targetResendElapsed = 0f;
        }
    }
}
