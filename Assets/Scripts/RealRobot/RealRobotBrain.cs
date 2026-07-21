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

        [Header("Debug")]
        [SerializeField] private bool logObservationVector;
        [Min(0.2f)] [SerializeField] private float observationLogIntervalSeconds = 0.5f;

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

        public override void Initialize()
        {
            controlHub ??= GetComponent<RealRobotControlHub>();
            gateway ??= GetComponent<RealRobotRosGateway>();
            sensors ??= GetComponent<RealSensors>();
            yoloCamera ??= GetComponent<RealYoloReceiver>();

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

            previousGas = 0f;
            previousSteer = 0f;
            lastKnownHorizontalAngle = 0f;
            timeSinceLastSeen = 0f;
            smoothedUsDistance = sensors.USNormalized;
            previousSmoothedUsDistance = smoothedUsDistance;
            searchHeadingAccum = 0f;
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
        }

        public override void CollectObservations(VectorSensor sensor)
        {
            float obsUS = sensors.USNormalized;                               // 1. УЗ-дальномер

            previousSmoothedUsDistance = smoothedUsDistance;
            smoothedUsDistance = Mathf.Lerp(smoothedUsDistance, obsUS, UsSmoothingAlpha);
            float obsUsClosingRate = Mathf.Clamp(
                previousSmoothedUsDistance - smoothedUsDistance, -1f, 1f);    // 14. Скорость сближения с препятствием

            float obsLeftIR = sensors.LeftIRObstacle ? 1f : 0f;               // 2. Левый ИК
            float obsRightIR = sensors.RightIRObstacle ? 1f : 0f;             // 3. Правый ИК
            float obsGripperIR = sensors.GripperHasBall ? 1f : 0f;            // 4. ИК клешни

            bool ballVisible = yoloCamera.BallVisible;

            float obsCamAngle = ballVisible ? yoloCamera.HorizontalAngle : 0f;       // 5. Угол на мяч по камере
            float obsCamDistance = ballVisible ? yoloCamera.NormalizedDistance : 1f; // 6. Расстояние до мяча по камере
            float obsLastKnownAngle = lastKnownHorizontalAngle;               // 7. Последнее известное направление
            float obsBallVisible = ballVisible ? 1f : 0f;                     // 8. Флаг видимости мяча
            float obsServoAngle = gateway.CameraYawNormalized;                // 9. Поворот сервопривода камеры
            float obsHasBall = IsHoldingBall() ? 1f : 0f;                     // 10. Статус захвата мяча

            float obsLastGas = previousGas;                                   // 11. Последняя команда газа
            float obsLastSteer = previousSteer;                               // 12. Последняя команда руля

            float obsTimeSinceLastSeen = timeSinceLastSeen;                   // 13. Время с последней детекции

            float obsSearchHeading = searchHeadingAccum / 180f;               // 15. Поисковый угол, -1..1

            sensor.AddObservation(obsUS);
            sensor.AddObservation(obsLeftIR);
            sensor.AddObservation(obsRightIR);
            sensor.AddObservation(obsGripperIR);
            sensor.AddObservation(obsCamAngle);
            sensor.AddObservation(obsCamDistance);
            sensor.AddObservation(obsLastKnownAngle);
            sensor.AddObservation(obsBallVisible);
            sensor.AddObservation(obsServoAngle);
            sensor.AddObservation(obsHasBall);
            sensor.AddObservation(obsLastGas);
            sensor.AddObservation(obsLastSteer);
            sensor.AddObservation(obsTimeSinceLastSeen);
            sensor.AddObservation(obsUsClosingRate);
            sensor.AddObservation(obsSearchHeading);

            logUS = obsUS;
            logLeftIr = obsLeftIR >= 0.5f;
            logRightIr = obsRightIR >= 0.5f;
            logGripperIr = obsGripperIR >= 0.5f;
            logCamAngle = obsCamAngle;
            logCamDistance = obsCamDistance;
            logLastKnownAngle = obsLastKnownAngle;
            logBallVisible = obsBallVisible >= 0.5f;
            logServoAngle = obsServoAngle;
            logHasBall = obsHasBall >= 0.5f;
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
                    " ServoAngle=" + obsServoAngle.ToString("F2") +
                    " HasBall=" + obsHasBall +
                    " LastGas=" + obsLastGas.ToString("F2") +
                    " LastSteer=" + obsLastSteer.ToString("F2") +
                    " TimeSinceSeen=" + obsTimeSinceLastSeen.ToString("F2") +
                    " ClosingRate=" + obsUsClosingRate.ToString("F2") +
                    " SearchHeading=" + obsSearchHeading.ToString("F2"));
                nextObservationLogTime = Time.unscaledTime + observationLogIntervalSeconds;
            }
        }

        public override void OnActionReceived(ActionBuffers actions)
        {
            float gas = Mathf.Clamp(actions.ContinuousActions[0], -1f, 1f);
            float steer = Mathf.Clamp(actions.ContinuousActions[1], -1f, 1f);
            float servoInput = Mathf.Clamp(actions.ContinuousActions[2], -1f, 1f);

            int gripCommand = actions.DiscreteActions[0]; // 0 стоять, 1 закрыть, 2 открыть
            RobotArmCommand arm = gripCommand switch
            {
                1 => RobotArmCommand.CloseAndRaise,
                2 => RobotArmCommand.OpenAndLower,
                _ => RobotArmCommand.None
            };

            controlHub.SubmitInference(new RealRobotCommand(gas, steer, servoInput, arm));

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
                    gas, steer, servoInput, gripCommand);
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
            ActionSegment<int> discreteActions = actionsOut.DiscreteActions;

            for (int i = 0; i < continuousActions.Length; i++)
            {
                continuousActions[i] = 0f;
            }
            for (int i = 0; i < discreteActions.Length; i++)
            {
                discreteActions[i] = 0;
            }
        }

        private bool IsHoldingBall() =>
            sensors.GripperHasBall && gateway.CurrentArmState == RobotArmCommand.CloseAndRaise;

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
        }
    }
}
