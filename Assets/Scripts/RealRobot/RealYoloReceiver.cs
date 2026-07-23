using System;
using System.Collections.Concurrent;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using UnityEngine;

namespace YandexCamp.Robotics.RealRobot
{
    /// <summary>
    /// Слушает UDP JSON-пакеты от <c>robot_scripts/yolo_vision_node.py</c> (127.0.0.1:5005 по
    /// умолчанию — узел работает на той же машине, что и Unity, а видео тянет удалённо с камеры
    /// робота по HTTP; это отдельный поток от ROS-моста в RealRobotRosGateway.cs). Протокол —
    /// см. <c>send_udp_packet()</c> в этом Python-файле:
    /// <c>{"angle","distance","sees","conf","w","h","classId","className"}</c>. Поля/семантика
    /// здесь должны построчно соответствовать актуальному Python-коду — при любом расхождении
    /// смотреть туда, а не полагаться на комментарии здесь как на источник истины.
    /// </summary>
    [DisallowMultipleComponent]
    public sealed class RealYoloReceiver : MonoBehaviour
    {
        [Serializable]
        private sealed class YoloPacket
        {
            public float angle;
            public float distance;
            public float sees;
            public float conf;
            public float w;
            public float h;
            public int classId = -1;
            public string className = "";
        }

        [SerializeField] private int udpPort = 5005;
        [Tooltip("Порт обратного канала команд (смена класса цели) — слушается " +
                 "command_listener_loop() в yolo_vision_node.py, см. SendTargetClassCommand().")]
        [SerializeField] private int commandUdpPort = 5006;
        [Min(0.05f)] [SerializeField] private float freshnessSeconds = 0.30f;
        [SerializeField] private bool invertHorizontalAngle;
        [SerializeField] private bool logPackets;
        [Min(0.2f)] [SerializeField] private float logIntervalSeconds = 0.5f;

        public bool BallVisible => packetSaysVisible && IsFresh;
        public bool IsFresh => hasPacket &&
            Time.realtimeSinceStartupAsDouble - lastPacketTime <= freshnessSeconds;
        public float RawHorizontalAngle { get; private set; }
        public float HorizontalAngle { get; private set; }
        public float NormalizedDistance { get; private set; } = 1f;
        public float Confidence { get; private set; }
        public float BoxWidthPixels { get; private set; }
        public float BoxHeightPixels { get; private set; }
        public int ClassId { get; private set; } = -1;
        public string ClassName { get; private set; } = "";
        public double LastPacketTime => lastPacketTime;

        private readonly ConcurrentQueue<YoloPacket> queue = new ConcurrentQueue<YoloPacket>();
        private Thread listenerThread;
        private UdpClient udpClient;
        private volatile bool running;
        private bool hasPacket;
        private bool packetSaysVisible;
        private double lastPacketTime;
        private float nextLogTime;

        private void OnEnable()
        {
            running = true;
            listenerThread = new Thread(ListenLoop)
            {
                IsBackground = true,
                Name = "RealRobot YOLO UDP"
            };
            listenerThread.Start();
        }

        private void Update()
        {
            YoloPacket newest = null;
            while (queue.TryDequeue(out YoloPacket packet))
            {
                newest = packet;
            }

            if (newest == null)
            {
                return;
            }

            hasPacket = true;
            lastPacketTime = Time.realtimeSinceStartupAsDouble;
            packetSaysVisible = newest.sees >= 0.5f;
            RawHorizontalAngle = newest.angle;
            float direction = invertHorizontalAngle
                ? -RawHorizontalAngle
                : RawHorizontalAngle;
            HorizontalAngle = packetSaysVisible ? Mathf.Clamp(direction, -1f, 1f) : 0f;
            Confidence = packetSaysVisible ? Mathf.Clamp01(newest.conf) : 0f;
            BoxWidthPixels = packetSaysVisible ? newest.w : 0f;
            BoxHeightPixels = packetSaysVisible ? newest.h : 0f;
            ClassId = packetSaysVisible ? newest.classId : -1;
            ClassName = packetSaysVisible ? newest.className : "";

            if (!packetSaysVisible)
            {
                NormalizedDistance = 1f;
            }
            else
            {
                // yolo_vision_node.py уже присылает откалиброванное расстояние, а не сырое
                // соотношение сторон bbox: estimate_target_distance_for_json() переводит размер
                // bbox в сантиметры по 5-точечной эмпирической таблице (DISTANCE_CALIBRATION —
                // замеры на 20/35/50/60/80см), затем делит метры на 2 — намеренно, чтобы прислать
                // значение в той же шкале, что и sim (RobotBrain: NormalizedDistance =
                // distance / sensor_cam_distance_normalization, где sensor_cam_distance_normalization
                // = 2.0, см. training_config.yaml/SimulatedYoloCamera.ApplyEnvironmentParameters()).
                // Поэтому здесь остаётся только заклэмпить — никакой отдельной нормировки по bbox
                // (как раньше через near/farBoundingBoxRatio) на Unity-стороне больше не нужно.
                // ВАЖНО: если sensor_cam_distance_normalization в training_config.yaml когда-нибудь
                // изменится, деление на 2 в yolo_vision_node.py нужно поправить синхронно вручную —
                // это разные репозитории/языки, автоматической связи между ними нет.
                NormalizedDistance = Mathf.Clamp01(newest.distance);
            }

            if (logPackets && Time.unscaledTime >= nextLogTime)
            {
                Debug.Log(
                    $"[RealRobot][YOLO] visible={BallVisible} x={HorizontalAngle:F3} " +
                    $"rawX={RawHorizontalAngle:F3} distance={NormalizedDistance:F3} " +
                    $"conf={Confidence:F3} class={ClassName}({ClassId}) " +
                    $"box={BoxWidthPixels:F0}x{BoxHeightPixels:F0}px",
                    this);
                nextLogTime = Time.unscaledTime + logIntervalSeconds;
            }
        }

        private void ListenLoop()
        {
            try
            {
                udpClient = new UdpClient(udpPort);
                udpClient.Client.ReceiveTimeout = 250;
                if (!running)
                {
                    // OnDisable() already ran and closed a still-null udpClient before this
                    // thread reached the bind above — close it ourselves so the port isn't
                    // left open for the process lifetime.
                    udpClient.Close();
                    udpClient = null;
                    return;
                }

                IPEndPoint endpoint = new IPEndPoint(IPAddress.Any, 0);
                while (running)
                {
                    try
                    {
                        byte[] bytes = udpClient.Receive(ref endpoint);
                        string json = Encoding.UTF8.GetString(bytes);
                        YoloPacket packet = JsonUtility.FromJson<YoloPacket>(json);
                        if (packet != null)
                        {
                            queue.Enqueue(packet);
                        }
                    }
                    catch (SocketException exception)
                    {
                        if (exception.SocketErrorCode != SocketError.TimedOut && running)
                        {
                            Debug.LogWarning($"[RealRobot][YOLO] UDP: {exception.Message}");
                        }
                    }
                }
            }
            catch (Exception exception)
            {
                if (running)
                {
                    Debug.LogError($"[RealRobot][YOLO] Listener failed: {exception.Message}");
                }
            }
        }

        private void OnDisable()
        {
            running = false;
            udpClient?.Close();
            udpClient = null;
            if (listenerThread != null && listenerThread.IsAlive)
            {
                listenerThread.Join(300);
            }
            listenerThread = null;
        }

        private void OnValidate()
        {
            udpPort = Mathf.Max(1, udpPort);
            commandUdpPort = Mathf.Max(1, commandUdpPort);
            freshnessSeconds = Mathf.Max(0.05f, freshnessSeconds);
            logIntervalSeconds = Mathf.Max(0.2f, logIntervalSeconds);
        }

        /// <summary>
        /// Шлёт <c>yolo_vision_node.py</c> (<c>command_listener_loop()</c>, порт <see cref="commandUdpPort"/>)
        /// команду переключить класс цели детекции на <paramref name="className"/> — например, "cube" сразу
        /// после того как гриппер подтвердил захват мяча (см. RealRobotBrain). UDP не гарантирует доставку —
        /// вместо ack-протокола команда просто дублируется несколько раз подряд по localhost (дёшево, почти
        /// нулевой риск потери всех копий сразу); set_target_class() на Python-стороне идемпотентна, так что
        /// повторная доставка безвредна.
        /// </summary>
        public void SendTargetClassCommand(string className)
        {
            byte[] payload = Encoding.UTF8.GetBytes("{\"target\":\"" + className + "\"}");
            IPEndPoint destination = new IPEndPoint(IPAddress.Loopback, commandUdpPort);

            try
            {
                using UdpClient sender = new UdpClient();
                for (int i = 0; i < 5; i++)
                {
                    sender.Send(payload, payload.Length, destination);
                }

                Debug.Log($"[RealRobot][YOLO] Команда смены цели отправлена: {className}", this);
            }
            catch (Exception exception)
            {
                Debug.LogWarning(
                    $"[RealRobot][YOLO] Не удалось отправить команду смены цели '{className}': {exception.Message}",
                    this);
            }
        }
    }
}
