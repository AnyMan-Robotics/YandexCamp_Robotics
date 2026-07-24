using System;
using System.Collections.Concurrent;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using UnityEngine;

namespace YandexCamp.Robotics.RealRobot
{
    /// <summary>
    /// HTTP handoff from the scout rover to the final GFS-X runtime.
    /// Accepts a validated ball target and then switches RealRobotControlHub
    /// from Stopped to Inference. No Unity API is called off the main thread.
    /// </summary>
    [DisallowMultipleComponent]
    public sealed class M2MHttpServer : MonoBehaviour
    {
        [Serializable]
        private sealed class M2MCommand
        {
            public string target;
            public string action;
            public string class_name;
            public string state;
        }

        [Serializable]
        private sealed class ApiResponse
        {
            public bool ok;
            public string status;
            public string detail;
            public string target_class;
            public string control_mode;
            public bool ros_connected;
            public bool sensors_fresh;
            public bool emergency_stop;
        }

        private sealed class PendingRequest
        {
            public string Method;
            public string Path;
            public string Body;
            public int StatusCode = 500;
            public string ResponseBody;
            public readonly ManualResetEventSlim Completed = new(false);
        }

        [Header("Scout rover M2M")]
        [SerializeField, Min(1)] private int listenPort = 8088;
        [SerializeField] private string allowedTargetClass = "ball";
        [SerializeField, Min(1f)] private float targetCommandLifetimeSeconds = 30f;
        [SerializeField] private bool allowRemoteInferenceStart = true;

        private const int MaximumBodyCharacters = 16 * 1024;
        private const int RequestTimeoutMilliseconds = 5000;

        private readonly ConcurrentQueue<PendingRequest> pendingRequests = new();
        private RealRobotControlHub controlHub;
        private TcpListener listener;
        private Thread listenerThread;
        private volatile bool running;
        private string selectedTargetClass;
        private float selectedTargetTime;
        private string backgroundError;

        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
        private static void InstallAutomatically()
        {
            RealRobotControlHub hub =
                UnityEngine.Object.FindFirstObjectByType<RealRobotControlHub>();
            if (hub == null)
            {
                Debug.LogWarning(
                    "[M2M] RealRobotControlHub was not found; server was not installed.");
                return;
            }

            if (hub.GetComponent<M2MHttpServer>() == null)
            {
                hub.gameObject.AddComponent<M2MHttpServer>();
            }
        }

        private void Awake()
        {
            controlHub = GetComponent<RealRobotControlHub>();
            if (controlHub == null)
            {
                controlHub =
                    UnityEngine.Object.FindFirstObjectByType<RealRobotControlHub>();
            }

            Application.runInBackground = true;
        }

        private void OnEnable()
        {
            StartServer();
        }

        private void OnDisable()
        {
            StopServer();
        }

        private void OnApplicationQuit()
        {
            StopServer();
        }

        private void Update()
        {
            if (!string.IsNullOrEmpty(backgroundError))
            {
                Debug.LogError("[M2M] " + backgroundError, this);
                backgroundError = null;
            }

            while (pendingRequests.TryDequeue(out PendingRequest request))
            {
                try
                {
                    ProcessOnMainThread(request);
                }
                catch (Exception exception)
                {
                    request.StatusCode = 500;
                    request.ResponseBody = BuildResponse(
                        false,
                        "internal_error",
                        exception.Message);
                }
                finally
                {
                    request.Completed.Set();
                }
            }
        }

        private void StartServer()
        {
            if (running)
            {
                return;
            }

            try
            {
                listener = new TcpListener(IPAddress.Any, listenPort);
                listener.Start();
                running = true;
                listenerThread = new Thread(ListenLoop)
                {
                    IsBackground = true,
                    Name = "GFS-X M2M HTTP"
                };
                listenerThread.Start();
                Debug.Log(
                    $"[M2M] Listening on http://0.0.0.0:{listenPort}/api/m2m/",
                    this);
            }
            catch (Exception exception)
            {
                running = false;
                Debug.LogError($"[M2M] Server failed to start: {exception}", this);
            }
        }

        private void StopServer()
        {
            running = false;
            try
            {
                listener?.Stop();
            }
            catch
            {
                // Already stopped.
            }

            if (listenerThread != null &&
                listenerThread.IsAlive &&
                Thread.CurrentThread != listenerThread)
            {
                listenerThread.Join(1000);
            }

            listener = null;
            listenerThread = null;
        }

        private void ListenLoop()
        {
            while (running)
            {
                try
                {
                    using TcpClient client = listener.AcceptTcpClient();
                    HandleClient(client);
                }
                catch (SocketException)
                {
                    if (running)
                    {
                        backgroundError = "TCP listener failed.";
                    }
                }
                catch (ObjectDisposedException)
                {
                    // Expected after Stop().
                }
                catch (Exception exception)
                {
                    if (running)
                    {
                        backgroundError = exception.ToString();
                    }
                }
            }
        }

        private void HandleClient(TcpClient client)
        {
            client.ReceiveTimeout = RequestTimeoutMilliseconds;
            client.SendTimeout = RequestTimeoutMilliseconds;

            using NetworkStream stream = client.GetStream();
            using StreamReader reader = new(
                stream,
                Encoding.UTF8,
                false,
                4096,
                true);

            string requestLine = reader.ReadLine();
            if (string.IsNullOrWhiteSpace(requestLine))
            {
                WriteResponse(stream, 400, BuildResponse(
                    false, "bad_request", "Empty HTTP request."));
                return;
            }

            string[] requestParts = requestLine.Split(' ');
            if (requestParts.Length < 2)
            {
                WriteResponse(stream, 400, BuildResponse(
                    false, "bad_request", "Invalid HTTP request line."));
                return;
            }

            string method = requestParts[0].Trim().ToUpperInvariant();
            string path = requestParts[1].Split('?')[0];
            int contentLength = 0;
            string header;

            while (!string.IsNullOrEmpty(header = reader.ReadLine()))
            {
                int separator = header.IndexOf(':');
                if (separator <= 0)
                {
                    continue;
                }

                string name = header.Substring(0, separator).Trim();
                string value = header.Substring(separator + 1).Trim();
                if (name.Equals("Content-Length", StringComparison.OrdinalIgnoreCase))
                {
                    int.TryParse(value, out contentLength);
                }
            }

            if (contentLength < 0 || contentLength > MaximumBodyCharacters)
            {
                WriteResponse(stream, 413, BuildResponse(
                    false, "body_too_large", "JSON body is too large."));
                return;
            }

            char[] buffer = new char[contentLength];
            int totalRead = 0;
            while (totalRead < contentLength)
            {
                int read = reader.Read(buffer, totalRead, contentLength - totalRead);
                if (read <= 0)
                {
                    break;
                }

                totalRead += read;
            }

            PendingRequest request = new()
            {
                Method = method,
                Path = path,
                Body = new string(buffer, 0, totalRead)
            };
            pendingRequests.Enqueue(request);

            if (!request.Completed.Wait(RequestTimeoutMilliseconds))
            {
                WriteResponse(stream, 503, BuildResponse(
                    false,
                    "unity_timeout",
                    "Unity main thread did not process the request."));
                return;
            }

            WriteResponse(
                stream,
                request.StatusCode,
                request.ResponseBody ?? BuildResponse(
                    false, "empty_response", "Unity returned no response."));
        }

        private void ProcessOnMainThread(PendingRequest request)
        {
            if (request.Method == "GET" && request.Path == "/api/m2m/health")
            {
                bool ready = IsReadyForInference(out string reason);
                request.StatusCode = ready ? 200 : 503;
                request.ResponseBody = BuildResponse(
                    ready,
                    ready ? "ready" : "not_ready",
                    reason);
                return;
            }

            if (request.Method != "POST")
            {
                request.StatusCode = 405;
                request.ResponseBody = BuildResponse(
                    false,
                    "method_not_allowed",
                    "Only GET /health and POST commands are supported.");
                return;
            }

            if (request.Path == "/api/m2m/stop")
            {
                StopInference(request);
                return;
            }

            M2MCommand command;
            try
            {
                command = JsonUtility.FromJson<M2MCommand>(request.Body);
            }
            catch
            {
                command = null;
            }

            if (command == null)
            {
                request.StatusCode = 400;
                request.ResponseBody = BuildResponse(
                    false, "invalid_json", "The body is not valid JSON.");
                return;
            }

            switch (request.Path)
            {
                case "/api/m2m/set_target":
                    SetTarget(request, command);
                    break;
                case "/api/m2m/activate":
                    ActivateInference(request, command);
                    break;
                default:
                    request.StatusCode = 404;
                    request.ResponseBody = BuildResponse(
                        false, "not_found", "Unknown M2M endpoint.");
                    break;
            }
        }

        private void SetTarget(PendingRequest request, M2MCommand command)
        {
            if (command.target != "gfsx_yolo" ||
                command.action != "set_target_class" ||
                string.IsNullOrWhiteSpace(command.class_name))
            {
                request.StatusCode = 400;
                request.ResponseBody = BuildResponse(
                    false,
                    "invalid_target_command",
                    "Expected gfsx_yolo/set_target_class.");
                return;
            }

            if (!command.class_name.Equals(
                    allowedTargetClass,
                    StringComparison.OrdinalIgnoreCase))
            {
                request.StatusCode = 422;
                request.ResponseBody = BuildResponse(
                    false,
                    "target_not_allowed",
                    $"Only target class '{allowedTargetClass}' is allowed.");
                return;
            }

            selectedTargetClass = allowedTargetClass;
            selectedTargetTime = Time.realtimeSinceStartup;
            request.StatusCode = 200;
            request.ResponseBody = BuildResponse(
                true, "target_configured", "Ball target accepted.");
            Debug.Log($"[M2M] Target accepted: {selectedTargetClass}", this);
        }

        private void ActivateInference(PendingRequest request, M2MCommand command)
        {
            if (command.target != "gfsx_robot" ||
                command.action != "activate" ||
                command.state != "start")
            {
                request.StatusCode = 400;
                request.ResponseBody = BuildResponse(
                    false,
                    "invalid_activation_command",
                    "Expected gfsx_robot/activate/start.");
                return;
            }

            if (!allowRemoteInferenceStart)
            {
                request.StatusCode = 403;
                request.ResponseBody = BuildResponse(
                    false,
                    "remote_start_disabled",
                    "Remote inference start is disabled in Unity.");
                return;
            }

            bool targetFresh = selectedTargetClass == allowedTargetClass &&
                Time.realtimeSinceStartup - selectedTargetTime <=
                targetCommandLifetimeSeconds;
            if (!targetFresh)
            {
                request.StatusCode = 409;
                request.ResponseBody = BuildResponse(
                    false,
                    "target_missing_or_expired",
                    "A fresh ball target command is required first.");
                return;
            }

            if (!IsReadyForInference(out string reason))
            {
                request.StatusCode = 409;
                request.ResponseBody = BuildResponse(
                    false, "activation_blocked", reason);
                return;
            }

            controlHub.SetMode(RobotControlMode.Inference);
            if (controlHub.Mode != RobotControlMode.Inference)
            {
                request.StatusCode = 409;
                request.ResponseBody = BuildResponse(
                    false,
                    "activation_blocked",
                    "Control hub did not enter Inference mode.");
                return;
            }

            selectedTargetClass = null;
            request.StatusCode = 200;
            request.ResponseBody = BuildResponse(
                true,
                "activated",
                "GFS-X inference mode is active.");
            Debug.Log("[M2M] GFS-X switched to Inference mode.", this);
        }

        private void StopInference(PendingRequest request)
        {
            if (controlHub == null)
            {
                request.StatusCode = 503;
                request.ResponseBody = BuildResponse(
                    false, "control_hub_missing", "Control hub was not found.");
                return;
            }

            selectedTargetClass = null;
            controlHub.SetMode(RobotControlMode.Stopped);
            controlHub.StopAll();
            request.StatusCode = 200;
            request.ResponseBody = BuildResponse(
                true, "stopped", "GFS-X was switched to Stopped mode.");
            Debug.Log("[M2M] GFS-X stopped by HTTP command.", this);
        }

        private bool IsReadyForInference(out string reason)
        {
            if (controlHub == null)
            {
                reason = "RealRobotControlHub was not found.";
                return false;
            }

            if (controlHub.EmergencyStopActive)
            {
                reason = "Emergency stop is active.";
                return false;
            }

            RealRobotRosGateway gateway = controlHub.Gateway;
            if (gateway == null || !gateway.IsInitialized)
            {
                reason = "RealRobotRosGateway is not initialized.";
                return false;
            }

            if (!gateway.HasConnectionThread || gateway.HasConnectionError)
            {
                reason = gateway.HasConnectionError
                    ? "ROS connection has an error."
                    : "ROS connection thread is not running.";
                return false;
            }

            if (!gateway.SensorsAreFresh())
            {
                reason = "ROS sensor telemetry is not fresh.";
                return false;
            }

            reason = "ROS and sensors are ready for inference.";
            return true;
        }

        private string BuildResponse(bool ok, string status, string detail)
        {
            RealRobotRosGateway gateway = controlHub != null
                ? controlHub.Gateway
                : null;
            return JsonUtility.ToJson(new ApiResponse
            {
                ok = ok,
                status = status,
                detail = detail,
                target_class = selectedTargetClass ?? string.Empty,
                control_mode = controlHub != null
                    ? controlHub.Mode.ToString()
                    : "Missing",
                ros_connected = gateway != null &&
                    gateway.HasConnectionThread &&
                    !gateway.HasConnectionError,
                sensors_fresh = gateway != null && gateway.SensorsAreFresh(),
                emergency_stop = controlHub != null && controlHub.EmergencyStopActive
            });
        }

        private static void WriteResponse(
            NetworkStream stream,
            int statusCode,
            string responseBody)
        {
            byte[] body = Encoding.UTF8.GetBytes(responseBody);
            string reason = statusCode switch
            {
                200 => "OK",
                400 => "Bad Request",
                403 => "Forbidden",
                404 => "Not Found",
                405 => "Method Not Allowed",
                409 => "Conflict",
                413 => "Payload Too Large",
                422 => "Unprocessable Entity",
                500 => "Internal Server Error",
                503 => "Service Unavailable",
                _ => "Error"
            };
            string headers =
                $"HTTP/1.1 {statusCode} {reason}\r\n" +
                "Content-Type: application/json; charset=utf-8\r\n" +
                $"Content-Length: {body.Length}\r\n" +
                "Connection: close\r\n\r\n";
            byte[] headerBytes = Encoding.ASCII.GetBytes(headers);
            stream.Write(headerBytes, 0, headerBytes.Length);
            stream.Write(body, 0, body.Length);
            stream.Flush();
        }

        private void OnValidate()
        {
            listenPort = Mathf.Max(1, listenPort);
            targetCommandLifetimeSeconds = Mathf.Max(
                1f,
                targetCommandLifetimeSeconds);
            if (string.IsNullOrWhiteSpace(allowedTargetClass))
            {
                allowedTargetClass = "ball";
            }
        }
    }
}
