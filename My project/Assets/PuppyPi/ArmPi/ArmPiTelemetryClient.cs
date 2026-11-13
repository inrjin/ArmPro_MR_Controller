using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Net.WebSockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using UnityEngine;

namespace PuppyPi
{
    // This bridge only subscribes and calls the three supported Trigger services.
    // Base and Cartesian motion belong to the UDP v3 session; joint_debug is never used.
    public sealed class ArmPiTelemetryClient : MonoBehaviour
    {
        public const string StopService = "/armpi/emergency_stop";
        public const string ResetService = "/armpi/reset_estop";
        public const string HomeService = "/armpi/arm/home";
        [SerializeField, Min(0.1f)] private float statusFreshSeconds = 1.5f;
        [SerializeField, Min(0.1f)] private float jointsFreshSeconds = 0.5f;
        [SerializeField, Min(0.1f)] private float connectTimeoutSeconds = 3f;
        [SerializeField, Min(0.1f)] private float serviceTimeoutSeconds = 3f;

        public ArmPiRuntimeStatus Status { get; private set; }
        public ArmPiJointState JointStates { get; private set; }
        public ArmPiBridgeCapabilities BridgeCapabilities { get; private set; }
        public string LastError { get; private set; } = "";
        public string ConnectionState => _transport?.State ?? "Disconnected";
        public bool IsConnected => _transport != null && _transport.Connected;
        public int ConnectionEpoch => _transport?.Epoch ?? -1;
        public bool StatusFresh => IsConnected && Fresh(_statusEpoch, ConnectionEpoch, LastStatusTime, Now, statusFreshSeconds);
        public bool JointStatesFresh => IsConnected && Fresh(_jointEpoch, ConnectionEpoch, LastJointStatesTime, Now, jointsFreshSeconds);
        public bool IsFresh => StatusFresh && JointStatesFresh;
        public bool BridgeStateFresh => IsConnected && Fresh(_bridgeEpoch, ConnectionEpoch, LastBridgeStateTime, Now, statusFreshSeconds);
        public bool JointControlAvailable => StatusFresh && BridgeStateFresh && Status.SupportsJointControl &&
            BridgeCapabilities.SupportsJointControl && Status.JointCommandSchema == ArmPiV3Constants.JointCommandSchema &&
            BridgeCapabilities.JointCommandSchema == ArmPiV3Constants.JointCommandSchema;
        public string JointControlUnavailableReason
        {
            get
            {
                if (!IsConnected) return "ROS bridge disconnected. Connect to the robot first.";
                if (Status == null || !StatusFresh) return "Waiting for fresh robot status.";
                if (!string.IsNullOrEmpty(Status.JointCommandSchema) &&
                    Status.JointCommandSchema != ArmPiV3Constants.JointCommandSchema)
                    return "Robot joint schema mismatch: " + Status.JointCommandSchema;
                if (!Status.SupportsJointControl || Status.JointCommandSchema != ArmPiV3Constants.JointCommandSchema)
                    return "Robot does not advertise joint control. Check its installed version and configuration.";
                if (BridgeCapabilities == null) return "Waiting for bridge capability (/armpi_vr_bridge/state).";
                if (!BridgeStateFresh) return "Bridge capability is stale or belongs to an earlier connection.";
                if (!string.IsNullOrEmpty(BridgeCapabilities.JointCommandSchema) &&
                    BridgeCapabilities.JointCommandSchema != ArmPiV3Constants.JointCommandSchema)
                    return "Bridge joint schema mismatch: " + BridgeCapabilities.JointCommandSchema;
                if (!BridgeCapabilities.SupportsJointControl ||
                    BridgeCapabilities.JointCommandSchema != ArmPiV3Constants.JointCommandSchema)
                    return "Bridge does not advertise joint control. Check bridge version/configuration and control-state freshness.";
                return null;
            }
        }
        public ArmPiPositionSource PositionSource => IsFresh ? Status.PositionSource : ArmPiPositionSource.Unknown;
        public double LastStatusTime { get; private set; } = double.NegativeInfinity;
        public double LastJointStatesTime { get; private set; } = double.NegativeInfinity;
        public double LastBridgeStateTime { get; private set; } = double.NegativeInfinity;
        public double StatusAgeSeconds => Math.Max(0, Now - LastStatusTime);
        public double JointStatesAgeSeconds => Math.Max(0, Now - LastJointStatesTime);
        public ArmPiServiceResult LastServiceResult { get; private set; }
        public bool HasPendingService => _pending.Count > 0;
        public event Action StateChanged;
        public event Action<ArmPiServiceResult> ServiceCompleted;

        private const int MaximumFrames = 32;
        private const int MaximumRequests = 8;
        private static readonly UTF8Encoding Utf8 = new UTF8Encoding(false, true);
        private readonly Dictionary<string, Request> _pending = new Dictionary<string, Request>();
        private Transport _transport;
        private Uri _desiredEndpoint;
        private bool _paused, _observedConnected;
        private int _statusEpoch = -1, _jointEpoch = -1, _bridgeEpoch = -1, _observedEpoch = -1;
        private string _observedState;
        private static double Now => (double)Stopwatch.GetTimestamp() / Stopwatch.Frequency;

        private sealed class Request
        {
            public string Id, Service, Json;
            public int Epoch, Cancelled;
            public double Deadline;
            public bool SendStarted;
        }
        private sealed class Frame { public int Epoch; public string Json; public double ReceivedAt; }
        private sealed class Transport
        {
            public readonly object Gate = new object();
            public readonly Uri Endpoint;
            public readonly double ConnectTimeout;
            public readonly CancellationTokenSource Cancellation = new CancellationTokenSource();
            public readonly Queue<Frame> Incoming = new Queue<Frame>();
            public readonly LinkedList<Request> Outgoing = new LinkedList<Request>();
            public volatile bool Connected;
            public volatile string State = "Connecting", Error = "";
            public int Epoch;
            public ClientWebSocket Socket;
            public Transport(Uri endpoint, double timeout) { Endpoint = endpoint; ConnectTimeout = timeout; }
        }

        public bool ConnectTo(string ipv4, int port, out string error)
        {
            error = "";
            string host = ipv4?.Trim();
            if (string.IsNullOrEmpty(host) || !IPAddress.TryParse(host, out var address) ||
                address.AddressFamily != AddressFamily.InterNetwork || address.ToString() != host ||
                port < 1 || port > 65535 || address.Equals(IPAddress.Any) || address.Equals(IPAddress.Broadcast) ||
                address.GetAddressBytes()[0] >= 224)
            {
                error = "Enter a unicast IPv4 address and a port from 1 to 65535.";
                LastError = error;
                return false;
            }
            var endpoint = new UriBuilder("ws", host, port, "/").Uri;
            if (_transport != null && _desiredEndpoint == endpoint && _transport.State != "Disconnected") return true;
            StopTransport(false);
            _desiredEndpoint = endpoint;
            LastError = "";
            LastServiceResult = null;
            if (isActiveAndEnabled && !_paused) StartTransport();
            return true;
        }

        public void Disconnect() => StopTransport(false);

        public string StopRobot() => QueueService(StopService, true);
        public string ResetRobotStop() => QueueService(ResetService, false);
        public string HomeArm() => QueueService(HomeService, false);

        // Cancel queued work; a request whose send already began may have executed.
        // Late responses are ignored by the existing request-ID correlation.
        public bool CancelServiceRequest(string id, string message)
        {
            if (string.IsNullOrEmpty(id) || !_pending.TryGetValue(id, out Request request)) return false;
            Transport transport = _transport;
            if (transport != null)
            {
                lock (transport.Gate)
                {
                    Interlocked.Exchange(ref request.Cancelled, 1);
                    for (var node = transport.Outgoing.First; node != null;)
                    {
                        var next = node.Next;
                        if (ReferenceEquals(node.Value, request)) transport.Outgoing.Remove(node);
                        node = next;
                    }
                }
            }
            Complete(request, false, false, false, message);
            return true;
        }

        private string QueueService(string service, bool urgent)
        {
            Transport transport = _transport;
            if (transport == null || !transport.Connected) return Reject("ROS bridge is disconnected; request was not sent.");
            // Emergency stop can always be requested. Reset/home require recent explicit state,
            // and a home request cannot race a locally pending reset/stop.
            if (!urgent && (!StatusFresh || (service == HomeService && !ArmPiTelemetryParser.CanHome(Status, StatusFresh))))
                return Reject("Fresh, eligible robot status is required for this request.");
            if (!urgent && _pending.Count > 0) return Reject("Wait for the pending robot service response.");
            string id = "armpi-" + Guid.NewGuid().ToString("N");
            var request = new Request { Id = id, Service = service, Epoch = transport.Epoch,
                Deadline = Now + Math.Max(0.1, serviceTimeoutSeconds),
                Json = "{\"op\":\"call_service\",\"service\":\"" + service + "\",\"id\":\"" + id + "\",\"args\":{}}" };
            var superseded = new List<Request>();
            lock (transport.Gate)
            {
                if (!transport.Connected || transport.Epoch != request.Epoch) return Reject("Connection changed; request was not sent.");
                if (urgent)
                {
                    foreach (Request old in _pending.Values)
                    {
                        if (old.SendStarted && old.Service != StopService) continue;
                        Interlocked.Exchange(ref old.Cancelled, 1);
                        superseded.Add(old);
                    }
                    for (var node = transport.Outgoing.First; node != null;)
                    {
                        var next = node.Next;
                        if (node.Value.Cancelled != 0) transport.Outgoing.Remove(node);
                        node = next;
                    }
                }
                if (_pending.Count - superseded.Count >= MaximumRequests) return Reject("Robot service queue is full.");
                _pending.Add(id, request);
                if (urgent) transport.Outgoing.AddFirst(request);
                else transport.Outgoing.AddLast(request);
            }
            foreach (Request old in superseded) Complete(old, false, false, false, "Superseded by a newer stop; earlier execution is unconfirmed.");
            return id;
        }

        private string Reject(string message) { LastError = message; StateChanged?.Invoke(); return null; }

        private void StartTransport()
        {
            if (_transport != null || _desiredEndpoint == null) return;
            ClearSnapshots();
            _observedEpoch = -1;
            _observedState = null;
            _observedConnected = false;
            var transport = new Transport(_desiredEndpoint, Math.Max(0.1, connectTimeoutSeconds));
            _transport = transport;
            _ = Task.Run(() => RunTransport(transport));
        }

        private void StopTransport(bool retainEndpoint)
        {
            Transport old = _transport;
            _transport = null;
            if (!retainEndpoint) _desiredEndpoint = null;
            if (old != null)
            {
                old.Connected = false;
                try { old.Cancellation.Cancel(); } catch (ObjectDisposedException) { }
                lock (old.Gate)
                {
                    foreach (var request in old.Outgoing) Interlocked.Exchange(ref request.Cancelled, 1);
                    old.Outgoing.Clear();
                    old.Incoming.Clear();
                    old.Socket?.Abort();
                }
            }
            ClearSnapshots();
            foreach (Request request in new List<Request>(_pending.Values))
                Complete(request, false, false, false, "Disconnected; service execution is unconfirmed.");
            _observedConnected = false;
            StateChanged?.Invoke();
        }

        private void ClearSnapshots()
        {
            Status = null;
            JointStates = null;
            BridgeCapabilities = null;
            _statusEpoch = _jointEpoch = _bridgeEpoch = -1;
            LastStatusTime = LastJointStatesTime = LastBridgeStateTime = double.NegativeInfinity;
        }
        private void OnEnable() { if (!_paused) StartTransport(); }
        private void OnDisable() => StopTransport(false);
        private void OnApplicationPause(bool paused)
        {
            _paused = paused;
            if (paused) StopTransport(true);
            else if (isActiveAndEnabled) StartTransport();
        }
        private void Update() => Tick();

        public void Tick()
        {
            Transport transport = _transport;
            if (transport == null) return;
            bool connected = transport.Connected;
            int epoch = transport.Epoch;
            if (_observedEpoch != epoch || _observedConnected != connected || _observedState != transport.State)
            {
                if (_observedEpoch != epoch || !connected) ClearSnapshots();
                _observedEpoch = epoch;
                _observedConnected = connected;
                _observedState = transport.State;
                LastError = transport.Error;
                StateChanged?.Invoke();
            }
            for (int i = 0; i < MaximumFrames && _transport == transport; i++)
            {
                Frame frame;
                lock (transport.Gate)
                {
                    if (transport.Incoming.Count == 0) break;
                    frame = transport.Incoming.Dequeue();
                }
                if (!transport.Connected || frame.Epoch != transport.Epoch) continue;
                HandleMessage(frame);
            }
            foreach (Request request in new List<Request>(_pending.Values))
            {
                if (_transport != transport) break;
                if (!transport.Connected || request.Epoch != transport.Epoch)
                    Complete(request, false, false, false, "Connection lost; service execution is unconfirmed.");
                else if (Now >= request.Deadline)
                    Complete(request, false, false, true, "Response timed out; service execution is unconfirmed.");
            }
        }

        private void HandleMessage(Frame frame)
        {
            if (!ArmPiBoundedJson.TryParseObject(frame.Json, out var root)) return;
            if (ArmPiTelemetryParser.TryBridgePublication(root, out var capabilities))
            {
                BridgeCapabilities = capabilities;
                _bridgeEpoch = frame.Epoch;
                LastBridgeStateTime = frame.ReceivedAt;
                StateChanged?.Invoke();
                return;
            }
            if (ArmPiTelemetryParser.TryPublication(root, out var status, out var joints))
            {
                if (status != null) { Status = status; _statusEpoch = frame.Epoch; LastStatusTime = frame.ReceivedAt; }
                if (joints != null) { JointStates = joints; _jointEpoch = frame.Epoch; LastJointStatesTime = frame.ReceivedAt; }
                StateChanged?.Invoke();
                return;
            }
            if (!ArmPiTelemetryParser.Text(root, "op", out var op) ||
                !ArmPiTelemetryParser.Text(root, "id", out var id) || !_pending.TryGetValue(id, out var request) ||
                request.Epoch != frame.Epoch || frame.ReceivedAt > request.Deadline) return;
            if (op == "service_response")
            {
                if (!ArmPiTelemetryParser.TryServiceResponse(root, request.Id, request.Service, out var response)) return;
                Complete(request, response.Success, true, false, response.Message +
                    (response.Success ? " Service acceptance does not confirm physical completion." : ""));
            }
            else if (op == "status" && ArmPiTelemetryParser.Text(root, "level", out var level) && level == "error")
            {
                string message = ArmPiTelemetryParser.Text(root, "msg", out var detail, 2048) ? detail : "ROS bridge rejected the request.";
                Complete(request, false, true, false, message);
            }
        }

        private void Complete(Request request, bool success, bool acknowledged, bool timedOut, string message)
        {
            if (!_pending.Remove(request.Id)) return;
            Interlocked.Exchange(ref request.Cancelled, 1);
            LastServiceResult = new ArmPiServiceResult { Id = request.Id, Service = request.Service,
                Success = success, Acknowledged = acknowledged, TimedOut = timedOut, Message = message };
            ServiceCompleted?.Invoke(LastServiceResult);
            StateChanged?.Invoke();
        }

        public static bool Fresh(int valueEpoch, int connectionEpoch, double receivedAt, double now, double maximumAge) =>
            ArmPiTelemetryParser.Fresh(valueEpoch, connectionEpoch, receivedAt, now, maximumAge);

        private static async Task RunTransport(Transport transport)
        {
            CancellationToken lifetime = transport.Cancellation.Token;
            double retryDelay = 0.5;
            try
            {
                while (!lifetime.IsCancellationRequested)
                {
                    double connectedAt = 0;
                    using (var socket = new ClientWebSocket())
                    {
                        socket.Options.KeepAliveInterval = TimeSpan.FromSeconds(10);
                        lock (transport.Gate) transport.Socket = socket;
                        try
                        {
                            using (var timeout = CancellationTokenSource.CreateLinkedTokenSource(lifetime))
                            {
                                timeout.CancelAfter(TimeSpan.FromSeconds(transport.ConnectTimeout));
                                await socket.ConnectAsync(transport.Endpoint, timeout.Token).ConfigureAwait(false);
                            }
                            int epoch = Interlocked.Increment(ref transport.Epoch);
                            using (var timeout = CancellationTokenSource.CreateLinkedTokenSource(lifetime))
                            {
                                timeout.CancelAfter(TimeSpan.FromSeconds(transport.ConnectTimeout));
                                await Send(socket, Subscribe(ArmPiTelemetryParser.StatusTopic, "std_msgs/msg/String", 100), timeout.Token).ConfigureAwait(false);
                                await Send(socket, Subscribe(ArmPiTelemetryParser.JointStatesTopic, "sensor_msgs/msg/JointState", 50), timeout.Token).ConfigureAwait(false);
                                await Send(socket, Subscribe(ArmPiTelemetryParser.BridgeStateTopic, "std_msgs/msg/String", 100), timeout.Token).ConfigureAwait(false);
                            }
                            transport.Error = "";
                            transport.State = "Connected";
                            transport.Connected = true;
                            connectedAt = Now;
                            using (var cycle = CancellationTokenSource.CreateLinkedTokenSource(lifetime))
                            {
                                Task receiver = ReceiveLoop(transport, socket, epoch, cycle.Token);
                                Task sender = SendLoop(transport, socket, epoch, cycle.Token);
                                Task first = await Task.WhenAny(receiver, sender).ConfigureAwait(false);
                                cycle.Cancel();
                                socket.Abort();
                                try { await Task.WhenAll(receiver, sender).ConfigureAwait(false); }
                                catch { if (first.IsFaulted) await first.ConfigureAwait(false); }
                                if (!lifetime.IsCancellationRequested) throw new IOException("ROS bridge connection closed.");
                            }
                        }
                        catch (Exception error) when (error is WebSocketException || error is IOException ||
                            error is OperationCanceledException || error is InvalidOperationException || error is ObjectDisposedException)
                        { if (!lifetime.IsCancellationRequested) transport.Error = error.Message; }
                        finally
                        {
                            transport.Connected = false;
                            lock (transport.Gate)
                            {
                                foreach (Request request in transport.Outgoing) Interlocked.Exchange(ref request.Cancelled, 1);
                                transport.Outgoing.Clear();
                                transport.Incoming.Clear();
                                transport.Socket = null;
                            }
                        }
                    }
                    if (lifetime.IsCancellationRequested) break;
                    transport.State = "Reconnecting";
                    // Reconnection restores subscriptions only. Service calls are never replayed.
                    if (connectedAt > 0 && Now - connectedAt >= 5) retryDelay = 0.5;
                    await Task.Delay(TimeSpan.FromSeconds(retryDelay), lifetime).ConfigureAwait(false);
                    retryDelay = Math.Min(8, retryDelay * 2);
                }
            }
            catch (OperationCanceledException) { }
            catch (Exception error) { transport.Error = error.Message; }
            finally { transport.Connected = false; transport.State = "Disconnected"; transport.Cancellation.Dispose(); }
        }

        private static string Subscribe(string topic, string type, int interval) =>
            "{\"op\":\"subscribe\",\"topic\":\"" + topic + "\",\"type\":\"" + type +
            "\",\"throttle_rate\":" + interval + ",\"queue_length\":1}";

        private static async Task ReceiveLoop(Transport transport, ClientWebSocket socket, int epoch, CancellationToken token)
        {
            byte[] buffer = new byte[4096];
            while (!token.IsCancellationRequested)
            {
                using (var message = new MemoryStream())
                {
                    WebSocketReceiveResult result;
                    do
                    {
                        result = await socket.ReceiveAsync(new ArraySegment<byte>(buffer), token).ConfigureAwait(false);
                        if (result.MessageType != WebSocketMessageType.Text) throw new IOException("ROS bridge sent a close or binary frame.");
                        if (message.Length + result.Count > ArmPiTelemetryParser.MaximumMessageBytes) throw new IOException("ROS message exceeds 64 KiB.");
                        message.Write(buffer, 0, result.Count);
                    } while (!result.EndOfMessage);
                    string json;
                    try { json = Utf8.GetString(message.GetBuffer(), 0, (int)message.Length); }
                    catch (DecoderFallbackException) { throw new IOException("ROS bridge message is not UTF-8."); }
                    lock (transport.Gate)
                    {
                        if (transport.Incoming.Count >= MaximumFrames) throw new IOException("ROS bridge receive queue overflow.");
                        transport.Incoming.Enqueue(new Frame { Epoch = epoch, Json = json, ReceivedAt = Now });
                    }
                }
            }
        }

        private static async Task SendLoop(Transport transport, ClientWebSocket socket, int epoch, CancellationToken token)
        {
            while (!token.IsCancellationRequested)
            {
                Request request = null;
                lock (transport.Gate)
                {
                    if (transport.Outgoing.Count > 0) { request = transport.Outgoing.First.Value; transport.Outgoing.RemoveFirst(); }
                }
                if (request == null) { await Task.Delay(10, token).ConfigureAwait(false); continue; }
                if (request.Cancelled != 0 || request.Epoch != epoch || Now >= request.Deadline) continue;
                using (var timeout = CancellationTokenSource.CreateLinkedTokenSource(token))
                {
                    timeout.CancelAfter(TimeSpan.FromSeconds(Math.Max(0.01, request.Deadline - Now)));
                    Task send;
                    lock (transport.Gate)
                    {
                        if (request.Cancelled != 0 || request.Epoch != epoch || Now >= request.Deadline) continue;
                        request.SendStarted = true;
                        send = Send(socket, request.Json, timeout.Token);
                    }
                    await send.ConfigureAwait(false);
                }
            }
        }
        private static Task Send(ClientWebSocket socket, string json, CancellationToken token) =>
            socket.SendAsync(new ArraySegment<byte>(Utf8.GetBytes(json)), WebSocketMessageType.Text, true, token);
    }
}
