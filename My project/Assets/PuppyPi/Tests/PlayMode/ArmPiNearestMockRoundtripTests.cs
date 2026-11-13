using System;
using System.Collections;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.IO;
using System.Net.WebSockets;
using System.Reflection;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.TestTools;

namespace PuppyPi.Tests
{
    public sealed class ArmPiNearestMockRoundtripTests
    {
        // Production UDP client -> unmodified pinned upstream mock -> real raw
        // rosbridge WebSocket. The public mock omits some production C++ status
        // fields, so this does not fabricate telemetry readiness or claim to test
        // ArmPiTelemetryClient/SDK integration. The separate EditMode fixture does.
        [UnityTest]
        public IEnumerator RawCartesianRequestIsAckedWhileServerReportsItsDifferentNearestGoal()
        {
            if (!Port("ARMPI_NEAREST_MOCK_CONTROL_PORT", out int controlPort) ||
                !Port("ARMPI_NEAREST_MOCK_ROSBRIDGE_PORT", out int statusPort))
            {
                Assert.Ignore("Start the pinned nearest-policy mock on loopback and set ARMPI_NEAREST_MOCK_CONTROL_PORT/ARMPI_NEAREST_MOCK_ROSBRIDGE_PORT.");
                yield break;
            }

            var root = new GameObject("Nearest reference mock loopback-only fixture");
            root.SetActive(false);
            var client = root.AddComponent<ArmPiV3Client>();
            var sent = new List<string>();
            client.Transport.PacketSent += packet => { if (sent.Count >= 256) sent.RemoveAt(0); sent.Add(packet.Json); };
            var observer = new RawStatusObserver();
            try
            {
                Task opening = observer.Connect(statusPort);
                yield return Wait(() => opening.IsCompleted, 6, "actual raw rosbridge WebSocket connection", observer.Pump,
                    () => observer.Diagnostics);
                opening.GetAwaiter().GetResult();
                root.SetActive(true);
                Assert.That(client.ConnectTo("127.0.0.1", controlPort, out string error), Is.True, error);
                Action pump = () => { observer.Pump(); Focus(client); };
                Func<string> diagnostics = () => "base=" + client.Session.Base.ServerState + "/" + client.Session.Base.ServerReason +
                    ", arm=" + client.Session.Arm.ServerState + "/" + client.Session.Arm.ServerReason + "; " + observer.Diagnostics;
                yield return Wait(() => client.Session.Base.NeutralConfirmed, 3, "base neutral ACK", pump, diagnostics);
                yield return Wait(() => client.Session.Arm.NeutralConfirmed, 3, "arm neutral ACK", pump, diagnostics);
                yield return Wait(() => observer.Latest != null && observer.Latest.arm_current != null, 6,
                    "raw /armpi/status from pinned mock_robot with arm_current", pump, diagnostics);
                // This pinned public mock identifies itself as mock_robot and
                // publishes no hardware field. Do not invent production fields.
                Assert.That(observer.Latest.source, Is.EqualTo("mock_robot"));

                // The exact raw request is not reachable at this fixed pitch by
                // the legacy local solver. The server nearest policy owns repair.
                var requested = new ArmPiCartesianTarget(.15, 0, .12, -Math.PI / 2, .37);
                Assert.That(new ArmPiKinematics().Inverse(requested.X, requested.Y, requested.Z, requested.Pitch, new double[4]),
                    Is.Not.EqualTo(ArmPiIkStatus.Ok));
                long before = observer.Revision;
                Action feed = () => { pump(); client.SetArmInput(true, true, requested); };
                yield return Wait(() => client.Session.LastAcceptedArmTarget.HasValue &&
                    Same(client.Session.LastAcceptedArmTarget.Value, requested) && client.Session.Arm.ServerState == "active" &&
                    observer.Revision > before && CorrectedGoal(observer.Latest, requested),
                    7, "active request ACK and a later independently reported nearest goal", feed, diagnostics);

                RawTarget applied = observer.Latest.arm_target;
                Assert.That(Math.Abs(applied.pitch - requested.Pitch), Is.GreaterThan(.01),
                    "The mock must demonstrate actual server pitch correction");
                Assert.That(applied.x, Is.InRange(.05, .32));
                Assert.That(applied.y, Is.InRange(-.25, .25));
                Assert.That(applied.z, Is.InRange(-.08, .32));
                Assert.That(applied.gripper, Is.EqualTo(requested.Gripper).Within(.00011));
                Assert.That(client.Session.Arm.Armed, Is.True);
                Assert.That(Same(client.Session.LastAcceptedArmTarget.Value, requested), Is.True,
                    "Accepted history is request history: an ACK is not an applied-pose measurement");
                bool sawRaw = false;
                foreach (string json in sent)
                {
                    Wire wire = JsonUtility.FromJson<Wire>(json);
                    if (wire.type != "arm_command" || !wire.control_active) continue;
                    Assert.That(wire.x, Is.EqualTo(requested.X).Within(1e-12));
                    Assert.That(wire.y, Is.EqualTo(requested.Y).Within(1e-12));
                    Assert.That(wire.z, Is.EqualTo(requested.Z).Within(1e-12));
                    Assert.That(wire.pitch, Is.EqualTo(requested.Pitch).Within(1e-12));
                    Assert.That(wire.gripper, Is.EqualTo(requested.Gripper).Within(1e-12));
                    sawRaw = true;
                }
                Assert.That(sawRaw, Is.True, "The actual UDP send event must carry the unprojected request");

                client.SetArmInput(false, false, requested);
                yield return Wait(() => client.Session.Arm.NeutralConfirmed && !client.Session.Arm.Armed, 3,
                    "release neutral ACK", () => { pump(); client.SetArmInput(false, false, requested); });
                Assert.That(client.Session.Arm.ServerState, Is.EqualTo("idle"));
                client.DisconnectSession();
                Assert.That(client.Transport.HasSocket, Is.False);
                Assert.That(client.Session.Retired, Is.True);
                LogAssert.NoUnexpectedReceived();
            }
            finally
            {
                client.DisconnectSession();
                observer.Dispose();
                UnityEngine.Object.Destroy(root);
            }
        }

        private static bool Port(string key, out int value) => int.TryParse(Environment.GetEnvironmentVariable(key), out value) && value >= 1 && value <= 65535;
        private static bool Same(ArmPiCartesianTarget a, ArmPiCartesianTarget b) => Math.Abs(a.X - b.X) < 1e-10 &&
            Math.Abs(a.Y - b.Y) < 1e-10 && Math.Abs(a.Z - b.Z) < 1e-10 && Math.Abs(a.Pitch - b.Pitch) < 1e-10 && Math.Abs(a.Gripper - b.Gripper) < 1e-10;
        private static bool CorrectedGoal(RawStatus status, ArmPiCartesianTarget requested) => status != null && status.arm_state == "active" &&
            status.arm_target != null && Finite(status.arm_target.x) && Finite(status.arm_target.y) && Finite(status.arm_target.z) &&
            Finite(status.arm_target.pitch) && Math.Abs(status.arm_target.gripper - requested.Gripper) < .00011 &&
            Math.Abs(status.arm_target.pitch - requested.Pitch) > .01;
        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
        private static void Focus(ArmPiV3Client client) => typeof(ArmPiV3Client).GetMethod("OnApplicationFocus", BindingFlags.Instance | BindingFlags.NonPublic)
            .Invoke(client, new object[] { true });
        private static IEnumerator Wait(Func<bool> condition, double seconds, string detail, Action feed, Func<string> diagnostics = null)
        {
            double deadline = Time.realtimeSinceStartupAsDouble + seconds;
            while (!condition() && Time.realtimeSinceStartupAsDouble < deadline) { feed(); yield return null; }
            Assert.That(condition(), Is.True, "Timed out waiting for " + detail + (diagnostics == null ? "" : "; " + diagnostics()));
        }

        [Serializable]
        private sealed class Wire { public string type; public bool control_active; public double x, y, z, pitch, gripper; }
        [Serializable]
        private sealed class RawTarget { public double x, y, z, pitch, gripper; }
        [Serializable]
        private sealed class RawStatus { public string source, arm_state; public RawTarget arm_current, arm_target; }
        [Serializable]
        private sealed class Envelope { public string op, topic; public StringMessage msg; }
        [Serializable]
        private sealed class StringMessage { public string data; }

        private sealed class RawStatusObserver : IDisposable
        {
            private readonly ClientWebSocket _socket = new ClientWebSocket();
            private readonly CancellationTokenSource _cancel = new CancellationTokenSource();
            private readonly ConcurrentQueue<string> _messages = new ConcurrentQueue<string>();
            private readonly ConcurrentQueue<Exception> _errors = new ConcurrentQueue<Exception>();
            private Task _reader;
            private long _frames, _statusFrames;
            private string _lastSource;
            public RawStatus Latest { get; private set; }
            public long Revision { get; private set; }
            public string Diagnostics => "WebSocket=" + _socket.State + ", frames=" + _frames + ", statusFrames=" + _statusFrames +
                ", lastSource=" + (_lastSource ?? "<none>") + ", acceptedStatus=" + Revision +
                ", arm_current=" + (Latest != null && Latest.arm_current != null);

            public async Task Connect(int port)
            {
                // The caller can choose only ports; remote hosts are impossible.
                await _socket.ConnectAsync(new Uri("ws://127.0.0.1:" + port + "/"), _cancel.Token).ConfigureAwait(false);
                byte[] subscription = Encoding.UTF8.GetBytes("{\"op\":\"subscribe\",\"topic\":\"/armpi/status\",\"type\":\"std_msgs/msg/String\",\"throttle_rate\":100,\"queue_length\":1}");
                await _socket.SendAsync(new ArraySegment<byte>(subscription), WebSocketMessageType.Text, true, _cancel.Token).ConfigureAwait(false);
                _reader = Receive();
            }

            private async Task Receive()
            {
                var buffer = new byte[8192];
                var utf8 = new UTF8Encoding(false, true);
                try
                {
                    while (!_cancel.IsCancellationRequested)
                    {
                        using (var frame = new MemoryStream())
                        {
                            WebSocketReceiveResult part;
                            do
                            {
                                part = await _socket.ReceiveAsync(new ArraySegment<byte>(buffer), _cancel.Token).ConfigureAwait(false);
                                if (part.MessageType == WebSocketMessageType.Close) throw new IOException("Mock closed the status stream unexpectedly");
                                if (part.MessageType != WebSocketMessageType.Text || frame.Length + part.Count > 65536)
                                    throw new IOException("Unexpected or oversized mock rosbridge message");
                                frame.Write(buffer, 0, part.Count);
                            } while (!part.EndOfMessage);
                            _messages.Enqueue(utf8.GetString(frame.ToArray()));
                        }
                    }
                }
                catch (Exception error)
                {
                    if (!_cancel.IsCancellationRequested) _errors.Enqueue(error);
                }
            }

            public void Pump()
            {
                if (_errors.TryDequeue(out Exception error)) throw new InvalidOperationException("Raw mock status observer failed", error);
                while (_messages.TryDequeue(out string json))
                {
                    _frames++;
                    Envelope envelope = JsonUtility.FromJson<Envelope>(json);
                    if (envelope.op != "publish" || envelope.topic != "/armpi/status" || envelope.msg == null || envelope.msg.data == null) continue;
                    _statusFrames++;
                    RawStatus parsed = JsonUtility.FromJson<RawStatus>(envelope.msg.data);
                    _lastSource = parsed.source;
                    if (parsed.source != "mock_robot") continue;
                    Latest = parsed;
                    Revision++;
                }
            }

            public void Dispose()
            {
                _cancel.Cancel();
                _socket.Abort();
                _socket.Dispose();
                // Receive catches cancellation; it cannot leak an unobserved fault.
                _cancel.Dispose();
            }
        }
    }
}
