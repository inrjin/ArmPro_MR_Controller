using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using NUnit.Framework;

namespace PuppyPi.Tests
{
    // These sockets only address loopback and use ephemeral ports; no discovery broadcast or robot is contacted.
    public sealed class ArmPiV3TransportTests
    {
        private UdpClient _peer;
        private ArmPiV3Transport _transport;
        private readonly List<ArmPiV3Packet> _sent = new List<ArmPiV3Packet>();
        private static readonly ArmPiCartesianTarget Target = new ArmPiCartesianTarget(0.11, 0, 0.08, -1, 0.5);

        private sealed class Datagram
        {
            public string Json;
            public IPEndPoint Source;
        }

        [SetUp]
        public void SetUp()
        {
            _sent.Clear();
            _peer = new UdpClient(new IPEndPoint(IPAddress.Loopback, 0));
            _peer.Client.ReceiveTimeout = 1000;
            _transport = new ArmPiV3Transport();
            _transport.PacketSent += packet => _sent.Add(packet);
        }

        [TearDown]
        public void TearDown()
        {
            _transport?.Dispose();
            _peer?.Close();
        }

        private List<Datagram> Read(int count)
        {
            var datagrams = new List<Datagram>();
            for (int i = 0; i < count; i++)
            {
                Assert.That(_peer.Client.Poll(1000000, SelectMode.SelectRead), Is.True, "Missing loopback datagram " + i);
                var source = new IPEndPoint(IPAddress.Any, 0);
                byte[] bytes = _peer.Receive(ref source);
                datagrams.Add(new Datagram { Json = Encoding.UTF8.GetString(bytes), Source = source });
            }
            return datagrams;
        }

        private List<Datagram> Connect(double now = 0)
        {
            int port = ((IPEndPoint)_peer.Client.LocalEndPoint).Port;
            Assert.That(_transport.ConnectTo("127.0.0.1", port, now, out string error), Is.True, error);
            _transport.Tick(now);
            return Read(2);
        }

        private void Reply(ArmPiV3Packet packet, IPEndPoint destination,
            string state = "idle", bool emergency = false, UdpClient sender = null)
        {
            string json = "{\"protocol\":3,\"type\":\"ack\",\"client_id\":\"" + _transport.Session.ClientId +
                "\",\"sequence\":" + packet.Sequence.ToString(CultureInfo.InvariantCulture) +
                ",\"accepted\":true,\"reason\":\"ok\",\"emergency_stop\":" + (emergency ? "true" : "false") +
                ",\"state\":\"" + state + "\"}";
            byte[] bytes = Encoding.UTF8.GetBytes(json);
            (sender ?? _peer).Send(bytes, bytes.Length, destination);
        }

        private void TickUntil(Func<bool> done, double now)
        {
            var clock = Stopwatch.StartNew();
            do
            {
                _transport.Tick(now);
                if (done()) return;
                Thread.Sleep(1);
            } while (clock.ElapsedMilliseconds < 1000);
            Assert.That(done(), Is.True, "Expected loopback ACK did not arrive.");
        }

        private IPEndPoint ConnectAndReady()
        {
            List<Datagram> datagrams = Connect();
            Reply(_sent[0], datagrams[0].Source);
            Reply(_sent[1], datagrams[1].Source);
            TickUntil(() => _transport.Session.Base.NeutralConfirmed && _transport.Session.Arm.NeutralConfirmed, 0.01);
            return datagrams[0].Source;
        }

        private void GrabBoth(double now)
        {
            _transport.SetBaseInput(true, true, 0.5, 0, -0.25, now);
            _transport.SetArmInput(true, true, Target, now);
            Assert.That(_transport.Session.Base.Armed && _transport.Session.Arm.Armed, Is.True);
        }

        private void Input(ArmPiChannel channel, bool grabbed, bool valid, double now)
        {
            if (channel == ArmPiChannel.Base) _transport.SetBaseInput(grabbed, valid, 0.5, 0, -0.25, now);
            else _transport.SetArmInput(grabbed, valid, Target, now);
        }

        [Test]
        public void BothChannelsUseOneActualSocketAndOneMonotonicSequence()
        {
            List<Datagram> initial = Connect();
            Assert.That(initial[0].Source.Port, Is.EqualTo(_transport.LocalPort));
            Assert.That(initial[1].Source, Is.EqualTo(initial[0].Source));
            Assert.That(initial[0].Json, Does.Contain("\"type\":\"command\""));
            Assert.That(initial[1].Json, Does.Contain("\"type\":\"arm_command\""));
            Assert.That(_sent[1].Sequence, Is.EqualTo(_sent[0].Sequence + 1));
            Assert.That(_sent.All(packet => packet.IsNeutral), Is.True);
            Reply(_sent[1], initial[1].Source);
            TickUntil(() => _transport.Session.Arm.NeutralConfirmed, 0.01);
            Assert.That(_transport.Session.Base.NeutralConfirmed, Is.False);
            Reply(_sent[0], initial[0].Source);
            TickUntil(() => _transport.Session.Base.NeutralConfirmed, 0.02);
            GrabBoth(0.03);
            _transport.Tick(0.051);
            List<Datagram> active = Read(2);
            Assert.That(active.All(packet => packet.Source.Port == initial[0].Source.Port), Is.True);
            Assert.That(_sent.Skip(2).All(packet => !packet.IsNeutral), Is.True);
            Assert.That(_sent[3].Sequence, Is.EqualTo(_sent[0].Sequence + 3));
        }

        [Test]
        public void AckFromDifferentLoopbackPortCannotArmOrRefreshConnection()
        {
            List<Datagram> initial = Connect();
            using (var foreign = new UdpClient(new IPEndPoint(IPAddress.Loopback, 0)))
            {
                Reply(_sent[0], initial[0].Source, sender: foreign);
                Thread.Sleep(10);
                _transport.Tick(0.01);
                Assert.That(_transport.Session.Base.Connected, Is.False);
                Assert.That(_transport.Session.Base.LastAckSequence, Is.EqualTo(-1));
            }
            Reply(_sent[0], initial[0].Source);
            TickUntil(() => _transport.Session.Base.Connected, 0.02);
            Assert.That(_transport.Session.Base.NeutralConfirmed, Is.True);
        }

        [Test]
        public void FirstGrabBeforeAckCannotBecomeActiveUntilReleaseAndNewGrab()
        {
            List<Datagram> initial = Connect();
            _transport.SetBaseInput(true, true, 1, 0, 1, 0.001);
            Reply(_sent[0], initial[0].Source);
            Reply(_sent[1], initial[1].Source);
            TickUntil(() => _transport.Session.Base.NeutralConfirmed, 0.01);
            _transport.Tick(0.051);
            Read(2);
            Assert.That(_sent[2].IsNeutral, Is.True);
            _transport.SetBaseInput(false, false, 0, 0, 0, 0.06);
            _transport.Tick(0.102);
            Read(2);
            ArmPiV3Packet released = _sent.Last(packet => packet.Channel == ArmPiChannel.Base);
            Reply(released, initial[0].Source);
            TickUntil(() => _transport.Session.Base.NeutralConfirmed, 0.11);
            _transport.SetBaseInput(true, true, 1, 0, 0, 0.12);
            _transport.Tick(0.153);
            Read(2);
            Assert.That(_sent.Last(packet => packet.Channel == ArmPiChannel.Base).IsNeutral, Is.False);
        }

        [Test]
        public void LostArmAcksDisarmBothWhileBaseAcksContinue()
        {
            IPEndPoint source = ConnectAndReady();
            GrabBoth(0.02);
            _transport.Tick(0.051);
            Read(2);
            foreach (ArmPiV3Packet packet in _sent.Skip(2).ToArray()) Reply(packet, source, "active");
            TickUntil(() => _transport.Session.Arm.LastAckSequence == _sent[3].Sequence, 0.06);
            foreach (double now in new[] { 0.102, 0.203, 0.304 })
            {
                // Keep the producers live while intentionally dropping only the arm channel ACKs.
                Input(ArmPiChannel.Base, true, true, now);
                Input(ArmPiChannel.Arm, true, true, now);
                _transport.Tick(now);
                Read(2);
                ArmPiV3Packet freshBase = _sent.Last(packet => packet.Channel == ArmPiChannel.Base);
                Reply(freshBase, source, "active");
                TickUntil(() => _transport.Session.Base.LastAckSequence == freshBase.Sequence, now + 0.001);
            }
            _transport.Tick(0.401);
            Assert.That(_transport.Session.Arm.Connected, Is.False);
            Assert.That(_transport.Session.Base.Connected, Is.True);
            Assert.That(_transport.Session.Base.Armed || _transport.Session.Arm.Armed, Is.False);
            Assert.That(_transport.Session.Base.NeutralConfirmed || _transport.Session.Arm.NeutralConfirmed, Is.False);
            Assert.That(_sent.Skip(_sent.Count - 2).All(packet => packet.IsNeutral), Is.True);
        }

        [TestCase(ArmPiChannel.Base)]
        [TestCase(ArmPiChannel.Arm)]
        public void MissingProducerUpdatesNeutralizeDespiteFreshRobotAcksAndRequireRegrab(ArmPiChannel stalled)
        {
            _transport.InputTimeoutSeconds = 0.30;
            IPEndPoint source = ConnectAndReady();
            GrabBoth(0.02);
            _transport.Tick(0.051);
            Read(2);
            foreach (ArmPiV3Packet packet in _sent.Skip(2).ToArray()) Reply(packet, source, "active");
            TickUntil(() => _transport.Session.Arm.LastAckSequence == _sent[3].Sequence, 0.06);
            ArmPiChannel other = stalled == ArmPiChannel.Base ? ArmPiChannel.Arm : ArmPiChannel.Base;
            foreach (double now in new[] { 0.102, 0.203 })
            {
                Input(other, true, true, now);
                int before = _sent.Count;
                _transport.Tick(now);
                Read(_sent.Count - before);
                ArmPiV3Packet latest = _sent.Last();
                foreach (ArmPiV3Packet packet in _sent.Skip(before).ToArray()) Reply(packet, source, "active");
                TickUntil(() => _transport.Session.GetChannel(latest.Channel.Value).LastAckSequence == latest.Sequence,
                    now + 0.001);
            }
            Input(other, true, true, 0.324);
            int beforeExpiry = _sent.Count;
            _transport.Tick(0.324);
            Read(_sent.Count - beforeExpiry);
            Assert.That(_transport.Session.GetChannel(stalled).Connected, Is.True, "Robot ACKs are still fresh.");
            Assert.That(_transport.Session.GetChannel(stalled).Armed, Is.False);
            Assert.That(_transport.Session.GetChannel(stalled).NeutralConfirmed, Is.False);
            Assert.That(_transport.Session.GetChannel(other).Armed, Is.True);
            Assert.That(_sent.Skip(beforeExpiry).Where(packet => packet.Channel == stalled)
                .All(packet => packet.IsNeutral), Is.True);
            ArmPiV3Packet neutral = _sent.Last(packet => packet.Channel == stalled);
            Reply(neutral, source);
            TickUntil(() => _transport.Session.GetChannel(stalled).NeutralConfirmed, 0.33);
            Input(stalled, true, true, 0.34);
            Assert.That(_transport.Session.GetChannel(stalled).Armed, Is.False, "A resumed producer cannot resume a held grab.");
            Input(stalled, false, false, 0.35);
            int beforeReleaseNeutral = _sent.Count;
            _transport.RequestNeutral(stalled, 0.35);
            Read(_sent.Count - beforeReleaseNeutral);
            Reply(_sent.Last(packet => packet.Channel == stalled), source);
            TickUntil(() => _transport.Session.GetChannel(stalled).NeutralConfirmed, 0.36);
            Input(stalled, true, true, 0.37);
            Assert.That(_transport.Session.GetChannel(stalled).Armed, Is.True);
        }

        [Test]
        public void DelayedFrameSendsOnePacketPerChannelWithoutCatchupBurst()
        {
            _transport.AckTimeoutSeconds = 100;
            Connect();
            int before = _sent.Count;
            _transport.Tick(10);
            Assert.That(_sent.Count - before, Is.EqualTo(2));
            Read(2);
            _transport.Tick(10.001);
            Assert.That(_sent.Count - before, Is.EqualTo(2));
            Assert.That(_peer.Client.Available, Is.Zero);
        }

        [Test]
        public void SuspensionReopensSameUuidButExplicitReconnectCreatesNewUuid()
        {
            ConnectAndReady();
            GrabBoth(0.02);
            ArmPiV3Session previous = _transport.Session;
            string identity = previous.ClientId;
            long sequence = previous.LastSequence;
            _transport.Suspend(0.03);
            Read(2);
            Assert.That(_transport.HasSocket, Is.False);
            _transport.Resume(0.04);
            _transport.Tick(1.0);
            Assert.That(_transport.HasSocket, Is.False, "Wait for the previous source-port lease to expire.");
            _transport.Tick(1.14);
            List<Datagram> resumed = Read(2);
            Assert.That(_transport.HasSocket, Is.True);
            Assert.That(_transport.Session.ClientId, Is.EqualTo(identity));
            Assert.That(_transport.Session.LastSequence, Is.GreaterThan(sequence));
            ArmPiV3Packet baseNeutral = _sent[_sent.Count - 2];
            ArmPiV3Packet armNeutral = _sent[_sent.Count - 1];
            Reply(baseNeutral, resumed[0].Source);
            Reply(armNeutral, resumed[1].Source);
            TickUntil(() => previous.Base.NeutralConfirmed && previous.Arm.NeutralConfirmed, 1.15);
            Assert.That(previous.Base.Armed || previous.Arm.Armed, Is.False);
            int port = ((IPEndPoint)_peer.Client.LocalEndPoint).Port;
            Assert.That(_transport.ConnectTo("127.0.0.1", port, 1.2, out _), Is.True);
            Assert.That(previous.Retired, Is.True);
            Assert.That(_transport.Session.ClientId, Is.Not.EqualTo(identity));
            Assert.That(_transport.Session.Base.Armed || _transport.Session.Arm.Armed, Is.False);
        }

        [Test]
        public void EmergencyBeforeConnectIsPreservedAndRetriedUntilStopAck()
        {
            _transport.EmergencyStop(0);
            int port = ((IPEndPoint)_peer.Client.LocalEndPoint).Port;
            Assert.That(_transport.ConnectTo("127.0.0.1", port, 0, out _), Is.True);
            _transport.Tick(0);
            List<Datagram> first = Read(3);
            Assert.That(_sent[0].Kind, Is.EqualTo("emergency_stop"));
            Assert.That(_transport.Session.EmergencyStopPending, Is.True);
            _transport.Tick(0.051);
            List<Datagram> retried = Read(3);
            ArmPiV3Packet stop = _sent.Last(packet => packet.Kind == "emergency_stop");
            Assert.That(stop.Sequence, Is.GreaterThan(_sent[0].Sequence));
            Assert.That(_sent.Where(packet => packet.Channel.HasValue).All(packet => packet.IsNeutral), Is.True);
            Reply(stop, retried[0].Source, "emergency_stop", true);
            TickUntil(() => !_transport.Session.EmergencyStopPending, 0.06);
            Assert.That(_transport.Session.Emergency, Is.True);
            Assert.That(_transport.ClearEmergency(0.07), Is.True);
            Read(1);
            Assert.That(_transport.Session.ClearEmergencyPending, Is.True);
            _transport.Tick(0.121);
            List<Datagram> clearRetries = Read(3);
            ArmPiV3Packet clear = _sent.Last(packet => packet.Kind == "clear_emergency");
            Reply(clear, clearRetries[0].Source, "awaiting_neutral");
            TickUntil(() => !_transport.Session.ClearEmergencyPending, 0.13);
            Assert.That(_transport.Session.Emergency, Is.False);
            Assert.That(_transport.Session.Base.Armed || _transport.Session.Arm.Armed, Is.False);
        }

        [Test]
        public void InvalidCartesianInputIsReplacedWithNeutralOnActualSocket()
        {
            ConnectAndReady();
            _transport.SetArmInput(true, true, new ArmPiCartesianTarget(double.NaN, 0, 0, 0, 0), 0.02);
            Assert.That(_transport.Session.Arm.Armed, Is.True);
            _transport.Tick(0.051);
            List<Datagram> wire = Read(2);
            ArmPiV3Packet arm = _sent.Last(packet => packet.Channel == ArmPiChannel.Arm);
            Assert.That(arm.IsNeutral, Is.True);
            Assert.That(arm.Json, Does.Not.Contain("NaN").And.Not.Contain("Infinity"));
            Assert.That(wire[1].Json, Is.EqualTo(arm.Json));
            Assert.That(_transport.Session.Arm.Armed, Is.False);
            Assert.That(_transport.Status, Does.Contain("invalid input"));
        }

        [Test]
        public void ReleaseSendsNeutralImmediatelyBetweenPeriodicTicks()
        {
            ConnectAndReady();
            GrabBoth(0.02);
            _transport.Tick(0.051);
            Read(2);
            int before = _sent.Count;
            _transport.SetBaseInput(false, false, 0.8, 0.2, 0.5, 0.06);
            List<Datagram> released = Read(1);
            Assert.That(_sent.Count, Is.EqualTo(before + 1));
            Assert.That(_sent.Last().Channel, Is.EqualTo(ArmPiChannel.Base));
            Assert.That(released[0].Json, Does.Contain("\"control_active\":false"));
            Assert.That(_transport.Session.Arm.Armed, Is.True);
        }
    }
}
