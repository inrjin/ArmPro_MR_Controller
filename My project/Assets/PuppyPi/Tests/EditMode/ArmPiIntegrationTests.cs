using System;
using System.IO;
using System.Reflection;
using System.Text;
using NUnit.Framework;
using UnityEngine;
using Object = UnityEngine.Object;

namespace PuppyPi.Tests
{
    public sealed class ArmPiIntegrationTests
    {
        [Test]
        public void EnablingTheArmPiComponentsDoesNotConnectToAnyRobot()
        {
            GameObject root = Fixture(out var controller);
            try
            {
                int sent = 0;
                controller.driveClient.Transport.PacketSent += packet => sent++;
                root.SetActive(true);
                Assert.That(controller.driveClient.networkEnabled, Is.False);
                Assert.That(controller.driveClient.Transport.Enabled, Is.False);
                Assert.That(controller.driveClient.Transport.HasSocket, Is.False);
                Assert.That(controller.driveClient.Transport.RemoteEndpoint, Is.Empty);
                Assert.That(controller.telemetry.IsConnected, Is.False);
                Assert.That(controller.telemetry.ConnectionState, Is.EqualTo("Disconnected"));
                Assert.That(controller.cameraStream.IsStreaming, Is.False);
                Assert.That(sent, Is.Zero);
            }
            finally { Object.DestroyImmediate(root); }
        }

        [Test]
        public void StopBeforeConnectionIsRetainedAndCannotBeClearedByTheDisconnectedUi()
        {
            GameObject root = Fixture(out var controller);
            try
            {
                controller.Stop();
                Assert.That(controller.driveClient.Session.Emergency, Is.True);
                Assert.That(controller.driveClient.Session.EmergencyStopPending, Is.True);
                Assert.That(controller.driveClient.Transport.HasSocket, Is.False);
                Assert.That(controller.CanClearStop, Is.False);
                controller.ClearUdpStop();
                Assert.That(controller.driveClient.Session.EmergencyStopPending, Is.True);
                Assert.That(controller.driveClient.Session.ClearEmergencyPending, Is.False);
                Assert.That(controller.driveClient.Session.LastSequence, Is.Zero);
            }
            finally { Object.DestroyImmediate(root); }
        }

        [TestCase("", 5001)]
        [TestCase("not-an-ip", 5001)]
        [TestCase("0.0.0.0", 5001)]
        [TestCase("255.255.255.255", 5001)]
        [TestCase("224.0.0.1", 5001)]
        [TestCase("127.0.0.1", 0)]
        public void InvalidTargetDoesNotStartAuxiliaryConnectionsOrReplaceTheSession(string address, int port)
        {
            GameObject root = Fixture(out var controller);
            try
            {
                string session = controller.driveClient.Session.ClientId;
                Assert.That(controller.ConnectTo(address, port), Is.False);
                Assert.That(controller.driveClient.Session.ClientId, Is.EqualTo(session));
                Assert.That(controller.driveClient.Session.Retired, Is.False);
                Assert.That(controller.driveClient.Session.LastSequence, Is.Zero);
                Assert.That(controller.driveClient.networkEnabled, Is.False);
                Assert.That(controller.driveClient.Transport.HasSocket, Is.False);
                Assert.That(controller.telemetry.ConnectionState, Is.EqualTo("Disconnected"));
                Assert.That(controller.telemetry.Status, Is.Null);
                Assert.That(controller.cameraStream.Status, Is.EqualTo("Camera disconnected"));
            }
            finally { Object.DestroyImmediate(root); }
        }

        [TestCase(false)]
        [TestCase(true)]
        public void LogWriteAndCloseFailuresCannotEscapeIntoTheControlLoop(bool endingTrial)
        {
            var root = new GameObject("ArmPi failing logger fixture");
            root.SetActive(false);
            try
            {
                var logger = root.AddComponent<ArmPiExperimentLogger>();
                var stream = new FaultingStream();
                var writer = new StreamWriter(stream, new UTF8Encoding(false)) { AutoFlush = true };
                typeof(ArmPiExperimentLogger).GetField("_writer", BindingFlags.Instance | BindingFlags.NonPublic)
                    .SetValue(logger, writer);
                stream.Failing = true;
                if (endingTrial) Assert.DoesNotThrow(logger.EndTrial);
                else Assert.DoesNotThrow(() => logger.MarkOutcome("observer result"));
                Assert.That(logger.Recording, Is.False);
                Assert.That(logger.LastError, Is.Not.Empty);
                Assert.DoesNotThrow(logger.EndTrial);
            }
            finally { Object.DestroyImmediate(root); }
        }

        private static GameObject Fixture(out ArmPiRobotController controller)
        {
            var root = new GameObject("ArmPi disconnected integration fixture");
            root.SetActive(false);
            var client = root.AddComponent<ArmPiV3Client>();
            var telemetry = root.AddComponent<ArmPiTelemetryClient>();
            var camera = root.AddComponent<PuppyPiCameraStream>();
            controller = root.AddComponent<ArmPiRobotController>();
            controller.driveClient = client;
            controller.telemetry = telemetry;
            controller.cameraStream = camera;
            return root;
        }

        private sealed class FaultingStream : MemoryStream
        {
            public bool Failing;
            public override void Write(byte[] buffer, int offset, int count)
            { if (Failing) throw new IOException("Simulated recording sink failure."); base.Write(buffer, offset, count); }
            public override void Flush()
            { if (Failing) throw new IOException("Simulated recording close failure."); base.Flush(); }
        }
    }
}
