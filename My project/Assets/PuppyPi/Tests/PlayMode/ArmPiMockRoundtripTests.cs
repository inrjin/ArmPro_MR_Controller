using System;
using System.Collections;
using System.Collections.Generic;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.TestTools;

namespace PuppyPi.Tests
{
    public sealed class ArmPiMockRoundtripTests
    {
        // The test harness starts the reference Python mock separately. Never accept
        // an IP/hostname from the environment: this fixture only reaches loopback.
        [UnityTest]
        public IEnumerator UnityClientNegotiatesJointCapabilitiesAndRoundtripsThroughTheReferenceMock()
        {
            if (!int.TryParse(Environment.GetEnvironmentVariable("ARMPI_MOCK_CONTROL_PORT"), out int controlPort) ||
                !int.TryParse(Environment.GetEnvironmentVariable("ARMPI_MOCK_ROSBRIDGE_PORT"), out int statusPort) ||
                controlPort < 1 || controlPort > 65535 || statusPort < 1 || statusPort > 65535)
            {
                Assert.Ignore("Start the local Python mock and explicitly set ARMPI_MOCK_CONTROL_PORT/ARMPI_MOCK_ROSBRIDGE_PORT.");
                yield break;
            }

            var root = new GameObject("Unity to Python loopback-only ArmPi fixture");
            root.SetActive(false);
            var client = root.AddComponent<ArmPiV3Client>();
            var telemetry = root.AddComponent<ArmPiTelemetryClient>();
            var controller = root.AddComponent<ArmPiRobotController>();
            controller.driveClient = client;
            controller.telemetry = telemetry;
            var packets = new List<string>();
            client.Transport.PacketSent += packet => { if (packets.Count >= 256) packets.RemoveAt(0); packets.Add(packet.Json); };
            try
            {
                root.SetActive(true);
                Assert.That(client.ConnectTo("127.0.0.1", controlPort, out string error), Is.True, error);
                Assert.That(telemetry.ConnectTo("127.0.0.1", statusPort, out error), Is.True, error);
                yield return Wait(() => client.Session.Base.NeutralConfirmed && client.Session.Arm.NeutralConfirmed &&
                    telemetry.IsFresh && telemetry.JointControlAvailable, 6, "fresh compatible control+bridge status and both neutral ACKs");
                Assert.That(telemetry.Status.Hardware, Is.EqualTo("mock"));
                Assert.That(telemetry.PositionSource, Is.EqualTo(ArmPiPositionSource.Commanded));
                Assert.That(telemetry.JointStates.MeasurementAgeKnown, Is.False);
                var q = new double[4];
                for (int i = 0; i < 4; i++) Assert.That(telemetry.JointStates.TryGetPosition("joint" + (i + 1), out q[i]), Is.True);
                Assert.That(telemetry.JointStates.TryGetPosition("r_joint", out double gripperRadians), Is.True);
                Assert.That(ArmPiGrabMapping.TryGripperFraction(gripperRadians, out double gripper), Is.True);
                var target = new ArmPiJointTarget(q[0] + .04, q[1], q[2], q[3], gripper);

                client.Transport.SelectArmMode(ArmPiArmMode.Joint, Time.realtimeSinceStartupAsDouble);
                Assert.That(client.Session.Arm.NeutralConfirmed, Is.False);
                yield return Wait(() => client.Session.Arm.NeutralConfirmed, 3, "typed joint neutral ACK",
                    () => client.SetJointInput(false, false, target));
                Assert.That(client.Session.Arm.Armed, Is.False);
                yield return Wait(() => client.Session.LastAcceptedJointTarget.HasValue &&
                    Math.Abs(client.Session.LastAcceptedJointTarget.Value.Q1 - target.Q1) < 1e-10, 3, "joint target acceptance",
                    () => { Focus(client); client.SetJointInput(true, true, target); });
                Assert.That(client.Session.LastAcceptedArmTarget.HasValue, Is.False, "joint ACK cannot update Cartesian target history");
                Assert.That(packets.Exists(json => json.Contains("\"type\":\"arm_joint_command\"") && json.Contains("\"control_active\":true")), Is.True);
                yield return Wait(() => telemetry.JointStatesFresh && telemetry.JointStates.TryGetPosition("joint1", out double angle) &&
                    Math.Abs(angle - target.Q1) < .012, 3, "reference mock joint output",
                    () => { Focus(client); client.SetJointInput(true, true, target); });

                client.SetJointInput(false, false, target);
                yield return Wait(() => client.Session.Arm.NeutralConfirmed && !client.Session.Arm.Armed, 3, "released joint neutral",
                    () => client.SetJointInput(false, false, target));
                client.Transport.SelectArmMode(ArmPiArmMode.Cartesian, Time.realtimeSinceStartupAsDouble);
                Assert.That(client.Session.Arm.NeutralConfirmed, Is.False);
                yield return Wait(() => client.Session.Arm.NeutralConfirmed, 3, "destination Cartesian neutral",
                    () => client.SetArmInput(false, false, ArmPiCartesianTarget.NeutralPlaceholder));
                Assert.That(client.Session.Arm.Armed, Is.False);

                yield return Wait(() => controller.CanHome, 3, "idle status permits returning to the robot start pose");
                controller.HomeArm();
                Assert.That(controller.ArmReturnBusy && client.ExternalMotionBlocked, Is.True);
                controller.HomeArm();
                yield return Wait(() => telemetry.LastServiceResult != null &&
                    telemetry.LastServiceResult.Service == ArmPiTelemetryClient.HomeService &&
                    !controller.ArmReturnBusy, 6, "real rosbridge home response and later reported idle");
                Assert.That(telemetry.LastServiceResult.Success && telemetry.LastServiceResult.Acknowledged, Is.True);
                Assert.That(controller.ArmReturnStatus, Does.Contain("reports idle"));
                Assert.That(client.Session.Base.Armed || client.Session.Arm.Armed, Is.False);

                client.EmergencyStop();
                yield return Wait(() => !client.Session.EmergencyStopPending && client.Session.Emergency, 3, "UDP emergency ACK");
                Assert.That(client.Session.Base.Armed || client.Session.Arm.Armed, Is.False);
                Assert.That(client.ClearEmergency(), Is.True);
                yield return Wait(() => !client.Session.Emergency && !client.Session.ClearEmergencyPending, 3, "explicit UDP clear ACK");
                Assert.That(client.Session.Base.Armed || client.Session.Arm.Armed, Is.False);
                client.DisconnectSession(); telemetry.Disconnect();
                Assert.That(client.Transport.HasSocket, Is.False);
                Assert.That(client.Session.Retired, Is.True);
                Assert.That(telemetry.JointControlAvailable, Is.False);
                LogAssert.NoUnexpectedReceived();
            }
            finally
            {
                client.DisconnectSession(); telemetry.Disconnect();
                UnityEngine.Object.Destroy(root);
            }
        }

        private static void Focus(ArmPiV3Client client)
        {
            // Batch mode has no focused headset window. Supply the valid local test
            // focus signal explicitly; normal app focus protection is unchanged.
            typeof(ArmPiV3Client).GetMethod("OnApplicationFocus", BindingFlags.Instance | BindingFlags.NonPublic)
                .Invoke(client, new object[] { true });
        }

        private static IEnumerator Wait(Func<bool> condition, double timeout, string detail, Action feed = null)
        {
            double deadline = Time.realtimeSinceStartupAsDouble + timeout;
            while (!condition() && Time.realtimeSinceStartupAsDouble < deadline)
            { feed?.Invoke(); yield return null; }
            Assert.That(condition(), Is.True, "Timed out waiting for " + detail);
        }
    }
}
