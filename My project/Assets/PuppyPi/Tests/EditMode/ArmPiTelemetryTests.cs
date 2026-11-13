using NUnit.Framework;

namespace PuppyPi.Tests
{
    public sealed class ArmPiTelemetryTests
    {
        private const string Status = "{\"source\":\"armpi_control\",\"hardware\":\"mock\",\"base_state\":\"idle\",\"arm_state\":\"idle\"," +
            "\"emergency_stop\":false,\"fault\":false,\"fault_reason\":\"\",\"udp_allowed\":true,\"battery_v\":11.8,\"battery_low\":false," +
            "\"position_source\":\"commanded\",\"arm_initialized\":true,\"arm_mode\":\"hold\",\"arm_moving\":false," +
            "\"arm_ik_blocked\":false,\"arm_last_target_result\":\"none\"}";
        private const string Joints = "{\"header\":{\"stamp\":{\"sec\":42,\"nanosec\":500000000},\"frame_id\":\"\"}," +
            "\"name\":[\"r_joint\",\"joint3\",\"joint1\",\"joint5\",\"joint2\",\"joint4\"],\"position\":[0.25,-0.3,0.1,0.5,-0.2,0.4]}";

        [Test]
        public void StatusMapsArmPiSafetyAndSourceWithoutPuppyDefaults()
        {
            Assert.That(ArmPiTelemetryParser.TryParseStatus(Status, out var value), Is.True);
            Assert.That(value.Hardware, Is.EqualTo("mock"));
            Assert.That(value.PositionSource, Is.EqualTo(ArmPiPositionSource.Commanded));
            Assert.That(value.UdpAllowed, Is.True);
            Assert.That(value.EmergencyStop, Is.False);
            Assert.That(value.ArmInitialized, Is.True);
            Assert.That(value.BatteryVolts, Is.EqualTo(11.8));
            Assert.That(value.ArmMode, Is.EqualTo("hold"));
            Assert.That(value.ArmCurrent, Is.Null);
            Assert.That(value.ArmTarget, Is.Null);
        }

        [Test]
        public void OptionalReportedCartesianPosesPreserveFiniteValuesOutsideTheLocalEnvelope()
        {
            string json = Status.Substring(0, Status.Length - 1) +
                ",\"arm_current\":{\"x\":-2,\"y\":4,\"z\":-1,\"pitch\":-1.5,\"gripper\":0.2}," +
                "\"arm_target\":{\"x\":3,\"y\":-5,\"z\":2,\"pitch\":1.2,\"gripper\":0.8}}";
            Assert.That(ArmPiTelemetryParser.TryParseStatus(json, out var value), Is.True);
            Assert.That(value.ArmCurrent.HasValue && value.ArmTarget.HasValue, Is.True);
            Assert.That(value.ArmCurrent.Value.X, Is.EqualTo(-2));
            Assert.That(value.ArmCurrent.Value.Z, Is.EqualTo(-1));
            Assert.That(value.ArmCurrent.Value.Gripper, Is.EqualTo(.2));
            Assert.That(value.ArmTarget.Value.X, Is.EqualTo(3));
            Assert.That(value.ArmTarget.Value.Y, Is.EqualTo(-5));
            Assert.That(value.ArmTarget.Value.Pitch, Is.EqualTo(1.2));
            Assert.That(value.ArmTarget.Value.Gripper, Is.EqualTo(.8));
        }

        [TestCase("null")]
        [TestCase("[]")]
        [TestCase("{}")]
        [TestCase("{\"x\":0,\"y\":0,\"z\":0,\"pitch\":0}")]
        [TestCase("{\"x\":\"0\",\"y\":0,\"z\":0,\"pitch\":0,\"gripper\":0}")]
        [TestCase("{\"x\":true,\"y\":0,\"z\":0,\"pitch\":0,\"gripper\":0}")]
        [TestCase("{\"x\":0,\"y\":1e999,\"z\":0,\"pitch\":0,\"gripper\":0}")]
        [TestCase("{\"x\":0,\"y\":0,\"z\":0,\"pitch\":3.141593,\"gripper\":0}")]
        [TestCase("{\"x\":0,\"y\":0,\"z\":0,\"pitch\":0,\"gripper\":-0.1}")]
        [TestCase("{\"x\":0,\"y\":0,\"z\":0,\"pitch\":0,\"gripper\":1.1}")]
        [TestCase("{\"x\":0,\"x\":1,\"y\":0,\"z\":0,\"pitch\":0,\"gripper\":0}")]
        public void PresentMalformedCartesianFieldsRejectTheStatusInsteadOfBecomingMissing(string pose)
        {
            foreach (string key in new[] { "arm_current", "arm_target" })
            {
                string json = Status.Substring(0, Status.Length - 1) + ",\"" + key + "\":" + pose + "}";
                Assert.That(ArmPiTelemetryParser.TryParseStatus(json, out _), Is.False, key);
            }
        }

        [TestCase(-3.141592653589793)] [TestCase(3.141592653589793)]
        public void OptionalCartesianPitchPreservesTheExactProtocolBoundary(double pitch)
        {
            string pose = "{\"x\":100,\"y\":0,\"z\":-100,\"pitch\":" +
                pitch.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + ",\"gripper\":1}";
            Assert.That(ArmPiTelemetryParser.TryParseStatus(Status.Substring(0, Status.Length - 1) +
                ",\"arm_target\":" + pose + "}", out var value), Is.True);
            Assert.That(value.ArmTarget.Value.Pitch, Is.EqualTo(pitch));
        }

        [Test]
        public void FaultAndEstopRemainIndependentAndMissingBatteryIsUnknown()
        {
            string json = Status.Replace("\"fault\":false", "\"fault\":true")
                .Replace("\"fault_reason\":\"\"", "\"fault_reason\":\"UART failed\"")
                .Replace("\"emergency_stop\":false", "\"emergency_stop\":true")
                .Replace("\"udp_allowed\":true", "\"udp_allowed\":false").Replace("11.8", "null")
                .Replace("\"arm_ik_blocked\":false", "\"arm_ik_blocked\":true");
            Assert.That(ArmPiTelemetryParser.TryParseStatus(json, out var value), Is.True);
            Assert.That(value.Fault, Is.True);
            Assert.That(value.EmergencyStop, Is.True);
            Assert.That(value.UdpAllowed, Is.False);
            Assert.That(value.BatteryVolts, Is.Null);
            Assert.That(value.ArmIkBlocked, Is.True);
            Assert.That(value.FaultReason, Is.EqualTo("UART failed"));
        }

        [TestCase("measured", ArmPiPositionSource.Measured)]
        [TestCase("commanded", ArmPiPositionSource.Commanded)]
        [TestCase("unknown", ArmPiPositionSource.Unknown)]
        public void SourceIsExplicit(string source, ArmPiPositionSource expected)
        {
            Assert.That(ArmPiTelemetryParser.TryParseStatus(Status.Replace("commanded", source), out var value), Is.True);
            Assert.That(value.PositionSource, Is.EqualTo(expected));
        }

        [TestCase("\"emergency_stop\":false,")]
        [TestCase("\"fault\":false,")]
        [TestCase("\"udp_allowed\":true,")]
        [TestCase("\"arm_initialized\":true,")]
        [TestCase("\"position_source\":\"commanded\",")]
        [TestCase("\"arm_ik_blocked\":false,")]
        public void MissingSafetyFieldsAreRejected(string field)
        { Assert.That(ArmPiTelemetryParser.TryParseStatus(Status.Replace(field, ""), out _), Is.False); }

        [TestCase("false", "\"false\"")]
        [TestCase("false", "0")]
        [TestCase("false", "null")]
        [TestCase("11.8", "\"11.8\"")]
        [TestCase("11.8", "NaN")]
        [TestCase("11.8", "1e999")]
        [TestCase("11.8", "-1")]
        [TestCase("commanded", "encoder")]
        public void WrongTypesAndUnboundedNumbersAreRejected(string before, string after)
        { Assert.That(ArmPiTelemetryParser.TryParseStatus(Status.Replace(before, after), out _), Is.False); }

        [Test]
        public void DuplicateKeysAndTrailingJunkAreRejected()
        {
            Assert.That(ArmPiTelemetryParser.TryParseStatus(Status.Replace("\"fault\":false", "\"fault\":false,\"fault\":true"), out _), Is.False);
            Assert.That(ArmPiTelemetryParser.TryParseStatus(Status + "{}", out _), Is.False);
            Assert.That(ArmPiTelemetryParser.TryParseStatus(Status.Replace("\"fault\":false", "\"fau\\u006ct\":false,\"fault\":true"), out _), Is.False);
            Assert.That(ArmPiTelemetryParser.TryParseStatus(Status.Replace("\"fault_reason\":\"\"", "\"fault_reason\":\"\\uD800\""), out _), Is.False);
        }

        [Test]
        public void JointNamesDeterminePositionsAndTimestampIsOnlyPublicationTime()
        {
            Assert.That(ArmPiTelemetryParser.TryParseJointStates(Joints, out var value), Is.True);
            Assert.That(value.TryGetPosition("joint1", out var joint1), Is.True);
            Assert.That(joint1, Is.EqualTo(0.1));
            Assert.That(value.TryGetPosition("r_joint", out var gripperRadians), Is.True);
            Assert.That(gripperRadians, Is.EqualTo(0.25));
            Assert.That(value.PublicationStampSeconds, Is.EqualTo(42.5));
            Assert.That(value.MeasurementAgeKnown, Is.False);
        }

        [TestCase("\"joint2\"", "\"joint1\"")]
        [TestCase("\"joint2\"", "\"unknown\"")]
        [TestCase("500000000", "1000000000")]
        [TestCase("500000000", "-1")]
        [TestCase("500000000", "500000000.0")]
        [TestCase("0.25", "NaN")]
        [TestCase("0.25", "\"0.25\"")]
        [TestCase("0.25", "100")]
        [TestCase("0.25,-0.3", "0.25")]
        public void InvalidJointArraysAndStampsAreRejected(string before, string after)
        { Assert.That(ArmPiTelemetryParser.TryParseJointStates(Joints.Replace(before, after), out _), Is.False); }

        [Test]
        public void RosbridgeStringStatusAndJointArraysUseDifferentShapes()
        {
            string statusEnvelope = "{\"op\":\"publish\",\"topic\":\"/armpi/status\",\"msg\":{\"data\":\"" +
                Status.Replace("\\", "\\\\").Replace("\"", "\\\"") + "\"}}";
            Assert.That(ArmPiTelemetryParser.TryParsePublication(statusEnvelope, out var status, out var joints), Is.True);
            Assert.That(status, Is.Not.Null);
            Assert.That(joints, Is.Null);
            string jointEnvelope = "{\"op\":\"publish\",\"topic\":\"/joint_states\",\"msg\":" + Joints + "}";
            Assert.That(ArmPiTelemetryParser.TryParsePublication(jointEnvelope, out status, out joints), Is.True);
            Assert.That(status, Is.Null);
            Assert.That(joints, Is.Not.Null);
            Assert.That(ArmPiTelemetryParser.TryParsePublication(statusEnvelope.Replace("/armpi/status", "/joint_states"), out _, out _), Is.False);
            Assert.That(ArmPiTelemetryParser.TryParsePublication(jointEnvelope.Replace("/joint_states", "/robot/status"), out _, out _), Is.False);
        }

        [Test]
        public void AdditiveStatusFieldsAreAllowedButBoundsStillApply()
        {
            Assert.That(ArmPiTelemetryParser.TryParseStatus(Status.Replace("\"source\":", "\"extra\":{\"future\":[1,2]},\"source\":"), out _), Is.True);
            Assert.That(ArmPiTelemetryParser.TryParseStatus(Status.Replace("\"source\":", "\"extra\":\"" + new string('x', 65536) + "\",\"source\":"), out _), Is.False);
            string nested = "true";
            for (int i = 0; i < 20; i++) nested = "[" + nested + "]";
            Assert.That(ArmPiTelemetryParser.TryParseStatus(Status.Replace("\"source\":", "\"extra\":" + nested + ",\"source\":"), out _), Is.False);
        }

        [Test]
        public void FreshnessRejectsPriorConnectionFutureTimesAndExpiredSamples()
        {
            Assert.That(ArmPiTelemetryParser.Fresh(2, 2, 10, 10.3, 0.5), Is.True);
            Assert.That(ArmPiTelemetryParser.Fresh(1, 2, 10, 10.3, 0.5), Is.False);
            Assert.That(ArmPiTelemetryParser.Fresh(2, 2, 10, 10.6, 0.5), Is.False);
            Assert.That(ArmPiTelemetryParser.Fresh(2, 2, 11, 10, 0.5), Is.False);
            Assert.That(ArmPiTelemetryParser.Fresh(-1, -1, 10, 10.3, 0.5), Is.False);
            Assert.That(ArmPiTelemetryParser.Fresh(2, 2, double.NegativeInfinity, 10, 0.5), Is.False);
        }

        [Test]
        public void HomeCanInitializeAnIdleArmButCannotOverrideAnInhibitedOrMovingArm()
        {
            Assert.That(ArmPiTelemetryParser.TryParseStatus(Status.Replace("\"arm_initialized\":true", "\"arm_initialized\":false"), out var status), Is.True);
            Assert.That(ArmPiTelemetryParser.CanHome(status, true), Is.True);
            Assert.That(ArmPiTelemetryParser.CanHome(status, false), Is.False);
            Assert.That(ArmPiTelemetryParser.TryParseStatus(Status.Replace("\"emergency_stop\":false", "\"emergency_stop\":true"), out status), Is.True);
            Assert.That(ArmPiTelemetryParser.CanHome(status, true), Is.False);
            Assert.That(ArmPiTelemetryParser.TryParseStatus(Status.Replace("\"fault\":false", "\"fault\":true"), out status), Is.True);
            Assert.That(ArmPiTelemetryParser.CanHome(status, true), Is.False);
            Assert.That(ArmPiTelemetryParser.TryParseStatus(Status.Replace("\"arm_moving\":false", "\"arm_moving\":true"), out status), Is.True);
            Assert.That(ArmPiTelemetryParser.CanHome(status, true), Is.False);
        }

        [Test]
        public void TriggerResponsesRequireMatchingIdServiceAndExplicitBooleans()
        {
            const string response = "{\"op\":\"service_response\",\"id\":\"request-1\",\"service\":\"/armpi/arm/home\",\"result\":true," +
                "\"values\":{\"success\":true,\"message\":\"accepted\"}}";
            Assert.That(ArmPiTelemetryParser.TryParseServiceResponse(response, "request-1", "/armpi/arm/home", out var result), Is.True);
            Assert.That(result.Success, Is.True);
            Assert.That(result.Acknowledged, Is.True);
            Assert.That(ArmPiTelemetryParser.TryParseServiceResponse(response, "request-2", "/armpi/arm/home", out _), Is.False);
            Assert.That(ArmPiTelemetryParser.TryParseServiceResponse(response, "request-1", "/armpi/reset_estop", out _), Is.False);
            Assert.That(ArmPiTelemetryParser.TryParseServiceResponse(response.Replace("\"success\":true", "\"success\":\"true\""), "request-1", "/armpi/arm/home", out _), Is.False);
            Assert.That(ArmPiTelemetryParser.TryParseServiceResponse(response.Replace("\"success\":true,", ""), "request-1", "/armpi/arm/home", out _), Is.False);
            Assert.That(ArmPiTelemetryParser.TryParseServiceResponse(response.Replace("\"success\":true", "\"success\":false"), "request-1", "/armpi/arm/home", out result), Is.True);
            Assert.That(result.Success, Is.False);
        }
    }
}
