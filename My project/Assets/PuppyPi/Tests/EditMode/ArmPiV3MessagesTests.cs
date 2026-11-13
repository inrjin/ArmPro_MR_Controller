using System;
using System.Globalization;
using System.Net;
using System.Text;
using NUnit.Framework;

namespace PuppyPi.Tests
{
    public sealed class ArmPiV3MessagesTests
    {
        private const string ClientId = "d8b27f10-09a8-4c21-b649-1e7058d46b72";
        private const string Nonce = "0123456789abcdef0123456789abcdef";
        private const string DeviceId = "58ad7561bb722863312f66ee26e535e7";

        private static string Ack => "{\"protocol\":3,\"type\":\"ack\",\"client_id\":\"" + ClientId +
            "\",\"sequence\":12,\"accepted\":true,\"reason\":\"ok\",\"emergency_stop\":false,\"state\":\"idle\"}";

        private static string Reply(string name = "armpi-ros2") =>
            "ARMPI_HERE/1|" + Nonce + "|" + DeviceId + "|" + name + "|5001|3";

        [Test]
        public void EncodersKeepWireFieldsAndNumbersInvariantAcrossCultures()
        {
            CultureInfo before = CultureInfo.CurrentCulture;
            try
            {
                CultureInfo.CurrentCulture = CultureInfo.GetCultureInfo("fr-FR");
                Assert.That(ArmPiV3Json.Command(ClientId, 3, true, .6, 0, -.3), Is.EqualTo(
                    "{\"protocol\":3,\"type\":\"command\",\"client_id\":\"" + ClientId +
                    "\",\"sequence\":3,\"control_active\":true,\"forward\":0.6,\"strafe\":0,\"turn\":-0.3}"));
                string arm = ArmPiV3Json.ArmCommand(ClientId, ArmPiV3Constants.MaxSequence, false,
                    .1047, 0, .0753, -1.0263, .5);
                Assert.That(arm, Does.Contain("\"sequence\":9007199254740991"));
                Assert.That(arm, Does.Contain("\"pitch\":-1.0263,\"gripper\":0.5"));
                Assert.That(arm.Split(':').Length - 1, Is.EqualTo(10));
                string stop = ArmPiV3Json.Event("emergency_stop", ClientId, 4);
                Assert.That(stop.Split(':').Length - 1, Is.EqualTo(4));
                Assert.That(stop, Does.Contain("\"type\":\"emergency_stop\""));
            }
            finally { CultureInfo.CurrentCulture = before; }
        }

        [TestCase(1)]
        [TestCase(-1)]
        public void PitchPiBoundaryRoundtripsInsideExactReceiverRange(int sign)
        {
            double expected = sign * Math.PI;
            string packet = ArmPiV3Json.ArmCommand(ClientId, 1, true, .1, 0, .1, expected, 0);
            string marker = "\"pitch\":";
            int start = packet.IndexOf(marker, StringComparison.Ordinal) + marker.Length;
            double encoded = double.Parse(packet.Substring(start, packet.IndexOf(',', start) - start), CultureInfo.InvariantCulture);
            Assert.That(encoded, Is.EqualTo(expected));
            Assert.That(encoded, Is.InRange(-Math.PI, Math.PI));
        }

        [Test]
        public void EncoderRejectsInvalidIdentitySequencesEventsAndActiveTargets()
        {
            Assert.That(ArmPiV3Json.IsUuid(ClientId.ToUpperInvariant()), Is.True);
            Assert.That(ArmPiV3Json.IsUuid("00000000-0000-0000-0000-000000000000"), Is.False);
            Assert.That(ArmPiV3Json.IsUuid(ClientId.Replace("-", "")), Is.False);
            Assert.That(ArmPiV3Json.IsUuid(null), Is.False);
            Assert.Throws<ArgumentException>(() => ArmPiV3Json.Command(null, 0, false, 0, 0, 0));
            Assert.Throws<ArgumentOutOfRangeException>(() => ArmPiV3Json.Command(ClientId, -1, false, 0, 0, 0));
            Assert.Throws<ArgumentOutOfRangeException>(() => ArmPiV3Json.Command(ClientId,
                ArmPiV3Constants.MaxSequence + 1, false, 0, 0, 0));
            Assert.Throws<ArgumentException>(() => ArmPiV3Json.Event("arm_joint_command", ClientId, 1));
            Assert.Throws<ArgumentOutOfRangeException>(() => ArmPiV3Json.Command(ClientId, 1, true, double.NaN, 0, 0));
            Assert.Throws<ArgumentOutOfRangeException>(() => ArmPiV3Json.Command(ClientId, 1, true, 0, 1.01, 0));
            Assert.Throws<ArgumentOutOfRangeException>(() => ArmPiV3Json.ArmCommand(ClientId, 1, true, .1, 0, .1, 4, 0));
            Assert.Throws<ArgumentOutOfRangeException>(() => ArmPiV3Json.ArmCommand(ClientId, 1, false, .1, 0, .1, 0, 1.1));
            Assert.Throws<ArgumentOutOfRangeException>(() => ArmPiV3Json.ArmCommand(ClientId, 1, false, double.PositiveInfinity, 0, .1, 0, 0));
        }

        [Test]
        public void InactiveDriveHasExplicitZeroAxesAndArmNeutralStillValidatesNumbers()
        {
            string packet = ArmPiV3Json.Command(ClientId, 0, false, double.NaN, 7, double.NegativeInfinity);
            Assert.That(packet, Does.Contain("\"control_active\":false,\"forward\":0,\"strafe\":0,\"turn\":0}"));
            Assert.That(ArmPiV3Json.ArmCommand(ClientId, 1, false, 1e-7, -0.0, .1, 0, 0), Does.Contain("\"y\":0"));
        }

        [Test]
        public void AckAcceptsOnlyKnownStrictShapeAndUnidentifiedFailure()
        {
            Assert.That(ArmPiV3Ack.TryParse(Ack, out ArmPiV3Ack ack), Is.True);
            Assert.That(ack.client_id, Is.EqualTo(ClientId));
            Assert.That(ack.sequence, Is.EqualTo(12));
            Assert.That(ack.protocol, Is.EqualTo(3));
            Assert.That(ack.type, Is.EqualTo("ack"));
            Assert.That(ack.accepted && !ack.emergency_stop, Is.True);
            foreach (string reason in new[] { "ok", "invalid_packet", "unsupported_protocol", "out_of_order", "not_owner",
                "emergency_stop", "neutral_required", "fault", "workspace_limit", "ik_unreachable" })
                Assert.That(ArmPiV3Ack.TryParse(Ack.Replace("\"ok\"", "\"" + reason + "\""), out _), Is.True, reason);
            foreach (string state in new[] { "awaiting_neutral", "idle", "active", "timeout", "emergency_stop", "fault" })
                Assert.That(ArmPiV3Ack.TryParse(Ack.Replace("\"idle\"", "\"" + state + "\""), out _), Is.True, state);
            string unidentified = Ack.Replace("\"" + ClientId + "\"", "null")
                .Replace("\"sequence\":12", "\"sequence\":-1").Replace("\"accepted\":true", "\"accepted\":false");
            Assert.That(ArmPiV3Ack.TryParse(unidentified, out ack), Is.True);
            Assert.That(ack.client_id, Is.Null);
            Assert.That(ack.sequence, Is.EqualTo(-1));
            Assert.That(ArmPiV3Ack.TryParse(Ack.Replace(ClientId, ClientId.ToUpperInvariant()), out _), Is.True);
        }

        [TestCase("\"protocol\":3", "\"protocol\":3.0")]
        [TestCase("\"protocol\":3", "\"protocol\":2")]
        [TestCase("\"sequence\":12", "\"sequence\":12.0")]
        [TestCase("\"sequence\":12", "\"sequence\":1e1")]
        [TestCase("\"sequence\":12", "\"sequence\":012")]
        [TestCase("\"sequence\":12", "\"sequence\":+12")]
        [TestCase("\"sequence\":12", "\"sequence\":9007199254740992")]
        [TestCase("\"sequence\":12", "\"sequence\":9999999999999999999999999999")]
        [TestCase("\"sequence\":12", "\"sequence\":true")]
        [TestCase("\"sequence\":12", "\"sequence\":null")]
        [TestCase("\"accepted\":true", "\"accepted\":1")]
        [TestCase("\"accepted\":true", "\"accepted\":\"true\"")]
        [TestCase("\"emergency_stop\":false", "\"emergency_stop\":False")]
        [TestCase("\"reason\":\"ok\"", "\"reason\":\"joint_limit\"")]
        [TestCase("\"state\":\"idle\"", "\"state\":\"tracking\"")]
        [TestCase("\"state\":\"idle\"", "\"state\":{\"state\":\"idle\"}")]
        [TestCase("\"state\":\"idle\"", "\"state\":[\"idle\"]")]
        [TestCase("\"state\":\"idle\"", "\"state\":\"id\\u006ce\"")]
        [TestCase("\"state\":\"idle\"", "\"state\":\"idle\",\"state\":\"active\"")]
        [TestCase(",\"state\":\"idle\"", "")]
        [TestCase("}", ",\"extra\":1}")]
        [TestCase("}", ",}")]
        [TestCase("}", "}x")]
        [TestCase("\"client_id\":", "\"client_id\":null,\"old_client_id\":")]
        public void AckRejectsCoercionsDuplicatesExtraFieldsAndMalformedJson(string original, string replacement)
        {
            Assert.That(ArmPiV3Ack.TryParse(Ack.Replace(original, replacement), out ArmPiV3Ack ack), Is.False);
            Assert.That(ack, Is.Null);
        }

        [Test]
        public void AckRejectsInconsistentOrInvalidIdentity()
        {
            Assert.That(ArmPiV3Ack.TryParse(Ack.Replace("\"" + ClientId + "\"", "null"), out _), Is.False);
            Assert.That(ArmPiV3Ack.TryParse(Ack.Replace("\"sequence\":12", "\"sequence\":-1"), out _), Is.False);
            Assert.That(ArmPiV3Ack.TryParse(Ack.Replace(ClientId, "00000000-0000-0000-0000-000000000000"), out _), Is.False);
            Assert.That(ArmPiV3Ack.TryParse(Ack.Replace(ClientId, "not-a-uuid"), out _), Is.False);
        }

        [Test]
        public void AckBoundsBytesValidatesUtf8AndFailsWithoutThrowing()
        {
            byte[] bytes = Encoding.UTF8.GetBytes(Ack);
            Assert.That(ArmPiV3Ack.TryParse(bytes, bytes.Length, out _), Is.True);
            Assert.That(ArmPiV3Ack.TryParse((string)null, out _), Is.False);
            Assert.That(ArmPiV3Ack.TryParse("", out _), Is.False);
            Assert.That(ArmPiV3Ack.TryParse(new string(' ', 2049), out _), Is.False);
            Assert.That(ArmPiV3Ack.TryParse(Ack + "\ud800", out _), Is.False);
            Assert.That(ArmPiV3Ack.TryParse(null, 1, out _), Is.False);
            Assert.That(ArmPiV3Ack.TryParse(bytes, -1, out _), Is.False);
            Assert.That(ArmPiV3Ack.TryParse(bytes, bytes.Length + 1, out _), Is.False);
            Assert.That(ArmPiV3Ack.TryParse(new byte[] { 0xc0, 0xaf }, 2, out _), Is.False);
            Assert.That(ArmPiV3Ack.TryParse(new byte[2049], 2049, out _), Is.False);
            string maximum = Ack + new string(' ', 2048 - bytes.Length);
            Assert.That(ArmPiV3Ack.TryParse(maximum, out _), Is.True);
        }

        [Test]
        public void DiscoveryMatchesExistingV3WireAndValidatesSource()
        {
            Assert.That(ArmPiV3Discovery.Request(Nonce), Is.EqualTo("ARMPI_DISCOVER/1|" + Nonce));
            Assert.That(ArmPiV3Discovery.Request(ArmPiV3Discovery.NewNonce()).Length,
                Is.EqualTo(ArmPiV3Discovery.RequestPrefix.Length + 32));
            Assert.That(ArmPiV3Discovery.TryParseReply(Reply("%EB%A1%9C%EB%B4%87"), Nonce, out ArmPiV3RobotInfo info), Is.True);
            Assert.That(info.Name, Is.EqualTo("로봇"));
            Assert.That(info.DeviceId, Is.EqualTo(DeviceId));
            byte[] packet = Encoding.ASCII.GetBytes(Reply());
            Assert.That(ArmPiV3Discovery.TryParse(packet, new IPEndPoint(IPAddress.Loopback, 5002), Nonce, 5, out info), Is.True);
            Assert.That(info.Address, Is.EqualTo("127.0.0.1"));
            Assert.That(info.ControlPort, Is.EqualTo(5001));
            Assert.That(info.LastSeen, Is.EqualTo(5));
            Assert.That(ArmPiV3Discovery.TryParse(packet, new IPEndPoint(IPAddress.Loopback, 5001), Nonce, 5, out _), Is.False);
            Assert.That(ArmPiV3Discovery.TryParse(packet, new IPEndPoint(IPAddress.Loopback, 15002), Nonce, 5, out _), Is.False);
            Assert.That(ArmPiV3Discovery.TryParse(packet, new IPEndPoint(IPAddress.Loopback, 15002), Nonce, 5, 15002, out _), Is.True);
            Assert.That(ArmPiV3Discovery.TryParse(packet, new IPEndPoint(IPAddress.Loopback, 5002), Nonce, 5, 15002, out _), Is.False);
            Assert.That(ArmPiV3Discovery.TryParse(packet, new IPEndPoint(IPAddress.IPv6Loopback, 5002), Nonce, 5, out _), Is.False);
            Assert.That(ArmPiV3Discovery.TryParse(packet, null, Nonce, 5, out _), Is.False);
        }

        [TestCase("")]
        [TestCase(" ")]
        [TestCase("%20")]
        [TestCase("armpi%")]
        [TestCase("armpi%ZZ")]
        [TestCase("%FF")]
        [TestCase("%C0%AF")]
        [TestCase("%ED%A0%80")]
        [TestCase("armpi%00")]
        [TestCase("armpi%0A")]
        [TestCase("armpi%C2%85")]
        [TestCase("armpi+robot")]
        [TestCase("abcdefghijklmnopqrstuvwxyz0123456")]
        public void DiscoveryRejectsMalformedEncodedAndOutOfBoundsNames(string name)
        {
            Assert.That(ArmPiV3Discovery.TryParseReply(Reply(name), Nonce, out _), Is.False);
        }

        [Test]
        public void DiscoveryAcceptsUnicodeCodepointLimitAndRejectsForeignVersionNonceAndFields()
        {
            string emoji = "%F0%9F%A4%96";
            var maximum = new StringBuilder();
            for (int i = 0; i < 32; i++) maximum.Append(emoji);
            Assert.That(ArmPiV3Discovery.TryParseReply(Reply(maximum.ToString()), Nonce, out ArmPiV3RobotInfo info), Is.True);
            Assert.That(info.Name.Length, Is.EqualTo(64));
            Assert.That(ArmPiV3Discovery.TryParseReply(Reply(maximum + emoji), Nonce, out _), Is.False);
            Assert.That(ArmPiV3Discovery.TryParseReply(Reply().Replace("|3", "|4"), Nonce, out _), Is.False);
            Assert.That(ArmPiV3Discovery.TryParseReply(Reply().Replace("ARMPI_HERE/1", "PUPPYPI_HERE/1"), Nonce, out _), Is.False);
            Assert.That(ArmPiV3Discovery.TryParseReply(Reply(), "11111111111111111111111111111111", out _), Is.False);
            Assert.That(ArmPiV3Discovery.TryParseReply(Reply(), Nonce.ToUpperInvariant(), out _), Is.False);
            Assert.That(ArmPiV3Discovery.TryParseReply(Reply().Replace(DeviceId, DeviceId.ToUpperInvariant()), Nonce, out _), Is.False);
            Assert.That(ArmPiV3Discovery.TryParseReply(Reply().Replace("|5001|", "|0|"), Nonce, out _), Is.False);
            Assert.That(ArmPiV3Discovery.TryParseReply(Reply().Replace("|5001|", "|65536|"), Nonce, out _), Is.False);
            Assert.That(ArmPiV3Discovery.TryParseReply(Reply() + "|extra", Nonce, out _), Is.False);
            Assert.That(ArmPiV3Discovery.TryParseReply(null, Nonce, out _), Is.False);
            Assert.Throws<ArgumentException>(() => ArmPiV3Discovery.Request(Nonce.ToUpperInvariant()));
        }
    }
}
