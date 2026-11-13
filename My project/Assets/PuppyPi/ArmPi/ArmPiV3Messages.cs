// Adapted from ArmPro_Cpp_ROS2/clients/vr_handoff/ArmPiV3Messages.cs,
// commit 942a6feddd10eeabee421048f3e411d14b81d9a4 (Apache-2.0).
// Copyright 2026 ArmPro_Cpp_ROS2 contributors. See LICENSE.txt and NOTICE.txt.
// Modified 2026-11-04: PuppyPi API, strict validation, bounded parsers, and
// roundtrip numeric precision. Modified 2026-11-05: additive joint command v1;
// existing v3 command, ACK and discovery schemas are unchanged.

using System;
using System.Collections.Generic;
using System.Globalization;
using System.Net;
using System.Net.Sockets;
using System.Text;

namespace PuppyPi
{
    public static class ArmPiV3Constants
    {
        public const int Protocol = 3;
        public const int ControlPort = 5001;
        public const int DiscoveryPort = 5002;
        public const int MaxPacketBytes = 2048;
        public const long MaxSequence = 9007199254740991L;
        public const double AckTimeoutSeconds = 0.30;
        public const double SendPeriodSeconds = 0.05;
        public const double EstopRetrySeconds = 0.05;
        public const double ReconnectDelaySeconds = 1.1;
        public const string JointCommandSchema = "arm_joint_command_v1";

        public static bool IsKnownState(string value) => value == "awaiting_neutral" || value == "idle" ||
            value == "active" || value == "timeout" || value == "emergency_stop" || value == "fault";

        public static bool IsKnownReason(string value) => value == "ok" || value == "invalid_packet" ||
            value == "unsupported_protocol" || value == "out_of_order" || value == "not_owner" ||
            value == "emergency_stop" || value == "neutral_required" || value == "fault" ||
            value == "workspace_limit" || value == "ik_unreachable";

        internal static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }

    // Encoding performs wire validation; input scaling and clamping belong to the caller.
    public static class ArmPiV3Json
    {
        public static string Command(string id, long sequence, bool active, double forward, double strafe, double turn)
        {
            CheckIdentity(id, sequence);
            if (!active) forward = strafe = turn = 0;
            CheckRange(forward, -1, 1, nameof(forward));
            CheckRange(strafe, -1, 1, nameof(strafe));
            CheckRange(turn, -1, 1, nameof(turn));
            return Head("command", id, sequence) + ",\"control_active\":" + Boolean(active) +
                ",\"forward\":" + Number(forward) + ",\"strafe\":" + Number(strafe) +
                ",\"turn\":" + Number(turn) + "}";
        }

        public static string ArmCommand(string id, long sequence, bool active,
            double x, double y, double z, double pitch, double gripper)
        {
            CheckIdentity(id, sequence);
            CheckFinite(x, nameof(x));
            CheckFinite(y, nameof(y));
            CheckFinite(z, nameof(z));
            CheckRange(pitch, -Math.PI, Math.PI, nameof(pitch));
            CheckRange(gripper, 0, 1, nameof(gripper));
            return Head("arm_command", id, sequence) + ",\"control_active\":" + Boolean(active) +
                ",\"x\":" + Number(x) + ",\"y\":" + Number(y) + ",\"z\":" + Number(z) +
                ",\"pitch\":" + Number(pitch) + ",\"gripper\":" + Number(gripper) + "}";
        }

        public static string Event(string type, string id, long sequence)
        {
            if (type != "emergency_stop" && type != "clear_emergency" && type != "disconnect")
                throw new ArgumentException("Unknown ArmPi v3 event.", nameof(type));
            CheckIdentity(id, sequence);
            return Head(type, id, sequence) + "}";
        }

        public static string ArmJointCommand(string id, long sequence, bool active, double[] joints, double gripper)
        {
            CheckIdentity(id, sequence);
            if (joints == null || joints.Length != 4) throw new ArgumentException("Exactly q1..q4 are required.", nameof(joints));
            for (int i = 0; i < joints.Length; i++) CheckFinite(joints[i], nameof(joints));
            CheckRange(gripper, 0, 1, nameof(gripper));
            return Head("arm_joint_command", id, sequence) + ",\"control_active\":" + Boolean(active) +
                ",\"joints\":[" + Number(joints[0]) + "," + Number(joints[1]) + "," + Number(joints[2]) + "," + Number(joints[3]) +
                "],\"gripper\":" + Number(gripper) + "}";
        }

        public static bool IsUuid(string value)
        {
            if (value == null || value.Length != 36) return false;
            bool nonzero = false;
            for (int i = 0; i < value.Length; i++)
            {
                char c = value[i];
                if (i == 8 || i == 13 || i == 18 || i == 23)
                {
                    if (c != '-') return false;
                }
                else
                {
                    if (Hex(c) < 0) return false;
                    nonzero |= c != '0';
                }
            }
            return nonzero;
        }

        private static string Head(string type, string id, long sequence) =>
            "{\"protocol\":3,\"type\":\"" + type + "\",\"client_id\":\"" + id +
            "\",\"sequence\":" + sequence.ToString(CultureInfo.InvariantCulture);

        private static string Boolean(bool value) => value ? "true" : "false";

        // Do not quantize pitch: rounding Math.PI to six decimals exceeds the receiver's limit.
        private static string Number(double value) => (value == 0 ? 0 : value).ToString("R", CultureInfo.InvariantCulture);

        private static void CheckIdentity(string id, long sequence)
        {
            if (!IsUuid(id)) throw new ArgumentException("A non-nil, hyphenated UUID is required.", nameof(id));
            if (sequence < 0 || sequence > ArmPiV3Constants.MaxSequence)
                throw new ArgumentOutOfRangeException(nameof(sequence));
        }

        private static void CheckFinite(double value, string name)
        {
            if (!ArmPiV3Constants.Finite(value)) throw new ArgumentOutOfRangeException(name, "A finite number is required.");
        }

        private static void CheckRange(double value, double minimum, double maximum, string name)
        {
            CheckFinite(value, name);
            if (value < minimum || value > maximum) throw new ArgumentOutOfRangeException(name);
        }

        internal static int Hex(char c) => c >= '0' && c <= '9' ? c - '0' :
            c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
    }

    [Serializable]
    public sealed class ArmPiV3Ack
    {
        public int protocol;
        public string type;
        public string client_id;
        public long sequence;
        public bool accepted;
        public string reason;
        public bool emergency_stop;
        public string state;

        private static readonly UTF8Encoding StrictUtf8 = new UTF8Encoding(false, true);
        private static readonly string[] Keys =
            { "protocol", "type", "client_id", "sequence", "accepted", "reason", "emergency_stop", "state" };

        public static bool TryParse(byte[] bytes, int length, out ArmPiV3Ack ack)
        {
            ack = null;
            if (bytes == null || length <= 0 || length > bytes.Length || length > ArmPiV3Constants.MaxPacketBytes)
                return false;
            try { return TryParse(StrictUtf8.GetString(bytes, 0, length), out ack); }
            catch (DecoderFallbackException) { return false; }
        }

        public static bool TryParse(string json, out ArmPiV3Ack ack)
        {
            ack = null;
            if (string.IsNullOrEmpty(json) || json.Length > ArmPiV3Constants.MaxPacketBytes) return false;
            try { if (StrictUtf8.GetByteCount(json) > ArmPiV3Constants.MaxPacketBytes) return false; }
            catch (EncoderFallbackException) { return false; }
            if (!FlatJson.TryParse(json, out Dictionary<string, object> values) || values.Count != Keys.Length) return false;
            foreach (string key in Keys) if (!values.ContainsKey(key)) return false;
            if (!(values["protocol"] is long protocol) || protocol != ArmPiV3Constants.Protocol ||
                !(values["type"] is string type) || type != "ack" ||
                !(values["sequence"] is long sequence) || sequence < -1 || sequence > ArmPiV3Constants.MaxSequence ||
                !(values["accepted"] is bool accepted) || !(values["emergency_stop"] is bool emergency) ||
                !(values["reason"] is string reason) || !ArmPiV3Constants.IsKnownReason(reason) ||
                !(values["state"] is string state) || !ArmPiV3Constants.IsKnownState(state)) return false;
            object rawId = values["client_id"];
            string id = rawId as string;
            if (rawId == null)
            {
                if (sequence != -1 || accepted) return false;
            }
            else if (!ArmPiV3Json.IsUuid(id) || sequence < 0) return false;
            ack = new ArmPiV3Ack { protocol = (int)protocol, type = type, client_id = id,
                sequence = sequence, accepted = accepted, reason = reason, emergency_stop = emergency, state = state };
            return true;
        }

        // ACKs contain only ASCII strings, literal booleans/null, and lexical JSON integers.
        // No generic deserializer is used because it could coerce float or duplicate fields.
        private sealed class FlatJson
        {
            private readonly string _json;
            private int _position;

            private FlatJson(string json) { _json = json; }

            public static bool TryParse(string json, out Dictionary<string, object> values)
            {
                values = new Dictionary<string, object>(StringComparer.Ordinal);
                var parser = new FlatJson(json);
                if (!parser.Take('{')) return false;
                if (parser.Take('}')) return parser.End();
                while (values.Count < Keys.Length)
                {
                    if (!parser.String(out string key) || values.ContainsKey(key) || !parser.Take(':') ||
                        !parser.Value(out object value)) return false;
                    values.Add(key, value);
                    if (parser.Take('}')) return parser.End();
                    if (!parser.Take(',')) return false;
                }
                return false;
            }

            private void Whitespace()
            {
                while (_position < _json.Length)
                {
                    char c = _json[_position];
                    if (c != ' ' && c != '\t' && c != '\r' && c != '\n') break;
                    _position++;
                }
            }

            private bool Take(char character)
            {
                Whitespace();
                if (_position >= _json.Length || _json[_position] != character) return false;
                _position++;
                return true;
            }

            private bool End() { Whitespace(); return _position == _json.Length; }

            private bool String(out string value)
            {
                value = null;
                if (!Take('"')) return false;
                int start = _position;
                while (_position < _json.Length && _json[_position] != '"')
                {
                    char c = _json[_position++];
                    if (!(c >= 'a' && c <= 'z') && !(c >= 'A' && c <= 'Z') &&
                        !(c >= '0' && c <= '9') && c != '_' && c != '-') return false;
                }
                if (_position >= _json.Length) return false;
                value = _json.Substring(start, _position - start);
                _position++;
                return true;
            }

            private bool Value(out object value)
            {
                value = null;
                Whitespace();
                if (_position >= _json.Length) return false;
                char c = _json[_position];
                if (c == '"')
                {
                    if (!String(out string text)) return false;
                    value = text;
                    return true;
                }
                if (Literal("true")) { value = true; return true; }
                if (Literal("false")) { value = false; return true; }
                if (Literal("null")) return true;
                int start = _position;
                if (c == '-') _position++;
                if (_position >= _json.Length || _json[_position] < '0' || _json[_position] > '9') return false;
                if (_json[_position] == '0' && _position + 1 < _json.Length &&
                    _json[_position + 1] >= '0' && _json[_position + 1] <= '9') return false;
                while (_position < _json.Length && _json[_position] >= '0' && _json[_position] <= '9') _position++;
                if (_position < _json.Length && (_json[_position] == '.' || _json[_position] == 'e' || _json[_position] == 'E'))
                    return false;
                if (!long.TryParse(_json.Substring(start, _position - start), NumberStyles.AllowLeadingSign,
                    CultureInfo.InvariantCulture, out long integer)) return false;
                value = integer;
                return true;
            }

            private bool Literal(string value)
            {
                if (_json.Length - _position < value.Length ||
                    string.CompareOrdinal(_json, _position, value, 0, value.Length) != 0) return false;
                _position += value.Length;
                return true;
            }
        }
    }

    public sealed class ArmPiV3RobotInfo
    {
        public string DeviceId;
        public string Name;
        public int ControlPort;
        public string Address;
        public double LastSeen;
    }

    public static class ArmPiV3Discovery
    {
        public const string RequestPrefix = "ARMPI_DISCOVER/1|";
        public const string ReplyPrefix = "ARMPI_HERE/1|";
        private static readonly UTF8Encoding StrictUtf8 = new UTF8Encoding(false, true);

        public static string NewNonce() => Guid.NewGuid().ToString("N");

        public static string Request(string nonce)
        {
            if (!LowerHex32(nonce)) throw new ArgumentException("A lowercase 32-hex nonce is required.", nameof(nonce));
            return RequestPrefix + nonce;
        }

        // Socket callers must validate the response endpoint; this overload does it before parsing.
        public static bool TryParse(byte[] packet, IPEndPoint source, string nonce, double now, out ArmPiV3RobotInfo info)
            => TryParse(packet, source, nonce, now, ArmPiV3Constants.DiscoveryPort, out info);

        // Custom ports are explicit for isolated loopback fixtures; production defaults remain 5002.
        public static bool TryParse(byte[] packet, IPEndPoint source, string nonce, double now,
            int expectedDiscoveryPort, out ArmPiV3RobotInfo info)
        {
            info = null;
            if (packet == null || packet.Length < 80 || packet.Length > 640 || source == null ||
                expectedDiscoveryPort < 1 || expectedDiscoveryPort > 65535 ||
                source.Address.AddressFamily != AddressFamily.InterNetwork || source.Port != expectedDiscoveryPort ||
                !ArmPiV3Constants.Finite(now)) return false;
            foreach (byte value in packet) if (value < 32 || value > 126) return false;
            if (!TryParseReply(Encoding.ASCII.GetString(packet), nonce, out info)) return false;
            info.Address = source.Address.ToString();
            info.LastSeen = now;
            return true;
        }

        // For offline fixtures. The caller must separately check source IPv4 and UDP port 5002.
        public static bool TryParseReply(string reply, string nonce, out ArmPiV3RobotInfo info)
        {
            info = null;
            if (!LowerHex32(nonce) || reply == null || reply.Length < 80 || reply.Length > 640) return false;
            foreach (char value in reply) if (value < 32 || value > 126) return false;
            string[] fields = reply.Split('|');
            if (fields.Length != 6 || fields[0] != "ARMPI_HERE/1" || fields[1] != nonce || !LowerHex32(fields[2]) ||
                fields[5] != "3" || !int.TryParse(fields[4], NumberStyles.None, CultureInfo.InvariantCulture, out int port) ||
                port < 1 || port > 65535 || !TryName(fields[3], out string name)) return false;
            info = new ArmPiV3RobotInfo { DeviceId = fields[2], Name = name, ControlPort = port };
            return true;
        }

        private static bool LowerHex32(string value)
        {
            if (value == null || value.Length != 32) return false;
            foreach (char c in value) if (!(c >= '0' && c <= '9') && !(c >= 'a' && c <= 'f')) return false;
            return true;
        }

        private static bool TryName(string encoded, out string name)
        {
            name = null;
            if (encoded.Length == 0 || encoded.Length > 384) return false;
            byte[] bytes = new byte[encoded.Length];
            int count = 0;
            for (int i = 0; i < encoded.Length; i++)
            {
                char c = encoded[i];
                if (c == '%')
                {
                    if (i + 2 >= encoded.Length) return false;
                    int high = ArmPiV3Json.Hex(encoded[i + 1]), low = ArmPiV3Json.Hex(encoded[i + 2]);
                    if (high < 0 || low < 0) return false;
                    bytes[count++] = (byte)(high * 16 + low);
                    i += 2;
                }
                else
                {
                    if (!(c >= 'a' && c <= 'z') && !(c >= 'A' && c <= 'Z') && !(c >= '0' && c <= '9') &&
                        c != '_' && c != '.' && c != '-' && c != '~') return false;
                    bytes[count++] = (byte)c;
                }
            }
            try { name = StrictUtf8.GetString(bytes, 0, count); }
            catch (DecoderFallbackException) { return false; }
            if (string.IsNullOrWhiteSpace(name)) return false;
            int characters = 0;
            for (int i = 0; i < name.Length; i++)
            {
                if (char.IsControl(name[i])) return false;
                if (char.IsHighSurrogate(name[i])) i++;
                if (++characters > 32) return false;
            }
            return true;
        }
    }
}
