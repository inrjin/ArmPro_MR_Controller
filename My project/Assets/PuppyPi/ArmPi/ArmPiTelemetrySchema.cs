using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;

namespace PuppyPi
{
    public enum ArmPiPositionSource { Unknown, Commanded, Measured }

    public sealed class ArmPiRuntimeStatus
    {
        public string Hardware { get; internal set; }
        public string BaseState { get; internal set; }
        public string ArmState { get; internal set; }
        public bool EmergencyStop { get; internal set; }
        public bool Fault { get; internal set; }
        public string FaultReason { get; internal set; }
        public bool UdpAllowed { get; internal set; }
        public double? BatteryVolts { get; internal set; }
        public bool BatteryLow { get; internal set; }
        public ArmPiPositionSource PositionSource { get; internal set; }
        public bool ArmInitialized { get; internal set; }
        public string ArmMode { get; internal set; }
        public bool ArmMoving { get; internal set; }
        public bool ArmIkBlocked { get; internal set; }
        public string ArmLastTargetResult { get; internal set; }
        public bool SupportsJointControl { get; internal set; }
        public string JointCommandSchema { get; internal set; } = "";
        public ArmPiCartesianTarget? ArmCurrent { get; internal set; }
        public ArmPiCartesianTarget? ArmTarget { get; internal set; }
    }

    public sealed class ArmPiBridgeCapabilities
    {
        public bool SupportsJointControl { get; internal set; }
        public string JointCommandSchema { get; internal set; }
        public string Owner { get; internal set; }
        public long? LastSequence { get; internal set; }
        public string ArmState { get; internal set; }
        public ArmPiCartesianTarget? ArmTarget { get; internal set; }
        public bool? ArmTargetActive { get; internal set; }
        public bool? HasGoal { get; internal set; }
    }

    public sealed class ArmPiJointState
    {
        private readonly Dictionary<string, double> _positions;
        public long StampSeconds { get; }
        public int StampNanoseconds { get; }
        // This is the ROS publication stamp, not a servo measurement timestamp.
        public double PublicationStampSeconds => StampSeconds + StampNanoseconds * 1e-9;
        public bool MeasurementAgeKnown => false;
        public int Count => _positions.Count;

        internal ArmPiJointState(Dictionary<string, double> positions, long seconds, int nanoseconds)
        { _positions = positions; StampSeconds = seconds; StampNanoseconds = nanoseconds; }

        public bool TryGetPosition(string name, out double radians) => _positions.TryGetValue(name, out radians);
    }

    public sealed class ArmPiServiceResult
    {
        public string Id { get; internal set; }
        public string Service { get; internal set; }
        public bool Success { get; internal set; }
        public bool Acknowledged { get; internal set; }
        public bool TimedOut { get; internal set; }
        public string Message { get; internal set; }
    }

    // Kept independent of Unity and transport so malformed network data can be tested offline.
    public static class ArmPiTelemetryParser
    {
        public const int MaximumMessageBytes = 65536;
        public const string StatusTopic = "/armpi/status";
        public const string JointStatesTopic = "/joint_states";
        public const string BridgeStateTopic = "/armpi_vr_bridge/state";

        public static bool TryParseBridgePublication(string json, out ArmPiBridgeCapabilities capabilities)
        {
            capabilities = null;
            return ArmPiBoundedJson.TryParseObject(json, out var root) && TryBridgePublication(root, out capabilities);
        }

        internal static bool TryBridgePublication(Dictionary<string, object> root, out ArmPiBridgeCapabilities capabilities)
        {
            capabilities = null;
            if (!Text(root, "op", out var op) || op != "publish" || !Text(root, "topic", out var topic) ||
                topic != BridgeStateTopic || !Object(root, "msg", out var msg) || !Text(msg, "data", out var data, 32768) ||
                !ArmPiBoundedJson.TryParseObject(data, out var state)) return false;
            bool identified = state.ContainsKey("source");
            bool supported = false;
            string schema = "";
            if (identified && (!Text(state, "source", out var source) || source != "armpi_vr_bridge" ||
                !ReadJointCapability(state, out supported, out schema))) return false;
            if (!OptionalNullableText(state, "owner", out string owner) ||
                (owner != null && !ArmPiV3Json.IsUuid(owner)) ||
                !OptionalNullableText(state, "owner_addr", out _) ||
                !OptionalSequence(state, "last_sequence", out long? sequence) ||
                !OptionalCartesian(state, "arm_target", out ArmPiCartesianTarget? target)) return false;
            string armState = null;
            if (state.ContainsKey("arm_state") && (!Text(state, "arm_state", out armState) || !ChannelState(armState))) return false;
            bool? active = null, hasGoal = null;
            if (state.ContainsKey("arm_target"))
            {
                var targetObject = (Dictionary<string, object>)state["arm_target"];
                if (!OptionalBoolean(targetObject, "active", out active) ||
                    !OptionalBoolean(targetObject, "has_goal", out hasGoal)) return false;
            }
            // The current C++ bridge omits source. Accept only its complete state
            // shape, and never infer joint capability from this unidentified path.
            if (!identified && (!state.ContainsKey("owner") || !state.ContainsKey("owner_addr") ||
                armState == null || !sequence.HasValue || !target.HasValue || !active.HasValue || !hasGoal.HasValue ||
                !Boolean(state, "udp_permitted", out _) || !Boolean(state, "emergency_stop", out _))) return false;
            capabilities = new ArmPiBridgeCapabilities { SupportsJointControl = supported, JointCommandSchema = schema,
                Owner = owner, LastSequence = sequence, ArmState = armState, ArmTarget = target,
                ArmTargetActive = active, HasGoal = hasGoal };
            return true;
        }

        private static bool OptionalNullableText(Dictionary<string, object> root, string key, out string value)
        {
            value = null;
            return !root.TryGetValue(key, out var raw) || raw == null || Text(root, key, out value);
        }

        private static bool OptionalSequence(Dictionary<string, object> root, string key, out long? value)
        {
            value = null;
            if (!root.TryGetValue(key, out var raw) || raw == null) return true;
            if (!(raw is long number) || number < -1 || number > ArmPiV3Constants.MaxSequence) return false;
            value = number;
            return true;
        }

        private static bool OptionalBoolean(Dictionary<string, object> root, string key, out bool? value)
        {
            value = null;
            if (!root.ContainsKey(key)) return true;
            if (!Boolean(root, key, out bool boolean)) return false;
            value = boolean;
            return true;
        }

        private static bool OptionalCartesian(Dictionary<string, object> root, string key, out ArmPiCartesianTarget? value)
        {
            value = null;
            if (!root.ContainsKey(key)) return true;
            if (!Object(root, key, out var pose) || !pose.TryGetValue("x", out var rawX) || !Number(rawX, out double x) ||
                !pose.TryGetValue("y", out var rawY) || !Number(rawY, out double y) ||
                !pose.TryGetValue("z", out var rawZ) || !Number(rawZ, out double z) ||
                !pose.TryGetValue("pitch", out var rawPitch) || !Number(rawPitch, out double pitch) ||
                pitch < -Math.PI || pitch > Math.PI ||
                !pose.TryGetValue("gripper", out var rawGripper) || !Number(rawGripper, out double gripper) ||
                gripper < 0 || gripper > 1) return false;
            // This is reported data, not local workspace/IK eligibility or a
            // claim that the current pose has physically reached the target.
            value = new ArmPiCartesianTarget(x, y, z, pitch, gripper);
            return true;
        }

        private static bool ReadJointCapability(Dictionary<string, object> root, out bool supported, out string schema)
        {
            supported = false;
            schema = "";
            if (!root.TryGetValue("supports_joint_control", out var raw)) return true;
            if (!(raw is bool value)) return false;
            if (root.ContainsKey("joint_command_schema") && !Text(root, "joint_command_schema", out schema)) return false;
            supported = value && schema == ArmPiV3Constants.JointCommandSchema;
            return true;
        }

        public static bool Fresh(int valueEpoch, int connectionEpoch, double receivedAt, double now, double maximumAge)
        {
            double age = now - receivedAt;
            return valueEpoch >= 0 && valueEpoch == connectionEpoch && maximumAge > 0 &&
                !double.IsNaN(age) && !double.IsInfinity(age) && age >= 0 && age <= maximumAge;
        }

        public static bool CanHome(ArmPiRuntimeStatus status, bool fresh) => status != null && fresh &&
            !status.Fault && !status.EmergencyStop && !status.ArmMoving && status.ArmState != "active";

        public static bool TryParseServiceResponse(string json, string expectedId, string expectedService, out ArmPiServiceResult response)
        {
            response = null;
            return ArmPiBoundedJson.TryParseObject(json, out var root) &&
                TryServiceResponse(root, expectedId, expectedService, out response);
        }

        internal static bool TryServiceResponse(Dictionary<string, object> root, string expectedId, string expectedService,
            out ArmPiServiceResult response)
        {
            response = null;
            if (string.IsNullOrEmpty(expectedId) || string.IsNullOrEmpty(expectedService) ||
                !Text(root, "op", out var op) || op != "service_response" ||
                !Text(root, "id", out var id) || id != expectedId ||
                !Text(root, "service", out var service) || service != expectedService ||
                !Boolean(root, "result", out var result)) return false;
            bool success = false;
            string message = "ROS bridge rejected the service call.";
            if (result && (!Object(root, "values", out var values) || !Boolean(values, "success", out success) ||
                !Text(values, "message", out message, 2048))) return false;
            response = new ArmPiServiceResult { Id = id, Service = service, Acknowledged = true,
                Success = result && success, Message = message };
            return true;
        }

        public static bool TryParseStatus(string json, out ArmPiRuntimeStatus status)
        {
            status = null;
            return ArmPiBoundedJson.TryParseObject(json, out var root) && TryStatus(root, out status);
        }

        public static bool TryParseJointStates(string json, out ArmPiJointState joints)
        {
            joints = null;
            return ArmPiBoundedJson.TryParseObject(json, out var root) && TryJoints(root, out joints);
        }

        public static bool TryParsePublication(string json, out ArmPiRuntimeStatus status, out ArmPiJointState joints)
        {
            status = null;
            joints = null;
            return ArmPiBoundedJson.TryParseObject(json, out var root) && TryPublication(root, out status, out joints);
        }

        internal static bool TryPublication(Dictionary<string, object> root, out ArmPiRuntimeStatus status, out ArmPiJointState joints)
        {
            status = null;
            joints = null;
            if (!Text(root, "op", out var op) || op != "publish" || !Text(root, "topic", out var topic) ||
                !Object(root, "msg", out var msg)) return false;
            if (topic == StatusTopic)
                return Text(msg, "data", out var data, 32768) && TryParseStatus(data, out status);
            return topic == JointStatesTopic && TryJoints(msg, out joints);
        }

        private static bool TryStatus(Dictionary<string, object> root, out ArmPiRuntimeStatus status)
        {
            status = null;
            if (!Text(root, "source", out var source) || source != "armpi_control" ||
                !Text(root, "hardware", out var hardware) || (hardware != "mock" && hardware != "real") ||
                !Text(root, "base_state", out var baseState) || !ChannelState(baseState) ||
                !Text(root, "arm_state", out var armState) || !ChannelState(armState) ||
                !Boolean(root, "emergency_stop", out var emergency) || !Boolean(root, "fault", out var fault) ||
                !Text(root, "fault_reason", out var reason, 1024) || !Boolean(root, "udp_allowed", out var allowed) ||
                !root.TryGetValue("battery_v", out var rawBattery) || !Boolean(root, "battery_low", out var batteryLow) ||
                !Text(root, "position_source", out var positionSource) ||
                !Boolean(root, "arm_initialized", out var initialized) || !Text(root, "arm_mode", out var mode) ||
                !Boolean(root, "arm_moving", out var moving) || !Boolean(root, "arm_ik_blocked", out var blocked) ||
                !Text(root, "arm_last_target_result", out var lastTarget)) return false;
            if (positionSource != "commanded" && positionSource != "measured" && positionSource != "unknown") return false;
            double? battery = null;
            if (rawBattery != null)
            {
                if (!Number(rawBattery, out var volts) || volts < 0 || volts > 100) return false;
                battery = volts;
            }
            if (!ReadJointCapability(root, out bool jointSupported, out string jointSchema) ||
                !OptionalCartesian(root, "arm_current", out ArmPiCartesianTarget? armCurrent) ||
                !OptionalCartesian(root, "arm_target", out ArmPiCartesianTarget? armTarget)) return false;
            status = new ArmPiRuntimeStatus { Hardware = hardware, BaseState = baseState, ArmState = armState,
                EmergencyStop = emergency, Fault = fault, FaultReason = reason, UdpAllowed = allowed,
                BatteryVolts = battery, BatteryLow = batteryLow, ArmInitialized = initialized,
                PositionSource = positionSource == "measured" ? ArmPiPositionSource.Measured :
                    positionSource == "commanded" ? ArmPiPositionSource.Commanded : ArmPiPositionSource.Unknown,
                ArmMode = mode, ArmMoving = moving, ArmIkBlocked = blocked, ArmLastTargetResult = lastTarget,
                SupportsJointControl = jointSupported, JointCommandSchema = jointSchema,
                ArmCurrent = armCurrent, ArmTarget = armTarget };
            return true;
        }

        private static bool TryJoints(Dictionary<string, object> root, out ArmPiJointState joints)
        {
            joints = null;
            if (!Object(root, "header", out var header) || !Object(header, "stamp", out var stamp) ||
                !Integer(stamp, "sec", out var seconds) || seconds < int.MinValue || seconds > int.MaxValue ||
                !Integer(stamp, "nanosec", out var nanoseconds) || nanoseconds < 0 || nanoseconds > 999999999 ||
                !root.TryGetValue("name", out var namesRaw) || !(namesRaw is List<object> names) ||
                !root.TryGetValue("position", out var positionsRaw) || !(positionsRaw is List<object> positions) ||
                names.Count < 6 || names.Count > 32 || names.Count != positions.Count) return false;
            var values = new Dictionary<string, double>(StringComparer.Ordinal);
            for (int i = 0; i < names.Count; i++)
            {
                if (!(names[i] is string name) || name.Length == 0 || name.Length > 64 || values.ContainsKey(name) ||
                    !Number(positions[i], out var angle) || Math.Abs(angle) > 2 * Math.PI) return false;
                values.Add(name, angle);
            }
            for (int i = 1; i <= 5; i++) if (!values.ContainsKey("joint" + i)) return false;
            if (!values.ContainsKey("r_joint")) return false;
            joints = new ArmPiJointState(values, seconds, (int)nanoseconds);
            return true;
        }

        internal static bool Text(Dictionary<string, object> root, string key, out string value, int maximum = 128)
        {
            value = null;
            if (!root.TryGetValue(key, out var raw) || !(raw is string text) || text.Length > maximum) return false;
            value = text;
            return true;
        }
        internal static bool Boolean(Dictionary<string, object> root, string key, out bool value)
        {
            value = false;
            if (!root.TryGetValue(key, out var raw) || !(raw is bool boolean)) return false;
            value = boolean;
            return true;
        }
        internal static bool Object(Dictionary<string, object> root, string key, out Dictionary<string, object> value)
        {
            value = null;
            return root.TryGetValue(key, out var raw) && (value = raw as Dictionary<string, object>) != null;
        }
        private static bool Integer(Dictionary<string, object> root, string key, out long value)
        {
            value = 0;
            if (!root.TryGetValue(key, out var raw) || !(raw is long integer)) return false;
            value = integer;
            return true;
        }
        private static bool Number(object raw, out double value)
        {
            value = raw is double d ? d : raw is long l ? l : double.NaN;
            return !double.IsNaN(value) && !double.IsInfinity(value);
        }
        private static bool ChannelState(string state) => state == "unknown" || state == "awaiting_neutral" ||
            state == "idle" || state == "active" || state == "timeout" || state == "emergency_stop" || state == "fault";
    }

    // Duplicate keys, coercions, non-JSON numbers, excessive nesting and unbounded allocations
    // must be rejected before data can turn a missing safety flag into a false default.
    internal sealed class ArmPiBoundedJson
    {
        private static readonly UTF8Encoding Utf8 = new UTF8Encoding(false, true);
        private readonly string _text;
        private int _at, _nodes;
        private ArmPiBoundedJson(string text) { _text = text; }

        public static bool TryParseObject(string text, out Dictionary<string, object> value)
        {
            value = null;
            if (string.IsNullOrEmpty(text) || text.Length > ArmPiTelemetryParser.MaximumMessageBytes) return false;
            try
            {
                if (Utf8.GetByteCount(text) > ArmPiTelemetryParser.MaximumMessageBytes) return false;
                var parser = new ArmPiBoundedJson(text);
                object parsed = parser.Read(0);
                parser.Space();
                if (parser._at != text.Length) return false;
                value = parsed as Dictionary<string, object>;
                return value != null;
            }
            catch (FormatException) { return false; }
            catch (EncoderFallbackException) { return false; }
        }

        private object Read(int depth)
        {
            if (depth > 16 || ++_nodes > 4096) throw new FormatException();
            Space();
            if (_at == _text.Length) throw new FormatException();
            char c = _text[_at];
            if (c == '"') return String();
            if (c == '{')
            {
                _at++;
                var result = new Dictionary<string, object>(StringComparer.Ordinal);
                if (Take('}')) return result;
                do
                {
                    Space();
                    string key = String();
                    if (key.Length > 128 || result.ContainsKey(key) || result.Count >= 128 || !Take(':')) throw new FormatException();
                    result.Add(key, Read(depth + 1));
                    if (Take('}')) return result;
                } while (Take(','));
                throw new FormatException();
            }
            if (c == '[')
            {
                _at++;
                var result = new List<object>();
                if (Take(']')) return result;
                do
                {
                    if (result.Count >= 128) throw new FormatException();
                    result.Add(Read(depth + 1));
                    if (Take(']')) return result;
                } while (Take(','));
                throw new FormatException();
            }
            if (Literal("true")) return true;
            if (Literal("false")) return false;
            if (Literal("null")) return null;
            return Number();
        }

        private object Number()
        {
            int start = _at;
            if (Peek('-')) _at++;
            if (Peek('0')) _at++;
            else { if (_at >= _text.Length || _text[_at] < '1' || _text[_at] > '9') throw new FormatException(); Digits(); }
            bool integer = true;
            if (Peek('.')) { integer = false; _at++; RequireDigits(); }
            if (Peek('e') || Peek('E'))
            {
                integer = false;
                _at++;
                if (Peek('+') || Peek('-')) _at++;
                RequireDigits();
            }
            string token = _text.Substring(start, _at - start);
            if (integer && long.TryParse(token, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out var l)) return l;
            if (!double.TryParse(token, NumberStyles.Float, CultureInfo.InvariantCulture, out var d) ||
                double.IsNaN(d) || double.IsInfinity(d)) throw new FormatException();
            return d;
        }
        private void Digits() { while (_at < _text.Length && _text[_at] >= '0' && _text[_at] <= '9') _at++; }
        private void RequireDigits() { int start = _at; Digits(); if (start == _at) throw new FormatException(); }
        private string String()
        {
            if (!Peek('"')) throw new FormatException();
            _at++;
            var result = new StringBuilder();
            while (_at < _text.Length)
            {
                char c = _text[_at++];
                if (c == '"')
                {
                    string value = result.ToString();
                    Utf8.GetByteCount(value); // Also reject unpaired escaped Unicode surrogates.
                    return value;
                }
                if (c < 32 || result.Length >= 32768) throw new FormatException();
                if (c == '\\')
                {
                    if (_at == _text.Length) throw new FormatException();
                    c = _text[_at++];
                    switch (c)
                    {
                        case '"': case '\\': case '/': break;
                        case 'b': c = '\b'; break;
                        case 'f': c = '\f'; break;
                        case 'n': c = '\n'; break;
                        case 'r': c = '\r'; break;
                        case 't': c = '\t'; break;
                        case 'u':
                            if (_at + 4 > _text.Length || !ushort.TryParse(_text.Substring(_at, 4), NumberStyles.AllowHexSpecifier,
                                CultureInfo.InvariantCulture, out var code)) throw new FormatException();
                            _at += 4;
                            c = (char)code;
                            break;
                        default: throw new FormatException();
                    }
                }
                result.Append(c);
            }
            throw new FormatException();
        }
        private bool Literal(string text)
        {
            if (_at + text.Length > _text.Length || string.CompareOrdinal(_text, _at, text, 0, text.Length) != 0) return false;
            _at += text.Length;
            return true;
        }
        private bool Peek(char c) => _at < _text.Length && _text[_at] == c;
        private bool Take(char c) { Space(); if (!Peek(c)) return false; _at++; return true; }
        private void Space() { while (_at < _text.Length && (_text[_at] == ' ' || _text[_at] == '\r' || _text[_at] == '\n' || _text[_at] == '\t')) _at++; }
    }
}
