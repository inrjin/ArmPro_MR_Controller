using System;
using System.Globalization;
using System.IO;
using System.Text;
using UnityEngine;

namespace PuppyPi
{
    // Opt-in JSONL observations. Outcomes are supplied by the experimenter, never inferred from ACKs.
    public sealed class ArmPiExperimentLogger : MonoBehaviour
    {
        public ArmPiV3Client client;
        public ArmPiTelemetryClient telemetry;
        public ArmPiEndEffectorGrabController armInput;
        public ArmPiJointGrabController jointInput;
        public bool Recording => _writer != null;
        public string OutputPath { get; private set; } = "";
        public string LastError { get; private set; } = "";
        private StreamWriter _writer;
        private string _condition, _trial, _task;
        private double _nextObservation;

        [Serializable]
        private sealed class Entry
        {
            public int schema_version = 1;
            public string utc, condition, trial, task, kind, client_id, channel, command_kind, reason, state, outcome;
            public double monotonic_seconds;
            public long sequence = -1;
            public bool accepted, emergency, base_grabbed, arm_grabbed, base_armed, arm_armed;
            public double rtt_seconds = -1;
            public double[] target;
            public string position_source = "unknown";
            public double[] reported_q;
            public double[] reported_tcp;
            public string reported_pose_source = "unavailable";
            public string reported_pose_frame = "backend_ros_xyz_m_pitch_rad";
            public double publication_stamp_seconds = -1;
            public double receipt_age_seconds = -1;
            public bool measurement_age_known;
            public string packet;
            public bool network_enabled, base_connected, arm_connected, status_fresh, joints_fresh;
            public string base_state, base_reason, arm_state, arm_reason;
            public bool fault, robot_emergency_stop, udp_allowed, arm_moving, arm_ik_blocked;
            public string fault_reason, arm_mode, arm_last_target_result;
            public string hand_pose_frame = "unity_world";
            public double[] hand_position, hand_rotation_xyzw, preview_target;
            public bool arm_tracking_valid;
            public string input_source, arm_grab_status;
            public string arm_input_dof = "none";
            public string mode;
            public int selected_joint = -1;
            public double[] target_q, preview_q;
        }

        public bool BeginTrial(string condition, string trial, string task)
        {
            EndTrial();
            if (string.IsNullOrWhiteSpace(condition) || string.IsNullOrWhiteSpace(trial) || string.IsNullOrWhiteSpace(task))
            { LastError = "Condition, trial and task labels are required."; return false; }
            client = client != null ? client : GetComponent<ArmPiV3Client>();
            telemetry = telemetry != null ? telemetry : GetComponent<ArmPiTelemetryClient>();
            if (client == null) { LastError = "ArmPi client is missing."; return false; }
            try
            {
                string directory = Path.Combine(Application.persistentDataPath, "ArmPiLogs");
                Directory.CreateDirectory(directory);
                OutputPath = Path.Combine(directory, DateTime.UtcNow.ToString("yyyyMMddTHHmmssfff", CultureInfo.InvariantCulture) +
                    "_" + Guid.NewGuid().ToString("N") + ".jsonl");
                _writer = new StreamWriter(OutputPath, false, new UTF8Encoding(false)) { AutoFlush = true };
                _condition = condition; _trial = trial; _task = task;
                client.Transport.PacketSent += OnSent;
                client.Transport.AckReceived += OnAck;
                LastError = "";
                Write(NewEntry("trial_begin"));
                return Recording;
            }
            catch (IOException ex) { LastError = ex.Message; EndTrial(); return false; }
            catch (UnauthorizedAccessException ex) { LastError = ex.Message; EndTrial(); return false; }
        }

        public void MarkOutcome(string outcome)
        {
            if (!Recording) return;
            Entry entry = NewEntry("experimenter_outcome");
            entry.outcome = outcome ?? "unspecified";
            Write(entry);
        }

        public void EndTrial()
        {
            if (client != null)
            {
                client.Transport.PacketSent -= OnSent;
                client.Transport.AckReceived -= OnAck;
            }
            if (_writer == null) return;
            Write(NewEntry("trial_end"));
            CloseWriter();
        }

        private void OnSent(ArmPiV3Packet packet)
        {
            Entry entry = NewEntry("send");
            entry.sequence = packet.Sequence;
            entry.channel = packet.Channel?.ToString() ?? "event";
            entry.command_kind = packet.Kind;
            entry.packet = packet.Json;
            Write(entry);
        }

        private void OnAck(ArmPiV3Ack ack)
        {
            Entry entry = NewEntry("ack");
            entry.sequence = ack.sequence;
            entry.channel = client.Session.LastAckChannel?.ToString() ?? "event";
            entry.command_kind = client.Session.LastAckKind;
            entry.accepted = ack.accepted; entry.reason = ack.reason; entry.state = ack.state;
            entry.rtt_seconds = client.Session.LastRoundTripSeconds;
            Write(entry);
        }

        private void Update()
        {
            double now = Time.realtimeSinceStartupAsDouble;
            if (!Recording || now < _nextObservation) return;
            _nextObservation = now + 0.05;
            Entry entry = NewEntry("observation");
            bool jointMode = client.Session.ArmMode == ArmPiArmMode.Joint;
            if (jointMode && jointInput != null)
            {
                entry.arm_tracking_valid = jointInput.TrackingValid;
                entry.input_source = jointInput.InputSource;
                entry.arm_grab_status = jointInput.Status;
                entry.selected_joint = jointInput.SelectedJoint;
                if (jointInput.LastTrackedPose is Pose jointPose) CopyHandPose(entry, jointPose);
                if (jointInput.PreviewTarget is ArmPiJointTarget jointPreview)
                    entry.preview_q = new[] { jointPreview.Q1, jointPreview.Q2, jointPreview.Q3, jointPreview.Q4, jointPreview.Gripper };
            }
            else if (armInput != null)
            {
                entry.arm_tracking_valid = armInput.TrackingValid;
                entry.input_source = armInput.InputSource;
                entry.arm_grab_status = armInput.Status;
                if (armInput.LastTrackedPose is Pose pose)
                {
                    CopyHandPose(entry, pose);
                }
                if (armInput.PreviewTarget is ArmPiCartesianTarget preview)
                    entry.preview_target = new[] { preview.X, preview.Y, preview.Z, preview.Pitch, preview.Gripper };
            }
            if (!jointMode && client.Session.LastAcceptedArmTarget is ArmPiCartesianTarget target)
                entry.target = new[] { target.X, target.Y, target.Z, target.Pitch, target.Gripper };
            if (jointMode && client.Session.LastAcceptedJointTarget is ArmPiJointTarget acceptedJoint)
                entry.target_q = new[] { acceptedJoint.Q1, acceptedJoint.Q2, acceptedJoint.Q3, acceptedJoint.Q4, acceptedJoint.Gripper };
            if (telemetry != null && telemetry.IsFresh)
            {
                entry.position_source = telemetry.PositionSource.ToString().ToLowerInvariant();
                entry.reported_q = new double[6];
                for (int i = 0; i < 6; i++)
                    telemetry.JointStates.TryGetPosition(i == 5 ? "r_joint" : "joint" + (i + 1), out entry.reported_q[i]);
                entry.publication_stamp_seconds = telemetry.JointStates.PublicationStampSeconds;
                entry.receipt_age_seconds = telemetry.JointStatesAgeSeconds;
                entry.measurement_age_known = telemetry.JointStates.MeasurementAgeKnown;
                ArmPiRobotModel model = jointMode ? jointInput?.robotModel : armInput?.robotModel;
                if (model != null && model.kinematics != null)
                {
                    try
                    {
                        ArmPiVector3 tcp = model.kinematics.Forward(entry.reported_q, out double pitch);
                        entry.reported_tcp = new[] { tcp.X, tcp.Y, tcp.Z, pitch };
                        entry.reported_pose_source = "forward_kinematics_from_reported_q";
                    }
                    catch (ArgumentException) { /* Keep the joint evidence; do not fabricate a pose. */ }
                }
            }
            Write(entry);
        }

        private Entry NewEntry(string kind)
        {
            return new Entry { utc = DateTime.UtcNow.ToString("O", CultureInfo.InvariantCulture),
                monotonic_seconds = Time.realtimeSinceStartupAsDouble, condition = _condition, trial = _trial,
                task = _task, kind = kind, client_id = client?.Session.ClientId,
                mode = client != null ? client.Session.ArmMode.ToString() : "unknown",
                arm_input_dof = InputDof(),
                emergency = client != null && client.Session.Emergency,
                base_grabbed = client != null && client.Session.Base.Grabbed,
                arm_grabbed = client != null && client.Session.Arm.Grabbed,
                base_armed = client != null && client.Session.Base.Armed,
                arm_armed = client != null && client.Session.Arm.Armed,
                network_enabled = client != null && client.networkEnabled,
                base_connected = client != null && client.Session.Base.Connected,
                arm_connected = client != null && client.Session.Arm.Connected,
                base_state = client?.Session.Base.ServerState ?? "unknown",
                base_reason = client?.Session.Base.ServerReason ?? "unknown",
                arm_state = client?.Session.Arm.ServerState ?? "unknown",
                arm_reason = client?.Session.Arm.ServerReason ?? "unknown",
                status_fresh = telemetry != null && telemetry.StatusFresh,
                joints_fresh = telemetry != null && telemetry.JointStatesFresh,
                fault = telemetry != null && telemetry.StatusFresh && telemetry.Status.Fault,
                fault_reason = telemetry != null && telemetry.StatusFresh ? telemetry.Status.FaultReason : "unknown",
                robot_emergency_stop = telemetry != null && telemetry.StatusFresh && telemetry.Status.EmergencyStop,
                udp_allowed = telemetry != null && telemetry.StatusFresh && telemetry.Status.UdpAllowed,
                arm_mode = telemetry != null && telemetry.StatusFresh ? telemetry.Status.ArmMode : "unknown",
                arm_moving = telemetry != null && telemetry.StatusFresh && telemetry.Status.ArmMoving,
                arm_ik_blocked = telemetry != null && telemetry.StatusFresh && telemetry.Status.ArmIkBlocked,
                arm_last_target_result = telemetry != null && telemetry.StatusFresh ? telemetry.Status.ArmLastTargetResult : "unknown" };
        }

        private string InputDof()
        {
            if (client == null) return "none";
            if (client.Session.ArmMode == ArmPiArmMode.Joint)
                return jointInput == null || !jointInput.Grabbed ? "none" : jointInput.GripperGrabbed ? "gripper" : "joint";
            return armInput == null || !armInput.Grabbed ? "none" : armInput.GripperGrabbed ? "gripper" : "tcp";
        }

        private static void CopyHandPose(Entry entry, Pose pose)
        {
            entry.hand_position = new double[] { pose.position.x, pose.position.y, pose.position.z };
            entry.hand_rotation_xyzw = new double[] { pose.rotation.x, pose.rotation.y, pose.rotation.z, pose.rotation.w };
        }

        private void Write(Entry entry)
        {
            if (_writer == null) return;
            try { _writer.WriteLine(JsonUtility.ToJson(entry)); }
            catch (IOException ex) { LastError = ex.Message; CloseWriter(); }
            catch (UnauthorizedAccessException ex) { LastError = ex.Message; CloseWriter(); }
            catch (ObjectDisposedException ex) { LastError = ex.Message; CloseWriter(); }
        }

        private void CloseWriter()
        {
            if (client != null)
            {
                client.Transport.PacketSent -= OnSent;
                client.Transport.AckReceived -= OnAck;
            }
            StreamWriter writer = _writer;
            _writer = null;
            try { writer?.Dispose(); }
            catch (IOException ex) { LastError = ex.Message; }
            catch (UnauthorizedAccessException ex) { LastError = ex.Message; }
            catch (ObjectDisposedException ex) { LastError = ex.Message; }
        }

        private void OnDisable() => EndTrial();
    }
}
