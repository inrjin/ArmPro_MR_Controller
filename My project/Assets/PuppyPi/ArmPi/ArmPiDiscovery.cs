using System;
using System.Collections.Generic;
using System.Net;
using System.Net.NetworkInformation;
using System.Net.Sockets;
using System.Text;
using UnityEngine;

namespace PuppyPi
{
    // Discovery sends only ARMPI_DISCOVER probes, never control packets or lease claims.
    // Scanning starts only from BeginScan; enabling the component never scans the LAN.
    public sealed class ArmPiDiscovery : MonoBehaviour
    {
        public int discoveryPort = ArmPiV3Constants.DiscoveryPort;
        [Range(0.5f, 10f)] public float scanDurationSeconds = 3;
        [Range(0.1f, 2f)] public float probePeriodSeconds = 0.7f;
        [Range(1f, 60f)] public float deviceLifetimeSeconds = 10;

        public IReadOnlyList<ArmPiV3RobotInfo> Devices => _devices;
        public bool Searching => _socket != null;
        public string Status { get; private set; } = "Discovery idle";
        public string Error { get; private set; } = "";

        private const int MaximumDevices = 64;
        private readonly List<ArmPiV3RobotInfo> _devices = new List<ArmPiV3RobotInfo>();
        private readonly HashSet<IPAddress> _targets = new HashSet<IPAddress>();
        private UdpClient _socket;
        private string _nonce;
        private double _until;
        private double _nextProbe;
        private int _activePort;
        private static double Now => Time.realtimeSinceStartupAsDouble;

        public void BeginScan(bool loopbackOnly = false)
        {
            StopScan();
            _devices.Clear();
            Error = "";
            if (discoveryPort < 1 || discoveryPort > 65535 || !ValidPositive(scanDurationSeconds) ||
                !ValidPositive(probePeriodSeconds) || !ValidPositive(deviceLifetimeSeconds))
            { Error = "Invalid discovery port or timing settings"; Status = Error; return; }
            _targets.Clear();
            _targets.Add(IPAddress.Loopback);
            if (!loopbackOnly)
            {
                _targets.Add(IPAddress.Broadcast);
                AddDirectedBroadcasts();
            }
            _nonce = ArmPiV3Discovery.NewNonce();
            _activePort = discoveryPort;
            _until = Now + scanDurationSeconds;
            _nextProbe = Now;
            try
            {
                _socket = new UdpClient(new IPEndPoint(IPAddress.Any, 0));
                _socket.EnableBroadcast = true;
                _socket.Client.Blocking = false;
                Status = "Searching for ArmPi devices";
            }
            catch (SocketException e) { Fail(e.Message); }
        }

        public void StopScan()
        {
            _socket?.Close();
            _socket = null;
            _nonce = null;
            Status = _devices.Count == 0 ? "Discovery idle" : "Discovery stopped";
        }

        private void Update()
        {
            double now = Now;
            double lifetime = ValidPositive(deviceLifetimeSeconds) ? deviceLifetimeSeconds : 10;
            _devices.RemoveAll(device => now - device.LastSeen >= lifetime);
            if (_socket == null) return;
            // Expire the nonce before receiving queued replies from a completed scan.
            if (now >= _until)
            {
                StopScan();
                Status = _devices.Count == 0 ? "No ArmPi device found" : "ArmPi discovery complete";
                return;
            }
            try
            {
                if (now >= _nextProbe)
                {
                    _nextProbe = now + Math.Max(0.1, probePeriodSeconds);
                    byte[] probe = Encoding.ASCII.GetBytes(ArmPiV3Discovery.Request(_nonce));
                    bool sent = false;
                    foreach (IPAddress target in _targets)
                    {
                        try { _socket.Send(probe, probe.Length, new IPEndPoint(target, _activePort)); sent = true; }
                        catch (SocketException) { }
                    }
                    if (!sent) Error = "No discovery probe could be sent";
                }
                for (int i = 0; i < 64 && _socket != null && _socket.Available > 0; i++)
                {
                    IPEndPoint source = new IPEndPoint(IPAddress.Any, 0);
                    byte[] packet = _socket.Receive(ref source);
                    if (!ArmPiV3Discovery.TryParse(packet, source, _nonce, now, _activePort, out ArmPiV3RobotInfo device)) continue;
                    int index = _devices.FindIndex(item => item.DeviceId == device.DeviceId && item.Address == device.Address);
                    if (index >= 0) _devices[index] = device;
                    else if (_devices.Count < MaximumDevices) _devices.Add(device);
                }
            }
            catch (SocketException e)
            {
                if (e.SocketErrorCode != SocketError.WouldBlock) Fail(e.Message);
            }
            catch (ObjectDisposedException) { StopScan(); }
        }

        private void AddDirectedBroadcasts()
        {
            try
            {
                foreach (NetworkInterface adapter in NetworkInterface.GetAllNetworkInterfaces())
                {
                    if (adapter.OperationalStatus != OperationalStatus.Up || adapter.NetworkInterfaceType == NetworkInterfaceType.Loopback) continue;
                    foreach (UnicastIPAddressInformation unicast in adapter.GetIPProperties().UnicastAddresses)
                    {
                        if (unicast.Address.AddressFamily != AddressFamily.InterNetwork || unicast.IPv4Mask == null) continue;
                        byte[] address = unicast.Address.GetAddressBytes(), mask = unicast.IPv4Mask.GetAddressBytes();
                        if ((mask[3] & 254) == 254) continue;
                        for (int i = 0; i < address.Length; i++) address[i] |= (byte)~mask[i];
                        _targets.Add(new IPAddress(address));
                    }
                }
            }
            catch (NetworkInformationException) { }
            catch (NotSupportedException) { }
        }

        private static bool ValidPositive(float value) => !float.IsNaN(value) && !float.IsInfinity(value) && value > 0;
        private void Fail(string reason) { StopScan(); Error = reason; Status = "Discovery unavailable: " + reason; }
        private void OnDisable() => StopScan();
        private void OnDestroy() => StopScan();
        private void OnApplicationPause(bool paused) { if (paused) StopScan(); }
    }
}
