using System.Collections;
using System.Net;
using System.Net.Sockets;
using System.Text;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.TestTools;

namespace PuppyPi.Tests
{
    public sealed class ArmPiDiscoveryTests
    {
        private const string DeviceId = "58ad7561bb722863312f66ee26e535e7";
        private GameObject _root;
        private ArmPiDiscovery _discovery;
        private UdpClient _server;
        private IPEndPoint _peer;
        private string _nonce;

        [SetUp]
        public void Setup()
        {
            _server = new UdpClient(new IPEndPoint(IPAddress.Loopback, 0));
            _server.Client.Blocking = false;
            _root = new GameObject("ArmPi loopback discovery fixture");
            _discovery = _root.AddComponent<ArmPiDiscovery>();
            _discovery.discoveryPort = ((IPEndPoint)_server.Client.LocalEndPoint).Port;
            _discovery.scanDurationSeconds = 3;
            _discovery.probePeriodSeconds = .1f;
            _discovery.deviceLifetimeSeconds = 2;
        }

        [UnityTearDown]
        public IEnumerator Cleanup()
        {
            if (_root != null) Object.Destroy(_root);
            _server?.Close();
            yield return null;
        }

        private IEnumerator ReceiveProbe()
        {
            double deadline = Time.realtimeSinceStartupAsDouble + 1;
            while (_server.Available == 0 && Time.realtimeSinceStartupAsDouble < deadline) yield return null;
            Assert.That(_server.Available, Is.GreaterThan(0), "No loopback discovery probe");
            _peer = new IPEndPoint(IPAddress.Any, 0);
            string request = Encoding.ASCII.GetString(_server.Receive(ref _peer));
            Assert.That(request, Does.StartWith(ArmPiV3Discovery.RequestPrefix));
            _nonce = request.Substring(ArmPiV3Discovery.RequestPrefix.Length);
            Assert.That(_nonce.Length, Is.EqualTo(32));
        }

        private void Reply(string nonce, string name = "armpi-loopback", string version = "3")
        {
            byte[] packet = Encoding.ASCII.GetBytes("ARMPI_HERE/1|" + nonce + "|" + DeviceId + "|" + name + "|5001|" + version);
            _server.Send(packet, packet.Length, _peer);
        }

        private IEnumerator WaitForName(string expected)
        {
            double deadline = Time.realtimeSinceStartupAsDouble + 1;
            while ((_discovery.Devices.Count != 1 || _discovery.Devices[0].Name != expected) &&
                Time.realtimeSinceStartupAsDouble < deadline) yield return null;
            Assert.That(_discovery.Devices.Count, Is.EqualTo(1));
            Assert.That(_discovery.Devices[0].Name, Is.EqualTo(expected));
        }

        [UnityTest]
        public IEnumerator ScanIsExplicitAndNewNonceRejectsEarlierScanWhileRefreshKeepsOneDevice()
        {
            yield return null;
            yield return null;
            Assert.That(_discovery.Searching, Is.False);
            Assert.That(_server.Available, Is.EqualTo(0), "Enabling discovery must not scan automatically");
            _discovery.BeginScan(true);
            yield return ReceiveProbe();
            string firstNonce = _nonce;
            Reply("00000000000000000000000000000000");
            Reply(_nonce, version: "4");
            yield return null;
            yield return null;
            Assert.That(_discovery.Devices.Count, Is.EqualTo(0));
            Reply(_nonce);
            yield return WaitForName("armpi-loopback");
            Reply(_nonce, "armpi-updated");
            yield return WaitForName("armpi-updated");
            Assert.That(_discovery.Devices[0].Address, Is.EqualTo("127.0.0.1"));
            _discovery.StopScan();
            while (_server.Available > 0)
            {
                IPEndPoint ignored = new IPEndPoint(IPAddress.Any, 0);
                _server.Receive(ref ignored);
            }
            _discovery.BeginScan(true);
            yield return ReceiveProbe();
            Assert.That(_nonce, Is.Not.EqualTo(firstNonce));
            Reply(firstNonce);
            yield return null;
            yield return null;
            Assert.That(_discovery.Devices.Count, Is.EqualTo(0));
            Reply(_nonce);
            yield return WaitForName("armpi-loopback");
        }

        [UnityTest]
        public IEnumerator StoppingScanClosesSocketAndDevicesStillExpire()
        {
            _discovery.BeginScan(true);
            yield return ReceiveProbe();
            Reply(_nonce);
            yield return WaitForName("armpi-loopback");
            _discovery.StopScan();
            Assert.That(_discovery.Searching, Is.False);
            _discovery.deviceLifetimeSeconds = .05f;
            yield return new WaitForSecondsRealtime(.1f);
            Assert.That(_discovery.Devices.Count, Is.EqualTo(0));
        }
    }
}
