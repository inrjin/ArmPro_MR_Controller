using System;
using UnityEngine;

namespace PuppyPi
{
    public sealed class ArmPiArticulatedJoint : MonoBehaviour
    {
        public string jointName;
        public string jointType;
        public string parentLink;
        public string childLink;
        public Transform rotationPivot;
        public Vector3 sourceOriginXyzRos;
        public Vector3 sourceOriginRpyRos;
        public Vector3 sourceAxisRos;
        public Vector3 axisUnity;
        public double urdfLowerRadians;
        public double urdfUpperRadians;
        public string mimicJoint;
        public double mimicMultiplier = 1;
        public double mimicOffset;
        public int backendIndex = -1;
        public double backendSign = 1;
        public double backendOffset;
        [SerializeField] private double currentRadians;

        public Transform FixedOrigin => transform;
        public double CurrentRadians => currentRadians;
        public Vector3 WorldAxis => transform.TransformDirection(axisUnity).normalized;

        public bool SetUrdfAngle(double radians)
        {
            if (!ArmPiV3Constants.Finite(radians) || rotationPivot == null) return false;
            if (jointType == "fixed") radians = 0;
            if (jointType != "fixed" && axisUnity.sqrMagnitude < 1e-12f) return false;
            currentRadians = radians;
            rotationPivot.localRotation = jointType == "fixed" ? Quaternion.identity :
                Quaternion.AngleAxis((float)(radians * 180 / Math.PI), axisUnity);
            return true;
        }

        private void OnDrawGizmosSelected()
        {
            if (rotationPivot == null || jointType == "fixed") return;
            Gizmos.color = Color.magenta;
            float length = .04f * transform.lossyScale.x;
            Gizmos.DrawLine(rotationPivot.position - WorldAxis * length, rotationPivot.position + WorldAxis * length);
#if UNITY_EDITOR
            UnityEditor.Handles.Label(rotationPivot.position, jointName + " (rad)");
#endif
        }
    }
}
