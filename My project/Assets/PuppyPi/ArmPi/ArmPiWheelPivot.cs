using System;
using UnityEngine;

namespace PuppyPi
{
    public sealed class ArmPiWheelPivot : MonoBehaviour
    {
        public string logicalName;
        public Vector3 axisUnity = Vector3.right;
        public int[] sourceSolids;
        [TextArea] public string evidence;
        public double Radians { get; private set; }
        public string PositionSource { get; private set; } = "static; no wheel feedback";

        public bool SetEstimatedAngle(double radians)
        {
            if (!ArmPiV3Constants.Finite(radians) || axisUnity.sqrMagnitude < 1e-12f) return false;
            Radians = radians;
            transform.localRotation = Quaternion.AngleAxis((float)(radians * 180 / Math.PI), axisUnity);
            PositionSource = "commanded/estimated; no wheel feedback";
            return true;
        }

        private void OnDrawGizmosSelected()
        {
            Gizmos.color = Color.cyan;
            Vector3 direction = transform.parent != null ? transform.parent.TransformDirection(axisUnity).normalized : axisUnity.normalized;
            Gizmos.DrawLine(transform.position - direction * .04f, transform.position + direction * .04f);
        }
    }
}
