using System.Collections.Generic;
using System.Reflection;

namespace KRF
{
    /// <summary>
    /// Removes the autostruts that other parts attach to a servo with KRF on. Those parts keep their setting, and struts
    /// between other parts stay. A servo's own autostrut is turned off in ModuleKRF.
    /// </summary>
    public static class Autostruts
    {
        // KSP has no public way to see what an autostrut is attached to.
        private static readonly FieldInfo Joints =
            typeof(Part).GetField("autoStrutJoints", BindingFlags.Instance | BindingFlags.NonPublic);

        /// <summary>KSP makes them again after many kinds of event, so call this every physics step.</summary>
        public static void Remove(Vessel v, HashSet<Part> servos)
        {
            if (Joints == null) return;
            foreach (Part p in v.parts)
            {
                if (p.autoStrutMode == Part.AutoStrutMode.Off) continue;
                List<PartJoint> joints = Joints.GetValue(p) as List<PartJoint>;
                if (joints != null && joints.Exists(delegate(PartJoint j) { return j != null && (On(j.Host, servos) || On(j.Target, servos)); }))
                    p.ReleaseAutoStruts();
            }
        }

        private static bool On(Part p, HashSet<Part> servos) { return p != null && servos.Contains(p); }
    }
}
