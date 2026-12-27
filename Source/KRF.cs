using System;
using System.Collections;
using System.Collections.Generic;
using UnityEngine;

namespace KRF
{
    /// <summary>
    /// Takes the physics out of rotor, servo and hinge joints. After every physics step each one is set exactly where it
    /// should be, together with the parts attached directly to it, so it has no spring, sag or bounce.
    /// Each servo can be switched to stock on its own (see ModuleKRF).
    /// Autostruts are kept off those servos (see Autostruts). No other joint or setting that KSP made is changed.
    /// </summary>
    [KSPAddon(KSPAddon.Startup.Flight, false)]
    public class KRFAddon : MonoBehaviour
    {
        private readonly List<ServoRig> rigs = new List<ServoRig>();
        private readonly List<ServoRig.Fit> fits = new List<ServoRig.Fit>();
        private int wait;
        private bool failed;
        private static bool dirty;

        /// <summary>Call when a servo's toggle changes.</summary>
        public static void Refresh() { dirty = true; }

        private void Start()
        {
            dirty = true;
            GameEvents.onVesselWasModified.Add(OnVessel);
            GameEvents.onVesselGoOnRails.Add(OnVessel);
            GameEvents.onVesselGoOffRails.Add(OnVessel);
            GameEvents.onVesselLoaded.Add(OnVessel);
            GameEvents.onVesselDestroy.Add(OnVessel);
            GameEvents.onPartDeCouple.Add(OnPart);
            GameEvents.onPartUndock.Add(OnPart);
            GameEvents.onPartWillDie.Add(OnPart);
            GameEvents.onPartJointBreak.Add(OnJointBreak);
            StartCoroutine(AfterPhysics());
        }

        private void OnDestroy()
        {
            GameEvents.onVesselWasModified.Remove(OnVessel);
            GameEvents.onVesselGoOnRails.Remove(OnVessel);
            GameEvents.onVesselGoOffRails.Remove(OnVessel);
            GameEvents.onVesselLoaded.Remove(OnVessel);
            GameEvents.onVesselDestroy.Remove(OnVessel);
            GameEvents.onPartDeCouple.Remove(OnPart);
            GameEvents.onPartUndock.Remove(OnPart);
            GameEvents.onPartWillDie.Remove(OnPart);
            GameEvents.onPartJointBreak.Remove(OnJointBreak);
        }

        // Any change to a craft means working out again what each joint carries.
        private void OnVessel(Vessel v) { dirty = true; }
        private void OnPart(Part p) { dirty = true; }
        private void OnJointBreak(PartJoint joint, float force) { dirty = true; }

        private static void Say(string text)
        {
            ScreenMessages.PostScreenMessage(text, 4f, ScreenMessageStyle.UPPER_CENTER);
        }

        private IEnumerator AfterPhysics()
        {
            WaitForFixedUpdate step = new WaitForFixedUpdate();
            while (!failed)
            {
                yield return step;
                if (FlightDriver.Pause) continue;
                try
                {
                    foreach (ServoRig r in rigs) if (!r.Valid) dirty = true;
                    if (dirty || wait > 0 && --wait == 0) Rebuild();
                    foreach (ServoRig r in rigs) r.Apply(Time.fixedDeltaTime);
                }
                catch (Exception e)
                {
                    failed = true;
                    rigs.Clear();
                    Debug.LogError("[KRF] Turned off after an error: " + e);
                    Say("KRF hit an error and turned itself off.");
                }
            }
        }

        private void Rebuild()
        {
            dirty = false;
            wait = 0;
            rigs.Clear();
            fits.RemoveAll(delegate(ServoRig.Fit f) { return f.a == null || f.b == null; });
            foreach (Vessel v in FlightGlobals.VesselsLoaded)
            {
                if (v == null || v.packed || v.rootPart == null) continue;
                ServoRig rig = ServoRig.Create(v, fits);
                if (rig == null) continue;
                if (rig.Valid) rigs.Add(rig);
                else wait = 50; // KSP is still holding this craft in place, so look again in a second
            }
        }
    }
}
