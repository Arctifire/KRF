namespace KRF
{
    /// <summary>The KRF on/off toggle in a servo's right-click menu. It is saved with the craft.</summary>
    public class ModuleKRF : PartModule
    {
        [KSPField(isPersistant = true, guiActive = true, guiActiveEditor = true, guiName = "KRF")]
        [UI_Toggle(enabledText = "On", disabledText = "Off", affectSymCounterparts = UI_Scene.None)]
        public bool rigid = true;

        public override void OnStart(StartState state)
        {
            Fields["rigid"].OnValueModified += Changed;
        }

        private void OnDestroy()
        {
            if (Fields != null) Fields["rigid"].OnValueModified -= Changed;
        }

        private void Changed(object value) { KRFAddon.Refresh(); }

        /// <summary>A servo without the module counts as on.</summary>
        public static bool IsOn(Part servo)
        {
            ModuleKRF m = servo.FindModuleImplementing<ModuleKRF>();
            return m == null || m.rigid;
        }
    }
}
