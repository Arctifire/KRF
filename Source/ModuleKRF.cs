namespace KRF
{
    /// <summary>The KRF and drag toggles in a servo's right-click menu. They are saved with the craft.</summary>
    public class ModuleKRF : PartModule
    {
        [KSPField(isPersistant = true, guiActive = true, guiActiveEditor = true, guiName = "KRF")]
        [UI_Toggle(enabledText = "On", disabledText = "Off", affectSymCounterparts = UI_Scene.None)]
        public bool rigid = true;

        [KSPField(isPersistant = true, guiActive = true, guiActiveEditor = true, guiName = "Aero drag")]
        [UI_Toggle(enabledText = "On", disabledText = "Off", affectSymCounterparts = UI_Scene.None)]
        public bool drag = true;

        public override void OnStart(StartState state)
        {
            Fields["rigid"].OnValueModified += Changed;
            Fields["drag"].OnValueModified += DragChanged;
            if (!drag) ApplyDrag();
        }

        private void OnDestroy()
        {
            if (Fields == null) return;
            Fields["rigid"].OnValueModified -= Changed;
            Fields["drag"].OnValueModified -= DragChanged;
        }

        private void Changed(object value) { KRFAddon.Refresh(); }

        private void DragChanged(object value) { ApplyDrag(); }

        // Only this part's own drag changes, not that of the parts attached to it. Lift and heating stay as they are.
        private void ApplyDrag()
        {
            if (!HighLogic.LoadedSceneIsFlight) return;
            Part stock = part.partInfo.partPrefab;
            part.dragModel = drag ? stock.dragModel : Part.DragModel.NONE;
            part.angularDrag = drag ? stock.angularDrag : 0f; // air resistance to spinning
        }

        /// <summary>A servo without the module counts as on.</summary>
        public static bool IsOn(Part servo)
        {
            ModuleKRF m = servo.FindModuleImplementing<ModuleKRF>();
            return m == null || m.rigid;
        }
    }
}
