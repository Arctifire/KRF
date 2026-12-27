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

        // The autostrut the part had before KRF turned it off, to give back when KRF is switched off.
        [KSPField(isPersistant = true)]
        public int stockAutostrut = (int)Part.AutoStrutMode.Off;

        private BaseEvent autostrutButton;

        public override void OnStart(StartState state)
        {
            Fields["rigid"].OnValueModified += Changed;
            Fields["drag"].OnValueModified += DragChanged;
            if (!drag) ApplyDrag();
            autostrutButton = part.Events["ToggleAutoStrut"];
            if (rigid) TakeAutostrut();
        }

        private void OnDestroy()
        {
            if (Fields == null) return;
            Fields["rigid"].OnValueModified -= Changed;
            Fields["drag"].OnValueModified -= DragChanged;
        }

        private void Changed(object value)
        {
            if (rigid) TakeAutostrut();
            else GiveBackAutostrut();
            KRFAddon.Refresh();
        }

        // Symmetry and other mods can turn autostrut on without the part's own button, so keep checking.
        private void Update()
        {
            if (rigid && autostrutButton != null) KeepAutostrutOff();
        }

        private void TakeAutostrut()
        {
            if (part.autoStrutMode != Part.AutoStrutMode.Off) stockAutostrut = (int)part.autoStrutMode;
            KeepAutostrutOff();
        }

        private void KeepAutostrutOff()
        {
            autostrutButton.guiActive = autostrutButton.guiActiveEditor = false;
            if (part.autoStrutMode == Part.AutoStrutMode.Off) return;
            part.autoStrutMode = Part.AutoStrutMode.Off;
            part.UpdateAutoStrut(); // removes the strut itself
        }

        private void GiveBackAutostrut()
        {
            bool allowed = part.AllowAutoStruts();
            autostrutButton.guiActive = autostrutButton.guiActiveEditor = allowed;
            part.autoStrutMode = (Part.AutoStrutMode)stockAutostrut;
            stockAutostrut = (int)Part.AutoStrutMode.Off;
            part.UpdateAutoStrut();
            // Other parts' autostruts may attach to this one again. See Autostruts.
            if (HighLogic.LoadedSceneIsFlight && vessel != null) vessel.CycleAllAutoStrut();
        }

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
