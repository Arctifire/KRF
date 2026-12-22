KRF 1.0: physicsless rotor, servo and hinge joints (KSP 1.12.5, Breaking Ground)

After every physics step, each rotor, rotation servo and hinge is set exactly where it should be, together with the parts
attached directly to it. These joints have no spring, sag or bounce. Powered or locked hinges and rotation servos sit
exactly at their angle. Rotors, and hinges with no power, still turn freely. Pistons keep their stock slide.

Everything else on the craft keeps its stock physics, including autostruts.

Right-click a rotor, servo, hinge or piston and use its KRF toggle to switch that one between KRF and stock. The setting
is saved with the craft, and works in the editor and in flight. The toggle needs Module Manager.

KRF no longer records flights. You can delete the old GameData/KRF/PluginData folder.
To uninstall, close KSP and delete the KRF folder.
