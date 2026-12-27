KRF 1.3: physicsless rotor, servo and hinge joints (KSP 1.12.5, Breaking Ground)

After every physics step, each rotor, rotation servo and hinge is set exactly where it should be, together with the parts
attached directly to it. These joints have no spring, sag or bounce. Powered or locked hinges and rotation servos sit
exactly at their angle. Rotors, and hinges with no power, still turn freely. Pistons keep their stock slide.

Everything else on the craft keeps its stock physics, including autostruts between other parts.

Right-click a rotor, servo, hinge or piston for its two toggles:

KRF        on: held exactly in place. off: stock joint.
           While it is on, autostruts don't affect that part: its own stays off, and those of other parts can't
           attach to it.
Aero drag  on: stock drag. off: no air drag on that part. The parts attached to it keep theirs.

Both start on, are saved with the craft, and work in the editor and in flight. They need Module Manager.

With BDArmory installed, servos and hinges that have a turret number follow its aim smoothly.

KRF no longer records flights. You can delete the old GameData/KRF/PluginData folder.
To uninstall, close KSP and delete the KRF folder.
