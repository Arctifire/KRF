# KRF

A Kerbal Space Program mod that stops robotic rotors, servos and hinges from wobbling.

After every physics step, KRF sets each Breaking Ground rotor, rotation servo and hinge exactly where it should be, together with the parts attached directly to it. Those joints have no spring, sag or bounce.

- Powered or locked hinges and rotation servos sit exactly at their commanded angle.
- Rotors, and hinges with no power, still turn freely.
- Pistons keep their stock slide. Only the parts attached to them are locked.
- Everything else on the craft keeps its stock physics, including autostruts between other parts.

## Requirements

- Kerbal Space Program 1.12.5
- The Breaking Ground expansion
- [Module Manager](https://github.com/sarbian/ModuleManager), for the toggles

## Install

1. Download [KRF-1.3.zip](https://github.com/Arctifire/KRF/raw/main/Download/KRF-1.3.zip).
2. Unzip it into your Kerbal Space Program folder, so that you have `GameData/KRF`.
3. Restart the game.

To uninstall, close the game and delete `GameData/KRF`.

## Use

Right-click a rotor, servo, hinge or piston for its two toggles:

- **KRF:** on holds the joint exactly in place. Off puts that joint back to stock. While it's on, autostruts don't affect that part: its own stays off, and other parts' autostruts can't attach to it.
- **Aero drag:** on is stock drag. Off removes air drag from that part only. The parts attached to it keep theirs.

Both start on, are saved with the craft, and work in the editor and in flight.

With BDArmory installed, servos and hinges that have a turret number follow its aim smoothly.
