# KRF

A Kerbal Space Program mod that stops robotic rotors, servos and hinges from wobbling.

After every physics step, KRF sets each Breaking Ground rotor, rotation servo and hinge exactly where it should be, together with the parts attached directly to it. Those joints have no spring, sag or bounce.

- Powered or locked hinges and rotation servos sit exactly at their commanded angle.
- Rotors, and hinges with no power, still turn freely.
- Pistons keep their stock slide. Only the parts attached to them are locked.
- Everything else on the craft keeps its stock physics, including autostruts.

## Requirements

- Kerbal Space Program 1.12.5
- The Breaking Ground expansion
- [Module Manager](https://github.com/sarbian/ModuleManager), for the on/off toggles

## Install

1. Download [KRF-1.0.zip](https://github.com/Arctifire/KRF/raw/main/Download/KRF-1.0.zip).
2. Unzip it into your Kerbal Space Program folder, so that you have `GameData/KRF`.
3. Restart the game.

To uninstall, close the game and delete `GameData/KRF`.

## Use

KRF is on for every servo by default. Right-click a rotor, servo, hinge or piston and use its **KRF** toggle to switch that one between KRF and stock. The toggle works in the editor and in flight, and is saved with the craft.

## Good to know

- KRF joints absorb nothing, so a heavy load that starts or stops suddenly pushes hard on the rest of the craft. A lower traverse rate on the servo softens this.
- KRF adds a little drag to fast rotors. In a test with the motor off, a rotor at about 190 rpm was at 145 rpm after 12 seconds, compared with 175 rpm in stock.

## Build

You need Mono's `mcs`.

```sh
./build.sh "<KSP folder>/KSP_x64_Data/Managed"
```

The DLL goes to `GameData/KRF/Plugins`.

## How it works

`Source/JointSolver.cs` treats everything on each side of a joint as one rigid mass. An equal and opposite push between the two masses removes the joint's whole error at once, so no momentum is created and the parts further out aren't bent.

`Tests/JointSolverTests.cs` checks the solver against snapshots from `Tests/PhysX`, a test craft that runs in PhysX 4.1.

```sh
mcs -out:tests.exe -r:UnityEngine.CoreModule.dll Source/JointSolver.cs Tests/JointSolverTests.cs
mono tests.exe Tests/PhysX/rotor.snap
```

For this, copy `UnityEngine.CoreModule.dll` from the game's `Managed` folder into the current folder.
