# Haptics Training for Motor Rehabilitation

Build the GLUT Visual Studio solution in Release x64 from a CHAI3D 3.3.0 checkout with this repository at the HapticsProject directory. Launch from HapticsProject:

```powershell
& ..\bin\win-x64\application-GLUT.exe --test-experiment 0 0
& ..\bin\win-x64\application-GLUT.exe --experiment 0 0
```

Run one command at a time. The arguments are the recruitment slot (0–11) and the physical leader device (0 or 1). The defaults are Test-data/test_1 and data/subject_01. Pass an existing empty directory as the final argument for subsequent sessions.

Seat both styluses before launch. When both cursors are in the blue start marker, use the leader's grey button to start. Completed trials save and advance automatically. Use Space after a rest or to acknowledge an aborted trial.

## CHAI3D PHANToM driver

The SDK source is in the parent checkout. Before building chai3d.lib, verify the following in src/devices/CPhantomDevices.cpp:

- In cPhantomDevice::getPosition, return false immediately when hdPhantomGetPosition returns a nonzero value, before reading its output coordinates. Return true after processing a successful sample.
- In cPhantomDevice::getUserSwitches, check the signed return from hdPhantomGetButtons. Return false for a negative result before converting the button mask to unsigned.

Rebuild the SDK library and relink the app after either correction.
