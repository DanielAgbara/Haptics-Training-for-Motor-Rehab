# Haptics Training for Motor Rehabilitation

Build the GLUT Visual Studio solution in Release x64 from a CHAI3D 3.3.0 checkout with this repository at the HapticsProject directory. Launch from HapticsProject:

```powershell
& ..\bin\win-x64\application-GLUT.exe --test-experiment 0 0
& ..\bin\win-x64\application-GLUT.exe --experiment 0 0
```

Run one command at a time. The arguments are the recruitment slot (0–11) and the physical leader device (0 or 1). The app creates the first available numbered folder under Test-data (test_1, test_2, …) or data (subject_01, subject_02, …). Pass an existing empty directory as the final argument to choose a specific location.

Seat both styluses before launch. When both cursors are in the blue start marker, use the leader's grey button to start. Completed trials save and advance automatically. Between stages and training blocks, trace the upcoming path freely and press Space to continue. Use Space to acknowledge an aborted trial. In test mode, press S to skip only the current trial. The skip is saved with reason operator_skip.

## CHAI3D PHANToM driver

The SDK source is in the parent checkout. Before building chai3d.lib, verify the following in src/devices/CPhantomDevices.cpp:

- In cPhantomDevice::getPosition, return false immediately when hdPhantomGetPosition returns a nonzero value, before reading its output coordinates. Return true after processing a successful sample.
- In cPhantomDevice::getUserSwitches, check the signed return from hdPhantomGetButtons. Return false for a negative result before converting the button mask to unsigned.

Rebuild the SDK library and relink the app after either correction.
