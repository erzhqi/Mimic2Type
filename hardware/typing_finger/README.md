# Typing distal shell

The replacement shell adds a flared, 7 mm diameter rounded tip to the stock distal shell for the ring and middle fingers. The tip projects 10 mm along its axis from the design reference point. The stock shell mounting features accept the two original 2.5 × 6 mm thermoplastic screws per shell. The added solid clears the stock distal linkage in the CAD assembly frame.

- [Printable STL](typing_shell.stl) in millimetres
- [Editable STEP](typing_shell.step) in millimetres
- [CAD generator](build_shell.py) for modifying the tip projection
- [Tip collision mesh](typing_tip.stl) in millimetres, used with the stock shell collider in MuJoCo
- [Provisional simulator layout](sim-layout.json) for keys `1`–`5`

## MuJoCo checks

Run these from the repository root.

```sh
.venv/bin/python sim/probe_typing_shell.py hardware/typing_finger/sim-layout.json --typing-shell --cycles 3
.venv/bin/python sim/probe_typing_shell.py hardware/typing_finger/sim-layout.json --typing-shell --cycles 3 --timestep 0.0005
.venv/bin/python sim/probe_typing_shell.py hardware/typing_finger/sim-layout.json --typing-shell --transitions
.venv/bin/python sim/probe_typing_shell.py config/sim-provisional.json --transitions
```

The revised layout positions the palm origin at (−36.5, −171, 40) mm with −5° yaw and 0° pitch. It was selected from a local search around the stock mount, then rechecked using the full collision geometry. The modeled minimum clearance to a neighboring keycap is 2.66 mm across the five press paths. Key `1` improves from 0.41 mm to 5.22 mm with the new shell and mount. All five keys have a 12 mm lift pose.

The isolated probe starts from the approach pose. The transition probe records power-up motion from the model's zero pose, then checks five singles and all 25 ordered pairs. It exits nonzero if startup or any trial generates unexpected switch events. The simulator uses the provisional key geometry, the stock link inertia, and rigid shell and tip collision geoms. The added CAD volume is about 406 mm³. Measure the printed mass and compliance for the calibrated simulator.

The typing shells passed three isolated cycles per key at both 1.0 ms and 0.5 ms physics steps. At 1.0 ms, all 30 transition trials passed after homing. Homing itself triggered `Enter`, `.`, and `5`. The stock shell layout passed the isolated probe at 1.0 ms, but its trial motion after homing produced no switch events in the same transition probe. Hardware fit and reliability are pending.

## Rebuild and bench check

In a separate CAD environment, install CadQuery 2.6.1 and Trimesh 5.2.4, then run:

```sh
python hardware/typing_finger/build_shell.py ../AmazingHand/cad/step
```

Print one copy of `typing_shell.stl` for the ring finger first. Match the stock shell material for the fit trial, then check both screw seats, the loaded tip deflection, and full travel by hand. Establish a startup pose clear of the keypad before powering the mounted hand. Measure the actual switch force and confirm down/up events with the real numpad. Once the ring finger passes, print a second copy of the same STL for the middle finger. The STEP is the editable CAD file, and `typing_tip.stl` is the MuJoCo collider.

The modified geometry is based on Pollen Robotics' Amazing Hand `Distal_Shell.step`, available under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The source CAD is from commit [3e824107](https://github.com/pollen-robotics/AmazingHand/tree/3e8241074df3436a3044ced4881e3bb2133aa725/cad/step). The derived geometry adds the fused typing tip.
