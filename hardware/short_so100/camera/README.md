# Fixed camera for the typing demo

Use an existing webcam first if it can keep a 30 mm marker sharp at 41 cm.
For a new purchase, the [EMEET SmartCam C960 1080p](https://emeet.com/en-ca/products/webcam-c960)
has fixed focus from 30 cm, a 90° diagonal view, 1080p at 30 fps and a ¼-inch
tripod socket. The Canadian product page listed CAD 55 when checked.
The existing capture tools request 1280 × 720. Keep camera resolution,
framing and lighting constant throughout calibration and recording.

[STEP](camera_shelf.step) · [STL in mm](camera_shelf.stl) · [Generator](build.py)

## Fit and position

This is an untested shelf for an independently supported vertical 20 × 20 mm
T-slot extrusion. Supply the post and a rigid desk clamp or foot separately.
Use a slot compatible with M5 nuts. Fit two M5 screws through the 5.5 mm holes
24 mm apart on the 8 mm back plate. Choose length to suit the slot. Attach
the camera with a ¼-inch tripod screw and washer through the 7 × 27 mm slot.
The shelf is 8 mm thick normal to the camera base. Check socket depth, clip
footprint, access, cable clearance and hinge stability before tightening.
The shell is a single watertight mesh oriented on its side for printing.
Its 160 × 100 × 48 mm print envelope includes a bridge between side ribs.

- Centre the post behind the keypad, opposite the arm. With key 5 as XY
  origin, +Y pointing toward 8, set the near post face at Y = 410 mm.
  Use a post reaching at least 400 mm above the desk.
- Start with the lower M5 hole 254 mm above the desk. The tripod slot centre
  is then 330 mm beyond key 5 and 320 mm above the desk.
- Adjust post height, slot and camera hinge for the **lens** to be 290 mm
  beyond key 5 and 290 mm above its top (320 mm above the modeled desk).
  Aim down 45° at 5. The camera will see the digits upside down. Keep the
  same orientation for calibration and inference.
- Place four 30 mm ArUco markers on the desk at X = ±150 mm and Y = −35
  and +65 mm. Keep white borders clear. Register the actual marker positions
  using the [capture guide](../../../capture/README.md#6-calibrate-the-camera-and-keypad).
  Check detection with the moving hand before collecting demonstrations.

## Visibility check

From the repository root run `.venv/bin/python sim/check_camera_view.py`.
At the intended lens position, all four markers had unobstructed centre
and corner rays in 1,517 samples taken 20 ms apart through startup and
`0123456789`. Individual key centres were clear in 80–96% of samples.
The test checks simulated occlusion only. It excludes lens distortion,
motion blur, image quality and actual marker detection.

A 90° diagonal rectilinear view at 720p gives about 34 pixels per 19.05 mm
horizontal key pitch at the centre. Use the webcam for keypad registration
and recording. Keep USB events for switch labels and calibrate key height
separately. A single webcam has no demonstrated submillimetre depth accuracy
in this rig.

Rebuild with CadQuery 2.6.1 and Trimesh 5.2.5 using
`python hardware/short_so100/camera/build.py`.
