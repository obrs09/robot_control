# Yahboom pan-tilt head to RVMARINEPAT linear actuator

This adapter mounts the Yahboom 2DOF light head (6000301355 / B0BRXVFCKX) on the moving rod of the RVMARINEPAT 200 mm stroke actuator (B0D728CS53). The flat rod tip seats against the center of the printed plate and carries the weight of the head. Two V-shaped jaws steady the rod. A metal pin passes through both jaws and the existing hole in the rod to keep the head from pulling off.

![Assembled pan-tilt head on the actuator, alongside an underside view of the two jaws, retaining pin, and clamp screws](assembly_en.png)

## Choose a print file

Measure the **smooth shank of the metal retaining pin** with calipers. If you do not have calipers, first print [the pin gauge](pin_gauge.stl) in millimeters at 100% scale. Check that the pin fits the original rod hole closely. Then try it in the smaller gauge hole first. Choose the smallest hole the pin slides through freely.

| Retaining pin | Gauge hole | Print file |
|---|---|---|
| Approximately 6 mm or 1/4 in | 6.7 mm | [6 mm pin version](pin6.3mf) |
| Approximately 8 mm or 5/16 in | 8.6 mm | [8 mm pin version](pin8.3mf) |

Each 3MF contains one plate with a fixed jaw and one removable jaw. To import the parts individually, use the two STL files in the matching `STL/pin6` or `STL/pin8` folder and select millimeters.

**For a quick fit check, print just the removable jaw.** Hold its V-groove against the rod and align the jaw's plate-side end with the flat tip of the rod. Try passing the pin through the jaw and rod together. The gauge holes print vertically and the jaw holes print horizontally, so their clearances can differ slightly. If the pin falls between sizes, has obvious play, or binds in both gauge holes, measure it and adjust the model before printing the plate.

## Hardware

| Quantity | Hardware | Fit check |
|---|---|---|
| 4 sets | M3 × 12 mm pan-head or socket-head screws, one flat washer each | Insert from the actuator side of the plate into the brass standoffs. A 6 mm plate and a typical washer leave about 5.5 mm of thread engagement. Use shorter screws if they bottom out before the standoffs seat. |
| 2 sets | M4 × 55 mm through-bolts, two flat washers and one M4 locknut per bolt | These go on either side of the center pin. Both V-grooves should grip the rod while a gap remains between the jaws. |
| 1 set | Metal retaining pin sized to the rod hole, matching retaining clip and flat washer | Try the original pin first. With a 20 mm rod, the distance across the outer jaw faces is about 41 mm. Allow room for the washer and check that the clip passes fully through the pin. |

## Print and assemble

1. **Print the two parts.** Import the selected 3MF as a model at **100% scale** and keep the supplied orientation. The plate's flat standoff face and the removable jaw's flat end face sit on the bed. Together they occupy about **85.1 × 112.0 × 24 mm**. A starting setup for fit testing is PETG, a 0.4 mm nozzle, 0.2 mm layers, five walls, five top and bottom layers, and 40% infill. Check the slicer preview for bridging at the top of each horizontal hole and clear any loose strands before inserting the pin.
2. **Prepare the rod.** Remove the load, support the head and disconnect actuator power. If the original U-shaped bracket is on the moving rod, remove its clip, pin and bracket. Keep the pin for the fit check.
3. **Attach the plate to the head.** Seat the flat face against all four brass standoffs. Install the four M3 screws from below. Check that each standoff sits flush and that the plate clears the servo housing and its cable.
4. **Attach the head to the rod.** Seat the rod tip against the center of the plate. Fit the removable jaw and loosely install both M4 bolts. Pass the retaining pin through both jaws and the rod, then fit the washer and retaining clip. Tighten the two M4 bolts evenly until the head is secure. Stop if the plastic crushes, the layers split or the rod deforms. If the pin binds, check the actual hole position before adjusting the model.
5. **Check travel before fitting the lamp.** Support the head and slowly approach full retraction. Confirm there is **at least 3 mm** between the bottom of the jaws and the actuator's black end cap. Move the pan and tilt axes through their intended travel and check for cable tension or movement at the standoffs and jaws. If the entire actuator rod turns with the pan axis, fit an anti-rotation guide to the chassis. Begin lamp testing with the actuator at its lowest position.

## Dimensions and fit

| Feature | Design dimension | Basis |
|---|---|---|
| Four gimbal mounting holes | 71.064 mm center-to-center between adjacent holes, 100.5 mm diagonally, 3.6 mm plate holes | The manufacturer's STEP assembly gives the pattern. The underside photo of the actual unit shows four internally threaded brass standoffs. |
| Mounting plate | 6 mm thick, about 85.1 × 85.1 mm overall, 24 mm high including the fixed jaw | Each rounded lug supports one standoff. |
| Rod diameter | 20 mm nominal, approximately 18–22 mm of geometric adjustment with the two 90° V-grooves | Estimated from the rod photographs and product drawing. Confirm the fit on the actual rod. |
| Rod insertion depth | 18 mm | The rod tip seats against the plate. Check the end-cap clearance at full retraction. |
| Retaining-pin center | Nominally 10 mm from the rod tip. The slots accommodate a center position of about 9–11 mm. | Estimated from photographs. The product information does not give a tolerance for the rod hole position or pin diameter. |
| Removable jaw | 48 × 18.5 × 18 mm, with the M4 bolt centers 35 mm apart | Dimensions of the printed jaw. |

The ruler lay on the table below the rod in the reference photos. That difference in height limits the accuracy of the rod measurements and leaves the pin size to be checked on the hardware. The gimbal illustration uses Yahboom's assembly model. [Yahboom assembled head](https://cdn.shopify.com/s/files/1/0066/9686/1780/files/2DOF_Electric_Platform-Details-Yahboom-3_2048x2048.jpg?v=1672123293) · [Yahboom dimension drawing](https://cdn.shopify.com/s/files/1/0066/9686/1780/files/2DOF_Electric_Platform-Details-Yahboom-7_2048x2048.jpg?v=1672123354) · [Yahboom STEP model](https://github.com/YahboomTechnology/2DOF-PTZ/blob/main/5.3D%20Model%20file/2DOF%20PTZ.STEP) · [Actuator rod and original bracket](https://m.media-amazon.com/images/I/81A7C-5Rn4L._SL1500_.jpg)

## Verification and model editing

Both 3MF files match their respective STL meshes. Each printed part is a single closed solid, and its cross-sections were checked through the full height at 0.2 mm intervals. The adapter still needs a physical fit check and load test. Its allowable load has not been established. The actuator's 1,000 N axial rating applies to the actuator alone.

Open [the Blender model](Yahboom_mount.blend) to edit the meshes. The two collections correspond to the two pin sizes, with the 8 mm version visible by default. To regenerate the files, adjust the dimensions at the top of [the Blender build script](build_mount.py). The same source is available in Blender's Text Editor. All design dimensions are in millimeters.
