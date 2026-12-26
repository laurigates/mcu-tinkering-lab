# Sensor mounts: floor sensors and rangefinders

Printed brackets that hang robocar's floor sensors in front of the wheels and
hold the RCWL-1601 rangefinders: the mounting part of #1010, and what #1033
waits for. **Nothing here has been printed, and the chassis has not been
measured.** Slots cover the unknowns, so a measurement should change a setting,
not a part.

![front corners: two VL53L4CD and a rangefinder](output/showcase/assembled-front-left.png)
![interim: reflective sensor and rangefinder on one foot](output/showcase/assembled-interim.png)
![parts](output/showcase/parts.png)

Printed parts are in colour. Pale blue is a stand-in: the plate, wheels and
floor (all estimates), the sensors, and what each sensor must see past.

## How it goes together

A **foot** stands on top of the chassis plate at its edge. A **slider** clamps
to the front of the foot and carries one sensor. Every slider fits every foot,
at the front or the rear.

| Part | Holds | Adjusts |
|---|---|---|
| `foot` | any slider; 4 holes wide, for the corners | 20 mm fore and aft; takes two chassis holes 10, 20 or 30 mm apart |
| `foot_narrow` | any slider; 2 holes wide, for the middle | the same, holes 10 mm apart |
| `tof_slider_left`, `tof_slider_right` | VL53L4CD breakout (Adafruit 5396), face down, 15 mm outboard | height, and sideways in 10 mm steps |
| `reflective_slider` | TCRT5000-size sensor, face down, with a 1.5 mm side shield | height, 3 to 10 mm above the floor on any plate in range |
| `ranger_slider` | RCWL-1601, facing out | height, 5 mm either way; board up, or board down on a plate top of 45 mm or more |

The foot takes a plate whose top is 28 to 68 mm above the floor. Its leg goes
up, so no part of it hangs below the plate. The rangefinder's slider is 3 mm
thick so that it can share a foot with the reflective one, under the same four
screws.

With the board down, the rangefinder needs a foot of its own on most plates:
over the reflective slider it hits that sensor or its leads unless the plate
top is at least 60 mm (55 with the slider at its highest).

Height of the VL53L4CD above the floor: 30 mm where the slot allows it, which is
a plate top of 41 to 73 mm. On the lowest plate (28 mm) it is at most 17 mm.
Both are far inside the 200 mm of ADR-040.

## Print

At home, PETG (PLA works on the bench), 0.4 mm nozzle, 4 perimeters, 40 %
infill. No supports. `design.py` uses `cadstd`'s `fdm` fits, which are not
measured yet (#1050).

| Set | Print | Volume |
|---|---|---|
| Interim, now (#1033), front and rear | 2 × `foot_narrow`, 2 × `reflective_slider`, 2 × `ranger_slider` | 41 cm³ |
| VL53L4CD pair, later (#1010) | 2 × `foot`, `tof_slider_left`, `tof_slider_right` | 38 cm³ |

The VL53L4CD set goes beside the interim front foot. Once it is fitted the
front reflective slider comes off and the rangefinder stays.

Orientation: feet flat on their base, sliders on their back face.

## Hardware

| Joint | Per foot |
|---|---|
| Foot to chassis | 2 × M3 × 12 from below, 2 nuts, washers under the nuts |
| One 5 mm slider to foot | M3 × 12, nuts in the foot's pockets: 4, or 2 at the outermost corner step |
| Rangefinder alone | 4 × M3 × 10, 4 nuts |
| Rangefinder over the reflective slider | 4 × M3 × 16, 4 nuts |
| VL53L4CD board | 4 × M2 × 6, from below into the plastic |
| Reflective sensor | 1 × M2 × 6, through the block's front, pressing on the sensor |
| RCWL-1601 | 4 × M3 × 8 button head beside the board; the heads clamp its long edges |

The RCWL-1601's own corner holes are not used: their spacing has not been
checked on the fitted boards.

## Fit it

For the front, do the camera test below first.

1. Bolt the foot down loosely, leg flush with the plate's edge or ahead of it.
   If the chassis has no holes that fit, drill two Ø3.4 holes 12 mm behind the
   edge, using the foot as the template. That gives the full 20 mm of reach.
2. Screw the sensor to its slider. Route its lead up the slider and tie it
   through an empty part of the slots.
3. Clamp the slider at height: rest the reflective slider's rim on
   3.5 mm of card or shim, which puts the sensor's face at 5 mm, and tighten.
4. Slide the foot forward as far as the robot's use allows. More reach means
   more room to stop.
5. Turn all four wheels, and the head through its travel, and check nothing
   touches.

The VL53L4CD's STEMMA QT sockets face sideways. For the carrier's J22 and J23
the lead crosses GND and VIN at the breakout's header
([cliff-sensors.md](../../docs/firmware/cliff-sensors.md), ADR-040).

## Does it block the head camera?

Probably, at the front, with the rangefinder's board up. On the plant's
estimated head position (lens 100 mm above the floor, 80 mm behind the plate's
edge) and a 45 mm plate, the bracket's top edge is between 3° below and 4° above
the lens axis. The camera sees about 21° down, so the bracket would hide the
lower middle of the picture, where the floor ahead is. A higher plate is worse.

**Test it before printing the front set:** hold a card the size of the board,
45 mm wide, at the plate's front edge with its top 100 mm above the floor, and
take a `snap`. If it hides floor the planner needs:

- On a plate top of 45 mm or more, mount the rangefinder board down. At 45 mm
  only its 20 mm wide strip then stands up, to 10° or more below the lens axis;
  on a higher plate cut that strip too, as below. In the interim set, give it a
  second `foot_narrow` beside the reflective one, at least 35 mm between
  centres.
- On a lower plate, leave the front rangefinder where it is now.

The other sliders also end about 100 mm above the floor. They stand at the edge
of the picture with the head straight ahead, and in it when the head pans. Once
the height is set, cut the strip off above the upper clamp screws.

![board down](output/showcase/assembled-board-down.png)

## Is it far enough ahead?

From the centre of the front wheel's contact to the sensor, on the plant's
estimates (plate edge 50 mm ahead of the axle):

| | Reach 0 | Reach 20 mm |
|---|---|---|
| VL53L4CD | 65 mm | 85 mm |
| Reflective | 61 mm | 81 mm |

At full duty the plant gives 60 cm/s. Two to three ticks to trip (up to 100 ms)
is 60 mm, and the longest braked stop in the plant is 61 mm: about 120 mm in
all, **more than either mount gives**. So on these estimates a full-duty
drive goes over the edge. Measure stopping distance (#1292, #1188)
before trusting the reflex at full duty.

## Measure

| What | Assumed | If it differs |
|---|---|---|
| Plate top above the floor | 28 to 68 mm | outside: change `PLATE_TOP` and the slider slots |
| Chassis holes near the front and rear edges | two, 10/20/30 mm apart, 12 mm from the edge | farther from the edge: less reach, down to none at 32 mm; else drill |
| Lens height, and lens to the plate's front edge | 100 mm, 80 mm | see "Does it block the head camera?"; try the card first |
| Plate thickness | 3 mm | other bolt length |
| Plate edge to the front of the tyre | 17.5 mm | `AXLE_BEHIND_EDGE` |
| Free plate width between the front tyres | 104 mm; the three front feet take 102 | narrower: leave out the middle foot, or move it to the rear |
| Tyre centre from the robot's centre line | 65 mm; the sensors reach 66 | up to 10 mm closer in: one step inboard (two hits the rangefinder's slider). More, or farther out: change `TOF_OUT` |
| Reflective sensor body | 10.2 × 5.8 × 7 mm (Vishay TCRT5000; the salvaged parts are unmarked) | `REFL_BODY`; trim any side clips |
| RCWL-1601 outline, can diameter and pitch, parts on its back | 40 × 18, Ø16 at 24, 4 mm | `RANGER_*` |
| VL53L4CD breakout | board file's outline and holes | not bought yet; check on arrival |

## Gates

`output/check.json`: no clash in any of the 22 poses (three sets of mounts ×
plate top 28, 45 and 68 mm × reach 0 and 20 mm, and the front set with the
rangefinder board down at 45 and 68 mm), every printed wall at least
2.0 mm, mounting holes on the 10 mm grid. One kind of excuse: each VL53L4CD's
view starts at its own board. The view is the 25° exclusion cone of DS13812
Table 16, and nothing enters it, screws and connectors included.

The gate does not cover the head, the carrier board, cables, or how stiff the
printed parts are.

## Re-running

From the repo root (`just mechanism::setup` once):

```sh
D=packages/robotics/robocar/hardware/sensor-mounts
just mechanism::build $D
just mechanism::check $D
just mechanism::showcase $D
cd tools/mechanism && PYTHONPATH=.:.. uv run pytest ../../$D/test_design.py
```

CI does not run these, as with the pan-tilt.
