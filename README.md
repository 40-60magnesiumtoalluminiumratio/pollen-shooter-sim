# Pollen deflector-shooter simulator (FTC BIOBUZZ 2026–27)

A browser simulation of #32893 turret shooter.

It models two opposing 72 mm 30A wheels, the deflector, the transfer (storage → gate → star wheel → wheels) and the raised hive cell.

It shoots either **pollen** (71 mm, yellow) or **nectar** (91 mm, red); pick one with the Pollen / Nectar switch. Nectar weighs 41 g; its grip is set as a % of pollen grip (100% by default) and is an estimate until calibrated.

The **Basic / Advanced** switch above the parameters shows only the settings you design or choose (rpm, deflector, robot position, feed) or every setting, including measured ones like mass, air resistance, grip and motor constants. On wide screens the model notes sit on the left and the reviews on the right, both always in view.

**Reviews** are stored in a public jsonbin.io bin (`6b1598cc9ae09061bb9bc646`) as `{"reviews": [{name, team, text, ts}]}`. Anyone can post without an account; edit the bin on jsonbin.io to remove a review.

Shooter positions (the deflector pivot, the height above the tiles) are measured from the **hole centre**: the midpoint between the two wheel axles. Each ball leaves the wheels at its own exit point above that: 12 mm up for pollen, 41 mm up for nectar.

**Live:** https://40-60magnesiumtoalluminiumratio.github.io/pollen-shooter-sim/

Or open `index.html` in any browser. It's a single file with no install or server.

## What it does

- **Shooter cross-section:** the feed and launch, animated. **Upload CAD image** puts your own shooter drawing behind it (kept in your browser, never uploaded anywhere); **Align to CAD** lets you move and zoom the image and drag the parts onto it: deflector pivot, end and angle, wheel diameter, star wheel, storage (with the transfer and gate), turret ring and frame. Dragging the deflector or wheels changes the physics; the rest is only for the animation.
- **Field side view:** the full flight to the hive, with predicted path, traces and results (scored, bounced out, rim, short, long).
- **Roller speed graph:** how far the wheel rpm drops between back-to-back shots, and how long the HD Hex motors take to recover.
- **Tuning map:** sweeps wheel rpm against distance, deflector angle or exit height. It produces a distance → rpm Java table for the TeleOp.
- **Grip calibration:** separate pollen and nectar calibrations; enter a measured straight-up shot height for each and it sets that ball's grip.

## Physics model

| Part | Model |
|---|---|
| Launch | exit speed = grip efficiency × wheel surface speed; a speed difference between the wheels adds spin |
| Ball | pollen 71 mm, 25 g and nectar 91 mm, 41 g; quadratic drag with a drag coefficient for each (0.47); no Magnus lift |
| Contacts | restitution + Coulomb friction impulses, so glancing hits spin the ball |
| Wheels | one REV HD Hex per wheel (6000 rpm free, 0.105 N·m stall) under feedforward + P velocity control; each ball removes (ball KE ÷ grip) from the wheels |
| Feed | like our TeleOp: wait for both wheels within tolerance → open gate → intake after the gate delay |

Not modelled: ball-to-ball collisions, and the variation across the cell's width (the side view is a slice through the middle).

## Geometry sources

**Hive:** read from the official BIOBUZZ field STEP.
- Pivot 1.1165 m above the tiles at the hive centre; beam tilted 30°.
- Each cell is a pentagon-section tube, 52 cm wide and 37.5 cm tall, running 0.24–0.54 m out along the beam. It's closed at the inner end and open at the outer end.
- The raised cell's mouth faces outward and 30° up, centred 1.51 m high and 0.40 m from the hive centre.
- The hive base keeps robots at least 0.495 m from the hive centre.

**Shooter:** read from our shooter STEP (`shooter ramp alt motor alt`).
- Wheel centres are 141 mm apart, giving a 69 mm gap at rest: about 1 mm of squeeze per side on a 71 mm ball. The 30A wheels grow about 5 mm in diameter at 4500 rpm (scaled with rpm² in the sim), closing the gap to about 64 mm, or 3.5 mm of squeeze per side.
- The deflector is a 104 mm plate. The robot runs it at 76°, not the CAD's 67.5°. At 76° the CAD hinge position (62 mm behind, 67 mm above the exit) misses the ball, so the sim uses 55 mm behind, which matches the robot. The ball leaves the wheels 22 cm above the tiles (measured).
- The ball rises up the turret axis.

**Still guesses (measure these on the robot):**
- grip efficiency (0.32, back-calculated from the robot scoring at 4900 rpm from its 95 cm orbit)
- deflector and hive bounciness


Distances in the sim are measured from the shooter exit (the turret axis) to the TeleOp's aim point, by default Y55, which is 43.2 cm from the hive centre, so they match `SHOOT_DISTANCE_FRONT_CM`.

## Measuring the motors and wheel inertia

`ftc/ShooterIdent.java` is an OpMode ("Shooter Ident (sim params)", Debug group) that measures, for each shooter wheel:
- inertia (wheel + adapter + hub + motor rotor)
- motor free speed and stall torque at 12 V
- friction torque

Copy it into `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`, then:
1. Take every ball out of the shooter, keep the gate closed and hands clear.
2. Start the OpMode and press A to test each wheel (B skips one). Each wheel takes about a minute.
3. Type the results from the Driver Station into the sim's **Motors and feed** section.

After both wheels, the OpMode offers a **burst test**:
1. Load balls (4 by default; dpad left/right to change) and set the speed (4500 rpm by default; dpad up/down).
2. Press X. It holds both wheels at speed with velocity control, opens the `gate` servo, starts the `intake` after 0.3 s (your TeleOp's sequence) and fires them all.
3. It reports energy per ball, the **burst load factor** to type into the sim, the rpm dip per ball, lowest rpm, time between shots, recovery time, peak current and battery sag.

The burst test works out energy per ball as the motors' energy above their steady draw minus the change in wheel kinetic energy, using the inertia and motor constants measured just before. Tested on a simulated burst, it recovers the load within about 3%.

Every sample is also saved to `/sdcard/FIRST/shooter_ident.csv` on the Control Hub.

How it works:
- **Motor constants:** it runs the wheel at six steady powers and fits the motor's back-EMF constant and winding resistance from speed, current and battery voltage.
- **Inertia:** it compares full-power spin-up with coast-down at the same speeds, so friction cancels out. Two other methods (coast-down ÷ friction, and the spin-up time constant) are shown as a cross-check.
- **Tested** against a simulated motor with noisy, 28-tick-encoder data: inertia within about 2% and motor constants within 0.5%.

## Measured on the robot (ShooterIdent, Dec 2026)

| | shootermotor1 | shootermotor2 |
|---|---|---|
| Inertia per side | 546 g·cm² | 605 g·cm² |
| Free speed @12 V | 5932 rpm | 5896 rpm |
| Stall torque @12 V | 0.194 N·m | 0.184 N·m |
| Friction torque (4500 rpm) | **0.031 N·m** | 0.018 N·m |
| No-load speed, full power | 5117 rpm @ 12.3 V | 5464 rpm @ 12.4 V |

Burst at 4500 rpm (4 balls): 1.88 J per ball (load factor 0.26), lowest speed 3814 rpm, 284 ms recovery, battery down to 10.7 V. The sim reproduces this burst (3742 rpm lowest, 371 ms recovery at 10.7 V) and motor 1's no-load speed (5132 rpm predicted against 5117 measured).

## Calibrating

1. Swing the deflector out of the way and shoot straight up at a known rpm, logged from the encoders.
2. Film in slow motion against a tape measure and read how high the ball's centre rises above the wheel exit. Average 5–10 shots.
3. Enter the rpm and rise in the **Pollen** row of "Calibrate grip efficiency".
4. Repeat with nectar and enter it in the **Nectar** row. Do this after pollen, since nectar grip is stored as a % of pollen grip.
5. Put the deflector back. Compare where real shots land with the sim, and adjust the deflector's bounciness until they match.

STEP files are git-ignored (they're 40–55 MB). Keep them in the team drive.
