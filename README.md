# Pollen shooter simulator (FTC BIOBUZZ 2026–27)

A browser simulation of our turret shooter firing pollen into the BIOBUZZ hive.

It models two opposing 72 mm 30A wheels, the deflector, the transfer (storage → gate → star wheel → wheels) and the raised hive cell.

Open `index.html` in any browser. It's a single file with no install or server.

## What it does

- **Shooter cross-section:** the feed and launch, animated on top of our CAD sketch. Drag the purple deflector to move or re-angle it.
- **Field side view:** the full flight to the hive, with predicted path, traces and results (scored, bounced out, rim, short, long).
- **Roller speed graph:** how far the wheel rpm drops between back-to-back shots, and how long the HD Hex motors take to recover.
- **Tuning map:** sweeps wheel rpm against distance, deflector angle or exit height. It produces a distance → rpm Java table for the TeleOp.
- **Grip calibration:** enter a measured straight-up shot height and it sets grip efficiency.

## Physics model

| Part | Model |
|---|---|
| Launch | exit speed = grip efficiency × wheel surface speed; a speed difference between the wheels adds spin |
| Ball | 71 mm, 25 g hollow shell; quadratic drag (Cd 0.47) and Magnus lift |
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
- Wheel centres are 141 mm apart, giving a 69 mm gap: about 1 mm of squeeze per side on a 71 mm ball.
- The deflector is a 104 mm plate hinged 62 mm behind and 67 mm above the exit point, set at 67.5°.
- The ball rises up the turret axis.

**Still guesses (measure these on the robot):**
- grip efficiency (0.45)
- exit height above the tiles (25 cm)
- deflector and hive bounciness

## Calibrating

1. Swing the deflector out of the way and shoot straight up at a known rpm, logged from the encoders.
2. Film in slow motion against a tape measure and read how high the ball's centre rises above the wheel exit. Average 5–10 shots.
3. Enter the rpm and rise in "Calibrate grip efficiency".
4. Put the deflector back. Compare where real shots land with the sim, and adjust the deflector's bounciness until they match.

## Repo layout

```
index.html            built standalone page (open this)
src/app.html          page, UI and rendering
src/sim.js            physics core (also runs in Node)
src/cad.jpg           our shooter cross-section sketch (overlay)
build.py              inlines src/ into index.html
test/sweep.js         node test/sweep.js: scoring sweep from the command line
tools/step_parts.py   lists parts + bounding boxes from any STEP assembly (no CAD kernel needed)
```

After editing anything in `src/`, run `python3 build.py`.

STEP files are git-ignored (they're 40–55 MB). Keep them in the team drive.
