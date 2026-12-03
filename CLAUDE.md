# Cyber2627 FTC Robot Code

## Project overview
- FIRST Tech Challenge (FTC) robot code, 2026-27 season: BIOBUZZ.
- Built on the official FTC SDK in Android Studio. Deploys to a REV Control Hub.
- Language: Java.
- All team code lives in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`.

## Hard rules
- Only edit files inside `TeamCode` unless explicitly asked.
- Never change `build.gradle`, `build.common.gradle`, `gradle-wrapper.properties`,
  AGP/Gradle versions, or anything in `FtcRobotController`.
- Never run `git push --force` or rewrite history. Never push without being asked.
- Before committing, show `git status` and `git diff` and only commit intended files.
- Don't delete or rewrite teammates' OpModes; create new files instead.
- If something is unclear about hardware or game rules, ask instead of guessing.

## Code structure
- OpModes:
  - TeleOps: `@TeleOp(name = "...", group = "...")`
  - Autos: `@Autonomous(name = "...", group = "...", preselectTeleOp = "...")`
  - Test/debug OpModes go in group "Test".
- Mechanisms go in their own subsystem classes (e.g. `subsystems/Drivetrain.java`,
  `subsystems/Intake.java`, `subsystems/Shooter.java`, `subsystems/Vision.java`).
- OpModes should be thin: read gamepads, call subsystem methods, send telemetry.
- Hardware map names and tunable values (powers, RPMs, PIDF gains, offsets)
  go in named constants at the top of the class or in a `Constants.java`. No magic numbers.
- Prefer `DcMotorEx` for motors so velocity and current are available.
- Avoid `sleep()` in TeleOp loops; use `ElapsedTime` timers or state machines.
- Use `LinearOpMode` unless there's a reason not to.

## Hardware (TODO: fill in as configured on the Driver Station)
| Name in config | Device | Port | Notes |
|---|---|---|---|
| testMotor | TODO motor type | TODO | single motor test |
| TODO | drivetrain motors | | drivetrain type: TODO (mecanum?) |
| TODO | intake | | |
| TODO | shooter flywheel | | wheel diameter: TODO, single/double: TODO |
| TODO | feeder/gate | | |
| limelight | Limelight 3A | USB | AprilTag pipeline |
| TODO | ball counting sensors | | |

Hardware map names are case-sensitive and must match the Driver Station config exactly.

## Game summary (BIOBUZZ)
- Match: 30 s AUTO, 8 s transition (robot must not move), 2:00 TELEOP.
- Scoring element we care about: POLLEN (2.8 in yellow balls). 4 preloaded per robot.
- Main goal: LAUNCH pollen into our alliance's upward-facing HIVE CELL until the HIVE TIPs.
  Each TIP = 20 points (AUTO or TELEOP). Ranking points at 4 and 7 tips.
- When a hive tips, the balls spill onto the floor and can be collected again.
- Team strategy: pollen-only cycling into the hive. We are NOT scoring in FLOWERS.
  (Pollen can still be pulled out of the bottom of a FLOWER as a source.)
- End of match: park in our LOADING ZONE.

## Game rules the code must respect
- G407: robot may not control more than 4 scoring elements at once.
  Intake must stop or reverse automatically once 4 balls are held.
- G409: don't catch balls falling from a tipping hive; don't camp under the hive.
- G417: only launching into the upward cell may tip the hive. Never drive into the hive.
- G402: in AUTO stay on our side (red: columns A-C, blue: columns D-F).
- G403: no powered movement during the AUTO-to-TELEOP transition,
  so INIT code must not move motors or servos.

## Vision (Limelight 3A)
- AprilTag family 36h11, tag size 82.55 mm (3.25 in).
- Tags are on the bottom face of each HIVE CELL:
  - Red: 30-33 (rear cell), 34-37 (audience cell)
  - Blue: 38-41 (audience cell), 42-45 (rear cell)
- At match start the upward cell is red audience side and blue rear side.
  The upward cell switches after every tip; track which one is up.
- Aim point is the cell opening, not the tag. Apply a measured offset from tag to opening.
- Average distance over several frames before using it.

## Shooter
- Use velocity control (`setVelocity` with tuned PIDF), with feedforward scaled
  by battery voltage.
- Do not feed a ball until flywheel velocity is within tolerance of the target.
- Distance-to-RPM: use an interpolation table built from real test data
  (TODO: add table here once measured).

## Testing and safety
- New mechanism code runs at low power first, robot on blocks or a stand.
- Every OpMode should show useful telemetry (states, powers, velocities, sensor values).
- Code must build (Build > Make Project) before deploying or committing.