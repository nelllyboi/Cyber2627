package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Config
public class Constants {

    // --- Hardware config names (final, not shown in Dashboard) ---
    public static final String FLYWHEEL_NAME   = "shooter";
    public static final String TRANSFER_NAME   = "transfer1";
    public static final String TRANSFER2_NAME  = "transfer2";
    public static final String INTAKE_NAME     = "intake";

    // --- Flywheel wiring (final: set in code only, not in Dashboard) ---
    // The flywheel encoder counts the OPPOSITE way to the motor. Our own PIDF (Shooter) works
    // around it by flipping the encoder sign, but the hub's setVelocity can't: it would push the
    // motor to full power. Before using Final TeleOp Velocity:
    //   1. Swap the red/black power wires of the "shooter" motor (motor side or hub side).
    //   2. Set FLYWHEEL_WIRES_SWAPPED = true and redeploy.
    // Every flywheel OpMode reads the two values below, so they all keep spinning the right way.
    // Wrong setting = flywheel spins BACKWARD. Test on blocks with no balls after changing it.
    public static final boolean FLYWHEEL_WIRES_SWAPPED = true; // 2026-11-30: shooter motor power wires swapped
    public static final DcMotorSimple.Direction FLYWHEEL_DIRECTION =
            FLYWHEEL_WIRES_SWAPPED ? DcMotorSimple.Direction.FORWARD : DcMotorSimple.Direction.REVERSE;
    /** Multiply getVelocity() by this so + = flywheel spinning the shooting way. */
    public static final double FLYWHEEL_ENCODER_SIGN = FLYWHEEL_WIRES_SWAPPED ? 1.0 : -1.0;
    public static final String BALL_BLOCK_NAME = "ballBlock";
    // Flower intake bar servos (names from the Driver Station config)
    public static final String FLOWER1_NAME = "flower1";
    public static final String FLOWER2_NAME = "flower2";

    // TODO check: drive motor and Pinpoint names are placeholders. They must match
    // the Driver Station config exactly (case-sensitive).
    public static final String FRONT_LEFT_NAME  = "frontLeft";
    public static final String FRONT_RIGHT_NAME = "frontRight";
    public static final String BACK_LEFT_NAME   = "backLeft";
    public static final String BACK_RIGHT_NAME  = "backRight";
    public static final String PINPOINT_NAME    = "pinpoint";

    // --- Drivetrain directions ---
    // TODO check on blocks: pushing forward should spin every wheel forward.
    // Flip the one that's wrong. Usually one whole side is reversed.
    // Same directions as the Pedro Mecanum Tuner result (pedro/Constants.drivetrainConfig).
    public static boolean FRONT_LEFT_REVERSED  = true;
    public static boolean BACK_LEFT_REVERSED   = true;
    public static boolean FRONT_RIGHT_REVERSED = false;
    public static boolean BACK_RIGHT_REVERSED  = false;

    // Stick direction fixes for TeleOp. Off now that the back motor wires are fixed;
    // flip one only if that stick drives the wrong way.
    public static boolean INVERT_FORWARD = false;
    public static boolean INVERT_STRAFE  = false;
    public static boolean INVERT_TURN    = false;

    // --- Driver 1 controls ---
    public static double DEADZONE          = 0.1;  // stick values smaller than this count as 0
    public static double TURN_CAP          = 0.8;  // max turn power (after squaring)
    // Final TeleOp stick feel (all live in Dashboard):
    //   power = MIN_POWER + (1 - MIN_POWER) * (stick past deadzone) ^ CURVE
    // MIN_POWER makes the robot start moving as soon as the stick leaves the deadzone
    // (before, squaring gave only 0.25 power at half stick, too little to move).
    // CURVE 1 = linear, 2 = old squared feel; in between = fine control but quick response.
    public static double MAX_DRIVE_POWER   = 1.0;  // top drive/strafe power at full left stick (0-1)
    public static double TURN_SENSITIVITY  = 0.5;  // turn power at full right stick (0-1). Was 0.4 (2026-11-29: a bit faster)
    public static double DRIVE_CURVE       = 1.5;  // stick response curve for drive, strafe and turn
    public static double DRIVE_MIN_POWER   = 0.08; // power just outside the deadzone. Raise if it still won't creep, lower if it jumps
    // Smoothing: how fast drive/strafe/turn power may RISE, in power per second.
    // 3.0 = 0 to full in about 0.33 s. Lower = smoother, less twitchy; 0 = off (instant).
    // Slowing down and stopping are never delayed.
    public static double DRIVE_RAMP_PER_SEC = 3.0;
    // Same drive speed at any battery level: drive powers are scaled by
    // DRIVE_NOMINAL_VOLTAGE / battery voltage (like the flywheel). Full stick can't go past
    // 1.0, so keep MAX_DRIVE_POWER below 1 or a low battery tops out slightly slower.
    public static boolean DRIVE_VOLTAGE_COMP    = true;
    public static double  DRIVE_NOMINAL_VOLTAGE = 12.0;
    public static double SLOW_MODE         = 0.4;  // drive/strafe/turn scale while RB, LT (intake) or LB (transfer) is held on gamepad1
    public static double TRIGGER_THRESHOLD = 0.5;  // trigger counts as pressed above this

    // --- Ball block servo ---
    // Used by FinalTeleOp, BallBlockTest (A/B buttons) and BiobuzzAuto.
    public static double BALL_BLOCK_OPEN   = 0.57;   // balls can pass into the flywheel (2026-11-30, was 0.47)
    public static double BALL_BLOCK_CLOSED = 0.95;   // balls are held back (2026-11-30, was 0.85)

    // --- Flower servos (Final TeleOp, gamepad1 A and B) ---
    // The servos face opposite ways, so for each button flower1 + flower2 should add to 1.
    // Both servos stay limp until A or B is pressed.
    public static double FLOWER1_A_POS = 0.06; // gamepad1 A
    public static double FLOWER2_A_POS = 0.94;
    public static double FLOWER1_B_POS = 0.83; // gamepad1 B
    public static double FLOWER2_B_POS = 0.17;

    // --- Flywheel ---
    public static double RPM_STEP  = 50;    // RPM change per dpad press (2026-12-06, was 100)
    public static double START_RPM = 1000;  // initial target RPM

    // --- Motor powers ---
    public static double INTAKE_POWER    = -1.0;
    public static double TRANSFER_POWER  = 1.0;
    public static double TRANSFER2_POWER = 1.0;  // flip sign if it spins the wrong way

    // The sign of INTAKE_POWER / TRANSFER_POWER / TRANSFER2_POWER sets which way
    // each motor spins. Feeding uses the same signs at FEED_POWER strength.
    public static double FEED_POWER = 0.8;       // intake power while feeding a shot
    public static double TRANSFER_SPEED  = 0.8;  // transfer1 power (0-1) when intaking AND feeding (2026-11-30, was 1.0)
    public static double TRANSFER2_SPEED = 0.8;  // transfer2 power (0-1) when intaking AND feeding (2026-11-29, was 0.6)
    public static double TELEOP_INTAKE_POWER = 0.8; // intake power (0-1) in Final TeleOp while the intake button is held (2026-12-06, was 1.0)
    public static double INTAKE_IDLE_POWER = 0.15; // intake power (0-1) in Final TeleOp when LT (either driver) / driver 2 Y aren't held; 0 = off

    // --- Shooter (velocity control) ---
    public static double NOMINAL_VOLTAGE = 12.0; // battery voltage the flywheel gains were tuned at
    public static double RPM_TOLERANCE   = 75;   // TODO measure: |target - actual| counted as "at speed"
    public static double READY_HOLD_SEC  = 0.12; // must stay at speed this long before feeding

    // Bang-bang + PIDF hybrid with two thresholds (so it doesn't flicker):
    //   RPM drops more than ENTER below target -> full power (1.0)
    //   RPM climbs to within EXIT of target     -> back to PIDF
    //   in between                              -> keep doing whatever it was doing
    // Bang-bang only pushes forward, never brakes. Keep ENTER > EXIT.
    public static boolean USE_BANG_BANG     = true;

    // Open loop = no PIDF, no bang-bang, no voltage scaling: the flywheel just gets
    // OPEN_LOOP_POWER, like Raw Power TeleOp. For comparing against PIDF in the same OpMode.
    // Target RPM is still logged, but "ready" means nothing in this mode.
    public static boolean SHOOTER_OPEN_LOOP = false;
    public static double  OPEN_LOOP_POWER   = 1.0;
    public static double BANG_BANG_ENTER_RPM = 40; // 2026-11-28: full power once 60 below target. 40 chattered ~10x/s with no balls (shooter_023); shots dip 180+ so they still trigger it
    public static double BANG_BANG_EXIT_RPM  = 0;  // 2026-11-28: stay at full power until back up to target (was 60)

    // Shot meter (telemetry only): measures each shot's dip, recovery time and overshoot.
    public static double SHOT_METER_DIP_RPM   = 60;  // a drop bigger than this counts as a shot (was 100; brass wheels cut single-shot dips to ~100)
    public static double SHOT_METER_BACK_RPM  = 20;  // "recovered" = back within this of target
    public static double SHOT_METER_WATCH_SEC = 0.5; // watch this long after recovering for overshoot

    // Kalman filter on the flywheel RPM reading (smooths the ~35 RPM encoder steps).
    // When on, PIDF, bang-bang, "ready" and the shot meter all use the filtered RPM.
    // More smoothing = more lag (bang-bang notices a dip later), so test bursts with it on.
    // CSV log of target/current RPM, power, mode and battery, one row per loop.
    // Saved on the Control Hub in /sdcard/FIRST/data/shooter_<date-time>.csv (about 1 MB per 2 min).
    public static boolean LOG_SHOOTER_CSV = true; // TODO set false once shooter tuning is done
    // Optional tag added to the next CSV file name, e.g. "2300burst" -> shooter_007_2300burst.csv.
    // Set it in Dashboard before pressing INIT/START. Letters, digits, - and _ only.
    public static String LOG_LABEL = "";

    public static boolean USE_KALMAN = false; // off = exactly the tuned behavior
    public static double KALMAN_Q = 100;      // bigger = follows changes faster, less smoothing
    public static double KALMAN_R = 100;      // bigger = more smoothing, more lag
    // NOTE: with fixed Q/R the filter above is just a moving average (Q = R = 100 -> gain 0.62,
    // ~0.6 loop of lag, barely smooths). RPM_SOURCE 1 or 2 below are the real fixes.

    // Where the flywheel RPM used for control comes from (PIDF, "ready", shot meter):
    //   0 = hub getVelocity() (+ old USE_KALMAN if on). What we competed with on 2026-12-06.
    //   1 = encoder position change over POS_WINDOW_SEC (Option A). Smoother, ~POS_WINDOW_SEC/2 delay.
    //   2 = model-based Kalman filter (Option B). Needs FLYWHEEL_MODEL_KA > 0 (Flywheel Step Test);
    //       falls back to 0 until it is set.
    // In 1 and 2, bang-bang and dipDetected() still use the fast hub reading so shot dips are
    // caught right away. Raw RPM in telemetry/CSV is always the hub reading.
    public static int    RPM_SOURCE = 0;
    public static double POS_WINDOW_SEC = 0.10;
    // Model filter settings (RPM_SOURCE = 2). All in "power at NOMINAL_VOLTAGE" units like kS/kV.
    public static double FLYWHEEL_MODEL_KA = 0;   // TODO run Flywheel Step Test: kA = kV * tau (power per RPM/s)
    public static double MODEL_KF_R = 375;        // TODO reading noise variance (RPM^2): Step Test prints it (raw RPM variance at steady speed)
    public static double MODEL_KF_Q = 16;         // model error per loop (RPM^2). Smaller = smoother, trusts model more
    public static double MODEL_KF_SHOT_Q_MULT = 20;   // Q x this while feeding or when the reading jumps (ball hit)
    public static double MODEL_KF_JUMP_RPM = 150;     // |reading - prediction| above this = model missed (shot)

    // --- Auto shooting ---
    public static double START_SHOT_RPM   = 1550; // same as TeleOp shot RPM (2026-12-06, was 1500; undershooting); TODO check it scores from the auto start pose
    public static double SHOT_DIP_RPM     = 60;   // RPM drop that means a ball went through (was 200; heavier flywheel dips only ~85-190). TODO check in auto
    public static int    PRELOAD_COUNT    = 4;    // balls shot in auto (G407: never more than 4)
    public static double SPIN_UP_TIMEOUT  = 8.0;  // s, give up shooting and go park if never at speed. Sweep 2026-11-28 (heavy flywheel, 12.8 V): 0 -> 2200 within tolerance at 5.4 s, steady 'ready' at ~6.2 s. 8 s leaves margin for a weaker battery
    public static double FEED_TIMEOUT     = 1.0;  // s, per ball: stop feeding if no dip is seen
    public static double RECOVER_TIMEOUT  = 1.5;  // s, feed the next ball even if not fully back to speed (was 0.8; heavier flywheel recovers slower)
    public static double SHOOT_TIME_CAP   = 18.0; // s, total shooting time incl. spin-up before we leave to park (was 5.0). Worst case 8 + 4 x (1.0 + 1.5) = 18. TODO check park still fits before AUTO_STOP_TIME
    public static double AUTO_STOP_TIME   = 29.5; // s, everything stops by here (AUTO is 30 s)

    // --- TeleOp shooting ---
    public static double TELEOP_MAX_RPM  = 3000;  // dpad cap; top speed 3375 at 13.6 V after 2026-11-28 hardware change (was 2600)
    public static double TELEOP_SHOT_RPM = 1550;  // shot RPM at START and on Dpad Left (2026-12-06, was 1500; undershooting)
    // Flywheel speed while RT / Y are off (after START only). Cuts spin-up time; costs some motor heat.
    // 0 = flywheel stops when not shooting (old behavior).
    public static double FLYWHEEL_IDLE_RPM = 1000;

    // --- Loop speed ---
    // Telemetry is only sent this often (not every loop). Sending ~60 lines every loop was
    // a big part of the ~45 ms loop. Controls and the flywheel still update every loop.
    public static int    TELEMETRY_INTERVAL_MS = 50;
    // Skip a flywheel setPower() when the power changed less than this (each write is a hub
    // command, a few ms). 0 is always written right away so stopping is never skipped.
    public static double POWER_WRITE_THRESHOLD = 0.005;
    // Show every motor's current (amps) in FinalTeleOp. Each read slows the loop a few ms,
    // so turn this off for matches.
    public static boolean SHOW_MOTOR_CURRENT = true;
}