package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Pedro Pathing follower config for our robot: Mecanum drivetrain + goBILDA Pinpoint localizer.
 *
 * Not the same class as org.firstinspires.ftc.teamcode.Constants.
 *
 * Every value here comes from AutoTune (see Tuning.java), not from guesses. Paste each
 * generated config in as a public static field:
 *   public static MecanumConfig drivetrainConfig = ...;   // from Mecanum Tuner
 *   public static PinpointConfig localizerConfig = ...;   // from Pinpoint Tuner
 *   public static ForesightConfig foresightConfig = ...;  // from Foresight Tuner
 *
 * Pinpoint wiring (from the Pedro docs): plug into an I2C port other than port 0,
 * sticker side up, forward pod in X, strafe pod in Y.
 */
public class Constants {
    // Reset 2026-12-02 to retune from the beginning (old values: TeamCode/pedro-backup-2026-12-02).
    // From Mecanum Tuner (AutoTune), 2026-12-02.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeft");
        c.frontRightName.set("frontRight");
        c.backLeftName.set("backLeft");
        c.backRightName.set("backRight");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    // Offsets measured by hand, 2026-12-02 (that day's tuner runs disagreed). Directions from tuner run 1.
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-1.3); // forward pod 1.3 in right of center
        c.yPodOffset.set(0.72638); // strafe pod 0.72638 in in front of center
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
        // Pedro's default only recalibrates the gyro. This also zeroes position and heading. Hold still during INIT.
        c.resetMode.set(PinpointLocalizer.ResetMode.RESET_AND_RECALIBRATE_IMU);
    });

    // From Foresight Tuner (AutoTune), 2026-12-02.
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller primaryTranslationalForward = Controller.proportional(0.3691220417957686);
        Controller secondaryTranslationalForward = Controller.proportional(0.13638073132092798);
        Controller primaryTranslationalLateral = Controller.proportional(0.4940490948055927);
        Controller secondaryTranslationalLateral = Controller.proportional(0.1825379392957227);

        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.012911605331488621));
        c.brake.set(Controller.proportionalFeedforward(0.010974864531765327));

        c.headingFeedback.set(Controller.proportional(5.6615144459679545));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04215043618155831, 0.006408056829129656));

        c.linearBrakeCoefficients.set(Matrix.diag(0.08332216636341239, 0.06863190162975043));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.00162668162361082, 0.0014103570501668207));

        c.maxAchievableForwardVelocity.set(79.52335547284574);
        c.maxAchievableStrafeVelocity.set(62.074958319425605);
        c.naturalForwardDeceleration.set(41.70004244826251);
        c.naturalStrafeDeceleration.set(68.24049531670234);
    });

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig));
    }
}
