package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import org.firstinspires.ftc.teamcode.Constants;

/**
 * Intake motor plus the two transfer motors that push balls up to the shooter.
 *
 * Motor directions match TeleOpTest. The sign of each power constant in
 * Constants (INTAKE_POWER, TRANSFER_POWER, TRANSFER2_POWER) sets which way that
 * motor spins, and feed() uses the same signs at FEED_POWER strength.
 *
 * Creating an Intake does not move anything.
 */
public class Intake {

    private final DcMotorEx intake;
    private final DcMotorEx transfer;
    private final DcMotorEx transfer2;

    private boolean feeding = false;

    public Intake(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotorEx.class, Constants.INTAKE_NAME);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        transfer = hardwareMap.get(DcMotorEx.class, Constants.TRANSFER_NAME);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        transfer2 = hardwareMap.get(DcMotorEx.class, Constants.TRANSFER2_NAME);
        transfer2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /** Collect balls: intake at full power, transfer1 at TRANSFER_SPEED, transfer2 at TRANSFER2_SPEED. */
    public void intake() {
        intake.setPower(Math.signum(Constants.INTAKE_POWER));
        transfer.setPower(Math.signum(Constants.TRANSFER_POWER) * Constants.TRANSFER_SPEED);
        transfer2.setPower(Math.signum(Constants.TRANSFER2_POWER) * Constants.TRANSFER2_SPEED);
        feeding = false;
    }

    /** Push balls into the shooter: intake at FEED_POWER, transfer1/transfer2 at TRANSFER_SPEED/TRANSFER2_SPEED. */
    public void feed() {
        intake.setPower(Math.signum(Constants.INTAKE_POWER) * Constants.FEED_POWER);
        transfer.setPower(Math.signum(Constants.TRANSFER_POWER) * Constants.TRANSFER_SPEED);
        transfer2.setPower(Math.signum(Constants.TRANSFER2_POWER) * Constants.TRANSFER2_SPEED);
        feeding = true;
    }

    /** Manual control: intake motor at full power (INTAKE_POWER direction) or off. */
    public void setIntake(boolean on) {
        intake.setPower(on ? Math.signum(Constants.INTAKE_POWER) : 0);
    }

    /** Manual control: transfer1 at TRANSFER_SPEED and transfer2 at TRANSFER2_SPEED, or off. */
    public void setTransfer(boolean on) {
        transfer.setPower(on ? Math.signum(Constants.TRANSFER_POWER) * Constants.TRANSFER_SPEED : 0);
        transfer2.setPower(on ? Math.signum(Constants.TRANSFER2_POWER) * Constants.TRANSFER2_SPEED : 0);
    }

    /** Manual control with direction: 1 = normal, -1 = reversed, 0 = off. Same power as setIntake. */
    public void setIntakeDirection(int dir) {
        intake.setPower(Math.signum(dir) * Math.signum(Constants.INTAKE_POWER));
    }

    /** Run the intake in its normal direction at the given power (0-1). */
    public void setIntakePower(double power) {
        intake.setPower(Math.signum(Constants.INTAKE_POWER) * power);
    }

    /** Run the intake slowly in its normal direction at INTAKE_IDLE_POWER. */
    public void setIntakeIdle() {
        intake.setPower(Math.signum(Constants.INTAKE_POWER) * Constants.INTAKE_IDLE_POWER);
    }

    /** Manual control with direction: 1 = normal, -1 = reversed, 0 = off. Same speeds as setTransfer. */
    public void setTransferDirection(int dir) {
        double d = Math.signum(dir);
        transfer.setPower(d * Math.signum(Constants.TRANSFER_POWER) * Constants.TRANSFER_SPEED);
        transfer2.setPower(d * Math.signum(Constants.TRANSFER2_POWER) * Constants.TRANSFER2_SPEED);
    }

    /** transfer1 only: 1 = normal, -1 = reversed, 0 = off, at TRANSFER_SPEED. */
    public void setTransfer1Direction(int dir) {
        transfer.setPower(Math.signum(dir) * Math.signum(Constants.TRANSFER_POWER) * Constants.TRANSFER_SPEED);
    }

    /** transfer2 only: 1 = normal, -1 = reversed, 0 = off, at TRANSFER2_SPEED. */
    public void setTransfer2Direction(int dir) {
        transfer2.setPower(Math.signum(dir) * Math.signum(Constants.TRANSFER2_POWER) * Constants.TRANSFER2_SPEED);
    }

    public void stopFeed() {
        intake.setPower(0);
        transfer.setPower(0);
        transfer2.setPower(0);
        feeding = false;
    }

    public boolean isFeeding() {
        return feeding;
    }

    // Motor current draw in amps (each read takes a few ms, so only call when shown).
    public double getIntakeCurrent()    { return intake.getCurrent(CurrentUnit.AMPS); }
    public double getTransfer1Current() { return transfer.getCurrent(CurrentUnit.AMPS); }
    public double getTransfer2Current() { return transfer2.getCurrent(CurrentUnit.AMPS); }
}
