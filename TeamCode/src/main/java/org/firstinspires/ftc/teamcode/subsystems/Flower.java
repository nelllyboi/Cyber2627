package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.Constants;

import java.util.Locale;

/** The two flower servos. They start limp and only move after setPositions(). */
public class Flower {

    private final ServoImplEx flower1;
    private final ServoImplEx flower2;
    private String status = "limp";

    public Flower(HardwareMap hardwareMap) {
        flower1 = hardwareMap.get(ServoImplEx.class, Constants.FLOWER1_NAME);
        flower2 = hardwareMap.get(ServoImplEx.class, Constants.FLOWER2_NAME);
        limp();
    }

    /** Power both servos and send them to these positions. name is shown in telemetry. */
    public void setPositions(double pos1, double pos2, String name) {
        flower1.setPwmEnable();
        flower2.setPwmEnable();
        flower1.setPosition(pos1);
        flower2.setPosition(pos2);
        status = String.format(Locale.US, "%s (%.2f / %.2f)", name, pos1, pos2);
    }

    /** Turn both servos off (they go limp). */
    public void limp() {
        flower1.setPwmDisable();
        flower2.setPwmDisable();
        status = "limp";
    }

    public String getStatus() { return status; }
}
