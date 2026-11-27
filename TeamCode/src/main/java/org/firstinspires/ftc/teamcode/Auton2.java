package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Auton2", group = "Hawk")
public class Auton2 extends Auton {
    @Override
    protected boolean finishRoute() {
        return driveForwardCm(330) && turnDegrees(-90) && driveForwardCm(60);
    }
}
