package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Hawk TeleOp")
public class DriveTrain extends LinearOpMode {
    @Override
    public void runOpMode() {
        // These names must match the active robot configuration.
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");    // Port 0
        DcMotor backLeft = hardwareMap.get(DcMotor.class, "backLeft");      // Port 1
        DcMotor backRight = hardwareMap.get(DcMotor.class, "backRight");    // Port 2
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "frontRight");  // Port 3
        DcMotor outTake1 = hardwareMap.get(DcMotor.class, "outTake1");

        // Keep your working motor directions
        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);   // Port 0
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);    // Port 1
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);   // Port 2
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);  // Port 3

        // Outtake coding
        outTake1.setDirection(DcMotorSimple.Direction.FORWARD);
        outTake1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        outTake1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outTake1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        DcMotor[] driveMotors = {frontLeft, backLeft, backRight, frontRight};
        for (DcMotor motor : driveMotors) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        telemetry.addLine("Ready: left stick drives/strafes, right stick turns, right trigger shoots");
        telemetry.update();
        waitForStart();

        try {
            while (opModeIsActive()) {
                double drive  = -gamepad1.left_stick_y;
                double strafe =  gamepad1.left_stick_x;
                double turn   =  gamepad1.right_stick_x;
                telemetry.addData("Raw sticks", "drive %.3f | strafe %.3f | turn %.3f",
                        drive, strafe, turn);

                final double deadzone = 0.10;
                if (Math.abs(drive)  <= deadzone) drive  = 0.0;
                if (Math.abs(strafe) <= deadzone) strafe = 0.0;
                if (Math.abs(turn)   <= deadzone) turn   = 0.0;

                telemetry.addData("After deadzone", "drive %.3f | strafe %.3f | turn %.3f",
                        drive, strafe, turn);
                telemetry.update();
                float shoot = gamepad1.right_trigger;

                // <-- UPDATED: Standard mecanum wheel mixing math
                // Flip the + and - signs on 'strafe' only
                double frontLeftPower  = drive + strafe + turn;
                double backLeftPower   = drive - strafe + turn;
                double frontRightPower = drive - strafe - turn;
                double backRightPower  = drive + strafe - turn;


                // <-- UPDATED: Normalize all 4 powers so none exceed 1.0
                double maxPower = Math.max(1.0, Math.max(
                        Math.max(Math.abs(frontLeftPower), Math.abs(backLeftPower)),
                        Math.max(Math.abs(frontRightPower), Math.abs(backRightPower))
                ));

                frontLeft.setPower(frontLeftPower / maxPower);
                backLeft.setPower(backLeftPower / maxPower);
                frontRight.setPower(frontRightPower / maxPower);
                backRight.setPower(backRightPower / maxPower);

                if (shoot > 0.05) {
                    outTake1.setPower(shoot);
                } else {
                    outTake1.setPower(0);
                }
            }
        } finally {
            for (DcMotor motor : driveMotors) {
                motor.setPower(0);
            }
            outTake1.setPower(0);
        }
    }
}
