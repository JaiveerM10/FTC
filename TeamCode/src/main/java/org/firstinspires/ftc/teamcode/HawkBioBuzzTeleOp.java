package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Hawk BIOBUZZ - 2 Driver", group = "Hawk")
public class HawkBioBuzzTeleOp extends LinearOpMode {
    private static final double DRIVE_DEADZONE = 0.10;
    private static final double TRIGGER_DEADZONE = 0.05;
    // Starting value for a separate DC motor driving the ramp rollers.
    private static final double ROLLER_POWER = 0.35;

    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");    // Port 0
        DcMotor backLeft = hardwareMap.get(DcMotor.class, "backLeft");      // Port 1
        DcMotor backRight = hardwareMap.get(DcMotor.class, "backRight");    // Port 2
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "frontRight");  // Port 3
        DcMotor leftShooter = hardwareMap.get(DcMotor.class, "outTake1");
        DcMotor rightShooter = hardwareMap.get(DcMotor.class, "outTake2");
        DcMotor rollers = hardwareMap.get(DcMotor.class, "rollers");

        DcMotor[] driveMotors = {frontLeft, backLeft, backRight, frontRight};
        DcMotor[] shooterMotors = {leftShooter, rightShooter};
        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotor motor : driveMotors) {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // Assumes mirrored shooters. On both sides, the contact surface
        // should carry a piece toward its hood exit.
        leftShooter.setDirection(DcMotorSimple.Direction.FORWARD);
        rightShooter.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor motor : shooterMotors) {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        rollers.setPower(0);
        rollers.setDirection(DcMotorSimple.Direction.FORWARD);
        rollers.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rollers.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("Driver 1: left stick drives/strafes, right stick turns");
        telemetry.addLine("Driver 2: RT runs both shooters; B pauses rollers; A resumes");
        telemetry.update();
        waitForStart();

        boolean rollersEnabled = true;
        try {
            while (opModeIsActive()) {
                double rawDrive = -gamepad1.left_stick_y;
                double rawStrafe = gamepad1.left_stick_x;
                double rawTurn = gamepad1.right_stick_x;
                double drive = applyDriveDeadzone(rawDrive);
                double strafe = applyDriveDeadzone(rawStrafe);
                double turn = applyDriveDeadzone(rawTurn);

                double frontLeftPower = drive + strafe + turn;
                double backLeftPower = drive - strafe + turn;
                double frontRightPower = drive - strafe - turn;
                double backRightPower = drive + strafe - turn;
                double maxPower = Math.max(1.0, Math.max(
                        Math.max(Math.abs(frontLeftPower), Math.abs(backLeftPower)),
                        Math.max(Math.abs(frontRightPower), Math.abs(backRightPower))));

                frontLeft.setPower(frontLeftPower / maxPower);
                backLeft.setPower(backLeftPower / maxPower);
                frontRight.setPower(frontRightPower / maxPower);
                backRight.setPower(backRightPower / maxPower);

                if (gamepad2.b) {
                    rollersEnabled = false;
                } else if (gamepad2.a) {
                    rollersEnabled = true;
                }

                double trigger = gamepad2.right_trigger;
                boolean shooting = trigger > TRIGGER_DEADZONE;
                double shooterPower = shooting ? trigger : 0.0;
                double rollerPower = rollersEnabled && !shooting ? ROLLER_POWER : 0.0;
                rollers.setPower(rollerPower);
                leftShooter.setPower(shooterPower);
                rightShooter.setPower(shooterPower);

                telemetry.addData("Raw sticks", "drive %.3f | strafe %.3f | turn %.3f",
                        rawDrive, rawStrafe, rawTurn);
                telemetry.addData("After deadzone", "drive %.3f | strafe %.3f | turn %.3f",
                        drive, strafe, turn);
                telemetry.addData("Roller power", "%.2f", rollerPower);
                telemetry.addData("Shooter power", "%.2f", shooterPower);
                telemetry.update();
            }
        } finally {
            for (DcMotor motor : driveMotors) {
                motor.setPower(0);
            }
            rollers.setPower(0);
            leftShooter.setPower(0);
            rightShooter.setPower(0);
        }
    } // End of runOpMode()

    private double applyDriveDeadzone(double input) {
        return Math.abs(input) <= DRIVE_DEADZONE ? 0.0 : input;
    }
} // End of HawkBioBuzzTeleOp