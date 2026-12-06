package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;

@TeleOp(name = "Hawk BIOBUZZ V2 - 2 Driver", group = "Hawk")
public class HawkBioBuzzTeleOp extends LinearOpMode {
    private static final double DRIVE_DEADZONE = 0.10;
    private static final double DPAD_POWER = 1.0;
    private static final double TRIGGER_DEADZONE = 0.05;
    private static final double SHOOTER_REVERSE_POWER = -0.35;
    private static final double ROLLER_POWER = 1.0;
    private static final double TRANSFER_POWER = 1.0;

    @Override
    public void runOpMode() {
        // The active robot configuration maps these names to the motor ports.
        DcMotor backRight = hardwareMap.get(DcMotor.class, "backRight");   // Control Hub 0
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "frontRight"); // Control Hub 1
        DcMotor transfer1 = hardwareMap.get(DcMotor.class, "transfer1");   // Control Hub 3 (UltraPlanetary)
        DcMotor rollers = hardwareMap.get(DcMotor.class, "rollers");       // Expansion Hub 0
        DcMotor shooter = hardwareMap.get(DcMotor.class, "outTake1");      // Expansion Hub 1
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");   // Expansion Hub 2
        DcMotor backLeft = hardwareMap.get(DcMotor.class, "backLeft");     // Expansion Hub 3

        DcMotor[] driveMotors = {frontLeft, backLeft, backRight, frontRight};
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotor motor : driveMotors) {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        shooter.setPower(0);
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        rollers.setPower(0);
        rollers.setDirection(DcMotorSimple.Direction.REVERSE);
        rollers.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rollers.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        transfer1.setPower(0);
        transfer1.setDirection(DcMotorSimple.Direction.FORWARD); // flipped so it feeds towards shooter
        transfer1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("Either pad: left stick drives/strafes, right stick turns, D-pad drives at full power");
        telemetry.addLine("Either pad: hold X or Y to reverse rollers, transfer and shooter to eject nectar");
        telemetry.addLine("RT shoots forward. B pauses rollers and transfer, A resumes");
        telemetry.update();
        waitForStart();
        boolean rollersEnabled = true;
        try {
            while (opModeIsActive()) {
                // Give one driver the full drivetrain for this loop. Mechanisms are independent.
                Gamepad driver = hasDriveInput(gamepad1) ? gamepad1 : gamepad2;
                double rawDrive = -driver.left_stick_y;
                double rawStrafe = driver.left_stick_x;
                double rawTurn = driver.right_stick_x;
                double drive = applyDriveDeadzone(rawDrive);
                double strafe = applyDriveDeadzone(rawStrafe);
                double turn = applyDriveDeadzone(rawTurn);
                if (drive == 0.0 && strafe == 0.0) {
                    if (driver.dpad_up) drive += DPAD_POWER;
                    if (driver.dpad_down) drive -= DPAD_POWER;
                    if (driver.dpad_right) strafe += DPAD_POWER;
                    if (driver.dpad_left) strafe -= DPAD_POWER;
                }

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

                boolean pauseFeed = gamepad1.b || gamepad2.b;
                if (pauseFeed) {
                    rollersEnabled = false;
                } else if (gamepad1.a || gamepad2.a) {
                    rollersEnabled = true;
                }

                double trigger = Math.max(gamepad1.right_trigger, gamepad2.right_trigger);
                boolean shooting = trigger > TRIGGER_DEADZONE;
                double shooterPower = shooting ? trigger : 0.0;
                double rollerPower = rollersEnabled ? ROLLER_POWER : 0.0;
                double transferPower = rollersEnabled ? TRANSFER_POWER : 0.0;
                boolean ejecting = gamepad1.x || gamepad1.y || gamepad2.x || gamepad2.y;
                if (ejecting) {
                    rollerPower = pauseFeed ? 0.0 : -ROLLER_POWER;
                    transferPower = pauseFeed ? 0.0 : -TRANSFER_POWER;
                    shooterPower = SHOOTER_REVERSE_POWER;
                }
                rollers.setPower(rollerPower);
                transfer1.setPower(transferPower);
                shooter.setPower(shooterPower);

                telemetry.addData("Raw sticks", "drive %.3f | strafe %.3f | turn %.3f",
                        rawDrive, rawStrafe, rawTurn);
                telemetry.addData("Drive controls", "drive %.3f | strafe %.3f | turn %.3f",
                        drive, strafe, turn);
                telemetry.addData("Roller power", "%.2f", rollerPower);
                telemetry.addData("Transfer power", "%.2f", transferPower);
                telemetry.addData("Shooter power", "%.2f", shooterPower);
                telemetry.update();
            }
        } finally {
            for (DcMotor motor : driveMotors) {
                motor.setPower(0);
            }
            rollers.setPower(0);
            transfer1.setPower(0);
            shooter.setPower(0);
        }
    }
    private boolean hasDriveInput(Gamepad pad) {
        return applyDriveDeadzone(pad.left_stick_y) != 0.0
                || applyDriveDeadzone(pad.left_stick_x) != 0.0
                || applyDriveDeadzone(pad.right_stick_x) != 0.0
                || pad.dpad_up || pad.dpad_down || pad.dpad_left || pad.dpad_right;
    }

    private double applyDriveDeadzone(double input) {
        return Math.abs(input) <= DRIVE_DEADZONE ? 0.0 : input;
    }
}
