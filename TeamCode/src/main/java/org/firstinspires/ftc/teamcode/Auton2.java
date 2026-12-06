package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Autonomous(name = "Auton2", group = "Hawk")
public class Auton2 extends LinearOpMode {
    // Original Auton measured 11.2 inches forward and 6.5 inches right in one second at 30%.
    private static final double MOVE_POWER = 0.30;
    private static final double FORWARD_CM_PER_SECOND = 11.2 * 2.54;
    private static final double STRAFE_CM_PER_SECOND = 6.5 * 2.54; // Initial estimate for left strafe.
    private static final double BACKUP_SECONDS = 0.20;
    private static final double STRAFE_LEFT_SECONDS = 70.0 / STRAFE_CM_PER_SECOND + 0.50;
    private static final double LONG_FORWARD_SECONDS = 260.0 / FORWARD_CM_PER_SECOND;
    private static final double FINAL_BACKUP_SECONDS = 8.0 / FORWARD_CM_PER_SECOND + 0.50;
    private static final double SHOOT_SECONDS = 5.0;
    private static final double SPIN_UP_SECONDS = 0.85;
    private static final double AUTO_LIMIT_SECONDS = 29.5;

    private DcMotor frontLeft, backLeft, backRight, frontRight, rollers, transfer, shooter;
    private DcMotor[] wheels;
    private IMU imu;
    private final ElapsedTime matchClock = new ElapsedTime();

    @Override
    public void runOpMode() {
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        backRight = hardwareMap.get(DcMotor.class, "backRight");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        wheels = new DcMotor[]{frontLeft, backLeft, backRight, frontRight};
        rollers = hardwareMap.get(DcMotor.class, "rollers");
        transfer = hardwareMap.get(DcMotor.class, "transfer1");
        shooter = hardwareMap.get(DcMotor.class, "outTake1");
        imu = hardwareMap.get(IMU.class, "imu");

        try {
            frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
            backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
            backRight.setDirection(DcMotorSimple.Direction.REVERSE);
            frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
            for (DcMotor wheel : wheels) {
                wheel.setPower(0);
                wheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                wheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
            stopFeedAndShooter();
            rollers.setDirection(DcMotorSimple.Direction.REVERSE);
            rollers.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            rollers.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            transfer.setDirection(DcMotorSimple.Direction.FORWARD);
            transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            shooter.setDirection(DcMotorSimple.Direction.FORWARD);
            shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); RevHubOrientationOnRobot mounting = new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.UP,
                    RevHubOrientationOnRobot.UsbFacingDirection.FORWARD);
            if (!imu.initialize(new IMU.Parameters(mounting))) {
                report("IMU initialization failed");
                return;
            }

            report("Ready. Back up, shoot, strafe left, drive forward, turn right, back up.");
            waitForStart();
            if (isStopRequested()) return;
            matchClock.reset();
            imu.resetYaw();

            if (!driveTimed("Back up", BACKUP_SECONDS, -MOVE_POWER, -MOVE_POWER)) return;
            if (!shoot()) return;
            if (!driveTimed("Strafe left", STRAFE_LEFT_SECONDS, -MOVE_POWER, MOVE_POWER)) return;
            if (!driveTimed("Forward 260 cm", LONG_FORWARD_SECONDS, MOVE_POWER, MOVE_POWER)) return;
            if (!turnRight90()) return;
            if (!driveTimed("Final backup", FINAL_BACKUP_SECONDS, -MOVE_POWER, -MOVE_POWER)) return;
            report("Route complete");
        } finally {
            stopWheels();
            stopFeedAndShooter();
        }
    }

    private boolean shoot() {
        if (!running()) return false;
        report("Shooting for 5 seconds");
        ElapsedTime timer = new ElapsedTime();
        shooter.setPower(1.0);
        while (running() && timer.seconds() < SPIN_UP_SECONDS) idle();
        if (!running()) return false;
        rollers.setPower(1.0);
        transfer.setPower(1.0);
        while (running() && timer.seconds() < SHOOT_SECONDS) idle();
        stopFeedAndShooter();
        return running();
    }

    private boolean driveTimed(String leg, double seconds, double frontLeftBackRight, double frontRightBackLeft) {
        if (!running()) return false;
        report(leg);
        for (DcMotor wheel : wheels) wheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontLeft.setPower(frontLeftBackRight);
        backRight.setPower(frontLeftBackRight);
        frontRight.setPower(frontRightBackLeft);
        backLeft.setPower(frontRightBackLeft);
        ElapsedTime timer = new ElapsedTime();
        while (running() && timer.seconds() < seconds) idle();
        stopWheels();
        return running();
    }
    private boolean turnRight90() {
        if (!running()) return false;
        report("Turn right 90 degrees");
        for (DcMotor wheel : wheels) wheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        double target = yawDegrees() - 90.0;
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime settled = new ElapsedTime();
        while (running() && timer.seconds() < 4.0) {
            double error = AngleUnit.normalizeDegrees(target - yawDegrees());
            if (Double.isNaN(error) || Double.isInfinite(error)) break;
            if (Math.abs(error) <= 2.0) {
                stopWheels();
                if (settled.seconds() >= 0.12) return true;
            } else {
                settled.reset();
                double magnitude = Math.min(0.40, Math.max(0.12, Math.abs(error) * 0.012));
                double turn = Math.copySign(magnitude, error);
                frontLeft.setPower(-turn);
                backLeft.setPower(-turn);
                backRight.setPower(turn);
                frontRight.setPower(turn);
            }
            idle();
        }
        stopWheels();
        report("Stopped before completing right turn");
        return false;
    }

    private double yawDegrees() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    private boolean running() {
        return opModeIsActive() && matchClock.seconds() < AUTO_LIMIT_SECONDS;
    }

    private void stopWheels() {
        for (DcMotor wheel : wheels) wheel.setPower(0);
    }

    private void stopFeedAndShooter() {
        rollers.setPower(0);
        transfer.setPower(0);
        shooter.setPower(0);
    }

    private void report(String message) {
        telemetry.addData("Hawk AUTO 2", message);
        telemetry.update();
    }
}

