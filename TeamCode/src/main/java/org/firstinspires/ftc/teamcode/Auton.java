package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Autonomous(name = "Auton", group = "Hawk")
public class Auton extends LinearOpMode {
    // Route settings. Change these to move more or less.
    private static final double FORWARD_SECONDS = 0.5;
    private static final double STRAFE_RIGHT_SECONDS = 1;
    private static final double MOVE_POWER = 0.30;

    private static final double FEED_REVS_PER_POLLEN = 0.50;
    private static final double SHOOTER_POWER = 0.65;
    private static final double ROLLER_POWER = 0.35;
    private static final double AUTO_LIMIT_SECONDS = 29.5;

    private DcMotor frontLeft, backLeft, backRight, frontRight, rollers, outTake2;
    private DcMotor[] wheels;
    private IMU imu;
    private final ElapsedTime matchClock = new ElapsedTime();

    @Override
    public final void runOpMode() {
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        backRight = hardwareMap.get(DcMotor.class, "backRight");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        rollers = hardwareMap.get(DcMotor.class, "rollers");
        outTake2 = hardwareMap.get(DcMotor.class, "outTake2");
        imu = hardwareMap.get(IMU.class, "imu");
        wheels = new DcMotor[]{frontLeft, backLeft, backRight, frontRight};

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
            rollers.setPower(0);
            rollers.setDirection(DcMotorSimple.Direction.FORWARD);
            rollers.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            rollers.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            outTake2.setPower(0);
            outTake2.setDirection(DcMotorSimple.Direction.REVERSE);
            outTake2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            outTake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

            // Set these two directions to match the physical Control Hub mounting.
            RevHubOrientationOnRobot mounting = new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.UP,
                    RevHubOrientationOnRobot.UsbFacingDirection.FORWARD);
            if (!imu.initialize(new IMU.Parameters(mounting))) {
                report("IMU initialization failed");
                return;
            }

            report("Ready. Stage three POLLEN in the right-side feed path.");
            waitForStart();
            if (isStopRequested()) return;
            matchClock.reset();
            imu.resetYaw();

            // Move forward a little, then strafe right a little.
            if (driveForwardTimed(FORWARD_SECONDS)
                    && strafeRightTimed(STRAFE_RIGHT_SECONDS)
                    && finishRoute()) {
                report("Route complete");
            }
        } finally {
            stopWheels();
            rollers.setPower(0);
            outTake2.setPower(0);
        }
    }

    protected boolean finishRoute() {
        return true;
    }

    // Same wheel pattern as the TeleOp: drive = all four wheels positive.
    protected final boolean driveForwardTimed(double seconds) {
        if (!running()) return false;
        report("Forward for " + seconds + " s");
        setWheelPowers(MOVE_POWER, MOVE_POWER, MOVE_POWER, MOVE_POWER);
        boolean ok = waitSeconds(seconds);
        stopWheels();
        return ok;
    }

    // Same wheel pattern as the TeleOp: positive strafe goes right.
    // frontLeft and backRight positive, backLeft and frontRight negative.
    protected final boolean strafeRightTimed(double seconds) {
        if (!running()) return false;
        report("Strafe right for " + seconds + " s");
        setWheelPowers(MOVE_POWER, -MOVE_POWER, MOVE_POWER, -MOVE_POWER);
        boolean ok = waitSeconds(seconds);
        stopWheels();
        return ok;
    }

    // Order: frontLeft, backLeft, backRight, frontRight.
    private void setWheelPowers(double fl, double bl, double br, double fr) {
        frontLeft.setPower(fl);
        backLeft.setPower(bl);
        backRight.setPower(br);
        frontRight.setPower(fr);
    }

    // Positive is a left turn, negative is a right turn, measured from the heading at the start of this leg.
    protected final boolean turnDegrees(double degrees) {
        if (!running()) return false;
        report("Turn " + degrees + " degrees (+ left, - right)");
        double target = yawDegrees() + degrees;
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
                setWheelPowers(-turn, -turn, turn, turn);
            }
            idle();
        }
        stopWheels();
        return failed("Turn stopped before reaching the requested heading");
    }

    private boolean shootThreePollen() {
        if (!running()) return false;
        report("Spinning up outTake2");
        outTake2.setPower(SHOOTER_POWER);
        try {
            if (!waitSeconds(0.85)) return false;
            for (int piece = 1; piece <= 3; piece++) {
                report("Feeding POLLEN " + piece + " of 3");
                int ticks = (int) Math.round(
                        rollers.getMotorType().getTicksPerRev() * FEED_REVS_PER_POLLEN);
                rollers.setTargetPosition(rollers.getCurrentPosition() + ticks);
                rollers.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                rollers.setPower(ROLLER_POWER);
                ElapsedTime feedTimer = new ElapsedTime();
                while (running() && rollers.isBusy()) {
                    if (feedTimer.seconds() >= 1.5) return failed("Roller feed timed out");
                    idle();
                }
                rollers.setPower(0);
                if (!running()) return false;
                if (!waitSeconds(0.35)) return false;
            }
            return true;
        } finally {
            rollers.setPower(0);
            outTake2.setPower(0);
        }
    }

    private double yawDegrees() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    private boolean waitSeconds(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (running() && timer.seconds() < seconds) idle();
        return running();
    }

    private boolean running() {
        return opModeIsActive() && matchClock.seconds() < AUTO_LIMIT_SECONDS;
    }

    private void stopWheels() {
        setWheelPowers(0, 0, 0, 0);
    }

    private void report(String message) {
        telemetry.addData("Hawk AUTO", message);
        telemetry.update();
    }

    private boolean failed(String reason) {
        report(reason);
        return false;
    }
}