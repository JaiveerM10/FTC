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
    private static final double WHEEL_DIAMETER_CM = 9.0;
    // External gearing only. The configured motor type already includes its gearbox.
    private static final double MOTOR_REVS_PER_WHEEL_REV = 1.0;
    // Calibrate on Hawk: roller MOTOR output turns needed to advance exactly one POLLEN.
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
            frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
            backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
            backRight.setDirection(DcMotorSimple.Direction.REVERSE);
            frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
            for (DcMotor wheel : wheels) {
                wheel.setPower(0);
                wheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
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

            if (driveForwardCm(10) && shootThreePollen() && finishRoute()) {
                report("Route complete");
            }
        } finally {
            stopWheels();
            rollers.setPower(0);
            outTake2.setPower(0);
        }
    }

    protected boolean finishRoute() {
        return turnDegrees(90) && driveForwardCm(15) && turnDegrees(-90);
    }

    protected final boolean driveForwardCm(double cm) {
        if (!running()) return false;
        report("Forward " + cm + " cm");
        double wheelRevs = cm / (Math.PI * WHEEL_DIAMETER_CM);
        for (DcMotor wheel : wheels) {
            int ticks = (int) Math.round(wheelRevs * MOTOR_REVS_PER_WHEEL_REV
                    * wheel.getMotorType().getTicksPerRev());
            wheel.setTargetPosition(wheel.getCurrentPosition() + ticks);
            wheel.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        }
        double power = cm <= 20 ? 0.30 : 0.55;
        for (DcMotor wheel : wheels) wheel.setPower(power);
        ElapsedTime timer = new ElapsedTime();
        double timeout = 1.5 + cm / 22.0;
        while (running() && timer.seconds() < timeout) {
            if (!frontLeft.isBusy() && !backLeft.isBusy()
                    && !backRight.isBusy() && !frontRight.isBusy()) {
                stopWheels();
                return true;
            }
            idle();
        }
        stopWheels();
        return failed("Drive stopped before reaching " + cm + " cm");
    }

    // Positive is a left turn measured from the heading at the start of this leg.
    protected final boolean turnDegrees(double degrees) {
        if (!running()) return false;
        report("Turn " + degrees + " degrees (+ left)");
        for (DcMotor wheel : wheels) wheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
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
                frontLeft.setPower(-turn);
                backLeft.setPower(-turn);
                backRight.setPower(turn);
                frontRight.setPower(turn);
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
                // Keep the shooter running as each piece clears, including the last.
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
        for (DcMotor wheel : wheels) wheel.setPower(0);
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
