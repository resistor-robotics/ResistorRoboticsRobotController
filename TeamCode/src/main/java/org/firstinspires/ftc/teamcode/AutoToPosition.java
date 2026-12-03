package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;

@Autonomous(name="To Position Test", group="Linear Opmode")

public class AutoToPosition extends LinearOpMode {

    // declare robot motors and sensors
    private DcMotorEx fr;
    private DcMotorEx fl;
    private DcMotorEx br;
    private DcMotorEx bl;
    private DcMotor launch;
    private DcMotor intake;
    private CRServo intakeR;
    private CRServo intakeL;
    private CRServo windmill;
    IMU imu;

    // the starting position of the robot on the field from top left of field
    double[] position = {0, 0};
    // number of ticks per revolution of drive 312 rpm motor
    double ticksPerRevolution = ((((1.0+(46.0/17.0)))*(1.0+(46.0/11.0)))*28.0);
    // number of ticks of the motor to get across one tile if 100% of wheel spin goes into moving
    double crossTicks = ticksPerRevolution * (24.0/(Math.PI*520.0/127.0));
    // target velocity of fly wheel
    int launchVelocity = 1324;
    // velocity balls are fed into fly wheel
    int shootVelocity = 1200;
    // the current heading to check if the robot is turning when it should not be
    double currentHeading = 0;
    // cap the motor speeds to make more acurate
    double speedCap = 0.8;
    // offset ticks
    double FLOff = 0;
    double FROff = 0;
    double BLOff = 0;
    double BROff = 0;

    // EXAMPLE IF NEEDED
    ElapsedTime launchTime = new ElapsedTime();
    ElapsedTime checkDrift = new ElapsedTime();

    @Override
    public void runOpMode() {

        // set up hardware map
        fr = hardwareMap.get(DcMotorEx.class, "right_front_drive");
        fl = hardwareMap.get(DcMotorEx.class, "left_front_drive");
        br = hardwareMap.get(DcMotorEx.class, "right_back_drive");
        bl = hardwareMap.get(DcMotorEx.class, "left_back_drive");
        launch = hardwareMap.get(DcMotor.class, "launcher");
        intake = hardwareMap.get(DcMotor.class, "intake");
        intakeR = hardwareMap.get(Servo.class, "right_intake_servo");
        intakeL = hardwareMap.get(Servo.class, "left_intake_servo");
        windmill = hardwareMap.get(Servo.class, "windmillServo");
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT, RevHubOrientationOnRobot.UsbFacingDirection.FORWARD));
        imu.initialize(parameters);

        // set wheels to brake when stop and make sure launch motor does not brake when stop
        fr.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        fl.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        bl.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launch.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // durections of motors
        fl.setDirection(DcMotorEx.Direction.REVERSE);
        fr.setDirection(DcMotorEx.Direction.FORWARD);
        bl.setDirection(DcMotorEx.Direction.REVERSE);
        br.setDirection(DcMotorEx.Direction.FORWARD);

        // set to run with an encoder to get back position of drive motors
        fr.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        fr.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        fl.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        fl.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        br.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        br.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        bl.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        bl.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        // set up launch motor
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        // set up servos
        intakeR.setDirection(Servo.Direction.REVERSE);
        windmill.setDirection(Servo.Direction.REVERSE);

        // reset imu
        imu.resetYaw();
        
        // Wait for the game to start (driver presses PLAY)
        waitForStart();

        move(0.2, {0, 1});
    }

    // move to certain position on field
    public static void move(double speed, double[] goTo) {
        // the distance the robot has to travel in number of tiles
        double distance = Math.hypot(xChange, yChange);

        double x = goTo[0] - position[0];
        double y = goTo[1] - position[1];
        double rx = 0;
        double heading = -imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double angle = Math.atan2(x, y) - heading;
        double magnitude = Math.hypot(x, y);

        double FR_BL = -Math.sin(angle - Math.PI*0.25) * magnitude;
        double FL_BR = Math.sin(angle + Math.PI*0.25) * magnitude;

        // scale wheel speeds to never exceed 100%
        double greatest = 1;
        if (Math.abs(FR_BL) > greatest) {
            greatest = Math.abs(FR_BL);
        }
        if (Math.abs(FL_BR) > greatest) {
            greatest = Math.abs(FL_BR);
        }

        // the percent of power wheels actual put on floor
        double FR_BL_Percent = -Math.sin(angle - (63.0 * Math.PI / 28.0)) * Math.sqrt(2);
        double FL_BR_Percent = Math.sin(angle + (63.0 * Math.PI / 28.0)) * Math.sqrt(2);

        // predicted final ticks
        double finalTicksFR = distance * crossTicks * FR_BL_Percent;
        double finalTicksFL = distance * crossTicks * FL_BR_Percent;
        double finalTicksBR = distance * crossTicks * FL_BR_Percent;
        double finalTicksBL = distance * crossTicks * FR_BL_Percent;

        // power to wheels
        double FRPower = (FR_BL / greatest) * speed;
        double FLPower = (FL_BR / greatest) * speed;
        double BLPower = (FR_BL / greatest) * speed;
        double BRPower = (FL_BR / greatest) * speed;

        if (FRPower > speedCap || FLPower > speedCap) {
            FRPower *= speedCap;
            FLPower *= speedCap;
            BLPower *= speedCap;
            BRPower *= speedCap;
        }

        // set power to motors
        fr.setVelocity((FRPower * 312.0 / 60.0) * ticksPerRevolution);
        fl.setVelocity((FLPower * 312.0 / 60.0) * ticksPerRevolution);
        bl.setVelocity((BLPower * 312.0 / 60.0) * ticksPerRevolution);
        br.setVelocity((BRPower * 312.0 / 60.0) * ticksPerRevolution);

        // check if ticks of motor is at the final number
        // check for each wheel
        boolean done = false;
        while (true) {
            // get the position of the wheels
            double ticksFR = fr.getCurrentPosition() - FROff;
            double ticksFL = fl.getCurrentPosition() - FLOff;
            double ticksBR = br.getCurrentPosition() - BROff;
            double ticksBL = bl.getCurrentPosition() - BLOff;

            // check if the robot is getting turned
            double imu = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));
            double amountOff = currentHeading + imu;

            // heading drifting off to the left, bot turning counter clockwise
            /*if (checkDrift.milliseconds() > 0.5) {
                checkDrift.reset();
                if (amountOff > 1) {
                    fr.setPower(FRPower - 0.1);
                    fl.setPower(FLPower - 0.1);
                }
                // heading drifting off to the right, bot turning clockwise
                if (amountOff < 1) {
                    fr.setPower(FRPower + 0.1);
                    fl.setPower(FLPower + 0.1);
                }
            }*/

            // if the number of ticks is at the final predicted number stop
            if (Math.abs(finalTicksFR) < Math.abs(ticksFR)) {
                done = true;
            }
            if (Math.abs(finalTicksFL) < Math.abs(ticksFL)) {
                done = true;
            }
            if (Math.abs(finalTicksBR) < Math.abs(ticksBR)) {
                done = true;
            }
            if (Math.abs(finalTicksBL) < Math.abs(ticksBL)) {
                done = true;
            }

            // check if done
            if (done == true) {
                reset(goTo);
                stop();
                break;
            }
        }
    }

    // turn the robot
    public static void turn(double newHeading) {
        currentHeading = newHeading;
        double imu = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        if (imu < 0) {
            imu = 360 + imu;
        }

        // negative go right positive go left
        if (newHeading - imu < 0) {
            while (true) {
                double imu = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
                if (imu < 0) {
                    imu = 360 + imu;
                }

                fr.setPower(-1);
                fl.setPower(1);
                br.setPower(-1);
                bl.setPower(1);

                // add a threashold of 2 on either side
                if (newHeading < imu + 2 && newHeading > imu - 2) {
                    break;
                }   
            }
        } else {
            while (true) {
                double imu = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
                if (imu < 0) {
                    imu = 360 + imu;
                }

                fr.setPower(1);
                fl.setPower(-1);
                br.setPower(1);
                bl.setPower(-1);

                // add a threashold of 2 on either side
                if (newHeading < imu + 2 && newHeading > imu - 2) {
                    break;
                }
            }
        }

        stop();
    }

    // stop and reset encoder to 0 all drive motors
    public void stop() {
        fr.setPower(0);
        FROff = fr.getCurrentPosition();
        fl.setPower(0);
        FLOff = fl.getCurrentPosition();
        br.setPower(0);
        BROff = br.getCurrentPosition();
        bl.setPower(0);
        BLOff = bl.getCurrentPosition();
    }

    // reset position
    public static void reset(double[] newPosition) {
        position = newPosition;
    }

    // function to shoot
    public void shoot() {
        launcher.setVelocity(launchVelocity);

        while (true) {
            if (launcher.getVelocity() > shootVelocity || launchTime > 3100) {
                launchTime.reset();
                windmillServo.setPower(1);
                intake.setPower(0.5);
            }
            // stop launching after 3 seconds
            if (launchTime.milliseconds() > 3000) {
                break;
            }
        }
        intake.setPower(0);
        windmillServo.setPower(0);
    }

    // intake balls
    public void intake() {
        intake.setPower(1);
        intakeR.setPower(1);
        intakeL.setPower(1);
    }

    // stop intaking balls
    public void stopIntake() {
        intake.setPower(0);
        intakeR.setPower(0);
        intakeL.setPower(0);
    }

    // check which aliance we are on (using camera)
    public void aliance() {
        
    }

    // check if hive is tipped
    public boolean tipped() {
        
    }
}
