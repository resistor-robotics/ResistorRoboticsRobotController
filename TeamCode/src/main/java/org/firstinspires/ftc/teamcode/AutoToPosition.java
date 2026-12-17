package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraCompatibilityManager;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import com.qualcomm.robotcore.hardware.PIDFCoefficients;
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
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

@Autonomous(name="To Position Test", group="Linear Opmode")

public class AutoToPosition extends LinearOpMode {

    // declare robot motors and sensors
    private DcMotorEx fr;
    private DcMotorEx fl;
    private DcMotorEx br;
    private DcMotorEx bl;
    private DcMotorEx launch;
    private DcMotor intake;
    private CRServo intakeR;
    private CRServo intakeL;
    private CRServo windmill;
    IMU imu;
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    static final int VENDOR_ID_SUNPLUS_INNOVATION_TECHNOLOGY = 0x046D;
    static final int PRODUCT_ID_ARDUCAM_OV5648 = 0x0825;

    // the starting position of the robot on the field from top left of field
    double[] position = {0, 0};
    // number of ticks per revolution of drive 312 rpm motor
    double ticksPerRevolution = ((((1.0+(46.0/17.0)))*(1.0+(46.0/11.0)))*28.0);
    // number of ticks of the motor to get across one tile if 100% of wheel spin goes into moving
    double crossTicks = ticksPerRevolution * (24.0/(Math.PI*520.0/127.0));
    // target velocity of fly wheel
    int launchVelocity = 1400;
    // velocity balls are fed into fly wheel
    int shootVelocity = 1300;
    // cap the motor speeds to make more acurate
    double speedCap = 0.8;
    // offset ticks
    double FLOff = 0;
    double FROff = 0;
    double BLOff = 0;
    double BROff = 0;
    // the alliance that we are on
    boolean blue = false;

    // EXAMPLE IF NEEDED
    ElapsedTime launchTime = new ElapsedTime();
    ElapsedTime checkCamera = new ElapsedTime();
    ElapsedTime checkAlliance = new ElapsedTime();

    @Override
    public void runOpMode() {

        CameraCompatibilityManager.getInstance()
                .addQuirk(
                        VENDOR_ID_SUNPLUS_INNOVATION_TECHNOLOGY,
                        PRODUCT_ID_ARDUCAM_OV5648,
                        CameraCompatibilityManager.Quirk.AVOID_LIB_USB_RESET_DEVICE);
        initAprilTag();

        // set up hardware map
        fr = hardwareMap.get(DcMotorEx.class, "right_front_drive");
        fl = hardwareMap.get(DcMotorEx.class, "left_front_drive");
        br = hardwareMap.get(DcMotorEx.class, "right_back_drive");
        bl = hardwareMap.get(DcMotorEx.class, "left_back_drive");
        launch = hardwareMap.get(DcMotorEx.class, "launcher");
        intake = hardwareMap.get(DcMotor.class, "intake");
        intakeR = hardwareMap.get(CRServo.class, "right_intake_servo");
        intakeL = hardwareMap.get(CRServo.class, "left_intake_servo");
        windmill = hardwareMap.get(CRServo.class, "windmillServo");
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
        launch.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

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
        launch.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        launch.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        // set up servos
        intakeR.setDirection(CRServo.Direction.REVERSE);
        windmill.setDirection(CRServo.Direction.REVERSE);

        // reset imu
        imu.resetYaw();

        checkAlliance.reset();
        while (checkAlliance.milliseconds() < 4000) {
            aliance();
        }

        // Wait for the game to start (driver presses PLAY)
        waitForStart();

        // list of functions
        /*
            move(speed, newPosition)
            turn(speed, newHeading, durectionToTurn)
            reset(newPosition)
            shoot()
            intake()
            stopIntake()
            aliance()
                check which alliance on
            tipped()
                check if the hive is tipped, returns boolean
        */

        /*
        shoot();
        move(0.6, new double[] {2 + (3.125 / 24), 0.25});
        turn(0.5, -90, 'R');
        move(0.6, new double[] {2 + (3.125 / 24), 0});
        move(0.6, new double[] {1, 0});
        intake();
        move(0.1, new double[] {-0.2, 0});
        stopIntake();
        reset(new double[] {0, 0});
        move(0.6, new double[] {2 + (3.125 / 24), 0});
        move(0.6, new double[] {2 + (3.125 / 24), 0.25});
        turn(0.5, 0, 'L');
        move(0.6, new double[] {2 + (3.125 / 24), 0});

        checkCamera.reset();
        boolean tip = false;
        while (checkCamera.milliseconds() < 1000 || tip == true) {
            tip = tipped();
        }

        if (tip == true) {
            move(0.6, new double[] {2 + (3.125 / 24), 5});
            turn(0.5, 180, 'R');
            move(0.6, new double[] {2 + (3.125 / 24), 5 + (6.5 / 24)});
            shoot();
            move(0.6, new double[] {2 + (3.125 / 24), 5 - (6.5 / 24)});
            turn(0.5, 90, 'R');
            move(0.6, new double[] {0, 5 - (6.5 / 24)});
        } else {
            shoot();
            move(0.6, new double[] {2 + (3.125 / 24), 5 - (6.5 / 24)});
            turn(0.5, 90, 'L');
            move(0.6, new double[] {0, 5 - (6.5 / 24)});
        }
        */


        shoot();

        telemetry.addData("done", "done");
        telemetry.update();

        sleep(5000);

        // -- code to check if tipped --
        checkCamera.reset();
        boolean tip = true;
        while (true) {
            tip = tipped();

            if (checkCamera.milliseconds() < 1500 || tip == false) {
                break;
            }
        }

        telemetry.addData("tipped", tip);
        telemetry.addData("blue alliance", blue);
        telemetry.update();

        stopDrive();
        sleep(10000);
        visionPortal.close();
    }

    // move to certain position on field
    public void move(double speed, double[] goTo) {
        double x = -(goTo[0] - position[0]);
        double y = -(goTo[1] - position[1]);

        // the distance the robot has to travel in number of tiles
        double distance = Math.hypot(x, y);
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

        // predicted final ticks
        double finalTicksFR = (distance * crossTicks) - Math.abs(Math.cos(angle) * 150);
        double finalTicksFL = (distance * crossTicks) - Math.abs(Math.cos(angle) * 150);
        double finalTicksBR = (distance * crossTicks) - Math.abs(Math.cos(angle) * 150);
        double finalTicksBL = (distance * crossTicks) - Math.abs(Math.cos(angle) * 150);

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

            // if the number of ticks is at the final predicted number stop
            if (Math.abs(finalTicksFR) + 10 < Math.abs(ticksFR)) {
                done = true;
            }
            if (Math.abs(finalTicksFL) + 10 < Math.abs(ticksFL)) {
                done = true;
            }
            if (Math.abs(finalTicksBR) + 10 < Math.abs(ticksBR)) {
                done = true;
            }
            if (Math.abs(finalTicksBL) + 10 < Math.abs(ticksBL)) {
                done = true;
            }

            // check if done
            if (done == true) {
                reset(goTo);
                stopDrive();
                break;
            }
        }
    }

    // turn the robot
    public void turn(double speed, double newHeading, char direction) {
        if (speed > speedCap) {
            speed *= speed;
        }
        // turn right or left
        if (direction == 'R') {
            while (true) {
                double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);

                fr.setPower(-speed * speedCap);
                fl.setPower(speed * speedCap);
                br.setPower(-speed * speedCap);
                bl.setPower(speed * speedCap);

                // add a threashold of 2 on either side
                if (newHeading < heading + 8 && newHeading > heading - 8) {
                    break;
                }
            }
        } else {
            while (true) {
                double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);

                fr.setPower(speed * speedCap);
                fl.setPower(-speed * speedCap);
                br.setPower(speed * speedCap);
                bl.setPower(-speed * speedCap);

                // add a threashold of 2 on either side
                if (newHeading < heading + 8 && newHeading > heading - 8) {
                    break;
                }
            }
        }

        stopDrive();
    }

    // stop and reset encoder to 0 all drive motors
    public void stopDrive() {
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
    public void reset(double[] newPosition) {
        position = newPosition;
    }

    // function to shoot
    public void shoot() {
        launch.setVelocity(launchVelocity);
        launchTime.reset();

        boolean startedLaunching = false;
        while (true) {
            if (launch.getVelocity() > shootVelocity && startedLaunching == false) {
                startedLaunching = true;
                launchTime.reset();
                windmill.setPower(0.25);
                intake.setPower(0.5);
            }

            // stop launching after 3 seconds
            if (launchTime.milliseconds() > 3000) {
                break;
            }

            telemetry.addData("launch time", launchTime.milliseconds());
            telemetry.addData("launch velocity", launch.getVelocity());
            telemetry.addData("target velocity", shootVelocity);
            telemetry.update();
        }

        intake.setPower(0);
        windmill.setPower(0);
        launch.setVelocity(0);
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
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();

        // Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : currentDetections) {
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection singleDet = (AprilTagSingleDetection) detection;

                    if (singleDet.metadata != null) {
                        blue = singleDet.metadata.name == "BLUE SCORING";
                    }
            } else {
                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                blue = clusterDet.metadata.name == "BLUE SCORING";
            }
        }
    }

    private void initAprilTag() {
        // Create the AprilTag processor.
        aprilTag = new AprilTagProcessor.Builder().build();

        // Create the vision portal by using a builder.
        VisionPortal.Builder builder = new VisionPortal.Builder();

        // Set the camera (webcam vs. built-in RC phone camera).
        builder.setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"));

        // Set and enable the processor.
        builder.addProcessor(aprilTag);

        // Build the Vision Portal, using the above settings.
        visionPortal = builder.build();
        //visionPortal.setProcessorEnabled(aprilTag, true);
    }

    // check if hive is tipped
    private boolean tipped() {
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();

        // Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : currentDetections) {
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection singleDet = (AprilTagSingleDetection) detection;

                if (singleDet.metadata != null) {
                    if (blue == true) {
                        return singleDet.metadata.name != "BLUE SCORING";
                    } else {
                        return singleDet.metadata.name != "RED SCORING";
                    }
                } else {
                    return true;
                }
            } else {
                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                if (blue == true) {
                    return clusterDet.metadata.name != "BLUE SCORING";
                } else {
                    return clusterDet.metadata.name != "RED SCORING";
                }
            }
        }
        return true;
    }
}
