package org.firstinspires.ftc.teamcode.cydogs.chassis;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * BeethovenHardware: the single configuration interface between the physical robot and the code.
 *
 * Everything that is a hardcoded property of the robot lives here: hardware-map names,
 * directions, zero-power behavior, limits, preset positions, and preset speeds. Mechanism
 * classes should reference these constants and never hold a literal name or number of their own.
 *
 * One static nested class per device or mechanism, e.g. BeethovenHardware.Launcher.MOTOR_NAME.
 *
 * All values below were taken from the code as it stood in the repo when this file was written.
 * Where two files disagreed about the same device, the conflict is called out with "CONFLICT".
 */
public final class BeethovenHardware {

    private BeethovenHardware() {} // constants only, never instantiated

    // ------------------------------------------------------------------
    // Drivetrain (mecanum) - used by BioBuzzRobotChassis
    // ------------------------------------------------------------------
    public static final class Drive {
        private Drive() {}

        public static final String FRONT_LEFT_NAME  = "FrontLeftWheel";
        public static final String FRONT_RIGHT_NAME = "FrontRightWheel";
        public static final String BACK_LEFT_NAME   = "BackLeftWheel";
        public static final String BACK_RIGHT_NAME  = "BackRightWheel";

        public static final DcMotorSimple.Direction FRONT_LEFT_DIRECTION  = DcMotorSimple.Direction.REVERSE;
        public static final DcMotorSimple.Direction FRONT_RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;
        public static final DcMotorSimple.Direction BACK_LEFT_DIRECTION   = DcMotorSimple.Direction.REVERSE;
        public static final DcMotorSimple.Direction BACK_RIGHT_DIRECTION  = DcMotorSimple.Direction.FORWARD;

        // Zero-power behavior: coast while driving in teleop, brake in autonomous
        public static final DcMotor.ZeroPowerBehavior TELEOP_ZERO_POWER_BEHAVIOR = DcMotor.ZeroPowerBehavior.FLOAT;
        public static final DcMotor.ZeroPowerBehavior AUTON_ZERO_POWER_BEHAVIOR   = DcMotor.ZeroPowerBehavior.BRAKE;
        public static final DcMotor.ZeroPowerBehavior TELEOP_BRAKE_ZERO_POWER_BEHAVIOR = DcMotor.ZeroPowerBehavior.BRAKE; // ChassisTeleopBrakeWheels

        // Physical measurements (GoBilda Yellow Jacket 312 RPM, 537.7 PPR; 104 mm Mecanum wheels)
        public static final int    WHEEL_DIAMETER_MM = 104;
        public static final double MOTOR_RPM = 312;
        public static final double MOTOR_TICKS_PER_REV = 537.7;
        public static final double MM_PER_90_DEGREES_ROTATION = 785; // depends on chassis size
        public static final double STRAFE_COMPENSATION = 1.081;      // friction correction when strafing

        // Teleop speeds and joystick shaping
        public static final double DEAD_ZONE = 0.05;
        public static final double HIGH_SPEED = 0.95;
        public static final double LOW_SPEED = 0.65; //Matthew suggested to increase from 30% because of low use
        public static final double ROTATE_SPEED = 0.6;
        public static final double ROTATE_LOW_SPEED = 0.3; // bumper rotation
    }

    // ------------------------------------------------------------------
    // Intake: roller motor plus two continuous-rotation side rotators (Intake.java)
    // ------------------------------------------------------------------
    public static final class Intake {
        private Intake() {}

        public static final String MOTOR_NAME       = "IntakeMotor";
        public static final DcMotorSimple.Direction MOTOR_DIRECTION       = DcMotorSimple.Direction.FORWARD;
        public static final DcMotor.ZeroPowerBehavior MOTOR_ZERO_POWER_BEHAVIOR = DcMotor.ZeroPowerBehavior.FLOAT;

        public static final double MOTOR_INTAKE_POWER  = 0.75;
        public static final double MOTOR_REVERSE_POWER = -0.6;
    }

    // ------------------------------------------------------------------
    // Launcher: velocity-controlled flywheel plus a speed LED (Launcher.java)
    // ------------------------------------------------------------------
    public static final class Launcher {
        private Launcher() {}

        public static final String MOTOR_NAME = "LauncherMotor";
        public static final String LED_NAME   = "LauncherSpeedLED";

        public static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;
        public static final DcMotor.ZeroPowerBehavior ZERO_POWER_BEHAVIOR = DcMotor.ZeroPowerBehavior.FLOAT;

        // PIDF values for specific Launcher motor, calculated via code
        public static final double MOTOR_PIDF_kP = 75.5; //Indiana's value was 65
        public static final double MOTOR_PIDF_kI = 0;
        public static final double MOTOR_PIDF_kD = 0;
        public static final double MOTOR_PIDF_kF = 13.399; //Indiana's value was 13.19168, most recent 13.675

        // Specs for typical launcher motor: GoBILDA 5203 Series Yellow Jacket 312 RPM, 537.7 PPR
        //    Without gearbox, theoretical 6,000RPM, empirical needs to be calculated.
        //    PPR = Ticks/second is always 28 at the motor shaft for goBILDA Yellow Jacket motors
        // Max velocity = (RPM / 60) * ticks per rev
        public static final double MOTOR_RPM = 5200; //Calculated with code for specific motor
        public static final double MOTOR_TICKS_PER_REV = 28;
        public static final double MAX_TICKS_PER_SECOND = (MOTOR_RPM / 60) * MOTOR_TICKS_PER_REV;

        // Launch speed as a fraction of top speed, and the size of one D-pad adjustment
        public static final double LAUNCH_PERCENT = 0.455;
        public static final double LAUNCH_DISTANT_PERCENT = 0.465;
        public static final double NECTAR_LAUNCH_PERCENT = 0.47;
        public static final double PERCENT_STEP = 0.005;

        // Time for a controlled spin-down from the current speed to stopped, in seconds. Tune this.
        public static final double SPINDOWN_SECONDS = 3.0;
    }

    // ------------------------------------------------------------------
    // Loader servo: pushes one element into the launcher (LoaderServo.java)
    // ------------------------------------------------------------------
    public static final class Loader {
        private Loader() {}

        public static final String NAME = "LaunchLoaderServo";
        public static final Servo.Direction DIRECTION = Servo.Direction.FORWARD;

        public static final double MIN_POSITION = 0.0;
        public static final double MAX_POSITION = 1.0;
        public static final double STARTING_POSITION = 0.56;
        public static final double LOAD_POSITION = 0.61;
        public static final double LAUNCH_POSITION = 0.94;

        public static final double LAUNCH_HOLD_SECONDS = 0.3;
    }
    // ------------------------------------------------------------------
    // Launch gate: blocks balls from reaching the launcher until a shot (LaunchGate.java)
    // ------------------------------------------------------------------
    public static final class LaunchGate {
        private LaunchGate() {}

        public static final String NAME = "LaunchGate"; // PLACEHOLDER: change to match the robot configuration
        public static final Servo.Direction DIRECTION = Servo.Direction.FORWARD;

        public static final double MIN_POSITION = 0.2;   // PLACEHOLDER: narrow once the safe range is known
        public static final double MAX_POSITION = 0.6;   // PLACEHOLDER
        public static final double CLOSED_POSITION = 0.46; // PLACEHOLDER: tune on the robot
        public static final double OPEN_POSITION = 0.36;   // PLACEHOLDER: tune on the robot
        public static final double STARTING_POSITION = CLOSED_POSITION;

        // Wait after commanding the gate open (from closed) before the loader pushes the ball
        public static final double OPEN_DELAY_SECONDS = 0.1;
        // How long the gate stays open after the most recent shot, then it closes
        public static final double OPEN_HOLD_SECONDS = 2.0;
    }


    public static final class FlowerRamp {
        private FlowerRamp(){}
        public static final double STARTING_POSITION = 0.80;
        public static final double UP_POSITION = 0.74;
        public static final double DOWN_POSITION = 0.30;
    }

    // ------------------------------------------------------------------
    // Launcher size servo: switches between nectar and pollen (LauncherSizeServo.java)
    // ------------------------------------------------------------------
    public static final class LauncherSize {
        private LauncherSize() {}

        public static final String NAME = "LauncherSizeServo";
        public static final Servo.Direction DIRECTION = Servo.Direction.FORWARD;

        public static final double MIN_POSITION = 0.00;
        public static final double MAX_POSITION = 0.9;
        public static final double STARTING_POSITION = 0.5;

        public static final double NECTAR_POSITION = 0.35; // Changed to 0.2 from 0.0 (flush) after build modification
        public static final double POLLEN_POSITION = 0.85; //changed to 0.8 from 0.59
    }

    // ------------------------------------------------------------------
    // Turret servo (Turret.java)
    // ------------------------------------------------------------------
    public static final class Turret {
        private Turret() {}

        public static final String NAME = "TurretTurnerServo";
        public static final Servo.Direction DIRECTION = Servo.Direction.FORWARD;

        // Servo positions (safe range from testing)
        // 5:1 reduction means 1 full turret turn (360°) = 1 full servo range (0.0 to 1.0)
        // Math: 360° total / 1.0 range = 36° per 0.1 servo step (or 360° * position)

        // Absolute structural safety limits calculated from system geometry:
        // Absolute Min: 0.23 servo = 82.8° (Lower bound)
        // Absolute Max: 0.78 servo = 280.8° (Upper bound)

        // Safe, balanced symmetrical programming bounds (95° travel each way from 180° center):
        // Center:  0.500 servo = 180.0° (Turret facing 6:00)
        // Min Cap: 0.236 servo = 85.0°  (180° - 95° | Safely above absolute 82.8°)
        // Max Cap: 0.764 servo = 275.0° (180° + 95° | Safely below absolute 280.8°)
        // Old Min: 0.35 servo = 126.0° (180° - 54° | Turret moved 1.8 hours toward 4:00)
        // Old Max: 0.65 servo = 234.0° (180° + 54° | Turret moved 1.8 hours toward 8:00)

        public static final double MIN_POSITION = 0.28; //new min .23 (82.8 degrees) , changed from 0.35, then changed from 0.23
        public static final double STRAIGHT_POSITION = 0.5; //(180 degrees)
        public static final double MAX_POSITION = 0.72; //New Max .78 (280.8 degrees), changed from 0.65, then changed from .78

        // Robot angles in degrees: 0 = intake, 180 = straight ahead for aiming
        public static final double STRAIGHT_DEGREES = 180.0;
        public static final double MAX_OFFSET_DEGREES = 80.0; // set to 80, was 95
        public static final double MIN_DEGREES = STRAIGHT_DEGREES - MAX_OFFSET_DEGREES;
        public static final double MAX_DEGREES = STRAIGHT_DEGREES + MAX_OFFSET_DEGREES;
    }

    // ------------------------------------------------------------------
    // Conveyors that move elements through the robot
    // ------------------------------------------------------------------
    public static final class MoveToLauncher {
        private MoveToLauncher() {}

        public static final String NAME = "MoveToLauncherMotor";
        public static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.REVERSE;
        public static final DcMotor.ZeroPowerBehavior ZERO_POWER_BEHAVIOR = DcMotor.ZeroPowerBehavior.BRAKE;
        public static final double RUN_POWER = 0.75; // power while a bumper is held in BioBuzzTeleop (negative for reverse)
    }

    /** Gate that opens to drop elements into the flower (FlowerScoringServo.java). */
    public static final class FlowerScoring {
        private FlowerScoring() {}

        public static final String NAME = "FlowerScoringServo";
        public static final Servo.Direction DIRECTION = Servo.Direction.FORWARD;

        public static final double MIN_POSITION = 0.0;
        public static final double MAX_POSITION = 1.0;

        public static final double CLOSED_POSITION = 0.5;
        public static final double OPEN_POSITION = 0.8;
    }

    /** HuskyLens counting balls between the intake and the first mover (FlingyMag.java). */
    public static final class HuskyLens {
        private HuskyLens() {}

        public static final String NAME = "HuskyLens";

        // IDs match the order the colors were trained on the camera
        public static final int YELLOW_ID = 1;
        public static final int RED_ID = 2;
        public static final int BLUE_ID = 3;

        public static final int FRAME_WIDTH = 320;
        public static final int FRAME_HEIGHT = 240;
        public static final int CENTER_X = 160;

        public static final double READ_INTERVAL_MS = 50;


        // Ball counting in the camera view (FlingyMag). Touching balls of one color merge into one
        // box, so the count is box width / one ball's width. Measure with the "camera box widths"
        // telemetry line: put ONE pollen in the view and copy the width here.
        public static final double SINGLE_BALL_WIDTH_PX = 60; // PLACEHOLDER: measure on the robot
        public static final int MIN_BLOCK_WIDTH_PX = 15;      // smaller boxes are ignored as specks. Tune.
        public static final int MAX_BALLS_IN_VIEW = 3;        // the spot between intake and first mover holds 3
    }

    /** AprilTag webcam (TagSight.java). */
    public static final class Webcam {
        private Webcam() {}

        public static final String NAME = "Webcam 1";

        public static final int FRAME_WIDTH = 1280;
        public static final int FRAME_HEIGHT = 800;
    }

    /** Color/distance sensors that identify the elements in the magazine (FlingyMag.java). */
    public static final class FlingyMag {
        private FlingyMag() {}

        public static final String INTAKE_SENSOR_RIGHT_NAME = "IntakeSensorRight";
        public static final String INTAKE_SENSOR_LEFT_NAME  = "IntakeSensorLeft";
        public static final String LAUNCHER_SENSOR_NAME     = "LauncherSensor";


        // Pollen count LEDs: [LED 1][LED 2]. See FlingyMag for the color code.
        public static final String COUNT_LED_1_NAME = "LauncherSpeedLED"; // PLACEHOLDER: match the robot configuration
        public static final String COUNT_LED_2_NAME = "TurretTargetLED"; // PLACEHOLDER: match the robot configuration

        public static final double COUNT_INTERVAL_SECONDS = 0.25; // how often the count reads all sensors + camera
        public static final int MATCHING_READS = 2;               // same result this many times in a row before the LEDs change
        public static final int MAX_BALLS = 4;                    // more than this inside = error (both LEDs red)
    }

}