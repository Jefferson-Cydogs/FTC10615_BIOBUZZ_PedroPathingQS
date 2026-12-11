package org.firstinspires.ftc.teamcode.cydogs.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.cydogs.chassis.BioBuzzRobotChassis;
import org.firstinspires.ftc.teamcode.cydogs.components.FlingyMag;
import org.firstinspires.ftc.teamcode.cydogs.components.FlowerRampServo;
import org.firstinspires.ftc.teamcode.cydogs.components.FlowerScoringServo;
import org.firstinspires.ftc.teamcode.cydogs.components.FlowerSlider;
import org.firstinspires.ftc.teamcode.cydogs.components.Intake;
import org.firstinspires.ftc.teamcode.cydogs.components.LaunchGate;
import org.firstinspires.ftc.teamcode.cydogs.components.Launcher;
import org.firstinspires.ftc.teamcode.cydogs.components.LauncherSizeServo;
import org.firstinspires.ftc.teamcode.cydogs.components.LoaderServo;
import org.firstinspires.ftc.teamcode.cydogs.components.MoveToLauncherMotor;
import org.firstinspires.ftc.teamcode.cydogs.components.Turret;
import org.firstinspires.ftc.teamcode.cydogs.chassis.BeethovenHardware;
import org.firstinspires.ftc.teamcode.cydogs.core.EventTracker;
import org.firstinspires.ftc.teamcode.cydogs.vision.Aimer;
import org.firstinspires.ftc.teamcode.cydogs.vision.TagSight;
//Adding for aimer logic
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.pedro.Constants;


/**
 * Common teleop for both alliances. It has no @TeleOp annotation, so it does not show up on the
 * Driver Hub. Use BioBuzzTeleopRED or BioBuzzTeleopBLUE, which pass in the alliance.
 */
public abstract class BioBuzzTeleop extends LinearOpMode {


    // How far a trigger must be pulled to count as "pressed"
    private static final double TRIGGER_THRESHOLD = 0.4;

    // How much each gamepad1 stick click moves the launcher size servo (servo position, 0 to 1)
    private static final double LAUNCHER_SIZE_STEP = 0.01;

    // Sensing: how often the sensors are read when idle, and while gamepad2's right bumper is held.
    // MANUAL_OVERRIDE_SECONDS: how long a manual Pollen/Nectar press pauses the launcher-size sensing.
    private static final double SENSE_INTERVAL_SECONDS = 0.25;
    private static final double HELD_SENSE_INTERVAL_SECONDS = 0.1;
    private static final double MANUAL_OVERRIDE_SECONDS = 5.0;

    // Auto-feed: each pulse runs moveToLauncher this long, then the sensors are checked again.
    // After MAX_FEED_PULSES in a row (20 x 0.1 s = 2 s) with the ball still not at launch, it stops.
    private static final double FEED_PULSE_SECONDS = 0.1;
    private static final int MAX_FEED_PULSES = 20;

    /** declare variables here */
    private BioBuzzRobotChassis Wheels;

    private Intake IggyTheIntake;
    private Launcher LarryTheLauncher;
    private LoaderServo LanceTheLoaderServo;
    private LaunchGate GretaTheLaunchGate;
    private LauncherSizeServo LauncherSize;
    private FlowerRampServo FlowerRamp;
    private FlowerSlider FrankTheFlowerSlider;
    private FlowerScoringServo FinnTheFlowerScoringServo;

    private MoveToLauncherMotor moveToLauncherMotor;

    private FlingyMag flingyMag;

    private ElapsedTime currentTimer;
    private ElapsedTime matchTimer;
    private EventTracker eventTracker;

    private Aimer myTurret;
    private PinpointLocalizer localizer;

    // The alliance this teleop is running for (set by BioBuzzTeleopRED / BioBuzzTeleopBLUE)
    private final TagSight.Alliance alliance;

    private boolean isLauncherAtSpeed = false;

    // Driver's sensing switch: gamepad1 D-pad left = off, D-pad right = on. Starts off.
    // OFF means no sensors are used at all: no size sensing, no blocking, no auto-feed.
    private boolean launchSensingOn = false;

    // Launcher-size sensing stays paused until currentTimer reaches this time
    // (set by a manual Pollen/Nectar press on gamepad2). Does not affect blocking or auto-feed.
    private double sensingPausedUntil = 0;

    // Latest sensor results and when the sensors are next due to be read
    private boolean launchSpotOccupied = false;
    private boolean nextSpotOccupied = false;
    private double nextSensorPassAt = 0;
    private double lastSensorPassMs = 0;

    // Auto-feed state
    private boolean feedPulsing = false;
    private double feedPulseEndsAt = 0;
    private int feedPulseCount = 0;
    private String feedStatus = "IDLE";

    // Shot waiting for the launch gate to finish opening before the loader pushes the ball
    private boolean shotPending = false;



    protected BioBuzzTeleop(TagSight.Alliance alliance)
    {
        this.alliance = alliance;
    }

    @Override
    public void runOpMode()
    {
        /** Execute initialization actions here */

        constructDevices();
        initializeDevices();
        initializePositions();
        currentTimer = new ElapsedTime();
        matchTimer = new ElapsedTime();
        eventTracker = new EventTracker();

        waitForStart();

        matchTimer.reset();

        while (opModeIsActive()) {
            /** Execute OpMode actions here */
            Wheels.OptimizedTeleopDrive();
            manageDriverControls();
            manageManipulatorControls();

            // Opens the gate / fires a waiting shot, then returns the loader to Load when its hold is up.
            // Runs BEFORE manageMoveToLauncher() so the feeder stops in the same loop the flipper goes up.
            manageShot();
            LanceTheLoaderServo.Update();

            manageSensorPass();
            manageMoveToLauncher();
            flingyMag.Update();   // pollen count LEDs (reads on its own timer, even with sensors OFF)

            LarryTheLauncher.Update();
            isLauncherAtSpeed = LarryTheLauncher.IsLauncherAtSpeed();
            feedTurretPose();
            myTurret.update();

            if (eventTracker.doEvent("Telemetry",currentTimer.seconds(),0.5)) {

                telemetry.addData("launcher target %:", LarryTheLauncher.GetTargetLaunchPercent());
                telemetry.addData("launcher actual %:", LarryTheLauncher.GetLaunchVelocityPercent());
                telemetry.addData("is launcher at speed:", isLauncherAtSpeed);
                telemetry.addData("launch gate:", GretaTheLaunchGate.GetStatus());
                telemetry.addData("magazine:", flingyMag.GetMagazineStatus());
                //telemetry.addData("camera box widths:", flingyMag.GetCameraBlockWidths());   // for tuning SINGLE_BALL_WIDTH_PX
                //telemetry.addData("count pass ms:", flingyMag.GetLastCountPassMs());
                //telemetry.addData("launcher size servo:", String.format("%.2f", LauncherSize.GetPosition()));
                //telemetry.addData("launch sensing", sensingStatus());
                //telemetry.addData("feed assist", feedStatus);
                //telemetry.addData("launcher sensor last saw:", flingyMag.flingyReady);
                //telemetry.addData("next sensor last saw:", flingyMag.flingyNext);
                //telemetry.addData("last sensor pass ms:", lastSensorPassMs);
                // TEMP: vision debugging (remove when search is fixed)
                //telemetry.addData("tag seen", myTurret.getEyes().hasTarget);
                //telemetry.addData("range (in.)", "%.1f", myTurret.getEyes().rangeInches);
                //telemetry.addData("bearing", "%.1f", myTurret.getEyes().bearingDegrees);
                //telemetry.addData("turret deg", "%.1f", myTurret.getTurret().getTurretDegrees());
                //telemetry.addData("mode", myTurret.getMode());

                if (LarryTheLauncher.IsRunning() && myTurret.getEyes().hasTarget) {
                    double range = myTurret.getEyes().rangeInches;
                    if (range > 62) {
                        LarryTheLauncher.StartDistantLauncher();
                    } else if (range < 58) {
                        LarryTheLauncher.StartLauncher();
                    }
                    // Between 58 and 62, or with no tag in view, keep whatever speed it already has.
                }

                telemetry.update();
            }
        }

        myTurret.close();
    }

    /*
     CONTROLS

     Gamepad 1 (driver)
       Left stick             Slow Drive (Forward / Backwards / Left Strafe / Right Strafe)
       Right stick            Fast Drive (Forward / Backwards / Left Strafe / Right Strafe)
       Left Bumper            Slow Rotate Left
       Left Trigger           Fast Rotate Left
       Right Bumper           Slow Rotate Right
       Right Trigger          Slow Rotate Right
       D-pad up / down        Launcher target speed + / - (1% per press)
       D-pad left             Sensors OFF (emergency: everything manual, no blocking, no auto-feed)
       D-pad right            Sensors ON
       Right stick click      Launcher size servo +0.01 (also pauses size sensing for 5 seconds)
       Left stick click       Launcher size servo -0.01 (also pauses size sensing for 5 seconds)
       Triangle               Turret preset: straight (180°)
       Circle                 Turret preset: 150°
       Square                 Turret preset: 210°
       Cross (X)              Turret search (sweeps until it sees a tag, then centers on it)

     Gamepad 2 (manipulator)
       Right trigger (hold)   Intake in
       Left trigger (hold)    Intake backwards
       Right bumper (hold)    moveToLauncherMotor forward (blocked while a ball is at launch, sensors ON)
       Left bumper (hold)     moveToLauncherMotor reverse
                              Both bumpers are ignored while the flipper (loader) is up, even with
                              sensors OFF: the feeder is always off during a launch push.
       Triangle               Launcher on
       Cross (X)              Launcher off
       Circle (one push)      Shoot: launch gate opens (0.1 s wait only if it was closed), then the
                              loader goes to Launch and right back to Load. The gate closes 3 s
                              after the last shot.
       D-pad left             Launcher size: Pollen (also pauses size sensing for 5 seconds)
       D-pad right            Launcher size: Nectar (also pauses size sensing for 5 seconds)
       D-pad up               Flower ramp up
       D-pad down             Flower ramp down

     Pollen count LEDs [1][2]: blue/off = 1, green/off = 2, green/blue = 3, green/green = 4,
     red/red = nectar inside or 5 balls. Always on, even with sensors OFF.

     With sensors ON and no bumper held: if a ball is in the Next spot and none at Launch, the
     move-to-launcher motor pulses 0.1 s at a time (checking the sensors between pulses) until
     the ball reaches Launch.
    */
    private void manageDriverControls()
    {
        if(gamepad1.dpadUpWasPressed()) {
            LarryTheLauncher.IncreaseLaunchPercent();
        }
        else if(gamepad1.dpadDownWasPressed()) {
            LarryTheLauncher.DecreaseLaunchPercent();
        }

        // ----- Sensors switch: left = off, right = on -----
        if(gamepad1.dpadLeftWasPressed()) {
            launchSensingOn = false;
        }
        else if(gamepad1.dpadRightWasPressed()) {
            launchSensingOn = true;
            sensingPausedUntil = 0;   // turning it on also cancels any manual-override pause
            nextSensorPassAt = 0;     // read the sensors right away
            feedPulseCount = 0;       // and let a capped auto-feed try again
        }

        // ----- Launcher size fine adjust: right stick click = up, left stick click = down -----
        // Also pauses the size sensing for a few seconds so the sensors don't overwrite the adjustment.
        if(gamepad1.rightStickButtonWasPressed()) {
            LauncherSize.IncrementPosition(LAUNCHER_SIZE_STEP);
            sensingPausedUntil = currentTimer.seconds() + MANUAL_OVERRIDE_SECONDS;
        }
        else if(gamepad1.leftStickButtonWasPressed()) {
            LauncherSize.DecrementPosition(LAUNCHER_SIZE_STEP);
            sensingPausedUntil = currentTimer.seconds() + MANUAL_OVERRIDE_SECONDS;
        }

        if(gamepad1.triangleWasPressed()) {
            myTurret.preset(BeethovenHardware.Turret.STRAIGHT_DEGREES);
        }
        else if(gamepad1.circleWasPressed()) {
            myTurret.preset(152);
        }
        else if(gamepad1.squareWasPressed()) {
            myTurret.preset(208);
        }
        else if(gamepad1.crossWasPressed()) {
            myTurret.search4();
        }

    }

    private void manageManipulatorControls()
    {
        // ----- Intake: hold right trigger = in, hold left trigger = backwards -----
        if(gamepad2.right_trigger > TRIGGER_THRESHOLD) {
            IggyTheIntake.RunIntake();
        }
        else if(gamepad2.left_trigger > TRIGGER_THRESHOLD) {
            IggyTheIntake.ReverseIntake();
        }
        else {
            IggyTheIntake.StopIntake();
        }

        // ----- Launcher size, manual: also pauses the size sensing for a few seconds -----
    /*    if(gamepad2.dpadLeftWasPressed()) {
            LauncherSize.SetPollen();
            LarryTheLauncher.StartLauncher();
            sensingPausedUntil = currentTimer.seconds() + MANUAL_OVERRIDE_SECONDS;
        }
        else if(gamepad2.dpadRightWasPressed()) {
            LauncherSize.SetNectar();
            LarryTheLauncher.StartLauncherNectar();
            sensingPausedUntil = currentTimer.seconds() + MANUAL_OVERRIDE_SECONDS;
        }  */

        // ----- Flower ramp: D-pad up = up, D-pad down = down -----
        if(gamepad2.dpadUpWasPressed()) {
            FlowerRamp.MoveUp();
        }
        else if(gamepad2.dpadDownWasPressed()) {
            FlowerRamp.MoveDown();
        }

        // (Move to launcher is handled in manageMoveToLauncher(), which needs the sensor results.)

        // ----- Launcher: triangle = on, cross = off -----
        if(gamepad2.triangleWasPressed()) {
            LarryTheLauncher.StartLauncher();
        }
        else if(gamepad2.crossWasPressed()) {
            LarryTheLauncher.StopLauncher();
        }

        if(gamepad2.dpadLeftWasPressed()) {
            myTurret.preset(208);
        } else if (gamepad2.dpadRightWasPressed()) {
            myTurret.preset(152);
        } else if (gamepad2.ps) {
            myTurret.preset(BeethovenHardware.Turret.STRAIGHT_DEGREES);
        } else if(gamepad2.squareWasPressed()) {
            myTurret.search4();
        }

        // ----- Shoot: one push of circle opens the gate; manageShot() fires once it is open -----
        if(gamepad2.circleWasPressed()) {
            GretaTheLaunchGate.OpenForShot();   // restarts the gate's 3 s hold even if already open
            shotPending = true;
        }
    }

    /**
     * Reads the sensors when they are due: every SENSE_INTERVAL_SECONDS, every
     * HELD_SENSE_INTERVAL_SECONDS while gamepad2's right bumper is held, right when that bumper
     * is first pressed, and right after each auto-feed pulse. Does nothing when sensing is off.
     *
     * Each pass reads the launcher sensor (one read when empty). It also sets the launcher
     * size (red/blue = Nectar, yellow = Pollen) when size sensing is active and the loader is
     * not mid-launch. The two intake sensors are read only when the launch spot is empty,
     * since "next" only matters then.
     */
    private void manageSensorPass()
    {
        if (!launchSensingOn) {
            return;
        }

        double now = currentTimer.seconds();

        if (gamepad2.rightBumperWasPressed()) {
            nextSensorPassAt = 0;   // fresh reading the moment the bumper goes down
        }
        if (now < nextSensorPassAt) {
            return;
        }

        ElapsedTime passTimer = new ElapsedTime();

        launchSpotOccupied = flingyMag.IsBallReadyForLaunch();

        if (launchSpotOccupied && isSizeSensingActive() && !LanceTheLoaderServo.IsLaunching()) {
            String color = flingyMag.flingyReady;
            if (color.equals("red") || color.equals("blue")) {
                LauncherSize.SetNectar();
                LarryTheLauncher.StartLauncherNectar();
            }
            else if (color.equals("yellow")) {
                LauncherSize.SetPollen();
                LarryTheLauncher.StartLauncher();
            }
        }

        if (!launchSpotOccupied) {
            nextSpotOccupied = flingyMag.IsBallInMidPosition();
        }

        lastSensorPassMs = passTimer.milliseconds();
        nextSensorPassAt = now + (gamepad2.right_bumper ? HELD_SENSE_INTERVAL_SECONDS : SENSE_INTERVAL_SECONDS);
    }

    /**
     * Decides the move-to-launcher motor power every loop.
     *   Flipper up:            always OFF, no matter what (sensors on or off, any bumper).
     *   Sensors OFF:           plain manual (right bumper forward, left bumper reverse).
     *   Left bumper:           reverse (only blocked while the flipper is up).
     *   Right bumper:          forward, unless a ball is at the launch spot (then blocked).
     *   No bumper:             auto-feed in 0.1 s pulses while a ball is in Next and none at Launch.
     */
    private void manageMoveToLauncher()
    {
        double now = currentTimer.seconds();
        boolean forward = gamepad2.right_bumper;
        boolean reverse = gamepad2.left_bumper;

        // ----- Flipper up: feeder off, no matter what the manipulator does -----
        if (LanceTheLoaderServo.IsLaunching()) {
            feedPulsing = false;   // also cuts off an auto-feed pulse that was running
            moveToLauncherMotor.SetPower(0);
            feedStatus = "BLOCKED - flipper up";
            return;
        }

        // ----- Sensors off: fully manual -----
        if (!launchSensingOn) {
            feedPulsing = false;
            feedPulseCount = 0;
            if (forward) {
                moveToLauncherMotor.SetPower(BeethovenHardware.MoveToLauncher.RUN_POWER);
            }
            else if (reverse) {
                moveToLauncherMotor.SetPower(-BeethovenHardware.MoveToLauncher.RUN_POWER);
            }
            else {
                moveToLauncherMotor.SetPower(0);
            }
            feedStatus = "OFF - sensors not used";
            return;
        }

        // ----- Manual reverse: allowed (the flipper check above already ran) -----
        if (reverse) {
            feedPulsing = false;
            moveToLauncherMotor.SetPower(-BeethovenHardware.MoveToLauncher.RUN_POWER);
            feedStatus = "MANUAL REVERSE";
            return;
        }

        // ----- Manual forward: blocked while a ball is at the launch spot -----
        if (forward) {
            feedPulsing = false;
            if (launchSpotOccupied) {
                moveToLauncherMotor.SetPower(0);
                feedStatus = "BLOCKED - ball at launch";
            }
            else {
                moveToLauncherMotor.SetPower(BeethovenHardware.MoveToLauncher.RUN_POWER);
                feedStatus = "MANUAL FEED";
            }
            return;
        }

        // ----- No bumper held: auto-feed -----
        if (feedPulsing) {
            if (now < feedPulseEndsAt) {
                feedStatus = "AUTO-FEEDING";
                return;   // motor is already running for this pulse
            }
            // Pulse is over: stop, then look again right away
            moveToLauncherMotor.SetPower(0);
            feedPulsing = false;
            nextSensorPassAt = 0;
            feedStatus = "CHECKING";
            return;
        }

        moveToLauncherMotor.SetPower(0);

        if (!launchSpotOccupied && nextSpotOccupied) {
            if (feedPulseCount >= MAX_FEED_PULSES) {
                feedStatus = "STOPPED - ball not reaching launch (jam?). Driver D-pad left = sensors off";
                return;
            }
            moveToLauncherMotor.SetPower(BeethovenHardware.MoveToLauncher.RUN_POWER);
            feedPulsing = true;
            feedPulseEndsAt = now + FEED_PULSE_SECONDS;
            feedPulseCount++;
            feedStatus = "AUTO-FEEDING";
        }
        else {
            feedPulseCount = 0;   // nothing to feed, or the ball made it: start counting fresh
            feedStatus = launchSpotOccupied ? "IDLE - ball at launch" : "IDLE";
        }
    }

    /**
     * Runs the launch gate and fires a waiting shot. A circle press opens the gate (or keeps it
     * open) and sets shotPending. As soon as the gate is fully open, the loader pushes the ball.
     * If the gate was already open, that happens in the same loop as the press (no delay).
     */
    private void manageShot()
    {
        GretaTheLaunchGate.Update();

        if (shotPending && GretaTheLaunchGate.IsOpen()) {
            LanceTheLoaderServo.LaunchOnce();   // ignored if a push is already in progress
            shotPending = false;
        }
    }

    /** True when the driver has sensing on AND no manual-override pause is running (size sensing only). */
    private boolean isSizeSensingActive()
    {
        return launchSensingOn && currentTimer.seconds() >= sensingPausedUntil;
    }

    /** Text for the telemetry line that says whether the sensors are being used. */
    private String sensingStatus()
    {
        if (!launchSensingOn) {
            return "OFF (driver) - sensors not used, everything manual";
        }
        double secondsLeft = sensingPausedUntil - currentTimer.seconds();
        if (secondsLeft > 0) {
            return String.format("ON - size sensing paused by manual override, resumes in %.1f s", secondsLeft);
        }
        return "ON";
    }

    private void feedTurretPose()
    {
        localizer.update();
        Pose p = localizer.pose();
        myTurret.updateRobotPose(p.x(), p.y(), p.heading());
    }

    private void constructDevices()
    {
        Wheels = new BioBuzzRobotChassis(this);

        IggyTheIntake = new Intake(this);
        LarryTheLauncher = new Launcher(this);
        LanceTheLoaderServo = new LoaderServo(this);
        GretaTheLaunchGate = new LaunchGate(this);
        // FrankTheFlowerSlider = new FlowerSlider(this);
        // FinnTheFlowerScoringServo = new FlowerScoringServo(this);
        myTurret = new Aimer(this, alliance);
        LauncherSize = new LauncherSizeServo(this);
        FlowerRamp = new FlowerRampServo(this);
        moveToLauncherMotor = new MoveToLauncherMotor(this);

        flingyMag = new FlingyMag(this);

        //adding for aimer logic:
        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        //localizer.setPose(new Pose(0, 0));   // any start is fine, only the CHANGE in pose matters
    }

    private void initializeDevices()
    {
        Wheels.InitializeChassisTeleop(BeethovenHardware.Drive.HIGH_SPEED, BeethovenHardware.Drive.LOW_SPEED, BeethovenHardware.Drive.ROTATE_SPEED);

        IggyTheIntake.Initialize();
        LarryTheLauncher.Initialize();
        LanceTheLoaderServo.Initialize();
        GretaTheLaunchGate.Initialize();
        LauncherSize.Initialize();
        FlowerRamp.Initialize();
        moveToLauncherMotor.Initialize();

        // initializeDevices(): runs once, before waitForStart()
        localizer.setPose(new Pose(0, 0));
        localizer.update();

        // FlingyMag has no Initialize(); its sensors, camera and LEDs are ready once constructed.

        // FrankTheFlowerSlider.Initialize();
        // FinnTheFlowerScoringServo.Initialize();
    }

    private void initializePositions()
    {
        // The loader no longer gets Load() every loop, so start it in the Load position.
        LanceTheLoaderServo.Load();
        GretaTheLaunchGate.Close();
        LauncherSize.SetPollen();
    }
}