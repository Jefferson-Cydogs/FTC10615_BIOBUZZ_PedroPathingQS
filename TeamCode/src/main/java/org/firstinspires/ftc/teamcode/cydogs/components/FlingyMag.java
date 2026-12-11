package org.firstinspires.ftc.teamcode.cydogs.components;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.cydogs.basedevices.BaseColorSensor;
import org.firstinspires.ftc.teamcode.cydogs.basedevices.BaseLED;
import org.firstinspires.ftc.teamcode.cydogs.chassis.BeethovenHardware;
import org.firstinspires.ftc.teamcode.cydogs.core.TargetColor;

/**
 * FlingyMag - the "magazine": everything that knows which balls are inside the robot.
 *
 * Ball spots, from the intake to the launcher:
 *   Camera view   HuskyLens, between the intake and the first mover. Up to 3 balls.
 *   Next spot     the two intake color sensors (left and right look at the SAME ball).
 *   Launch spot   the launcher color sensor.
 * The camera view does not overlap the color sensors, so a ball is never counted twice.
 *
 * Two LEDs show the pollen count:
 *   0 pollen   [off  ][off  ]
 *   1 pollen   [blue ][off  ]
 *   2 pollen   [green][off  ]
 *   3 pollen   [green][blue ]
 *   4 pollen   [green][green]
 *   ERROR      [red  ][red  ]   a nectar (red or blue) is anywhere inside, OR there are 5 balls
 *                               (2 at the color sensors and 3 in the camera view).
 *
 * The camera counts touching pollen from the width of the yellow box it sees, because the
 * HuskyLens often merges touching balls of the same color into one box. Tune
 * BeethovenHardware.HuskyLens.SINGLE_BALL_WIDTH_PX with GetCameraBlockWidths() in telemetry.
 *
 * Usage:
 *   1. new FlingyMag(this)   in constructDevices(). There is no Initialize().
 *   2. Update()              EVERY loop. It only reads the sensors every COUNT_INTERVAL_SECONDS,
 *                            and the LEDs only change after MATCHING_READS identical results in
 *                            a row, so they don't flicker while balls are moving.
 *   IsBallReadyForLaunch() and IsBallInMidPosition() still work as before (fresh reads).
 *
 * If the HuskyLens or an LED is missing from the robot configuration, FlingyMag still works
 * without it (no camera = camera counts 0; no LEDs = nothing to light). The status text says so.
 */
public class FlingyMag {

    /** Result code for an error (nectar inside, or too many balls). 0 to 4 = pollen count. */
    public static final int ERROR = -1;

    public BaseColorSensor ball0ScannerRight;
    public BaseColorSensor ball0ScannerLeft;
    public BaseColorSensor ball0ScannerMid;
    public String flingyReady = "none";   // what the launcher sensor sees
    public String flingyNext = "none";    // what the intake sensors see (left and right combined)

    // What each intake sensor saw the last time it was read
    private String leftColor = "none";
    private String rightColor = "none";

    // Camera and LEDs. Null when not found in the robot configuration.
    private HuskyLens huskyLens;
    private BaseLED countLed1;
    private BaseLED countLed2;

    // Results of the latest count pass (for telemetry)
    private int sensorPollen = 0;        // pollen at the two color-sensor spots (0 to 2)
    private int sensorBalls = 0;         // balls of any color at the two color-sensor spots (0 to 2)
    private int cameraPollen = 0;        // pollen in the camera view (0 to 3)
    private boolean cameraNectar = false;
    private String errorReason = "";
    private String cameraBlockWidths = "";
    private double lastCountPassMs = 0;

    // Timing and flicker filter
    private final ElapsedTime countTimer = new ElapsedTime();
    private int lastResult = 0;          // result of the latest pass
    private int matchCount = 0;          // how many passes in a row gave lastResult
    private int shownResult = 0;         // what the LEDs are showing now

    // Constructor: creates the color sensors, and the camera and LEDs if they are configured
    public FlingyMag(OpMode opMode)
    {
        ball0ScannerRight = new BaseColorSensor(opMode,BeethovenHardware.FlingyMag.INTAKE_SENSOR_RIGHT_NAME);
        ball0ScannerLeft = new BaseColorSensor(opMode,BeethovenHardware.FlingyMag.INTAKE_SENSOR_LEFT_NAME);
        ball0ScannerMid = new BaseColorSensor(opMode,BeethovenHardware.FlingyMag.LAUNCHER_SENSOR_NAME);

        try {
            huskyLens = opMode.hardwareMap.get(HuskyLens.class, BeethovenHardware.HuskyLens.NAME);
            huskyLens.selectAlgorithm(HuskyLens.Algorithm.COLOR_RECOGNITION);
        } catch (IllegalArgumentException e) {
            huskyLens = null;   // not in the robot configuration
        }

        try {
            countLed1 = new BaseLED(opMode.hardwareMap, BeethovenHardware.FlingyMag.COUNT_LED_1_NAME);
        } catch (IllegalArgumentException e) {
            countLed1 = null;
        }
        try {
            countLed2 = new BaseLED(opMode.hardwareMap, BeethovenHardware.FlingyMag.COUNT_LED_2_NAME);
        } catch (IllegalArgumentException e) {
            countLed2 = null;
        }

        showOnLeds(0);   // start with both LEDs off
    }

    // ---------- Public ----------

    /**
     * Call every loop. Every COUNT_INTERVAL_SECONDS it reads all three color sensors and the
     * camera, works out the pollen count (or an error), and updates the LEDs once the same
     * result has come up MATCHING_READS times in a row.
     */
    public void Update()
    {
        if (countTimer.seconds() < BeethovenHardware.FlingyMag.COUNT_INTERVAL_SECONDS) {
            return;
        }
        countTimer.reset();
        ElapsedTime passTimer = new ElapsedTime();

        IdentifyAll();
        readCamera();
        int result = countResult();

        // Flicker filter: only change the LEDs when the result holds steady
        if (result == lastResult) {
            matchCount++;
        } else {
            lastResult = result;
            matchCount = 1;
        }
        if (matchCount >= BeethovenHardware.FlingyMag.MATCHING_READS && result != shownResult) {
            showOnLeds(result);
        }

        lastCountPassMs = passTimer.milliseconds();
    }

    /** Pollen count the LEDs are showing (0 to 4), or ERROR. */
    public int GetPollenCount()
    {
        return shownResult;
    }

    /** True while the LEDs are showing the error (both red). */
    public boolean IsError()
    {
        return shownResult == ERROR;
    }

    /** One line for telemetry, e.g. "3 pollen (sensors 1 + camera 2)" or "ERROR - nectar inside". */
    public String GetMagazineStatus()
    {
        String text;
        if (shownResult == ERROR) {
            text = "ERROR - " + errorReason;
        } else {
            text = shownResult + " pollen (sensors " + sensorPollen + " + camera " + cameraPollen + ")";
        }
        if (huskyLens == null) {
            text += " [camera not configured]";
        }
        if (countLed1 == null || countLed2 == null) {
            text += " [count LED not configured]";
        }
        return text;
    }

    /** Width in pixels of every yellow box the camera saw on the last pass, for tuning SINGLE_BALL_WIDTH_PX. */
    public String GetCameraBlockWidths()
    {
        return cameraBlockWidths.isEmpty() ? "none" : cameraBlockWidths;
    }

    /** How long the last count pass took, in milliseconds (to watch loop time). */
    public double GetLastCountPassMs()
    {
        return lastCountPassMs;
    }

    /** Reads all three sensors and updates flingyReady and flingyNext. */
    public void IdentifyAll()
    {
        IdentifyLauncher();
        IdentifyRight();
        IdentifyLeft();
    }

    /**
     * True if the launcher sensor sees a ball of any color (yellow, red or blue).
     * Reads only the launcher sensor, fresh, each time it is called.
     */
    public boolean IsBallReadyForLaunch()
    {
        IdentifyLauncher();
        return !flingyReady.equals("none");
    }

    /**
     * True if either intake sensor sees a ball of any color.
     * Reads only the two intake sensors, fresh, each time it is called.
     */
    public boolean IsBallInMidPosition()
    {
        IdentifyRight();
        IdentifyLeft();
        return !flingyNext.equals("none");
    }

    // ---------- Private: counting ----------

    /**
     * Uses the latest sensor and camera readings to return the pollen count (0 to 4), or ERROR.
     * Also fills in sensorPollen, sensorBalls and errorReason.
     */
    private int countResult()
    {
        sensorPollen = 0;
        sensorBalls = 0;
        boolean nectarInside = cameraNectar;

        // Launch spot: one sensor, one ball
        if (!flingyReady.equals("none")) {
            sensorBalls++;
            if (flingyReady.equals("yellow")) {
                sensorPollen++;
            } else {
                nectarInside = true;
            }
        }

        // Next spot: left and right sensors look at the same ball. Nectar on either one counts.
        if (isNectar(leftColor) || isNectar(rightColor)) {
            sensorBalls++;
            nectarInside = true;
        } else if (leftColor.equals("yellow") || rightColor.equals("yellow")) {
            sensorBalls++;
            sensorPollen++;
        }

        if (nectarInside) {
            errorReason = "nectar inside";
            return ERROR;
        }
        // No nectar, so every ball in the camera view is pollen
        if (sensorBalls + cameraPollen > BeethovenHardware.FlingyMag.MAX_BALLS) {
            errorReason = "too many balls (" + (sensorBalls + cameraPollen) + ")";
            return ERROR;
        }
        errorReason = "";
        return sensorPollen + cameraPollen;
    }

    /** Reads the camera once and sets cameraPollen, cameraNectar and cameraBlockWidths. */
    private void readCamera()
    {
        cameraPollen = 0;
        cameraNectar = false;
        cameraBlockWidths = "";

        if (huskyLens == null) {
            return;
        }

        for (HuskyLens.Block block : huskyLens.blocks()) {
            if (block.width < BeethovenHardware.HuskyLens.MIN_BLOCK_WIDTH_PX) {
                continue;   // too small to be a ball: ignore specks
            }
            if (block.id == BeethovenHardware.HuskyLens.YELLOW_ID) {
                cameraPollen += ballsInBlock(block);
                cameraBlockWidths += block.width + " ";
            } else if (block.id == BeethovenHardware.HuskyLens.RED_ID
                    || block.id == BeethovenHardware.HuskyLens.BLUE_ID) {
                cameraNectar = true;
            }
        }

        // The view only holds MAX_BALLS_IN_VIEW, so a bigger estimate is a measuring error
        cameraPollen = Math.min(cameraPollen, BeethovenHardware.HuskyLens.MAX_BALLS_IN_VIEW);
    }

    /** How many balls one camera box holds, from its width (touching balls merge into one box). */
    private int ballsInBlock(HuskyLens.Block block)
    {
        int balls = (int) Math.round(block.width / BeethovenHardware.HuskyLens.SINGLE_BALL_WIDTH_PX);
        return Math.max(1, balls);
    }

    /** Sets both LEDs for a result: 0 to 4 pollen, or ERROR. */
    private void showOnLeds(int result)
    {
        shownResult = result;
        if (countLed1 == null || countLed2 == null) {
            return;
        }

        switch (result) {
            case ERROR: countLed1.setRed();   countLed2.setRed();   break;
            case 1:     countLed1.setWhite();  countLed2.setOff();   break;
            case 2:     countLed1.setGreen(); countLed2.setOff();   break;
            case 3:     countLed1.setGreen(); countLed2.setWhite();  break;
            case 4:     countLed1.setGreen(); countLed2.setGreen(); break;
            default:    countLed1.setOff();   countLed2.setOff();   break;   // 0 pollen
        }
    }

    private boolean isNectar(String color)
    {
        return color.equals("red") || color.equals("blue");
    }

    // ---------- Private: one method per sensor ----------

    private void IdentifyLauncher()
    {
        flingyReady = readColor(ball0ScannerMid);
    }

    private void IdentifyRight()
    {
        rightColor = readColor(ball0ScannerRight);
        updateNext();
    }

    private void IdentifyLeft()
    {
        leftColor = readColor(ball0ScannerLeft);
        updateNext();
    }

    // ---------- Private: helpers ----------

    /** Reads one sensor once and returns "yellow", "red", "blue" or "none". */
    private String readColor(BaseColorSensor sensor)
    {
        TargetColor color = sensor.ReadArtifactColor();
        if (color == null)
        {
            return "none";
        }
        return color.name().toLowerCase();
    }

    /** Combines the two intake sensors into flingyNext (yellow wins, then red, then blue). */
    private void updateNext()
    {
        if (rightColor.equals("yellow") || leftColor.equals("yellow"))
        {
            flingyNext = "yellow";
        }
        else if (rightColor.equals("red") || leftColor.equals("red"))
        {
            flingyNext = "red";
        }
        else if (rightColor.equals("blue") || leftColor.equals("blue"))
        {
            flingyNext = "blue";
        }
        else
        {
            flingyNext = "none";
        }
    }
}