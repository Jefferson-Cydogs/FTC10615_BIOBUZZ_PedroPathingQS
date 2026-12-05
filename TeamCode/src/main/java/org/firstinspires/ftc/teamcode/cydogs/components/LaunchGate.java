package org.firstinspires.ftc.teamcode.cydogs.components;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.cydogs.basedevices.BaseServo;
import org.firstinspires.ftc.teamcode.cydogs.chassis.BeethovenHardware;

/**
 * LaunchGate - a servo gate that blocks balls from reaching the launcher by accident.
 *
 * It is a BaseServo, so it inherits Initialize and SetPosition. Its name, direction, limits,
 * positions and times come from BeethovenHardware.LaunchGate.
 *
 * The gate has no button of its own. A shot calls OpenForShot():
 *   - If the gate is CLOSED, it starts opening, and IsOpen() becomes true after OPEN_DELAY_SECONDS
 *     (time for the servo to physically swing out of the way).
 *   - If the gate is already open (or opening), it just stays open, with no extra delay.
 *   - Either way the hold timer restarts, so the gate closes OPEN_HOLD_SECONDS after the LAST shot.
 *
 * Usage: make a LaunchGate, call Initialize() once and Close() in initializePositions(),
 * call OpenForShot() when the driver shoots, and call Update() EVERY loop.
 * Wait for IsOpen() before pushing the ball into the launcher.
 */
public class LaunchGate extends BaseServo {

    // The gate is always in exactly one of these states.
    private enum State {
        CLOSED,     // blocking balls
        OPENING,    // commanded open, waiting OPEN_DELAY_SECONDS for the servo to get there
        OPEN        // fully open, a ball can pass
    }

    private State state = State.CLOSED;

    // Times the servo swinging open
    private final ElapsedTime openingTimer = new ElapsedTime();

    // Times how long the gate has been held open since the last shot
    private final ElapsedTime holdTimer = new ElapsedTime();

    // Sets up the servo using the settings in BeethovenHardware.LaunchGate
    public LaunchGate(OpMode opMode)
    {
        super(opMode, BeethovenHardware.LaunchGate.NAME, BeethovenHardware.LaunchGate.DIRECTION,
                BeethovenHardware.LaunchGate.MIN_POSITION, BeethovenHardware.LaunchGate.MAX_POSITION,
                BeethovenHardware.LaunchGate.STARTING_POSITION);
    }

    /** Closes the gate right now and cancels any open/hold timing. */
    public void Close()
    {
        SetPosition(BeethovenHardware.LaunchGate.CLOSED_POSITION);
        state = State.CLOSED;
    }

    /**
     * Call when the driver shoots. Opens the gate if it is closed (IsOpen() turns true after
     * OPEN_DELAY_SECONDS), and restarts the OPEN_HOLD_SECONDS countdown every time it is called.
     */
    public void OpenForShot()
    {
        if (state == State.CLOSED) {
            SetPosition(BeethovenHardware.LaunchGate.OPEN_POSITION);
            openingTimer.reset();
            state = State.OPENING;
        }
        holdTimer.reset();   // another shot inside the hold time starts the count over
    }

    public void OpenWithoutTimer()
    {
        SetPosition(BeethovenHardware.LaunchGate.OPEN_POSITION);
        state = State.OPEN;
    }

    /** Call every loop. Finishes the opening wait and closes the gate when the hold time is up. */
    public void Update()
    {
        if (state == State.OPENING
                && openingTimer.seconds() >= BeethovenHardware.LaunchGate.OPEN_DELAY_SECONDS) {
            state = State.OPEN;
        }

        if (state == State.OPEN
                && holdTimer.seconds() >= BeethovenHardware.LaunchGate.OPEN_HOLD_SECONDS) {
            Close();
        }
    }

    /** True when the gate is fully open and a ball can pass. */
    public boolean IsOpen()
    {
        return state == State.OPEN;
    }

    /** Gate state as text, for telemetry. */
    public String GetStatus()
    {
        if (state == State.OPEN) {
            double secondsLeft = BeethovenHardware.LaunchGate.OPEN_HOLD_SECONDS - holdTimer.seconds();
            return String.format("OPEN - closes in %.1f s", Math.max(0, secondsLeft));
        }
        return state.toString();
    }
}