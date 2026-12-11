package org.firstinspires.ftc.teamcode.cydogs.vision;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.cydogs.components.Turret;

/**
 * Aimer — decides how the turret looks each loop.
 * Modes:
 *   HOLD   — do not move the turret
 *   PRESET — look at a saved angle (degrees)
 *   TRACK  — if we see a good tag, center on it; if not, hold still
 *   SEARCH — sweep until a tag is found, then center
 * powerSave (default false):
 *   false — camera stays on (good for Init camera stream / simpler testing)
 *   true  — camera on only for TRACK/SEARCH; off for HOLD/PRESET
 * Call update() once every loop.
 * Use isLocked() before shooting.
 * Hardware names live inside TagSight and Turret (Webcam 1, turret).
 */
public class Aimer {

    public enum Mode {
        HOLD,
        PRESET,
        TRACK,
        SEARCH,
        SEARCH2,
        SEARCH3,
        SEARCH4
    }

    // How close to center counts as locked (degrees of bearing)
    private static final double LOCK_TOL_DEG = 3.0;

    // How hard to nudge toward the tag while tracking
    private static final double TRACK_GAIN = 0.15;

    // How far to move each loop while searching (turret degrees)
    private static final double SEARCH_STEP_DEG = 0.3;

    private final TagSight eyes;
    private final Turret turret;

    private Mode mode = Mode.HOLD;
    private double presetDegrees = 0.0;
    private double searchDirection = 1.0;

    /**
     * When true, camera is on only during TRACK/SEARCH.
     * When false (default), camera stays on so Init/stream and aiming are simple.
     */
    private boolean powerSave = false;

    // =====================================================================================
    // SEARCH2 for Aimer.java — paste-in blocks. Your existing code and comments stay as is.
    //
    // Idea: a tag sighting is an EVENT, not a state.
    //   SWEEP  → see a tag → PAUSE (hold still ~150 ms so the camera catches up)
    //   PAUSE  → AIM once at (turret angle + bearing), not a stream of small nudges
    //   VERIFY → ignore frames while the servo moves / stale frames arrive, then look:
    //              centered  → LOCKED
    //              off center→ aim again (and flip the sign if the last aim made it worse)
    //              not seen  → LOCAL search around where we were aiming
    //   LOCAL  → try a few small offsets either side, then give up and SWEEP again
    //   LOCKED → latched. A single missed frame does NOT unlock; ~300 ms with no tag does.
    // =====================================================================================

    // ---- SEARCH2 tuning ----
    /** Hold still this long after first seeing a tag (lets stale frames flush out). */
    private static final long S2_PAUSE_MS = 150;
    /** After any turret move, ignore the camera this long (servo travel + stale frames). */
    private static final long S2_SETTLE_MS = 200;
    /** After settling, how long to look for the tag before trying the local search. */
    private static final long S2_VERIFY_MS = 400;
    /** How many times we re-aim from a new bearing before switching to the local search. */
    private static final int S2_MAX_AIM_TRIES = 3;
    /** Tag missing this long while LOCKED = unlock and recover. */
    private static final long S2_UNLOCK_AFTER_MS = 300;
    /** Gentle correction while LOCKED (much smaller than TRACK_GAIN). */
    private static final double S2_LOCKED_GAIN = 0.05;
    /** While LOCKED, correct at most this often (bearing only updates once per camera frame). */
    private static final long S2_NUDGE_INTERVAL_MS = 100;
    /** Local search offsets (turret degrees) around where we last aimed. */
    private static final double[] S2_LOCAL_OFFSETS = {4, -4, 8, -8};
    /** Dwell at each local offset. Must be longer than S2_SETTLE_MS. */
    private static final long S2_LOCAL_DWELL_MS = 350;

    /** Last bearing at or beyond this (degrees) means the tag probably left the frame instead of
     *  being a dropped frame. TUNE: about 70% of the camera's half field of view. */
    private static final double S2_EDGE_BEARING_DEG = 12.0;
    /** Chase: how far to step each time (turret degrees) in the direction the tag left. */
    private static final double S2_CHASE_STEP_DEG = 6.0;
    /** Chase: dwell at each step before stepping again. Must be longer than S2_SETTLE_MS. */
    private static final long S2_CHASE_DWELL_MS = 300;
    /** Chase: give up after moving this far from where the chase started (turret degrees). */
    private static final double S2_CHASE_MAX_DEG = 40.0;
    private static final long S2_LOST_HOLD_MS = 1000;
    private static final double S2_FAST_GAIN = 0.5;
    /** Robot moved farther than this (inches) since the last sighting: the ghost is stale. */
    private static final double S2_MOVED_IN = 12.0;
    /** Robot turned more than this (degrees) since the last sighting: the ghost is stale. */
    private static final double S2_TURNED_DEG = 20.0;
    /**
     * Optional: rotate the turret by this multiple of the robot's turn since the last sighting,
     * so the ghost stays on the (world-fixed) hive. 0 = off. After testing, set to +1 or -1
     * (whichever makes the turret counter-rotate the right way).
     */
    private static final double S2_TURN_COMP = 0.0;

    private enum Search2State { SWEEP, PAUSE, VERIFY, LOCAL, LOCKED, STILL, CHASE }

    // ---- SEARCH3: sweep → aim once → hold until robot moves ----
    private enum Search3State { SWEEP, HOLD }

    private Search3State s3State = Search3State.SWEEP;
    private long s3StateStartMs = 0;

    /** +1 = same as TRACK (angle + bearing). Set to -1 if the first aim moves away from the tag. */
    private double s3Sign = 1.0;

    private long s3LastSeenMs = 0;
    private double s3LastSeenBearing = 0;
    private double s3LastSeenTurretDeg = 0;

    // Pose for "hold until robot moves" (same idea as SEARCH2)
    private boolean s3PoseKnown = false;
    private double s3RobotX = 0, s3RobotY = 0, s3RobotHeadingRad = 0;
    private double s3AnchorX = 0, s3AnchorY = 0, s3AnchorHeadingRad = 0;

    // =====================================================================================
    // SEARCH4: lock and hold, but still center if we can see the tag.
    //   SWEEP  → see a tag → PAUSE (stop; that frame was taken while the turret was moving)
    //   PAUSE  → aim ONCE at (turret angle + bearing) using the freshest still frame
    //   SETTLE → ignore the camera while the servo moves / stale frames flush
    //   HOLD   → turret stays put.
    //              tag visible + centered   → stay, refresh anchor pose (LOCKED)
    //              tag visible + off center → if it stays off for S4_OFF_MS, aim once again
    //              tag not visible          → stay put (ghost). Only SWEEP if the robot
    //                                         turned/moved a lot since the last sighting.
    // =====================================================================================

    /** Hold still this long after first seeing a tag during the sweep. */
    private static final long S4_PAUSE_MS = 150;
    /** After any aim, ignore the camera this long (servo travel + stale frames). */
    private static final long S4_SETTLE_MS = 200;
    /** In HOLD, the tag must be off center continuously this long before we re-aim.
     *  Stops one noisy frame from moving the turret. */
    private static final long S4_OFF_MS = 150;
    /** Robot turned more than this since the last sighting = ghost is stale → sweep. */
    private static final double S4_TURNED_DEG = 20.0;
    /** Robot drove more than this since the last sighting = ghost is stale → sweep.
     *  Set very large (e.g. 999) if you only care about orientation. */
    private static final double S4_MOVED_IN = 12.0;

    private enum Search4State { SWEEP, PAUSE, SETTLE, HOLD }

    private Search4State s4State = Search4State.SWEEP;
    private long s4StateStartMs = 0;
    /** +1 = same as TRACK. Flips itself if an aim clearly makes the bearing worse. */
    private double s4Sign = 1.0;
    private double s4Bearing = 999;          // newest trusted bearing (999 = none yet)
    private double s4BearingBeforeAim = 0;
    private boolean s4CheckSign = false;
    private long s4OffSinceMs = 0;
    private long s4LastSeenMs = 0;

    private boolean s4PoseKnown = false;
    private double s4RobotX = 0, s4RobotY = 0, s4RobotHeadingRad = 0;
    private double s4AnchorX = 0, s4AnchorY = 0, s4AnchorHeadingRad = 0;

    private Search2State s2State = Search2State.SWEEP;
    private long s2StateStartMs = 0;
    /** +1 matches the existing nudge direction. Flips itself if aiming makes the bearing worse. */
    private double s2Sign = 1.0;
    private double s2LastBearing = 0;
    private double s2BearingBeforeAim = 0;
    private int s2AimTries = 0;
    private long s2LastSeenMs = 0;
    private long s2LastNudgeMs = 0;
    private int s2LocalIndex = 0;
    private double s2LocalCenter = 0;

    private double s2LastSeenBearing = 0;     // bearing from the most recent frame that saw the tag
    private double s2LastSeenTurretDeg = 0;   // turret angle at that moment
    private double s2ChaseDir = 0;            // +1 / -1: which way (turret degrees) the tag left
    private double s2ChaseStartDeg = 0;       // where the chase began

    private boolean s2PoseKnown = false;
    private double s2RobotX = 0, s2RobotY = 0, s2RobotHeadingRad = 0;                 // latest pose
    private double s2AnchorX = 0, s2AnchorY = 0, s2AnchorHeadingRad = 0;              // pose at last sighting


    /**
     * @param opMode    the running OpMode (needed for Turret)
     * @param alliance  RED, BLUE, or BOTH — passed through to TagSight
     */
    public Aimer(OpMode opMode, TagSight.Alliance alliance) {
        eyes = new TagSight(opMode.hardwareMap, alliance);
        turret = new Turret(opMode);
        turret.initialize();

        // Default: camera on (powerSave is false)
        applyCameraForMode();
    }

    /**
     * Turn power saving on or off.
     * true  = camera only for TRACK/SEARCH
     * false = camera stays on
     */
    public void setPowerSave(boolean enabled) {
        powerSave = enabled;
        applyCameraForMode();
    }

    public boolean isPowerSave() {
        return powerSave;
    }

    /** Do not move the turret. */
    public void hold() {
        mode = Mode.HOLD;
        applyCameraForMode();
    }

    /**
     * Look toward a known angle (turret degrees).
     * Good for auto: preset before driving to a shoot pose.
     */
    public void preset(double turretDegrees) {
        presetDegrees = turretDegrees;
        mode = Mode.PRESET;
        applyCameraForMode();
        turret.setTurretDegrees(presetDegrees);
    }

    /**
     * Follow a visible tag. If no tag, stay put (does not start a sweep).
     * Best default for match autos.
     */
    public void track() {
        mode = Mode.TRACK;
        applyCameraForMode();
    }

    /**
     * Sweep until a tag appears, then center on it (still SEARCH mode).
     * If the tag is lost, sweeping resumes.
     * Prefer preset + track in auto so you do not waste time scanning.
     */
    public void search() {
        mode = Mode.SEARCH;
        applyCameraForMode();
    }

    /**
     * Step-and-stare search for a camera that does not always see the tag.
     * Call isLocked() to know when it has a latched lock.
     */
    public void search2() {
        mode = Mode.SEARCH2;
        s2LastSeenMs = 0;                       // NEW
        s2LastSeenBearing = 0;                  // NEW (next to s2LastSeenMs = 0)
        applyCameraForMode();
        s2Enter(Search2State.SWEEP);
    }

    /**
     * SEARCH3 — simple lock:
     *   Sweep until a tag is seen once
     *   Aim once to center (ghost)
     *   Do not move again until the robot moves/turns a lot
     * Call updateRobotPose(...) each loop if you have odometry.
     */
    public void search3() {
        mode = Mode.SEARCH3;
        s3LastSeenMs = 0;
        s3LastSeenBearing = 0;
        s3PoseKnown = false;
        applyCameraForMode();
        s3Enter(Search3State.SWEEP);
    }

    /** For telemetry: SWEEP or HOLD. */
    public String getSearch3State() {
        return s3State.toString();
    }

    /**
     * SEARCH4 — lock and hold, but still center if we can see the tag.
     * Call updateRobotPose(...) every loop BEFORE update(), or it will never re-sweep.
     */
    public void search4() {
        mode = Mode.SEARCH4;
        s4LastSeenMs = 0;
        s4Bearing = 999;
        s4OffSinceMs = 0;
        s4CheckSign = false;
        applyCameraForMode();
        s4Enter(Search4State.SWEEP);
    }

    /** For telemetry: SWEEP / PAUSE / SETTLE / HOLD. */
    public String getSearch4State() {
        return s4State.toString();
    }

    /**
     * Optional. Call every loop with the robot's pose (Pinpoint) BEFORE update().
     * Only the CHANGE in pose matters, so any starting pose is fine.
     */
    public void updateRobotPose(double xInches, double yInches, double headingRadians) {
        s2RobotX = xInches;
        s2RobotY = yInches;
        s2RobotHeadingRad = headingRadians;
        s2PoseKnown = true;

        // SEARCH3
        s3RobotX = xInches;
        s3RobotY = yInches;
        s3RobotHeadingRad = headingRadians;
        s3PoseKnown = true;

        // SEARCH4
        s4RobotX = xInches;
        s4RobotY = yInches;
        s4RobotHeadingRad = headingRadians;
        s4PoseKnown = true;
    }

    private double s2MovedInches() {
        return Math.hypot(s2RobotX - s2AnchorX, s2RobotY - s2AnchorY);
    }

    /** Signed turn since the last sighting, wrapped to -180..180 degrees (0 if no pose feed). */
    private double s2TurnedDegrees() {
        if (!s2PoseKnown) {
            return 0;
        }
        double d = Math.toDegrees(s2RobotHeadingRad - s2AnchorHeadingRad);
        return ((d + 180) % 360 + 360) % 360 - 180;
    }

    private boolean s2RobotMovedALot() {
        return s2PoseKnown
                && (s2MovedInches() > S2_MOVED_IN || Math.abs(s2TurnedDegrees()) > S2_TURNED_DEG);
    }

    /** For telemetry: SWEEP / PAUSE / VERIFY / LOCAL / LOCKED. */
    public String getSearch2State() {
        return s2State.toString();
    }

    public Mode getMode() {
        return mode;
    }

    /**
     * Camera policy:
     *   powerSave false → always open
     *   powerSave true  → open only for TRACK and SEARCH
     */
    private void applyCameraForMode() {
        if (!powerSave) {
            eyes.openCamera();
            return;
        }

        if (mode == Mode.TRACK || mode == Mode.SEARCH
                || mode == Mode.SEARCH2 || mode == Mode.SEARCH3
                || mode == Mode.SEARCH4) {
            eyes.openCamera();
        } else {
            eyes.stopCamera();
        }
    }

    /**
     * Run one step of the current mode.
     * Call this every loop of the OpMode (alongside follower.update() if driving).
     */
    public void update() {
        eyes.update();

        switch (mode) {
            case HOLD:
                // intentionally do nothing to the turret
                break;

            case PRESET:
                turret.setTurretDegrees(presetDegrees);
                break;

            case TRACK:
                if (eyes.hasTarget) {
                    if (Math.abs(eyes.bearingDegrees) > LOCK_TOL_DEG) {
                        // If it tracks the wrong way, negate bearing:
                        // turret.nudgeByDegrees(-eyes.bearingDegrees * TRACK_GAIN);
                        turret.nudgeByDegrees(eyes.bearingDegrees * TRACK_GAIN);
                    }
                }
                break;

            case SEARCH:
                if (eyes.hasTarget) {
                    if (Math.abs(eyes.bearingDegrees) > LOCK_TOL_DEG) {
                        turret.nudgeByDegrees(eyes.bearingDegrees * TRACK_GAIN);
                    }
                } else {
                    if (turret.isAtMax()) {
                        searchDirection = -1.0;
                    } else if (turret.isAtMin()) {
                        searchDirection = 1.0;
                    }
                    turret.nudgeByDegrees(searchDirection * SEARCH_STEP_DEG);
                }
                break;

            case SEARCH2:
                updateSearch2();
                break;

            case SEARCH3:
                updateSearch3();
                break;

            case SEARCH4:
                updateSearch4();
                break;
        }
    }

    /**
     * True when we see a valid target and it is centered enough to shoot.
     */

    public boolean isLocked() {
        if (mode == Mode.SEARCH2) {
            if (s2State == Search2State.LOCKED) {
                return true;                               // latched: one missed frame does not unlock
            }
            // Holding the ghost: we aimed at a real sighting and the robot has not really moved
            return s2PoseKnown && s2State == Search2State.STILL
                    && s2LastSeenMs > 0 && !s2RobotMovedALot();
        }
        if (mode == Mode.SEARCH3) {
            // Holding a real or ghost center; unlock only after big robot move
            return s3State == Search3State.HOLD
                    && s3LastSeenMs > 0
                    && !s3RobotMovedALot();
        }
        if (mode == Mode.SEARCH4) {
            // Last real reading was centered and the robot hasn't really moved since.
            // A missed frame keeps the lock (ghost); an off-center frame drops it.
            return s4State == Search4State.HOLD
                    && s4LastSeenMs > 0
                    && Math.abs(s4Bearing) <= LOCK_TOL_DEG
                    && !s4RobotMovedALot();
        }
        return eyes.hasTarget && Math.abs(eyes.bearingDegrees) <= LOCK_TOL_DEG;
    }

    public TagSight getEyes() {
        return eyes;
    }

    public Turret getTurret() {
        return turret;
    }

    public boolean isTagVisible() {
        return eyes.hasTarget;
    }

    private void s2Enter(Search2State next) {
        s2State = next;
        s2StateStartMs = System.currentTimeMillis();
    }

    private void s2EnterLocked(long now) {
        s2Enter(Search2State.LOCKED);
        s2LastSeenMs = now;
    }

    /** One move to where the last good bearing says the tag is, then wait for it to settle. */
    private void s2AimFromBearing() {
        double target = turret.getTurretDegrees() + s2Sign * s2LastBearing;
        turret.setTurretDegrees(target);
        s2Enter(Search2State.VERIFY);
    }

    /** Try small offsets around where we are now. */
    private void s2StartLocal() {
        s2LocalCenter = turret.getTurretDegrees();
        s2LocalIndex = 0;
        turret.setTurretDegrees(s2LocalCenter + S2_LOCAL_OFFSETS[0]);
        s2Enter(Search2State.LOCAL);
    }

    /**
     * The tag left the frame. Move to where the last frame says it would be centered (the ghost),
     * then keep stepping the way it left. s2Sign converts camera bearing to turret direction.
     */
    private void s2StartChase() {
        s2ChaseDir = Math.signum(s2Sign * s2LastSeenBearing);
        s2ChaseStartDeg = turret.getTurretDegrees();
        // was:  turret.setTurretDegrees(s2LastSeenTurretDeg + s2Sign * s2LastSeenBearing);   // ghost center
        turret.setTurretDegrees(s2LastSeenTurretDeg + s2Sign * s2LastSeenBearing
                + S2_TURN_COMP * s2TurnedDegrees());                                   // ghost center
        s2Enter(Search2State.CHASE);
    }

    private void updateSearch2() {
        long now = System.currentTimeMillis();
        long inState = now - s2StateStartMs;

        if (eyes.hasTarget) {
            s2LastSeenMs = now;
            s2LastSeenBearing = eyes.bearingDegrees;
            s2LastSeenTurretDeg = turret.getTurretDegrees();
            s2AnchorX = s2RobotX;                       // NEW: where the robot was
            s2AnchorY = s2RobotY;
            s2AnchorHeadingRad = s2RobotHeadingRad;
        }

        switch (s2State) {

            case SWEEP:
                if (eyes.hasTarget) {
                    s2Enter(Search2State.PAUSE);
                    s2LastBearing = eyes.bearingDegrees;
                } else {
                    if (turret.isAtMax()) {
                        searchDirection = -1.0;
                    } else if (turret.isAtMin()) {
                        searchDirection = 1.0;
                    }
                    turret.nudgeByDegrees(searchDirection * SEARCH_STEP_DEG);
                }
                break;

            case PAUSE:
                // Turret is not moving. Keep the newest bearing; frames from while it was
                // still moving go stale during this pause.
                if (eyes.hasTarget) {
                    s2LastBearing = eyes.bearingDegrees;
                }
                if (inState >= S2_PAUSE_MS) {
                    s2AimTries = 0;
                    s2BearingBeforeAim = s2LastBearing;
                    s2AimFromBearing();
                }
                break;

            case VERIFY:
                if (inState < S2_SETTLE_MS) {
                    break;   // servo still moving / stale frames: do not trust the camera yet
                }
                if (eyes.hasTarget) {
                    s2LastBearing = eyes.bearingDegrees;
                    if (Math.abs(s2LastBearing) <= LOCK_TOL_DEG) {
                        s2EnterLocked(now);
                    } else if (s2AimTries >= S2_MAX_AIM_TRIES) {
                        s2Enter(Search2State.STILL);
                    } else {
                        // Last aim made it clearly worse = wrong sign. Flip it.
                        if (Math.abs(s2LastBearing) > Math.abs(s2BearingBeforeAim) * 1.2) {
                            s2Sign = -s2Sign;
                        }
                        s2AimTries++;
                        s2BearingBeforeAim = s2LastBearing;
                        s2AimFromBearing();
                    }
                } else if (inState >= S2_SETTLE_MS + S2_VERIFY_MS) {
                    s2Enter(Search2State.STILL);   // never saw it after aiming
                }
                break;

            case LOCAL:
                if (eyes.hasTarget) {
                    // Saw it: stop right here (do not step to the next offset), then re-aim once
                    s2LastBearing = eyes.bearingDegrees;
                    s2Enter(Search2State.PAUSE);
                } else if (inState >= S2_LOCAL_DWELL_MS) {
                    s2LocalIndex++;
                    if (s2LocalIndex >= S2_LOCAL_OFFSETS.length) {
                        s2Enter(Search2State.SWEEP);   // give up locally, resume the sweep
                    } else {
                        turret.setTurretDegrees(s2LocalCenter + S2_LOCAL_OFFSETS[s2LocalIndex]);
                        s2Enter(Search2State.LOCAL);
                    }
                }
                break;

            case LOCKED:
                if (eyes.hasTarget) {
                    s2LastSeenMs = now;
                    if (Math.abs(eyes.bearingDegrees) > LOCK_TOL_DEG
                            && now - s2LastNudgeMs >= S2_NUDGE_INTERVAL_MS) {
                        //turret.nudgeByDegrees(s2Sign * eyes.bearingDegrees * S2_LOCKED_GAIN);
                        double gain = (Math.abs(eyes.bearingDegrees) >= S2_EDGE_BEARING_DEG)
                                ? S2_FAST_GAIN : S2_LOCKED_GAIN;
                        turret.nudgeByDegrees(s2Sign * eyes.bearingDegrees * gain);
                        s2LastNudgeMs = now;
                    }
                } else if (now - s2LastSeenMs >= S2_UNLOCK_AFTER_MS) {
                    if (!s2PoseKnown && Math.abs(s2LastSeenBearing) >= S2_EDGE_BEARING_DEG) {
                        s2StartChase();                    // no pose feed: old behavior
                    } else {
                        s2Enter(Search2State.STILL);       // hold the ghost; STILL decides when to recover
                    }
                }
                break;

            case STILL:
                if (eyes.hasTarget) {
                    s2LastBearing = eyes.bearingDegrees;
                    if (Math.abs(s2LastBearing) <= LOCK_TOL_DEG) {
                        s2EnterLocked(now);
                    } else {
                        // Turret was holding still, so this bearing is fresh: aim right away
                        s2AimTries = 0;
                        s2BearingBeforeAim = s2LastBearing;
                        s2AimFromBearing();
                    }
                } else if (s2PoseKnown) {
                    // Hold the ghost position until the ROBOT has moved a lot. No timers.
                    if (s2RobotMovedALot()) {
                        if (Math.abs(s2LastSeenBearing) >= S2_EDGE_BEARING_DEG) {
                            s2StartChase();                // it left the frame: go after it
                        } else {
                            s2Enter(Search2State.SWEEP);   // the old spot is stale: full sweep
                        }
                    }
                } else if (s2LastSeenMs == 0 || now - s2LastSeenMs >= S2_LOST_HOLD_MS) {
                    s2StartLocal();                        // no pose feed: old timer behavior
                }
                break;
            case CHASE:
                if (eyes.hasTarget) {
                    // Found it again: stop, then PAUSE aims once at the fresh bearing
                    s2LastBearing = eyes.bearingDegrees;
                    s2Enter(Search2State.PAUSE);
                } else if (inState >= S2_CHASE_DWELL_MS) {
                    double traveled = Math.abs(turret.getTurretDegrees() - s2ChaseStartDeg);
                    boolean atLimit = (s2ChaseDir > 0) ? turret.isAtMax() : turret.isAtMin();
                    if (traveled >= S2_CHASE_MAX_DEG || atLimit) {
                        // Chase failed: full sweep, starting the way the tag left
                        // (or back the other way if we ran into the turret limit)
                        searchDirection = atLimit ? -s2ChaseDir : s2ChaseDir;
                        s2Enter(Search2State.SWEEP);
                    } else {
                        turret.setTurretDegrees(turret.getTurretDegrees() + s2ChaseDir * S2_CHASE_STEP_DEG);
                        s2Enter(Search2State.CHASE);
                    }
                }
                break;
        }
    }

    private void s3Enter(Search3State next) {
        s3State = next;
        s3StateStartMs = System.currentTimeMillis();
    }

    private double s3MovedInches() {
        return Math.hypot(s3RobotX - s3AnchorX, s3RobotY - s3AnchorY);
    }

    private double s3TurnedDegrees() {
        if (!s3PoseKnown) {
            return 0;
        }
        double d = Math.toDegrees(s3RobotHeadingRad - s3AnchorHeadingRad);
        return ((d + 180) % 360 + 360) % 360 - 180;
    }

    /** Same thresholds as SEARCH2: 12 in or 20 deg. */
    private boolean s3RobotMovedALot() {
        if (!s3PoseKnown) {
            return false; // no pose → stay HOLD after first aim
        }
        return s3MovedInches() > S2_MOVED_IN
                || Math.abs(s3TurnedDegrees()) > S2_TURNED_DEG;
    }

    private void updateSearch3() {
        long now = System.currentTimeMillis();

        if (eyes.hasTarget) {
            s3LastSeenMs = now;
            s3LastSeenBearing = eyes.bearingDegrees;
            s3LastSeenTurretDeg = turret.getTurretDegrees();
            s3AnchorX = s3RobotX;
            s3AnchorY = s3RobotY;
            s3AnchorHeadingRad = s3RobotHeadingRad;
        }

        switch (s3State) {
            case SWEEP:
                if (eyes.hasTarget) {
                    // One move to center the tag, then freeze (ghost)
                    double target = turret.getTurretDegrees()
                            + s3Sign * eyes.bearingDegrees;
                    turret.setTurretDegrees(target);
                    s3Enter(Search3State.HOLD);
                } else {
                    if (turret.isAtMax()) {
                        searchDirection = -1.0;
                    } else if (turret.isAtMin()) {
                        searchDirection = 1.0;
                    }
                    turret.nudgeByDegrees(searchDirection * SEARCH_STEP_DEG);
                }
                break;

            case HOLD:
                // Do not move the turret. Missed frames are OK.
                // Only search again if the robot moved/turned a lot.
                if (s3RobotMovedALot()) {
                    s3Enter(Search3State.SWEEP);
                }
                break;
        }
    }

    // ---------------------------------- SEARCH4 ----------------------------------

    private void s4Enter(Search4State next) {
        s4State = next;
        s4StateStartMs = System.currentTimeMillis();
    }

    private void s4SetAnchor() {
        s4AnchorX = s4RobotX;
        s4AnchorY = s4RobotY;
        s4AnchorHeadingRad = s4RobotHeadingRad;
    }

    private double s4TurnedDegrees() {
        double d = Math.toDegrees(s4RobotHeadingRad - s4AnchorHeadingRad);
        return ((d + 180) % 360 + 360) % 360 - 180;
    }

    private boolean s4RobotMovedALot() {
        if (!s4PoseKnown) {
            return false; // no pose feed → never re-sweep on its own
        }
        double moved = Math.hypot(s4RobotX - s4AnchorX, s4RobotY - s4AnchorY);
        return moved > S4_MOVED_IN || Math.abs(s4TurnedDegrees()) > S4_TURNED_DEG;
    }

    /** One move to center the tag, then wait for the servo and camera to catch up. */
    private void s4AimAt(double bearing, long now) {
        s4BearingBeforeAim = bearing;
        s4CheckSign = true;
        s4LastSeenMs = now;
        s4SetAnchor();
        turret.setTurretDegrees(turret.getTurretDegrees() + s4Sign * bearing);
        s4Enter(Search4State.SETTLE);
    }

    private void updateSearch4() {
        long now = System.currentTimeMillis();
        long inState = now - s4StateStartMs;

        switch (s4State) {

            case SWEEP:
                if (eyes.hasTarget) {
                    s4Bearing = eyes.bearingDegrees;
                    s4Enter(Search4State.PAUSE);       // stop moving; don't aim from a moving frame
                } else {
                    if (turret.isAtMax()) {
                        searchDirection = -1.0;
                    } else if (turret.isAtMin()) {
                        searchDirection = 1.0;
                    }
                    turret.nudgeByDegrees(searchDirection * SEARCH_STEP_DEG);
                }
                break;

            case PAUSE:
                if (eyes.hasTarget) {
                    s4Bearing = eyes.bearingDegrees;   // keep the newest still frame
                }
                if (inState >= S4_PAUSE_MS) {
                    s4AimAt(s4Bearing, now);
                }
                break;

            case SETTLE:
                if (inState >= S4_SETTLE_MS) {
                    s4OffSinceMs = 0;
                    s4Enter(Search4State.HOLD);
                }
                break;

            case HOLD:
                if (eyes.hasTarget) {
                    double b = eyes.bearingDegrees;
                    s4Bearing = b;
                    s4LastSeenMs = now;
                    s4SetAnchor();                     // "moved a lot" measured from last sighting

                    // First fresh frame after an aim: if it got clearly worse, the sign is wrong.
                    if (s4CheckSign) {
                        s4CheckSign = false;
                        if (Math.abs(b) > LOCK_TOL_DEG
                                && Math.abs(b) > Math.abs(s4BearingBeforeAim) * 1.2) {
                            s4Sign = -s4Sign;
                        }
                    }

                    if (Math.abs(b) <= LOCK_TOL_DEG) {
                        s4OffSinceMs = 0;              // centered: stay still
                    } else if (s4OffSinceMs == 0) {
                        s4OffSinceMs = now;            // start the off-center timer
                    } else if (now - s4OffSinceMs >= S4_OFF_MS) {
                        s4AimAt(b, now);               // consistently off center: aim once
                    }
                } else {
                    s4OffSinceMs = 0;
                    // Tag hidden (ball, robot, glare): hold the ghost.
                    // Only search again if the robot turned/moved a lot.
                    if (s4RobotMovedALot()) {
                        s4Enter(Search4State.SWEEP);
                    }
                }
                break;
        }
    }

    /** Call when the OpMode ends to shut the camera down fully. */
    public void close() {
        eyes.close();
    }
}