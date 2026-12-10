package org.firstinspires.ftc.teamcode.cydogs.auton;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.Scheduler.schedule;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.cydogs.core.AutonQuestions;
import org.firstinspires.ftc.teamcode.cydogs.core.ParkAfterTipSelector;
import org.firstinspires.ftc.teamcode.cydogs.core.ParkSide;
import org.firstinspires.ftc.teamcode.cydogs.core.ParkSideSelector;
import org.firstinspires.ftc.teamcode.cydogs.vision.TagSight;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Course 9 — Tip 1 us, tip 2 partner, tip 3 us (or park early on partner timeout).
 *
 * HEAD (always):
 *   Shoot1 → four pollen → garden → reverse to Shoot1
 *   → waitForPartnerTipOrTimeout (max PARTNER_TIMEOUT_MS)
 *
 * TAIL A — hiveTipped == false (saw partner tags):
 *   shoot → near flower → Shoot1 → shoot → park
 *
 * TAIL B — hiveTipped == true (timeout, no partner tip):
 *   park only
 */
public abstract class Course9HT extends LinearOpMode {

    private Follower follower;
    private AutoSkills skills;
    private ParkSideSelector parkSelector;
    private ParkAfterTipSelector afterTipPark;
    private AutonQuestions questions;

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final TagSight.Alliance alliance;

    private enum ParkSpot { A, B }
    private static ParkSpot PARK_SPOT = ParkSpot.A;
    private ParkSide parkside;

    private static final long FLOWER_COLLECT_WAIT_MS = 750;
    private static final long FEEDER_STOP_DELAY_MS = 500;
    private static final long INTAKE_STOP_DELAY_MS = 1500;
    private static final long PARTNER_TIMEOUT_MS = 7000;
    private static final double FLOWER_NUDGE_INCHES = 4.0;
    private static final double TIP_LOOK_DEGREES = 180.0 + 30.0;

    // Shared with Course 1
    private final Pose Start = poseFactory.of(35.5, 9.8125, 270);
    private final Pose Shoot1 = poseFactory.of(28.5, 15, 235);
    private final Pose GardenApproach = poseFactory.of(28, 9.25, 180);
    private final Pose GardenApproachControl1 = poseFactory.of(35, 20, 0);
    private final Pose GardenCollect = poseFactory.of(12.4, 9, 190);

    // Near flower
    private final Pose FlowerCollect = poseFactory.of(16.45, 48, 180);
    private final Pose FlowerApproach = poseFactory.of(20, 36, 180);
    private final Pose FlowerCollectShake = poseFactory.of(16.45, 49, 175);

    private final Pose ParkA = poseFactory.of(16, 120, 180);
    private final Pose ParkAControl1 = poseFactory.of(48, 120, 0);
    private final Pose ParkB = poseFactory.of(16, 92, 180);
    private final Pose ParkBControl1 = poseFactory.of(50, 86, 0);

    private final Pose FlowerNudgeBack = flowerNudgeBack();

    protected Course9HT(TagSight.Alliance alliance) {
        this.alliance = alliance;
    }

    private Pose flowerNudgeBack() {
        double dx = FlowerApproach.x() - FlowerCollect.x();
        double dy = FlowerApproach.y() - FlowerCollect.y();
        double len = Math.hypot(dx, dy);
        if (len < 0.01) {
            return poseFactory.of(FlowerCollect.x(), FlowerCollect.y() - FLOWER_NUDGE_INCHES, 180);
        }
        return poseFactory.of(
                FlowerCollect.x() + dx / len * FLOWER_NUDGE_INCHES,
                FlowerCollect.y() + dy / len * FLOWER_NUDGE_INCHES,
                180);
    }

    // ----- paths -----
    public Path Shoot1() {
        return Paths.line(Start, Shoot1).linear(Start, Shoot1);
    }

    public Path GardenApproach() {
        return Paths.curve(Shoot1, GardenApproachControl1, GardenApproach)
                .linear(Shoot1, GardenApproach);
    }

    public Path GardenCollect() {
        return Paths.line(GardenApproach, GardenCollect)
                .linear(GardenApproach, GardenCollect)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.3));
    }

    public Path GardenReverse() {
        return Paths.line(GardenCollect, Shoot1).linear(GardenCollect, Shoot1);
    }

    public Path FlowerApproach() {
        return Paths.line(Shoot1, FlowerApproach).linear(Shoot1, FlowerApproach);
    }

    public Path FlowerCollect() {
        return Paths.line(FlowerApproach, FlowerCollect)
                .linear(FlowerApproach, FlowerCollect)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.4));
    }

    public Path FlowerCollectShake() {
        return Paths.line(FlowerCollect, FlowerCollectShake)
                .linear(FlowerCollect, FlowerCollectShake);
    }

    public Path FlowerBackUp() {
        return Paths.line(FlowerCollect, FlowerApproach)
                .linear(FlowerCollect, FlowerApproach)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.7));
    }

    public Path FlowerNudgeBack() {
        return Paths.line(FlowerCollect, FlowerNudgeBack)
                .linear(FlowerCollect, FlowerNudgeBack)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.7));
    }

    public Path FlowerNudgeIn() {
        return Paths.line(FlowerNudgeBack, FlowerCollect)
                .linear(FlowerNudgeBack, FlowerCollect)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.3));
    }

    public Path Shoot1FromFlower() {
        return Paths.line(FlowerApproach, Shoot1).linear(FlowerApproach, Shoot1);
    }

    /** Park from Shoot1 (after tip 3, or early exit on timeout). */
    public Path Park() {
        Pose park = (PARK_SPOT == ParkSpot.A) ? ParkA : ParkB;
        Pose control = (PARK_SPOT == ParkSpot.A) ? ParkAControl1 : ParkBControl1;
        return Paths.curve(Shoot1, control, park).linear(Shoot1, park);
    }

    // ----- flower -----
    private Command doFlower() {
        return sequential(
                skills.emptyMagazineWhileDriving(),
                skills.flowerRampDown(),
                skills.startIntakeAndFeed(),
                follow(follower, FlowerCollect()),
                waitMs(FLOWER_COLLECT_WAIT_MS),
                follow(follower, FlowerCollectShake()),
                follow(follower, FlowerCollect()),
                follow(follower, FlowerNudgeBack()),
                skills.stopFeedAfter(FEEDER_STOP_DELAY_MS),
                skills.stopIntakeAfter(INTAKE_STOP_DELAY_MS),
                follow(follower, FlowerNudgeIn()),
                waitMs(FLOWER_COLLECT_WAIT_MS),
                skills.stopIntakeAndFeed(),
                follow(follower, FlowerBackUp()),
                skills.flowerRampUp()
        );
    }

    // ---------- HEAD (always) ----------
    private Command head() {
        return sequential(
                skills.startLauncher(),
                follow(follower, Shoot1()),
                skills.shootFourPollen(),
                skills.emptyMagazineWhileDriving(),
                follow(follower, GardenApproach()),
                skills.startIntakeAndFeed(),
                skills.stopFeedAfter(FEEDER_STOP_DELAY_MS),
                skills.turretAngleMoving(TIP_LOOK_DEGREES),
                follow(follower, GardenCollect()),
                waitMs(1500),
                skills.stopIntakeAndFeed(),

                // Always reverse to Shoot1 (no garden tip check)
                skills.turretStraight(),
                follow(follower, GardenReverse()),

                // Wait for partner tip; sets hiveTipped for chooseTail
                skills.turretAngle(TIP_LOOK_DEGREES),
                skills.waitForPartnerTipOrTimeout(alliance, TIP_LOOK_DEGREES, PARTNER_TIMEOUT_MS)
        );
    }

    // ---------- TAIL A: saw partner tags (hiveTipped == false) ----------
    private Command tailA_PartnerTipped() {
        return sequential(
                skills.turretStraight(),
                skills.shootFourPollen(),
                skills.emptyMagazineWhileDriving(),
                follow(follower, FlowerApproach()),
                doFlower(),
                follow(follower, Shoot1FromFlower()),
                skills.turretStraight(),
                skills.shootFourPollen(),
                follow(follower, Park())
        );
    }

    // ---------- TAIL B: timeout, no partner tip (hiveTipped == true) ----------
    private Command tailB_TimeoutPark() {
        return sequential(
                skills.turretStraight(),
                follow(follower, Park())
        );
    }

    /**
     * Same pattern as Course1 chooseTail:
     *   hiveTipped() true  → Tail B (timeout → park)
     *   hiveTipped() false → Tail A (partner tipped → full finish)
     */
    private Command chooseTail() {
        return Command.build()
                .setStart(() -> {
                    if (skills.hiveTipped()) {
                        schedule(tailB_TimeoutPark());
                    } else {
                        schedule(tailA_PartnerTipped());
                    }
                })
                .setDone(() -> true);
    }

    public Command autoRoutine() {
        return sequential(head(), chooseTail());
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        parkSelector = new ParkSideSelector(this);
        afterTipPark = new ParkAfterTipSelector(this);
        questions = new AutonQuestions(this);
        questions.add(parkSelector);
        questions.add(afterTipPark);

        follower = Constants.create(hardwareMap);
        follower.setPose(Start);
        follower.update();

        skills = new AutoSkills(this);
        skills.initialize();
        skills.prepareVision(alliance);

        while (!isStarted() && !isStopRequested()) {
            questions.update();
            skills.updateInitVision();
            telemetry.update();
        }

        waitForStart();

        parkside = parkSelector.getSelection();
        if (parkside == ParkSide.LEFT) {
            PARK_SPOT = ParkSpot.A;
        } else if (parkside == ParkSide.RIGHT) {
            PARK_SPOT = ParkSpot.B;
        } else {
            PARK_SPOT = ParkSpot.A;
        }

        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            skills.update();
            Scheduler.execute();
            telemetry.addData("hiveTipped", skills.hiveTipped());
            telemetry.update();
        }
    }
}