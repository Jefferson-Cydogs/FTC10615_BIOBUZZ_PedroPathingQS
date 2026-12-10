package org.firstinspires.ftc.teamcode.cydogs.auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.cydogs.vision.TagSight;


@Disabled
@Autonomous(name = "Hive Up BLUE M2", group = "Autonomous", preselectTeleOp = "Beethoven TeleOp RED")
public class Course1HTM2BLUE extends Course1HTM2 {
    public Course1HTM2BLUE()
    {
        super(TagSight.Alliance.BLUE);
    }
}