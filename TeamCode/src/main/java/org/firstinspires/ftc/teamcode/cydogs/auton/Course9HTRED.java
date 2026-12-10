package org.firstinspires.ftc.teamcode.cydogs.auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.cydogs.vision.TagSight;


@Autonomous(name = "Hive UP Double RED", group = "Autonomous", preselectTeleOp = "Beethoven TeleOp RED")
public class Course9HTRED extends Course9HT {
    public Course9HTRED()
    {
        super(TagSight.Alliance.RED);
    }
}