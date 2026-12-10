package org.firstinspires.ftc.teamcode.cydogs.auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.cydogs.vision.TagSight;


@Autonomous(name = "Hive UP Double BLUE", group = "Autonomous", preselectTeleOp = "Beethoven TeleOp BLUE")
public class Course9HTBLUE extends Course9HT {
    public Course9HTBLUE()
    {
        super(TagSight.Alliance.BLUE);
    }
}