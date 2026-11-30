package org.firstinspires.ftc.teamcode.cydogs.auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.cydogs.vision.TagSight;


@Autonomous(name = "World Record", group = "Autonomous", preselectTeleOp = "Beethoven TeleOp BLUE")
public class ParkHT extends Park {
    public ParkHT()
    {
        super(TagSight.Alliance.BLUE);
    }
}