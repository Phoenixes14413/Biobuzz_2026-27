package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

/** Safe starter autonomous. Existing BiobuzzAuton remains a separate fallback. */
@Autonomous(name="Biobuzz Timed Auton",group="Auton")
public class BiobuzzTimedAuton extends LinearOpMode {
    private BioBuzzTimedDrive drive;
    private void runPath(){
        // Start with ONE short calibrated move. Edit this path for the field.
        drive.forward(12);
        // drive.strafeLeft(12);
        // drive.turnRight(90);
        // drive.backward(12);
        // drive.runSeconds(BioBuzzTimedDrive.Direction.FORWARD, 0.5);
    }
    @Override public void runOpMode(){
        try{
            drive=new BioBuzzTimedDrive(this);
            telemetry.addLine("Starter route: forward 12 inches. Clear the area.");
            for(BioBuzzTimedDrive.Direction d:BioBuzzTimedDrive.Direction.values())
                telemetry.addData(d.name(),"%d points; max %.1f %s",drive.calibratedPoints(d),drive.maxDistance(d),d.units());
            telemetry.update();waitForStart();if(!opModeIsActive())return;
            runPath();telemetry.addLine("Path complete");
        }catch(RuntimeException e){telemetry.addData("Auton stopped",String.valueOf(e.getMessage()));}
        finally{if(drive!=null)drive.stop();telemetry.update();}
    }
}
