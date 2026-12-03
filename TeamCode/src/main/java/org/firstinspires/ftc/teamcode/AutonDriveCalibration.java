package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

/** Select one of four directions, choose duration, press A once. No distance storage. */
@TeleOp(name="Auton Drive Calibration",group="Calibration")
public class AutonDriveCalibration extends LinearOpMode {
    private BioBuzzTimedMotion drive;
    private final BioBuzzTimedMotion.Direction[] directions=BioBuzzTimedMotion.Direction.values();
    private int index=0,tenths=5;
    private boolean oldA,oldX,oldUp,oldDown,oldLeft,oldRight;
    private String lastDirection="--";
    private double lastRequested;
    private long lastTelemetry;

    @Override public void runOpMode(){
        try{
            drive=new BioBuzzTimedMotion(this);
            telemetry.addLine("Clear the field; A runs once, B/BACK cancels.");
            telemetry.addLine("X cycles FORWARD, BACKWARD, LEFT, RIGHT.");
            telemetry.update();waitForStart();remember(gamepad1);
            while(opModeIsActive()){
                Gamepad g=gamepad1;
                if(drive.running())drive.update(g.b||g.back);
                else if(!g.b&&!g.back){
                    if(g.x&&!oldX)index=(index+1)%directions.length;
                    if(g.dpad_up&&!oldUp)tenths++;
                    if(g.dpad_down&&!oldDown)tenths--;
                    if(g.dpad_right&&!oldRight)tenths+=10;
                    if(g.dpad_left&&!oldLeft)tenths-=10;
                    tenths=Math.max(1,Math.min(50,tenths));
                    if(g.a&&!oldA){lastDirection=directions[index].name();lastRequested=tenths/10.0;drive.start(directions[index],lastRequested);}
                }
                remember(g);
                long now=System.nanoTime();
                if(now-lastTelemetry>=100_000_000L){show();lastTelemetry=now;}
                idle();
            }
        }finally{if(drive!=null)drive.stop();}
    }
    private void remember(Gamepad g){oldA=g.a;oldX=g.x;oldUp=g.dpad_up;oldDown=g.dpad_down;oldLeft=g.dpad_left;oldRight=g.dpad_right;}
    private void show(){
        telemetry.addData("Direction",directions[index].name());
        telemetry.addData("Duration","%.1f seconds",tenths/10.0);
        telemetry.addData("Status",drive.status());
        telemetry.addLine("X direction | A run | B/BACK stop");
        telemetry.addLine("D-pad UP/DOWN +/-0.1 s | RIGHT/LEFT +/-1 s");
        if(!lastDirection.equals("--")){
            telemetry.addData("Last trial","%s | %.3f / %.1f s",lastDirection,drive.elapsedSeconds(),lastRequested);
            telemetry.addData("Voltage / power","%.2f V / %.3f",drive.voltage(),drive.power());
        }
        telemetry.update();
    }
}
