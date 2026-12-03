package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.teamcode.BioBuzzTimedDrive.Direction;

/** Tape-measure calibration, no Pedro, drive encoder readings optional and diagnostic only. */
@TeleOp(name="Auton Drive Calibration",group="Calibration")
public class AutonDriveCalibration extends LinearOpMode {
    private static final Direction[] DIRECTIONS=Direction.values();
    private int dir=0,slot=0;
    private BioBuzzTimedDrive drive;
    private BioBuzzTimedDrive.Result result;
    private double measured=0;
    private String status="Select direction and duration, then A to run";
    private boolean a,b,x,y,up,down,left,right,rb,lb,back;
    private void snapshot(Gamepad g){a=g.a;b=g.b;x=g.x;y=g.y;up=g.dpad_up;down=g.dpad_down;left=g.dpad_left;right=g.dpad_right;rb=g.right_bumper;lb=g.left_bumper;back=g.back;}
    @Override public void runOpMode(){
        try{
            drive=new BioBuzzTimedDrive(this);
            telemetry.addLine("Clear a large area. Start with 0.5 s to verify direction.");
            telemetry.addLine("A run | X direction | Y time | BACK abort/discard");telemetry.update();
            waitForStart();snapshot(gamepad1);
            while(opModeIsActive()){
                Gamepad g=gamepad1;
                if(g.back&&!back){result=null;measured=0;status="Discarded unsaved result";}
                else if(g.x&&!x){dir=(dir+1)%DIRECTIONS.length;result=null;measured=0;status="Direction changed";}
                else if(g.y&&!y){slot=(slot+1)%BioBuzzTimedDrive.DURATIONS.length;result=null;measured=0;status="Duration changed";}
                else if(g.a&&!a){
                    result=null;measured=0;
                    telemetry.addData("Running",DIRECTIONS[dir]+" for "+BioBuzzTimedDrive.DURATIONS[slot]+" s; BACK aborts");telemetry.update();
                    result=drive.runSeconds(DIRECTIONS[dir],BioBuzzTimedDrive.DURATIONS[slot],()->{},()->gamepad1.back);
                    status=result.message;
                    if(result.ok&&DIRECTIONS[dir].turning())measured=Math.abs(result.yawChange);
                    else if(result.ok&&drive.count(DIRECTIONS[dir],slot)>0)measured=drive.mean(DIRECTIONS[dir],slot);
                }else if(g.b&&!b){
                    if(result!=null&&result.ok&&drive.save(DIRECTIONS[dir],slot,measured)){
                        status="Saved trial. Repeat or change duration/direction.";result=null;
                    }else status="Not saved: run a valid test, enter positive measurement; must be monotonic.";
                }else if(result!=null&&result.ok&&!DIRECTIONS[dir].turning()){
                    if(g.dpad_up&&!up)measured+=1;if(g.dpad_down&&!down)measured-=1;
                    if(g.dpad_right&&!right)measured+=.1;if(g.dpad_left&&!left)measured-=.1;
                    if(g.right_bumper&&!rb)measured+=10;if(g.left_bumper&&!lb)measured-=10;
                    measured=Math.max(0,Math.round(measured*10)/10.0);
                }else if(result==null&&g.left_bumper&&g.right_bumper&&!(lb&&rb)){
                    drive.clear(DIRECTIONS[dir],slot);status="Selected calibration point cleared";
                }
                snapshot(gamepad1);
                show();idle();
            }
        }finally{if(drive!=null)drive.stop();}
    }
    private void show(){
        Direction d=DIRECTIONS[dir];
        telemetry.addData("Selection", "%s | %.1f s",d,BioBuzzTimedDrive.DURATIONS[slot]);
        telemetry.addData("Battery / IMU", "%.2f V | %s | %.1f deg",drive.battery(),drive.sensor(),drive.heading());
        telemetry.addLine("A run | X next direction | Y next duration | BACK abort/discard");
        telemetry.addLine("Measure after stop. D-pad U/D +/-1, L/R +/-0.1; bumpers +/-10; B save");
        telemetry.addLine("Turns measured automatically. Both bumpers clear selected point (no pending trial).");
        telemetry.addData("Status",status);
        if(result!=null){
            telemetry.addData("Trial", "%s | %.3f s | %.2f V | yaw %.1f deg",result.message,result.seconds,result.volts,result.yawChange);
            telemetry.addData("Encoder diagnostics", "forward %.0f | left %.0f ticks",result.forwardTicks,result.leftTicks);
            telemetry.addData("Measured", "%.1f %s",measured,d.units());
        }
        for(int i=0;i<BioBuzzTimedDrive.DURATIONS.length;i++){
            int n=drive.count(d,i);
            if(n==0)telemetry.addData(BioBuzzTimedDrive.DURATIONS[i]+" s", "NOT CALIBRATED");
            else telemetry.addData(BioBuzzTimedDrive.DURATIONS[i]+" s", "%.2f %s | n=%d | SD %.2f",drive.mean(d,i),d.units(),n,drive.spread(d,i));
        }
        for(Direction v:DIRECTIONS)telemetry.addData(v.name(),"%d/%d points | max %.1f %s",drive.calibratedPoints(v),BioBuzzTimedDrive.DURATIONS.length,drive.maxDistance(v),v.units());
        telemetry.update();
    }
}
