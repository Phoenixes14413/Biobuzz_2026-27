package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/** Single open-loop timed translation engine used by both the tester and autonomous. */
public final class BioBuzzTimedMotion {
    public enum Direction {
        FORWARD(1,0), BACKWARD(-1,0), LEFT(0,1), RIGHT(0,-1);
        final double forward, left;
        Direction(double forward,double left){this.forward=forward;this.left=left;}
    }
    public static final double POWER=0.50, REFERENCE_VOLTAGE=12.0, MAX_SECONDS=5.0;
    private final LinearOpMode op;
    private final DcMotorEx[] motors;
    private long startNs, durationNs;
    private boolean running, completed;
    private double actualSeconds, volts, appliedPower;
    private String status="Ready";

    public BioBuzzTimedMotion(LinearOpMode op){this.op=op;motors=BioBuzzDrive.motors(op.hardwareMap);}
    public boolean running(){return running;}
    public boolean completed(){return completed;}
    public double elapsedSeconds(){return running?(System.nanoTime()-startNs)/1e9:actualSeconds;}
    public double voltage(){return volts;}
    public double power(){return appliedPower;}
    public String status(){return status;}

    public boolean start(Direction d,double seconds){
        if(running) return false;
        completed=false; actualSeconds=0;
        if(!op.opModeIsActive()){status="Not active";return false;}
        if(d==null||!Double.isFinite(seconds)||seconds<0.1||seconds>MAX_SECONDS){status="Invalid duration";return false;}
        volts=battery();
        if(!Double.isFinite(volts)||volts<9||volts>15){status="Invalid battery voltage";return false;}
        appliedPower=Math.min(1,POWER*REFERENCE_VOLTAGE/volts);
        durationNs=Math.round(seconds*1e9);
        try{
            startNs=System.nanoTime();
            BioBuzzDrive.drive(motors,d.forward*appliedPower,d.left*appliedPower,0,1);
            running=true;status="Running";return true;
        }catch(RuntimeException e){stop();throw e;}
    }
    public void update(boolean cancel){
        if(!running)return;
        if(cancel||!op.opModeIsActive())finish(false,"Cancelled");
        else if(System.nanoTime()-startNs>=durationNs)finish(true,"Complete");
    }
    private void finish(boolean ok,String message){
        BioBuzzDrive.stop(motors);
        actualSeconds=(System.nanoTime()-startNs)/1e9;
        running=false;completed=ok;status=message;
    }
    public void stop(){if(running)finish(false,"Stopped");else BioBuzzDrive.stop(motors);}
    public boolean runSeconds(Direction d,double seconds){
        if(!start(d,seconds))return false;
        try{while(running){update(false);op.idle();}return completed;}
        finally{stop();}
    }
    public boolean forward(double seconds){return runSeconds(Direction.FORWARD,seconds);}
    public boolean backward(double seconds){return runSeconds(Direction.BACKWARD,seconds);}
    public boolean strafeLeft(double seconds){return runSeconds(Direction.LEFT,seconds);}
    public boolean strafeRight(double seconds){return runSeconds(Direction.RIGHT,seconds);}
    private double battery(){
        double result=Double.POSITIVE_INFINITY;
        for(VoltageSensor sensor:op.hardwareMap.voltageSensor){
            try{double v=sensor.getVoltage();if(Double.isFinite(v)&&v>0)result=Math.min(result,v);}catch(RuntimeException ignored){}
        }
        return Double.isFinite(result)?result:Double.NaN;
    }
}
