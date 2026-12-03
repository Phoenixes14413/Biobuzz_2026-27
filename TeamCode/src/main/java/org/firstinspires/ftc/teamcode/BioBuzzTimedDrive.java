package org.firstinspires.ftc.teamcode;

import android.content.Context;
import android.content.SharedPreferences;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import java.util.Locale;
import java.util.function.BooleanSupplier;

/** Open-loop translation/turn duration, with IMU heading hold during translation only. */
public final class BioBuzzTimedDrive {
    public enum Direction {
        FORWARD(1,0,0), BACKWARD(-1,0,0), LEFT(0,1,0), RIGHT(0,-1,0),
        TURN_LEFT(0,0,1), TURN_RIGHT(0,0,-1);
        final double f,l,t;
        Direction(double f,double l,double t){this.f=f;this.l=l;this.t=t;}
        public boolean turning(){return t!=0;}
        public String units(){return turning()?"deg":"in";}
    }
    // These settings must be identical in calibration and autonomous. Changing them invalidates the profile.
    public static final double POWER=0.50, REF_VOLTAGE=12.0, TURN_POWER=0.30;
    public static final double SETTLE_SECONDS=0.40, HEADING_KP=0.018, MAX_CORRECTION=0.20;
    public static final double[] DURATIONS={0.5,1.0,2.0,3.0};
    public static final double MAX_SECONDS=3.0;
    private static final String KEY="biobuzz_timed_v2_"+POWER+"_"+TURN_POWER+"_"+REF_VOLTAGE+"_"+SETTLE_SECONDS+"_"+HEADING_KP+"_"+MAX_CORRECTION+"_"+BioBuzzDrive.FORWARD_SIGN+"_"+BioBuzzDrive.LEFT_SIGN+"_"+BioBuzzDrive.TURN_SIGN;
    private final LinearOpMode op;
    private final DcMotorEx[] motors;
    private final IMU imu;
    private final SharedPreferences prefs;
    private final String sensorName;

    public BioBuzzTimedDrive(LinearOpMode op){
        this.op=op;
        motors=BioBuzzDrive.motors(op.hardwareMap);
        IMU first=init(op.hardwareMap,"imu",RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,RevHubOrientationOnRobot.UsbFacingDirection.UP);
        if(first!=null && Double.isFinite(readYaw(first))){imu=first;sensorName="imu";}
        else {imu=init(op.hardwareMap,"imu2",RevHubOrientationOnRobot.LogoFacingDirection.LEFT,RevHubOrientationOnRobot.UsbFacingDirection.DOWN);sensorName="imu2";}
        prefs=op.hardwareMap.appContext.getSharedPreferences(KEY+"_"+sensorName,Context.MODE_PRIVATE);
    }
    private static IMU init(HardwareMap h,String name,RevHubOrientationOnRobot.LogoFacingDirection logo,RevHubOrientationOnRobot.UsbFacingDirection usb){
        try{IMU i=h.get(IMU.class,name);return i.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(logo,usb)))?i:null;}catch(RuntimeException e){return null;}
    }
    private static double readYaw(IMU i){try{return i==null?Double.NaN:i.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);}catch(RuntimeException e){return Double.NaN;}}
    private static double wrap(double x){return Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(x)),Math.cos(Math.toRadians(x))));}
    public double heading(){return readYaw(imu);}
    public String sensor(){return sensorName;}
    private static double clamp(double v,double lo,double hi){return Math.max(lo,Math.min(hi,v));}
    public double battery(){double v=Double.POSITIVE_INFINITY;for(VoltageSensor s:op.hardwareMap.voltageSensor){try{double a=s.getVoltage();if(Double.isFinite(a)&&a>0)v=Math.min(v,a);}catch(RuntimeException ignored){}}return Double.isFinite(v)?v:Double.NaN;}
    public void stop(){BioBuzzDrive.stop(motors);}
    private int[] ticks(){int[] p=new int[4];for(int i=0;i<4;i++)p[i]=motors[i].getCurrentPosition();return p;}
    private static double elapsed(long start){return (System.nanoTime()-start)*1e-9;}
    public static final class Result {
        public final boolean ok;
        public final String message;
        public final double seconds, yawChange, volts, forwardTicks,leftTicks;
        Result(boolean ok,String message,double seconds,double yawChange,double volts,double forwardTicks,double leftTicks){this.ok=ok;this.message=message;this.seconds=seconds;this.yawChange=yawChange;this.volts=volts;this.forwardTicks=forwardTicks;this.leftTicks=leftTicks;}
    }
    /** Same exact execution for calibration and autonomous. Callback may service a shooter or other mechanism. */
    public Result runSeconds(Direction d,double seconds,Runnable service,BooleanSupplier cancel){
        if(d==null||!Double.isFinite(seconds)||seconds<=0||seconds>MAX_SECONDS)throw new IllegalArgumentException("Time must be >0 and <= "+MAX_SECONDS+" s");
        double startHeading=heading(), previous=startHeading, yaw=0, sumV=0, actual=0;
        int n=0;int[] start=ticks();long begin=System.nanoTime();String fault=null;
        try{
            if(!Double.isFinite(startHeading))fault="No usable IMU";
            while(fault==null && op.opModeIsActive() && !cancel.getAsBoolean() && elapsed(begin)<seconds){
                double h=heading(),v=battery();
                if(!Double.isFinite(h)){fault="IMU failed";break;}
                if(!Double.isFinite(v)||v<9||v>15){fault="Battery outside 9-15 V";break;}
                double dh=wrap(h-previous);if(Math.abs(dh)>45){fault="IMU jump";break;}
                yaw+=dh;previous=h;
                if(!d.turning()&&Math.abs(yaw)>20){fault="Heading deviation >20 deg: check turn sign";break;}
                double base=(d.turning()?TURN_POWER:POWER)*REF_VOLTAGE/v;
                double correction=d.turning()?d.t*base:clamp(-HEADING_KP*yaw,-MAX_CORRECTION,MAX_CORRECTION)*REF_VOLTAGE/v;
                // Keep translation below saturation so voltage compensation remains meaningful.
                BioBuzzDrive.drive(motors,d.f*base,d.l*base,correction,1.0);
                sumV+=v;n++;service.run();op.idle();
            }
            actual=elapsed(begin);
            if(fault==null&&(!op.opModeIsActive()||cancel.getAsBoolean()))fault="Cancelled";
        }finally{stop();}
        long settling=System.nanoTime();
        while(fault==null&&op.opModeIsActive()&&!cancel.getAsBoolean()&&elapsed(settling)<SETTLE_SECONDS){
            double h=heading();if(!Double.isFinite(h)){fault="IMU failed during stop";break;}
            double dh=wrap(h-previous);if(Math.abs(dh)>45){fault="IMU jump during stop";break;}
            yaw+=dh;previous=h;service.run();op.idle();
        }
        if(fault==null&&(!op.opModeIsActive()||cancel.getAsBoolean()))fault="Cancelled";
        if(fault==null&&n==0)fault="No motor commands sent";
        if(fault==null&&actual>seconds+0.15)fault="Timing overrun; repeat test";
        if(fault==null&&!d.turning()&&Math.abs(yaw)>8)fault="Final heading error >8 deg";
        if(fault==null&&d.turning()&&yaw*d.t<=0)fault="Turn went wrong way or did not move";
        int[] end=ticks();double a=end[0]-start[0],b=end[1]-start[1],c=end[2]-start[2],e=end[3]-start[3];
        return new Result(fault==null,fault==null?"Complete":fault,actual,yaw,n==0?Double.NaN:sumV/n,
                BioBuzzDrive.forwardTicks(a,b,c,e),BioBuzzDrive.leftTicks(a,b,c,e));
    }
    public Result runSeconds(Direction d,double seconds){return runSeconds(d,seconds,()->{},()->false);}
    private static String key(Direction d,int index){return d.name()+"_"+index;}
    public int count(Direction d,int i){return (int)prefs.getFloat(key(d,i)+"_n",0);}
    public double mean(Direction d,int i){return prefs.getFloat(key(d,i)+"_mean",0);}
    public double spread(Direction d,int i){int n=count(d,i);return n>1?Math.sqrt(Math.max(0,prefs.getFloat(key(d,i)+"_m2",0)/(n-1))):Double.NaN;}
    /** Online mean and variance; repeated trials do not overwrite earlier observations. */
    public boolean save(Direction d,int i,double measurement){
        if(i<0||i>=DURATIONS.length||!Double.isFinite(measurement)||measurement<=0||measurement>(d.turning()?720:144))return false;
        int n=count(d,i);double old=mean(d,i),m=old+(measurement-old)/(n+1),m2=prefs.getFloat(key(d,i)+"_m2",0)+(measurement-old)*(measurement-m);
        for(int j=0;j<DURATIONS.length;j++)if(j!=i&&count(d,j)>0&&((j<i&&mean(d,j)>=m)||(j>i&&mean(d,j)<=m)))return false;
        return prefs.edit().putFloat(key(d,i)+"_n",n+1).putFloat(key(d,i)+"_mean",(float)m).putFloat(key(d,i)+"_m2",(float)m2).commit();
    }
    public void clear(Direction d,int i){prefs.edit().putFloat(key(d,i)+"_n",0).putFloat(key(d,i)+"_mean",0).putFloat(key(d,i)+"_m2",0).commit();}
    public int calibratedPoints(Direction d){int n=0;for(int i=0;i<DURATIONS.length;i++)if(count(d,i)>0)n++;return n;}
    public double maxDistance(Direction d){double m=0;for(int i=0;i<DURATIONS.length;i++)if(count(d,i)>0)m=mean(d,i);return m;}
    /** Piecewise inverse calibration. Never extrapolate beyond a measured duration. */
    public double secondsFor(Direction d,double distance){
        if(!Double.isFinite(distance)||distance<=0)throw new IllegalArgumentException("Distance/angle must be positive");
        double lastD=0,lastT=0;
        for(int i=0;i<DURATIONS.length;i++)if(count(d,i)>0){double m=mean(d,i);if(m<=lastD)throw new IllegalStateException("Nonmonotonic calibration: "+d);if(distance<=m)return lastT+(DURATIONS[i]-lastT)*(distance-lastD)/(m-lastD);lastD=m;lastT=DURATIONS[i];}
        throw new IllegalStateException(String.format(Locale.US,"%s %.1f exceeds calibrated range %.1f %s; calibrate longer or split the move",d,distance,lastD,d.units()));
    }
    public void move(Direction d,double distance,Runnable service){
        if(!op.opModeIsActive())return;
        Result r=runSeconds(d,secondsFor(d,distance),service,()->false);
        if(!r.ok&&op.opModeIsActive())throw new IllegalStateException(r.message);
    }
    public void move(Direction d,double distance){move(d,distance,()->{});}
    public void forward(double inches){move(Direction.FORWARD,inches);}
    public void backward(double inches){move(Direction.BACKWARD,inches);}
    public void strafeLeft(double inches){move(Direction.LEFT,inches);}
    public void strafeRight(double inches){move(Direction.RIGHT,inches);}
    public void turnLeft(double degrees){move(Direction.TURN_LEFT,degrees);}
    public void turnRight(double degrees){move(Direction.TURN_RIGHT,degrees);}
}
