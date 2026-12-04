package org.firstinspires.ftc.teamcode;
import android.content.Context;
import android.content.SharedPreferences;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import com.qualcomm.robotcore.hardware.*;

/** Competition TeleOp: full field-centric translation, original adaptive shooter. */
@TeleOp(name="BiobuzzTeleop5", group="Linear Opmode")
public class BiobuzzTeleop5 extends LinearOpMode {
    private static final int MAX_RPM=6000, SHOOTER_RPM=3550; // fixed shooter speed
    private static final double TICKS_PER_REV=28, REF_V=12, GATE_CLOSED=150.0/300, GATE_OPEN=90.0/300;
    private static final long SAMPLE_NS=40_000_000L, READY_NS=150_000_000L, LEARN_COOLDOWN_NS=400_000_000L;
    private static final double MIN_V=9,MAX_V=15,READY_RPM=150;
    // Shoot button (G2 RB hold) feed directions -- same as BiobuzzTimedAuton.
    private static final double FEED_INTAKE=-1.0, FEED_INTAKE2=1.0;
    // Shooter jam detection: after reaching speed, if RPM stays below JAM_FRACTION of target
    // for JAM_NS, cut shooter power, close gate and reverse intakes for JAM_CLEAR_NS, then re-spin.
    private static final double JAM_FRACTION=0.5;
    private static final long JAM_NS=300_000_000L, JAM_CLEAR_NS=600_000_000L;
    private FieldDrive drive;
    private DcMotorEx intake,intake2;
    private Launcher shooter;
    private SharedPreferences prefs;
    private double battery=Double.NaN,minBattery=Double.POSITIVE_INFINITY;
    private boolean batteryFault,shootOn,secondOn,secondReverse,aOld,bOld,yOld,debugView,backOld;
    private long pauseUntil;
    private final int rpm=SHOOTER_RPM;

    @Override public final void runOpMode(){
        try{
            drive=new FieldDrive(hardwareMap);
            intake=hardwareMap.get(DcMotorEx.class,"intake");intake2=hardwareMap.get(DcMotorEx.class,"intake2");
            setup(intake,false);setup(intake2,true);intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            prefs=hardwareMap.appContext.getSharedPreferences("biobuzz_single_shooter_v1",Context.MODE_PRIVATE);
            shooter=new Launcher();
            telemetry.addLine("DIRECTION FIX V3 | F+ L+ | stick Y inverted");
            telemetry.addLine("G1 full field-centric | Y or BACK zero heading | X heading hold | RB precision | A auto IMU | Dpad L/R select IMU");
            telemetry.addLine("G2 RB HOLD = auto-shoot (spin up, feed only when READY)");
            telemetry.addLine("G2 A shooter ("+SHOOTER_RPM+" RPM) | B intake2 | Y reverse | left stick Y intake | right stick Y intake2 | BACK debug view");
            telemetry.addLine("Adaptive shooter; gate opens only at speed");
            telemetry.update();waitForStart();if(isStopRequested())return;
            drive.start(gamepad1);aOld=gamepad2.a;bOld=gamepad2.b;yOld=gamepad2.y;backOld=gamepad2.back;
            long lastBattery=0,lastTelemetry=0;int lastJams=0;boolean wasReady=false;
            while(opModeIsActive()){
                long now=System.nanoTime();
                if(now-lastBattery>=SAMPLE_NS){battery=readBattery();lastBattery=now;if(valid(battery))minBattery=Math.min(minBattery,battery);
                    if(!batteryFault&&(!valid(battery)||battery<MIN_V||battery>MAX_V)){batteryFault=true;shooter.fail("Battery cutoff");}}
                if(gamepad2.a&&!aOld)shootOn=!shootOn;
                if(gamepad2.b&&!bOld)secondOn=!secondOn;
                if(gamepad2.y&&!yOld){secondReverse=!secondReverse;pauseUntil=now+250_000_000L;}
                if(gamepad2.back&&!backOld)debugView=!debugView;
                aOld=gamepad2.a;bOld=gamepad2.b;yOld=gamepad2.y;backOld=gamepad2.back;
                if(batteryFault||shooter.fault!=null)shootOn=false;
                drive.update(gamepad1,now);
                // Left stick: intake (inverted). Right stick: intake2 -- down = B's default
                // direction, up = reverse. Stick overrides the B/Y toggle while it's moved.
                double in=-deadband(gamepad2.left_stick_y),stick2=deadband(gamepad2.right_stick_y);
                double in2=stick2!=0?stick2:secondOn&&now>=pauseUntil?(secondReverse?-1:1):0;
                // G2 RB held = auto-shoot: shooter spins up and intakes feed ONLY while READY,
                // so every shot waits for full speed. Overrides manual intake controls.
                boolean shootHeld=gamepad2.right_bumper&&!batteryFault&&shooter.fault==null;
                if(batteryFault)shooter.off();else shooter.update(shootOn||shootHeld?rpm:0,now);
                if(shooter.clearing(now)){in=-FEED_INTAKE;in2=-FEED_INTAKE2;} // jam: back pieces out
                else if(shootHeld){in=shooter.ready?FEED_INTAKE:0;in2=shooter.ready?FEED_INTAKE2:0;}
                intake.setPower(in);intake2.setPower(in2);
                if(shooter.jams!=lastJams){lastJams=shooter.jams;try{gamepad2.rumble(400);}catch(RuntimeException ignored){}}
                // Short double-buzz on G2 the first time the shooter reaches speed after spin-up
                // (not after every shot). everReady resets when the shooter stops or jams.
                if(shooter.everReady&&!wasReady){try{gamepad2.rumbleBlips(2);}catch(RuntimeException ignored){}}
                wasReady=shooter.everReady;
                if(now-lastTelemetry>=100_000_000L&&!debugView){
                    // Driver view: only what matters mid-match.
                    shooter.showShort();
                    telemetry.addData("Heading","%.0f deg | hold %s",Math.toDegrees(drive.heading),drive.holdStatus);
                    if(!"Zeroed".equals(drive.resetStatus))telemetry.addData("Heading reset",drive.resetStatus);
                    telemetry.addData("Intake / Intake2","%.1f / %.1f%s",in,in2,secondReverse?" (B REVERSED)":"");
                    telemetry.addData("Battery","%.1f V%s",battery,batteryFault?" LOCKED - SHOOTER OFF":"");
                    telemetry.addLine("G2 BACK: debug view");
                    telemetry.update();lastTelemetry=now;
                }else if(now-lastTelemetry>=100_000_000L){
                    telemetry.addData("Battery","%.2f V | min %.2f%s",battery,minBattery,batteryFault?" LOCKED":"");
                    telemetry.addData("Heading hold","%s | target %.1f deg",drive.holdStatus,Math.toDegrees(drive.holdTarget));
                    telemetry.addData("Heading","%.1f deg (%s)",Math.toDegrees(drive.heading),drive.source);
                    telemetry.addData("IMU difference","%.1f deg",Math.toDegrees(drive.difference));telemetry.addData("Wall reset",drive.resetStatus);
                    telemetry.addData("Yaw relative (imu / imu2)","%.1f / %.1f deg",Math.toDegrees(drive.yaw1),Math.toDegrees(drive.yaw2));
                    telemetry.addData("Raw stick X / Y","%.2f / %.2f",gamepad1.left_stick_x,gamepad1.left_stick_y);
                    telemetry.addData("Field F / L","%.2f / %.2f",drive.fieldF,drive.fieldL);
                    telemetry.addData("Robot F / L","%.2f / %.2f",drive.robotF,drive.robotL);
                    telemetry.addData("Motor FL / FR / BL / BR","%.2f / %.2f / %.2f / %.2f",drive.motors[0].getPower(),drive.motors[1].getPower(),drive.motors[2].getPower(),drive.motors[3].getPower());
                    telemetry.addData("Intake","%.2f",in);telemetry.addData("Intake2","%.1f | %s",in2,secondReverse?"REVERSED":"NORMAL");
                    telemetry.addData("Intake2 port",intake2.getConnectionInfo()+" / "+intake2.getPortNumber());
                    shooter.show();telemetry.update();lastTelemetry=now;
                }
                idle();
            }
        }finally{if(drive!=null)drive.stop();safeStop(intake);safeStop(intake2);if(shooter!=null)shooter.off();}
    }
    private static void setup(DcMotor m,boolean reverse){m.setPower(0);m.setDirection(reverse?DcMotor.Direction.REVERSE:DcMotor.Direction.FORWARD);m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);}
    private static void safeStop(DcMotor m){if(m!=null)try{m.setPower(0);}catch(RuntimeException ignored){}}
    private static double deadband(double v){return Math.abs(v)<=.04?0:Math.copySign((Math.abs(v)-.04)/.96,v);}
    private static boolean valid(double v){return Double.isFinite(v);}
    private static double clamp(double v,double lo,double hi){return Math.max(lo,Math.min(hi,v));}
    private double readBattery(){double v=Double.POSITIVE_INFINITY;for(VoltageSensor s:hardwareMap.voltageSensor){try{double x=s.getVoltage();if(valid(x)&&x>0)v=Math.min(v,x);}catch(RuntimeException ignored){}}return valid(v)?v:Double.NaN;}

    // Same RLS plant identification and bounded PI/FF gain learning as original TeleOp5.
    private static final class Model {
        static final double H=.05;
        final double[] theta={.143,.132,.004},phi=new double[3],q=new double[3];
        final double[][] cov=new double[3][3];
        int samples,transientSamples;double minX,maxX,minU,maxU,mse;
        boolean learned,loaded;double kp=.85,ki=2,kv=1.08,ks=.03;
        Model(){resetLearning();}
        void resetLearning(){samples=transientSamples=0;minX=minU=Double.POSITIVE_INFINITY;maxX=maxU=Double.NEGATIVE_INFINITY;mse=0;learned=false;for(int i=0;i<3;i++)for(int j=0;j<3;j++)cov[i][j]=i==j?100:0;}
        static boolean plausible(double a,double b,double c){return valid(a)&&valid(b)&&valid(c)&&a>=.025&&a<=.60&&b>=.025&&b<=.65&&c>=-.02&&c<=.10&&a/b>=.45&&a/b<=1.75&&c/b>=-.08&&c/b<=.25;}
        void observe(double oldX,double x,double u,double dt){
            if(dt<.025||dt>.15||oldX<.025||x<.025||u<.08)return;
            double h=dt/H;phi[0]=-h*(oldX+x)*.5;phi[1]=h*u;phi[2]=-h;
            double y=x-oldX,pred=0;for(int i=0;i<3;i++)pred+=phi[i]*theta[i];double e=y-pred;if(Math.abs(e)>.12)return;
            double den=1;for(int i=0;i<3;i++){q[i]=0;for(int j=0;j<3;j++)q[i]+=cov[i][j]*phi[j];den+=phi[i]*q[i];}
            if(!valid(den)||den<=0)return;
            for(int i=0;i<3;i++)theta[i]+=q[i]*e/den;
            for(int i=0;i<3;i++)for(int j=0;j<3;j++)cov[i][j]-=q[i]*q[j]/den;
            if(!valid(theta[0])||!valid(theta[1])||!valid(theta[2])){theta[0]=.143;theta[1]=.132;theta[2]=.004;resetLearning();return;}
            samples++;if(Math.abs(y)>.012)transientSamples++;
            minX=Math.min(minX,x);maxX=Math.max(maxX,x);minU=Math.min(minU,u);maxU=Math.max(maxU,u);
            mse=samples==1?e*e:.97*mse+.03*e*e;
            learned=samples>=35&&transientSamples>=12&&maxX-minX>=.18&&maxU-minU>=.15&&cov[0][0]<20&&cov[1][1]<20&&cov[2][2]<20&&mse<.0016&&plausible(theta[0],theta[1],theta[2]);
        }
        void applyModel(){double a=theta[0],b=theta[1],c=theta[2];if(!plausible(a,b,c))return;double tau=H/a,response=Math.max(.30,.7*tau);kp=clamp(H/(b*response),.20,1.50);ki=clamp(kp/Math.min(tau,4*response),.25,4);kv=clamp(a/b,.55,1.6);ks=clamp(c/b,0,.18);}
    }
    private final class Launcher {
        DcMotorEx motor;ServoImplEx gate;final Model model=new Model();
        String fault,key;int target,faultTarget;double raw=Double.NaN,filtered=Double.NaN,integral,duty,oldX,oldV,reference,peak,faultRpm,faultVolts,faultDuty;
        long sampleTime,readySince,learnAfter,stallSince,reverseSince;boolean gateOpen,ready,previousLearn,wasRunning;
        long jamSince,jamUntil;boolean everReady;int jams;
        boolean clearing(long now){return now<jamUntil;}
        void jam(long now){
            setGate(false,now);motor.setPower(0);duty=integral=0;
            jamUntil=now+JAM_CLEAR_NS;jams++;jamSince=0;everReady=false;
            ready=false;readySince=sampleTime=stallSince=0;previousLearn=false;
        }
        Launcher(){try{
            motor=hardwareMap.get(DcMotorEx.class,"pollenOuttake");setup(motor,true);motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            gate=hardwareMap.tryGet(ServoImplEx.class,"pollenGate");if(gate!=null){gateOpen=true;gate.setPwmRange(new PwmControl.PwmRange(500,2500));gate.setPosition(GATE_CLOSED);gateOpen=false;}else telemetry.addLine("No pollenGate configured");
            key="pollenOuttake:"+motor.getConnectionInfo()+":true";
            load();
        }catch(RuntimeException e){fail("Init: "+e.getMessage());}}
        void update(int rpm,long now){
            if(fault!=null||motor==null)return;
            try{
                if(rpm<=0){off();return;}
                if(!valid(battery)||battery<MIN_V||battery>MAX_V){fail("Battery invalid");return;}
                rpm=Math.min(MAX_RPM,rpm);
                if(rpm!=target){setGate(false,now);readySince=0;ready=false;target=rpm;}
                if(clearing(now)){motor.setPower(0);duty=0;sampleTime=0;return;} // jam clear: wheel off, then re-spin
                if(sampleTime!=0&&now-sampleTime<SAMPLE_NS)return;
                boolean first=sampleTime==0;double dt=first?.04:(now-sampleTime)*1e-9;
                if(dt>.25){fail("Control loop stalled");return;}
                raw=motor.getVelocity()*60/TICKS_PER_REV;
                if(!valid(raw)||Math.abs(raw)>6300){fail("Encoder/overspeed");return;}
                double x=raw/MAX_RPM;
                if(!first&&previousLearn&&!gateOpen&&now>=learnAfter)model.observe(oldX,x,duty*(oldV+battery)/(2*REF_V),dt);
                if(first){reference=clamp(raw,0,target);integral=0;wasRunning=true;}
                reference+=clamp(target-reference,-9000*dt,4500*dt);
                filtered=first?raw:filtered+dt/(.025+dt)*(raw-filtered);
                double error=(reference-filtered)/MAX_RPM,ff=model.ks+model.kv*reference/MAX_RPM,limit=Math.min(battery,REF_V)/REF_V;
                double unsat=ff+model.kp*error+integral;
                if(Math.abs(reference-target)<1&&!((unsat>=limit&&error>0)||(unsat<=0&&error<0)))integral=clamp(integral+model.ki*(Math.abs(error)>.05?.15:1)*error*dt,-.35,.35);
                duty=clamp(clamp(ff+model.kp*error+integral,0,limit)*REF_V/battery,0,1);motor.setPower(duty);
                if(!checkFaults(now))return;
                // Jam: was at speed, now held far below it (a normal shot only dips briefly).
                if(everReady&&target>=1000&&Math.abs(reference-target)<1&&raw<JAM_FRACTION*target){
                    if(jamSince==0)jamSince=now;
                    if(now-jamSince>=JAM_NS){jam(now);return;}
                }else jamSince=0;
                boolean band=target>=500&&Math.abs(reference-target)<1&&Math.abs(raw-target)<=READY_RPM&&Math.abs(filtered-target)<=READY_RPM;
                if(band){if(readySince==0)readySince=now;ready=now-readySince>=READY_NS;}else{readySince=0;ready=false;}
                if(ready)everReady=true;
                setGate(ready,now);previousLearn=!gateOpen&&now>=learnAfter;oldX=x;oldV=battery;sampleTime=now;
            }catch(RuntimeException e){fail("SDK: "+e.getMessage());}
        }
        boolean checkFaults(long now){
            if(!valid(raw)||Math.abs(raw)>6300){fail("Encoder/overspeed");return false;}
            if((duty>=.45)&&target>=1000&&Math.abs(raw)<100){if(stallSince==0)stallSince=now;if(now-stallSince>1_000_000_000L){fail("Stall/encoder disconnected");return false;}}else stallSince=0;
            if(raw< -150){if(reverseSince==0)reverseSince=now;if(now-reverseSince>250_000_000L){fail("Wrong encoder direction");return false;}}else reverseSince=0;return true;
        }
        void setGate(boolean open,long now){if(gate==null||gateOpen==open)return;gate.setPosition(open?GATE_OPEN:GATE_CLOSED);gateOpen=open;learnAfter=now+LEARN_COOLDOWN_NS;}
        void off(){
            if(gate!=null&&(gateOpen||fault!=null))try{gate.setPosition(GATE_CLOSED);gateOpen=false;learnAfter=System.nanoTime()+LEARN_COOLDOWN_NS;}catch(RuntimeException e){if(fault==null)fault="Gate close failed";}
            if(motor!=null)try{motor.setPower(0);}catch(RuntimeException e){if(fault==null)fault="Motor stop failed";}
            if(wasRunning&&fault==null&&model.learned){model.applyModel();save();}
            wasRunning=false;jamUntil=jamSince=0;everReady=false;target=0;reference=duty=integral=0;ready=false;readySince=sampleTime=stallSince=reverseSince=0;previousLearn=false;raw=filtered=Double.NaN;
        }
        void fail(String why){if(fault==null){fault=why;faultTarget=target;faultRpm=raw;faultVolts=battery;faultDuty=duty;}off();}
        void load(){try{String[] v=prefs.getString(key,"").split(",");if(v.length!=3)return;double a=Double.parseDouble(v[0]),b=Double.parseDouble(v[1]),c=Double.parseDouble(v[2]);if(!Model.plausible(a,b,c))return;model.theta[0]=a;model.theta[1]=b;model.theta[2]=c;model.loaded=true;model.applyModel();}catch(RuntimeException ignored){}}
        void save(){try{prefs.edit().putString(key,model.theta[0]+","+model.theta[1]+","+model.theta[2]).apply();}catch(RuntimeException ignored){}}
        void showShort(){
            String state=fault!=null?"FAULT: "+fault:clearing(System.nanoTime())?"JAM - clearing":target==0?"OFF":ready?">>> READY <<<":"spinning up";
            telemetry.addData("Shooter","%s | %.0f / %d RPM%s",state,valid(raw)?raw:0,rpm,jams>0?" | jams "+jams:"");
        }
        void show(){
            telemetry.addData("Shooter","%s | selected %d | target %d | actual %.0f RPM",fault!=null?"FAULT: "+fault:target==0?"OFF":ready?"READY":"RUNNING",rpm,target,raw);
            telemetry.addData("Shooter jams","%d%s",jams,clearing(System.nanoTime())?" (clearing now)":"");
            telemetry.addData("Shooter power/gate","%.0f%% | %s",100*duty,gate==null?"MISSING":gateOpen?"OPEN":"CLOSED");
            if(fault!=null)telemetry.addData("Fault snapshot","%d RPM | %.0f actual | %.2f V | %.2f duty",faultTarget,faultRpm,faultVolts,faultDuty);
            {telemetry.addData("Ramp RPM",reference);telemetry.addData("PI/F","%.3f %.3f %.3f %.3f",model.kp,model.ki,model.kv,model.ks);telemetry.addData("Model","%s | %d samples | %d transient",model.learned?"ADAPTIVE":model.loaded?"SAVED":"BASELINE",model.samples,model.transientSamples);}
            if(motor!=null)telemetry.addData("Shooter port",motor.getConnectionInfo()+" / "+motor.getPortNumber());
        }
    }

    static double[] fieldTranslation(double stickX,double stickY){
        double f=-deadband(stickY),l=-deadband(stickX);
        double norm=Math.max(1,Math.hypot(f,l));
        return new double[]{f/norm,l/norm};
    }

    /** Fully field-centric drive; no robot-relative fallback or bumper override. */
    private static final class FieldDrive {
        // FTC yaw is CCW positive with correct hub mounting orientations.
        // Only change a yaw sign after verifying physical CCW rotation reads negative.
        private static final double IMU1_YAW_SIGN = 1.0;
        private static final double IMU2_YAW_SIGN = 1.0;
        // Heading hold: when the turn stick is released, the robot keeps pointing where it stopped
        // (fights drift while strafing and recovers from bumps). G1 X toggles it.
        // If the robot spins AWAY instead of correcting, flip HOLD_SIGN to -1.0.
        private static final double HOLD_SIGN = 1.0;
        private static final double HOLD_KP = 1.2;                      // turn power per radian of error
        private static final double HOLD_MAX = 0.35;                    // max correction turn power
        private static final double HOLD_DEADBAND = Math.toRadians(1);  // ignore tiny errors (no jitter)
        private static final double HOLD_ABORT = Math.toRadians(30);    // bigger error = hold turns itself off
        private static final long HOLD_CAPTURE_NS = 250_000_000L;       // let turn momentum settle first
        public double holdTarget=Double.NaN;
        public boolean holdOn=true;
        public String holdStatus="ON";
        private long releasedAt;
        private boolean lastX;
        private double fieldF,fieldL,robotF,robotL;
        private final DcMotorEx[] motors;
        private final IMU imu1,imu2;
        private double yaw1=Double.NaN,yaw2=Double.NaN,old1=Double.NaN,old2=Double.NaN;
        private double offset1,offset2;
        private long oldTime,resetStart,stillSince;
        private int pref,mask; private boolean bad1,bad2,lastBack,pending;
        private double still1,still2;
        public double heading=Double.NaN,difference=Double.NaN;
        public String source="NONE",resetStatus="Ready";
        public FieldDrive(HardwareMap h){
            motors=BioBuzzDrive.motors(h);
            imu1=init(h,"imu",RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,RevHubOrientationOnRobot.UsbFacingDirection.UP);
            imu2=init(h,"imu2",RevHubOrientationOnRobot.LogoFacingDirection.LEFT,RevHubOrientationOnRobot.UsbFacingDirection.DOWN);
        }
        private static IMU init(HardwareMap h,String name,RevHubOrientationOnRobot.LogoFacingDirection logo,RevHubOrientationOnRobot.UsbFacingDirection usb){
            try{IMU i=h.get(IMU.class,name);return i.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(logo,usb)))?i:null;}catch(RuntimeException e){return null;}
        }
        private static double yaw(IMU i){try{return i==null?Double.NaN:i.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);}catch(RuntimeException e){return Double.NaN;}}
        private static double wrap(double a){return Math.atan2(Math.sin(a),Math.cos(a));}
        private static boolean valid(double x){return Double.isFinite(x);}
        private static double dead(double x){return Math.abs(x)<=.04?0:Math.copySign((Math.abs(x)-.04)/.96,x);}
        // Heading reset: BACK or Y on gamepad1.
        private static boolean resetPressed(Gamepad g){return g.back||g.y;}
        public void start(Gamepad g){zero();lastBack=resetPressed(g);}
        // Software offsets preserve the zero without resetting the hardware yaw mid-match.
        private void zero(){
            double a=yaw(imu1),b=yaw(imu2);bad1=!valid(a);bad2=!valid(b);
            offset1=a;offset2=b;old1=old2=Double.NaN;oldTime=0;holdTarget=Double.NaN;
            heading=(!bad1||!bad2)?0:Double.NaN;source="RESET";difference=Double.NaN;
            resetStatus=valid(heading)?"Zeroed":"No readable IMU";
        }
        private void read(long now){
            yaw1=wrap(IMU1_YAW_SIGN*(yaw(imu1)-offset1));yaw2=wrap(IMU2_YAW_SIGN*(yaw(imu2)-offset2));
            boolean both=valid(yaw1)&&valid(yaw2);
            difference=both?Math.abs(wrap(yaw1-yaw2)):Double.NaN;
            if(both&&valid(old1)&&valid(old2)&&oldTime!=0&&now-oldTime<150_000_000L&&difference>Math.toRadians(12)){
                double a=Math.abs(wrap(yaw1-old1)),b=Math.abs(wrap(yaw2-old2));
                if(a>Math.toRadians(50)&&b<Math.toRadians(15))bad1=true;
                else if(b>Math.toRadians(50)&&a<Math.toRadians(15))bad2=true;
            }
            old1=yaw1;old2=yaw2;oldTime=now;
            boolean a=valid(yaw1)&&!bad1,b=valid(yaw2)&&!bad2;
            if(pref==1&&a){heading=yaw1;source="CONTROL chosen";}
            else if(pref==2&&b){heading=yaw2;source="EXPANSION chosen";}
            else if(a&&b&&difference<Math.toRadians(12)){
                double taper=Math.min(1,(Math.toRadians(12)-difference)/Math.toRadians(4));
                heading=wrap(yaw1+.5*taper*wrap(yaw2-yaw1));source="FUSED";
            }else if(a){heading=yaw1;source="CONTROL";}
            else if(b){heading=yaw2;source="EXPANSION";}
            else{heading=Double.NaN;source="NONE - DRIVE LOCKED";}
        }
        public void update(Gamepad g,long now){
            int oldPref=pref;
            if(g.a)pref=0;else if(g.dpad_left)pref=1;else if(g.dpad_right)pref=2;
            if(pref!=oldPref)holdTarget=Double.NaN; // heading source changed: recapture
            if(g.x&&!lastX){holdOn=!holdOn;holdTarget=Double.NaN;}
            lastX=g.x;
            boolean reset=resetPressed(g);
            if(reset&&!lastBack){pending=true;resetStart=now;stillSince=0;mask=0;resetStatus="Waiting for stillness";}
            lastBack=reset;read(now);
            if(pending){
                stop();
                // Raw yaw permits recovery even if a sensor had no valid offset at start.
                double a=yaw(imu1),b=yaw(imu2);int m=(valid(a)?1:0)|(valid(b)?2:0);
                if(m==0){pending=false;resetStatus="No readable IMU";return;}
                if(m!=mask||stillSince==0||((m&1)!=0&&Math.abs(wrap(a-still1))>Math.toRadians(1))||((m&2)!=0&&Math.abs(wrap(b-still2))>Math.toRadians(1))){
                    mask=m;stillSince=now;still1=a;still2=b;
                }
                if(now-stillSince>=300_000_000L){zero();pending=false;try{g.rumble(160);}catch(RuntimeException ignored){}}
                else if(now-resetStart>=2_000_000_000L){pending=false;resetStatus="Timeout: press Y/BACK again";}
                return;
            }
            if(!valid(heading)){holdTarget=Double.NaN;stop();return;}
            // Gamepad up is NEGATIVE Y; left is NEGATIVE X. Convert to
            // forward-positive, left-positive BEFORE the inverse heading rotation.
            double[] field=fieldTranslation(g.left_stick_x,g.left_stick_y);
            fieldF=field[0];fieldL=field[1];
            double[] robot=BioBuzzDrive.robotRelative(fieldF,fieldL,heading);
            robotF=robot[0];robotL=robot[1];
            double r=dead(g.right_stick_x); // rotation direction reversed
            double turn=.55*r+.45*r*r*r;
            if(r!=0||!holdOn){
                holdTarget=Double.NaN;releasedAt=now;holdStatus=holdOn?"ON (turning)":"OFF";
            }else if(!valid(holdTarget)){
                holdStatus="ON (settling)";
                if(now-releasedAt>=HOLD_CAPTURE_NS)holdTarget=heading;
            }
            if(r==0&&holdOn&&valid(holdTarget)){
                double err=wrap(holdTarget-heading);
                if(Math.abs(err)>HOLD_ABORT){
                    holdOn=false;holdTarget=Double.NaN;
                    holdStatus="AUTO-OFF (big error / hit?) - G1 X to re-enable";
                }else{
                    turn=Math.abs(err)<HOLD_DEADBAND?0:clamp(HOLD_SIGN*HOLD_KP*err,-HOLD_MAX,HOLD_MAX);
                    holdStatus="ON (holding)";
                }
            }
            BioBuzzDrive.drive(motors,robotF,robotL,turn,g.right_bumper?.35:1);
        }
        public void stop(){fieldF=fieldL=robotF=robotL=0;BioBuzzDrive.stop(motors);}
    }
}
