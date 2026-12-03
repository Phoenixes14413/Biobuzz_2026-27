package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Shared physical conventions for TeleOp and timed autonomous.
 * Positive forward, left and turn mean forward, left and CCW respectively.
 * Signs below preserve old forward/turn inputs and reverse the reported bad strafe.
 * VERIFY on the actual robot; change only the corresponding sign if necessary.
 */
public final class BioBuzzDrive {
    private BioBuzzDrive() {}
    public static final String FL = "frontLeft", FR = "frontRight", BL = "backLeft", BR = "backRight";
    public static final DcMotorSimple.Direction LEFT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction RIGHT_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final double FORWARD_SIGN = -1.0;
    public static final double LEFT_SIGN = 1.0;
    public static final double TURN_SIGN = 1.0;

    public static DcMotorEx[] motors(HardwareMap hw) {
        DcMotorEx[] motors = {hw.get(DcMotorEx.class, FL), hw.get(DcMotorEx.class, FR),
                hw.get(DcMotorEx.class, BL), hw.get(DcMotorEx.class, BR)};
        for (int i=0; i<4; i++) {
            motors[i].setPower(0);
            motors[i].setDirection(i % 2 == 0 ? LEFT_DIRECTION : RIGHT_DIRECTION);
            motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        return motors;
    }
    public static double[] robotRelative(double fieldForward, double fieldLeft, double heading) {
        double c = Math.cos(heading), s = Math.sin(heading);
        return new double[]{fieldForward*c + fieldLeft*s, -fieldForward*s + fieldLeft*c};
    }
    public static double[] wheelPowers(double forward, double left, double ccw) {
        double f=FORWARD_SIGN*forward, l=LEFT_SIGN*left, t=TURN_SIGN*ccw;
        return new double[]{f-l-t, f+l+t, f+l-t, f-l+t};
    }
    public static void drive(DcMotor[] motors, double f, double l, double t, double scale) {
        double[] p=wheelPowers(f,l,t);
        double max=1;
        for(double a:p) max=Math.max(max,Math.abs(a));
        for(int i=0;i<4;i++) motors[i].setPower(scale*p[i]/max);
    }
    public static void stop(DcMotor[] motors) {
        if(motors!=null) for(DcMotor m:motors) if(m!=null) try {m.setPower(0);} catch(RuntimeException ignored){}
    }
    public static double forwardTicks(double fl,double fr,double bl,double br) {
        return FORWARD_SIGN*(fl+fr+bl+br)/4.0;
    }
    public static double leftTicks(double fl,double fr,double bl,double br) {
        return LEFT_SIGN*(-fl+fr+bl-br)/4.0;
    }
}
