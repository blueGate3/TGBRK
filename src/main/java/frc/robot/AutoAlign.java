package frc.robot;

import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose3d;
import frc.robot.Constants.AlignConst;
import frc.robot.Drivetrain;
import frc.robot.LimelightHelpers;

public class AutoAlign {
    PIDController aaX = new PIDController(AlignConst.pX, AlignConst.iX, AlignConst.dX);
    PIDController aaY = new PIDController(AlignConst.pY, AlignConst.iY, AlignConst.dY);
    PIDController aaRot = new PIDController(AlignConst.pRot, AlignConst.iRot, AlignConst.dRot);
    private final Pose3d currentPose = new Pose3d(); 
    private final AHRS navx = new AHRS(NavXComType.kMXP_SPI); 

    public AutoAlign() {
        LimelightHelpers.setCameraPose_RobotSpace( //all offsets are in meters for distance or degrees for rotation. 
            AlignConst.LL1, //name
            AlignConst.LL1_X, //x offset
            AlignConst.LL1_Y, //y offset
            AlignConst.LL1_Z, //z offset
            AlignConst.LL1_Roll, //roll offset
            AlignConst.LL1_Pitch, //pitch offset
            AlignConst.LL1_Yaw //yaw offset
        );
    }
    public Pose3d getTargetPose3d() {
        return LimelightHelpers.getTargetPose3d_RobotSpace(AlignConst.LL1);
    }

    public double[] AutoAlign(Pose3d setpoint) {
        Pose3d currentPosition = getTargetPose3d();

        double[] aa_pid_values = {
            aaX.calculate(currentPosition.getX(), setpoint.getX()),
            aaY.calculate(currentPosition.getY(), setpoint.getY()),
            aaRot.calculate(currentPosition.getRotation().getZ(), setpoint.getRotation().getZ())
        };
        return aa_pid_values;
    }
}