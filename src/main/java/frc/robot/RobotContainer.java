// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj.XboxController;
import frc.robot.Constants.DriveConst;

public class RobotContainer {

  XboxController driverController = new XboxController(0);
  Drivetrain drivetrain = new Drivetrain();
  AutoAlign autoAlign = new AutoAlign();

  private double driverXStick = 0;
  private double driverYStick = 0;
  private double driverRotStick = 0;

  public RobotContainer() {
    configureBindings();
  }

  private void configureBindings() {
    
  }

  public void driverController() {
    if(driverController.getLeftTriggerAxis() > .5) {
      double[] outputs = autoAlign.AutoAlign(new Pose3d()); //autoaligns so we're 0,0,0 in robot pose from tag. offsets are already handled in the constructor of autoalign. 
        drivetrain.drive(
        outputs[0],
        outputs[1],
        outputs[2],
        false,
        false
      );
    }
    else {
      driverXStick = driverController.getRawAxis(0);
      driverYStick = driverController.getRawAxis(1);
      driverRotStick = driverController.getRawAxis(4);
        
      driverXStick = MathUtil.applyDeadband(driverXStick, .08);
      driverYStick = MathUtil.applyDeadband(driverYStick, .08);
      driverRotStick = MathUtil.applyDeadband(driverRotStick, .08);

      driverXStick *= DriveConst.speedLimiter;
      driverYStick *= DriveConst.speedLimiter;
      driverRotStick *= .66; //dont have constant bc never been an issue/needed to be changed. 
    
      drivetrain.drive(
        driverXStick, 
        driverYStick, 
        driverRotStick, 
        true,
        false //depends on the driver but i doubt we'll use this, check with driver next season for possible removal unless we want it for auto scoring. 
        );
    }

    if(driverController.getYButton()) {
      drivetrain.resetNavX();
    }
  }
}
