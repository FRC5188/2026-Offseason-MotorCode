package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Radians;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.io.motor.MotorIO.PIDSlot;
import frc.lib.mechanisms.flywheel.FlywheelMechanism;
import frc.robot.Constants.DoubleMotorConstants;
import frc.robot.Constants.SingleMotorConstants;

public class Intake extends SubsystemBase {
    private final FlywheelMechanism<?> Roller;
    private final FlywheelMechanism<?> Pivot;
    public Intake(FlywheelMechanism<?> roller, FlywheelMechanism<?> pivot)
    {
        this.Pivot = pivot;
        this.Roller = roller;
    }

    @Override
    public void periodic()
    {
        Roller.periodic();
        Pivot.periodic();

        Logger.recordOutput("3D_Feild/0_2022_RobotPose", new Pose3d[] {new Pose3d(3.75,3.25,0.075, new Rotation3d(0, 0, 0))});
        Logger.recordOutput("3D_Feild/1_2022_Turret_Yaw", new Pose3d[] {new Pose3d(0.0,0,0, new Rotation3d(0, 0,0))});
        Logger.recordOutput("3D_Feild/2_2022_Turret_Pitch", new Pose3d[] {new Pose3d(0.0,0,0, new Rotation3d(0, 0,0))});
        Logger.recordOutput("3D_Feild/3_2022_Intake", new Pose3d[] {new Pose3d(0.19,0,0.37, new Rotation3d(0, Pivot.getPosition().in(Radians), 0))});
    }

    public Command setStow()
    {
        return this.run(
            () -> {
                Roller.runCoast();
                Pivot.runUnprofiledPosition(DoubleMotorConstants.Setpoint.STOW.getSetpoint(), PIDSlot.SLOT_0);
            }
        );
    }

    public Command setUnjam()
    {
        return this.run(
            () -> {
                Roller.runVelocity(SingleMotorConstants.Setpoint.UNJAM.getSetpoint(), PIDSlot.SLOT_3);
                Pivot.runUnprofiledPosition(DoubleMotorConstants.Setpoint.RAISED.getSetpoint(), PIDSlot.SLOT_0);
            }
        );
    }

    public Command setIntake()
    {
        return this.run(
            () -> {
                Roller.runVelocity(SingleMotorConstants.Setpoint.INTAKE.getSetpoint(), PIDSlot.SLOT_3);
                Pivot.runUnprofiledPosition(DoubleMotorConstants.Setpoint.RAISED.getSetpoint(), PIDSlot.SLOT_0);
            }
        );
    }
}
