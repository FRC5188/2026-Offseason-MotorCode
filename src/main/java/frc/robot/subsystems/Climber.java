package frc.robot.subsystems;

import frc.lib.io.motor.MotorIO.PIDSlot;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.mechanisms.linear.LinearMechanism;
import frc.robot.Constants.DoubleMotorConstants;

public class Climber extends SubsystemBase {
    private final LinearMechanism<?> Climber;

    public Climber(LinearMechanism<?> climber) {
        this.Climber = climber;
    }

    @Override
    public void periodic() {
        Climber.periodic();
    }

    public Command Elevate() {
        return this.run(
            () -> {
                Climber.runUnprofiledPosition(DoubleMotorConstants.STARTING_ANGLE, PIDSlot.SLOT_0);
            }
        );
    }
    public Command ElevateDistance(Distance climberLength) {
        return this.run(
            () -> {
                Climber.runUnprofiledLinearPosition(climberLength, PIDSlot.SLOT_0);
            }
        );
    }
}
