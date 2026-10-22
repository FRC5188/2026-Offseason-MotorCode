package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Radians;

import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.io.motor.MotorIO.PIDSlot;
import frc.lib.mechanisms.flywheel.FlywheelMechanism;
import frc.lib.mechanisms.rotary.RotaryMechanism;

public class Turret extends SubsystemBase {
    private final RotaryMechanism<?,?> Yaw;
    private final RotaryMechanism<?,?> Hood;
    private final FlywheelMechanism<?> Flywheel;

    public Turret(RotaryMechanism<?,?> yaw, RotaryMechanism<?,?> hood, FlywheelMechanism<?> flywheel)
    {
        this.Yaw = yaw;
        this.Hood = hood;
        this.Flywheel = flywheel;
    }

    @Override
    public void periodic()
    {
        Yaw.periodic();
        Hood.periodic();
        Flywheel.periodic();

        Logger.recordOutput("3D_Feild/1_2022_Turret_Yaw", new Pose3d[] {new Pose3d(-0.0762,0,0, new Rotation3d(0, 0, Yaw.getPosition().in(Radians)))});
        Logger.recordOutput("3D_Feild/2_2022_Turret_Pitch", new Pose3d[] {new Pose3d(-0.0775-0.0975*Math.cos(Yaw.getPosition().in(Radians)),-0.0975*Math.sin(Yaw.getPosition().in(Radians)),0.48, new Rotation3d(0, Hood.getPosition().in(Radians), Yaw.getPosition().in(Radians)))});
    }

    public Command setTurret(Supplier<Angle> pitchAngle, Supplier<Angle> yawAngle, Supplier<AngularVelocity> flywheelSpeed)
    {
        return this.run(
            () -> {
                Yaw.runUnprofiledPosition(setFilter(yawAngle.get()), PIDSlot.SLOT_0);
                Hood.runUnprofiledPosition(pitchAngle.get(), PIDSlot.SLOT_0);
                Flywheel.runVelocity(flywheelSpeed.get(), PIDSlot.SLOT_0);
            }
        );
    }
    public Angle setFilter(Angle inputAngle) {
        double angularAngle;
            if(inputAngle.in(Degrees) % 360 <= 0) {
                angularAngle = inputAngle.in(Degrees) % 360 + 360;
             }
            else {
                angularAngle = inputAngle.in(Degrees) % 360;
            }
            return Degrees.of(angularAngle);
        }
    }
