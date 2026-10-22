package frc.robot.subsystems;

import java.util.function.Supplier;

import frc.lib.io.motor.MotorIO.PIDSlot;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.mechanisms.flywheel.FlywheelMechanism;

public class Index extends SubsystemBase {
    private final FlywheelMechanism<?> leftwheel;
    private final FlywheelMechanism<?> rightwheel;
    private final FlywheelMechanism<?> bottomwheel;

    public Color color;
    public Alliance alliance;
    public Color defaultColor = Color.kBlack;
    public Color filterColor;
    public Color lastColor;
    public boolean triggered = false;
    public double timer = Timer.getTimestamp();
    public double triggerTime;

    public Index(FlywheelMechanism<?> leftwheel, FlywheelMechanism<?> rightwheel, FlywheelMechanism<?> bottomwheel) {
        this.leftwheel = leftwheel;
        this.rightwheel = rightwheel;
        this.bottomwheel = bottomwheel;
    }
    
    // Periodic loop
    @Override
    public void periodic() {
        this.leftwheel.periodic();
        this.rightwheel.periodic();
        this.bottomwheel.periodic();
    }

    // Command (may or may not be broken) (why is it like 50 lines help)
    public Command checkColor(Supplier<Color> color, Supplier<AngularVelocity> angularVelocity) {
        return this.run(
            () -> {
                if(color != Color.kRed && color != Color.kBlue) {
                    if(triggered == true) {
                        if(timer - triggerTime < 1) {
                            filterColor = lastColor;
                        } else {
                        filterColor = Color.kBlack;
                        }
                    } else {
                        triggered = true;
                        triggerTime = timer;
                        filterColor = lastColor;
                    }
                } else {
                    lastColor = color.get();
                    triggered = false;
                    filterColor = color.get();
                }
                if(alliance == Alliance.Red) {
                    if(color == Color.kRed) {
                        rightwheel.runVelocity(angularVelocity.get(), PIDSlot.SLOT_1);
                        leftwheel.runVelocity(angularVelocity.get().times(-1), PIDSlot.SLOT_1);
                        bottomwheel.runVelocity(angularVelocity.get().times(-1), PIDSlot.SLOT_1);
                    }
                    else if(color == Color.kBlue) {
                        rightwheel.runVelocity(angularVelocity.get(), PIDSlot.SLOT_1);
                        leftwheel.runVelocity(angularVelocity.get().times(-1), PIDSlot.SLOT_1);
                        bottomwheel.runVelocity(angularVelocity.get(), PIDSlot.SLOT_1);
                    }
                    else {
                        rightwheel.runVelocity(angularVelocity.get(), PIDSlot.SLOT_1);
                        bottomwheel.runVelocity(angularVelocity.get(), PIDSlot.SLOT_1);
                    }
                }
                else {
                    if(color == Color.kBlue) {
                        rightwheel.runVelocity(angularVelocity.get(), PIDSlot.SLOT_1);
                        leftwheel.runVelocity(angularVelocity.get().times(-1), PIDSlot.SLOT_1);
                        bottomwheel.runVelocity(angularVelocity.get().times(-1), PIDSlot.SLOT_1);
                    }
                    else if(color == Color.kRed) {
                        rightwheel.runVelocity(angularVelocity.get(), PIDSlot.SLOT_1);
                        leftwheel.runVelocity(angularVelocity.get().times(-1), PIDSlot.SLOT_1);
                        bottomwheel.runVelocity(angularVelocity.get(), PIDSlot.SLOT_1);
                    }
                    else {
                        rightwheel.runVelocity(angularVelocity.get(), PIDSlot.SLOT_1);
                        bottomwheel.runVelocity(angularVelocity.get(), PIDSlot.SLOT_1);
                    }
                }
            }
        );
    }
}
