/*
 * MIT License
 *
 * Copyright (c) 2026 Bear Metal
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */
package org.tahomarobotics.robot.util;

import static edu.wpi.first.units.Units.Amps;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.units.measure.Current;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

public abstract class AbstractSubsystem extends SubsystemBase {

    private static final List<AbstractSubsystem> allSubsystems = new ArrayList<>();
    private static final Map<String, SysIdRoutine> sysIdRoutines = new HashMap<>();

    public static List<AbstractSubsystem> getAllSubsystems() {
        return Collections.unmodifiableList(allSubsystems);
    }

    public static Map<String, SysIdRoutine> getSysIdRoutines() {
        return Collections.unmodifiableMap(sysIdRoutines);
    }

    private final String name;

    private Command savedDefaultCommand = null;

    @SuppressWarnings("this-escape")
    public AbstractSubsystem() {
        name = this.getClass().getSimpleName();
        allSubsystems.add(this);
        PerformanceMonitor.registerTask("Subsystem/" + name, PerformanceMonitor.PERIOD_SLOW_MS);
    }

    public void registerSysIdRoutine(String routineName, SysIdRoutine routine) {
       sysIdRoutines.put(routineName, routine);
    }

    public void restoreDefaultCommand() {
        removeDefaultCommand();
        if (savedDefaultCommand != null) {
            setDefaultCommand(savedDefaultCommand);
        }
    }

    public void clearDefaultCommand() {
        savedDefaultCommand = getDefaultCommand();
        removeDefaultCommand();
    }

    public final void periodic() {
        PerformanceMonitor.logExecutionTime("Subsystem/" + name, this::subsystemPeriodic);
    }

    public final void simulationPeriodic() {}

    public abstract void subsystemPeriodic();

    class SystemCheckMotor {
        String name;
        TalonFX motor;
        Current minNominal;
        Current maxNominal;

        SystemCheckMotor(String name, TalonFX motor, Current minNominal, Current maxNominal) {
            this.name = name;
            this.motor = motor;
            this.minNominal = minNominal;
            this.maxNominal = maxNominal;
        }

        private Current total = Amps.of(0);
        private int count = 0;

        Current getSupplyCurrent() {
            return motor.getSupplyCurrent().getValue();
        }

        void measureCurrent() {
            total = total.plus(getSupplyCurrent());
            count++;
        }

        void clearAverage() {
            total = Amps.of(0);
            count = 0;
        }

        Current getAverageCurrent() {
            return count > 0 ? total.div(count) : Amps.of(0);
        }

        boolean getIsNominal() {
            Current avg = getAverageCurrent();
            return avg.gt(minNominal) && avg.lt(maxNominal);
        }
    }

    class SystemCheckRoutine {
        String name;
        Command command;
        Subsystem requirement;
        SystemCheckMotor[] motors;

        SystemCheckRoutine(String name, Subsystem requirement,  SystemCheckMotor... motors) {
            this.name = name;
            this.requirement = requirement;
            this.motors = motors;
        }

        private void measureCurrents() {
            for (SystemCheckMotor motor : motors) {
                motor.measureCurrent();
            }
        }

        private void clearAverages() {
            for (SystemCheckMotor motor : motors) {
                motor.clearAverage();
            }
        }

        Command getCommand() {
            Command measureCommand = requirement.runOnce(this::clearAverages)
                .andThen(requirement.run(this::measureCurrents));
            
            return command.raceWith(measureCommand)
                .andThen(requirement.runOnce(() -> {
                    for (SystemCheckMotor motor : motors) {
                        System.out.println(name + " - " + motor.name + " average current: " + motor.getAverageCurrent());
                        if (!motor.getIsNominal()) {
                            System.out.println(name + " - " + motor.name + " is out of nominal range! Nominal is " + motor.minNominal + "A to " + motor.maxNominal + "A");
                        }
                    }
            }));
        }
    }
}