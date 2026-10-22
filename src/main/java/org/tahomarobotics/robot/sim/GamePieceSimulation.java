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
package org.tahomarobotics.robot.sim;

import java.util.List;
import java.util.function.Supplier;
import java.util.stream.Collectors;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.gamepieces.GamePiece;

import edu.wpi.first.math.geometry.Pose3d;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.*;
import org.littletonrobotics.junction.Logger;

public class GamePieceSimulation extends AbstractSimulation {

    private static final String FUEL_TYPE = RebuiltFuelOnField.REBUILT_FUEL_INFO.type();
    private final Supplier<List<Pose3d>> hopperFuel;

    public GamePieceSimulation(Supplier<List<Pose3d>> hopperFuel) {
        super("GamePieceSimulation");
        this.hopperFuel = hopperFuel;
    }

    @Override
    public void simulationPeriodic(int subFrame) {

        if (subFrame != 0) {
            return;
        }

        List<Pose3d> fuels = SimulatedArena.getInstance().getGamePiecesByType(FUEL_TYPE).stream().map(GamePiece::getPose3d).collect(Collectors.toList());
        fuels.addAll(hopperFuel.get());
        Logger.recordOutput("Sim/Fuels", fuels.toArray(Pose3d[]::new));
    }

}
