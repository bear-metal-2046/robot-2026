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
