package org.tahomarobotics.robot.sim;

import java.util.List;
import java.util.stream.Collectors;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.gamepieces.GamePiece;

import edu.wpi.first.math.geometry.Pose3d;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.*;
import org.littletonrobotics.junction.Logger;

public class GamePieceSimulation extends AbstractSimulation {

    private static final String FUEL_TYPE = RebuiltFuelOnField.REBUILT_FUEL_INFO.type();

    public GamePieceSimulation() {
        super("GamePieceSimulation");
    }

    @Override
    public void simulationPeriodic() {

        List<Pose3d> fuels = SimulatedArena.getInstance().getGamePiecesByType(FUEL_TYPE).stream().map(GamePiece::getPose3d).collect(Collectors.toList());
        Logger.recordOutput("Sim/Fuels", fuels.toArray(Pose3d[]::new));
    }

}
