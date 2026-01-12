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
package org.tahomarobotics.robot.vision;

import org.ironmaple.simulation.SimulatedArena;
import org.tahomarobotics.robot.sim.AbstractSimulation;
import org.photonvision.simulation.*;

public class VisionSimulation extends AbstractSimulation {

    private final SimulatedArena arena;
    private final VisionSystemSim aprilTagSimulation;

    VisionSimulation() {
        super("Vision Simulation");

        arena = SimulatedArena.getInstance();
        arena.addCustomSimulation(null);
        aprilTagSimulation = new VisionSystemSim("aprilTagSimulation");
    }

    @Override
    public void update() {
        // null, no need to update at high rate
    }

    @Override
    public void simulationPeriodic() {
        //aprilTagSimulation.update(arena.getSimulatedRobots());
    }

}
