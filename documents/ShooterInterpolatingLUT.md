# Shooter Interpolating Lookup Table Guide

This note walks through how the shooter lookup table (LUT) works so a student can understand, extend, and debug it. It references:

- `src/main/java/org/tahomarobotics/robot/util/InterpolatingLookupTable.java`
- `src/main/java/org/tahomarobotics/robot/shooter/ShooterConstants.java`
- `src/main/java/org/tahomarobotics/robot/shooter/Shooter.java`

## 1. Why use an interpolating LUT?
A shooter often needs a continuous mapping from **distance → mechanism setpoints**. Measuring and deriving a full ballistic model is hard, so we log a handful of “golden” calibration shots and let interpolation fill in the gaps. That’s the LUT: think of it as connecting straight lines between known data points.

When we know the robot distance but not the exact setpoints, the LUT linearly interpolates between the nearest rows to estimate the needed flywheel speed, hood angle, and projectile time of flight.

## 2. Table anatomy
Each LUT entry is `(x, y0, y1, …, yn)` where:

- `x` is the independent variable (meters to the target).
- `y0…yn` are correlated outputs (e.g., flywheel RPS, hood angle degrees, time-of-flight seconds).

Internally the table stores `TreeMap<Double, double[]>`. Every call to `addEntry(x, values…)` clones the data and enforces that every row has the same column count. This guardrail prevents mistakes like inserting only two outputs in one row and three in another.

Interpolation works by finding the floor and ceiling keys surrounding a query `x_query`. The blend factor is `t = (x_query - lower)/(upper - lower)`; each column is interpolated independently: `y_interp[i] = y_lower[i] + t * (y_upper[i] - y_lower[i])`. If the query falls below the first row or above the last row, we clamp to the closest row instead of extrapolating into unsafe regions.

## 3. Example initialization
Below is a shortened code snippet that mirrors the real shooter table. Notice how we convert from wheel surface speed (m/s) to revolutions per second before storing; this keeps downstream code unit-consistent.

```java
private static final InterpolatingLookupTable SHOOTER_LOOKUP_TABLE =
    new InterpolatingLookupTable() {{
        addEntry(2.5, MeterPerSecondToRPS(6.685), 67.689, 1.095);
        addEntry(3.0, MeterPerSecondToRPS(6.903), 63.664, 1.097);
        addEntry(3.5, MeterPerSecondToRPS(7.157), 59.850, 1.100);
    }};
```

When you need more fidelity, continue adding `addEntry` calls with the same column count. The production table currently covers 1.0–5.0 meters in 0.1 m increments.

## 4. Supporting multiple outputs
Because each table cell stores a `double[]`, you can pack as many outputs as you need. For example:

| Index | Meaning                                 | Units |
|-------|------------------------------------------|-------|
| `y0`  | Flywheel angular velocity                | revolutions/second |
| `y1`  | Hood aim angle                           | degrees |
| `y2`  | Estimated flight time (for indexing sync) | seconds |

If you later decide to add `y3 = desired shooter current`, extend every row with that value, update the record that wraps the output, and you instantly have a richer solution vector.

## 5. Wrapping in WPILib Measures
`ShooterConstants.getShooterSolution(distance)` retrieves the `double[]` from the LUT and immediately converts each element into a strongly-typed WPILib measure:

```java
return new ShooterSolution(
    RevolutionsPerSecond.of(values[0]),
    Degrees.of(values[1]),
    Seconds.of(values[2]));
```

Typed measures keep upstream and downstream subsystems honest: if we try to pass the hood angle into a method that expects a velocity, Java will fail to compile, preventing subtle physics bugs at the field.

## 6. Runtime usage flow
1. A command supplies a `Distance` (maybe from vision, odometry, or driver input).
2. The LUT converts that distance to `[velocity, hoodAngle, flightTime]` via interpolation.
3. The shooter subsystem commands the flywheel and hood using those measures.
4. AdvantageKit logs the query and the outputs so you can validate the LUT during testing.
5. When the command ends, the subsystem falls back to `idleBase()` to avoid stale LUT values staying active.

## 7. Student checklist for extending the LUT
- Gather calibration shots at known field marks; record distance and required mechanism setpoints.
- Convert raw units (e.g., wheel surface speed) into the units other code expects **before** inserting into the LUT.
- Keep the entries sorted by distance (the `TreeMap` will handle this automatically, but clean data helps reasoning).
- After editing the table, rerun shooter characterization scripts (`src/tools/shooter_lookup_table.py`) if needed and test with AdvantageScope logging enabled to confirm smooth interpolation.
- Consider adding unit tests that spot-check a few known distances to catch regressions before deploys.

Armed with this mental model, a student can confidently tweak the dataset, add new outputs, or port the pattern to other subsystems (e.g., arm presets, intake speed vs. game piece mass).
