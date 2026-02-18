# Shooter LUT Exercise

You now own the shooter lookup table (LUT) feature. This guide outlines the steps to implement your own multi-output interpolating LUT without copy-pasting the full solution. Work through each section in order, test after every step, and lean on your mentor when you hit blockers.

## Learning goals
- Understand why interpolation is useful for mechanism setpoints.
- Build a reusable `InterpolatingLookupTable` class.
- Feed real calibration data into the LUT and wrap outputs in WPILib measures.
- Use the LUT inside a command/subsystem flow (constants → subsystem → command → logger).

## Prerequisites
- You have cloned the repo and can build it with `./gradlew build`.
- You can run the simulator or unit tests to verify logic changes.
- You have a set of calibration shots: distance (m) → flywheel surface speed (m/s) → hood angle (deg) → optional metadata (e.g., time of flight).

## Step 1 – Sketch the API
Before writing code, draft the desired API in comments:

```java
// InterpolatingLookupTable table = new InterpolatingLookupTable();
// table.addEntry(double input, double... outputs);
// double[] outputs = table.get(double query);
```

Decide how many outputs you need. Start with three columns (velocity, hood angle, flight time) and note how you would extend to four later.

## Step 2 – Implement the table structure
1. Create `InterpolatingLookupTable.java` (or open the existing file if it already exists but is empty).
2. Back it with a `TreeMap<Double, double[]>` so the keys stay sorted for interpolation.
3. Track the number of columns from the first entry. Whenever `addEntry` is called, verify `values.length` matches the stored column count.
4. In `get(query)`, compute:
   ```java
   double t = (query - lowerKey) / (upperKey - lowerKey);
   result[i] = lower[i] + t * (upper[i] - lower[i]);
   ```
5. Clamp to the first or last row when the query lies outside the table range.

> Tip: write at least one unit test that inserts two rows and queries a midpoint to confirm the interpolation math.

## Step 3 – Populate shooter constants with real data
1. In `ShooterConstants`, add a helper that converts wheel linear speed to angular velocity (`MeterPerSecondToRPS`).
2. Create a static LUT instance and initialize it inside an instance initializer block:
   ```java
   private static final InterpolatingLookupTable SHOOTER_LOOKUP_TABLE =
       new InterpolatingLookupTable() {{
           addEntry(2.0, MeterPerSecondToRPS(6.505), 71.906, 1.092);
           // continue adding rows…
       }};
   ```
3. Source the numbers from `src/tools/shooter_lookup_table.csv` or your own calibration sheet. Keep the rows roughly 0.1 m apart for smoothness.

## Step 4 – Wrap outputs in WPILib measures
Create a small record or class to represent a shooter solution:

```java
record ShooterSolution(AngularVelocity velocity, Angle hoodAngle, Time flightTime) {}
```

When you fetch the `double[]` from the LUT, convert each column immediately:

```java
double[] values = SHOOTER_LOOKUP_TABLE.get(distance.in(Meters));
return new ShooterSolution(
    RevolutionsPerSecond.of(values[0]),
    Degrees.of(values[1]),
    Seconds.of(values[2]));
```

This keeps the rest of your code strongly typed and less error prone.

## Step 5 – Consume the LUT inside the shooter subsystem
1. Inject a `Supplier<Distance>` into the `aimShooter` command.
2. Each loop, call `ShooterConstants.getShooterSolution(distance)` and apply the resulting measures:
   ```java
   shooter.setAngularVelocity(solution.velocity());
   shooter.setHoodAngle(solution.hoodAngle());
   ```
3. Log `distance`, `hoodAngle`, `velocity`, and `timeOfFlight` through AdvantageKit so you can verify interpolation in real time.
4. Ensure `finallyDo` (or a similar hook) drops the shooter back to idle when the command exits.

## Step 6 – Validate and iterate
- Plot LUT outputs vs. distance (the Python script in `src/tools/shooter_lookup_table.py` can help).
- Add a test that confirms `get(2.5)` returns expected values within tolerance.
- During simulation, sweep distance inputs and watch for smooth transitions; any discontinuity means a data typo.
- Capture feedback from drive team and adjust LUT entries (never edit just one column—update the whole row).

## Stretch goals
- Extend the LUT to include feeder velocity or LED state (`y3`, `y4`).
- Generalize the class into a utility package so other subsystems (arm, climber) can reuse it.
- Write a CSV import helper that populates the LUT at startup instead of hardcoding values.

Work methodically, test often, and treat the LUT as a living calibration artifact rather than a magic constant blob.
