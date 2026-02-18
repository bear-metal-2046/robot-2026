    package org.tahomarobotics.robot.util;
    import java.util.Arrays;
    import java.util.Map;
    import java.util.TreeMap;

    public class InterpolatingLookupTable {
        private final TreeMap<Double, double[]> map = new TreeMap<>();
        private int colums = -1;

        public void addEntry(double input, double... outputs) {
            if (outputs == null || outputs.length == 0) {
                throw new IllegalArgumentException("InterpolatingLookupTable.addEntry requires at least 1 output column.");
            }

            if (colums < 0){
                colums = outputs.length;
            } else if (outputs.length != colums) {
                throw new IllegalArgumentException(
                        "Column count mismatch. Expected " + colums + " outputs but got " + outputs.length + ".");
            }
            map.put(input,Arrays.copyOf(outputs, outputs.length));
            }

        public double[] get(double query){
            if(map.isEmpty()){
                throw new IllegalStateException("InterpolatingLookupTable is empty.");
            }
            Map.Entry<Double, double[]> floor = map.floorEntry(query);
            Map.Entry<Double, double[]> ceil = map.ceilingEntry(query);

            // Clamp low
            if (floor == null) {
                return Arrays.copyOf(map.firstEntry().getValue(), colums);
            }
            // Clamp high
            if (ceil == null) {
                return Arrays.copyOf(map.lastEntry().getValue(), colums);
            }

            double x0 = floor.getKey();
            double x1 = ceil.getKey();
            double[] y0 = floor.getValue();
            double[] y1 = ceil.getValue();

            if (x1 == x0) {
                return Arrays.copyOf(y0, colums);
            }

            double t = (query - x0) / (x1 - x0);

            double[] result = new double[colums];
            for (int i = 0; i < colums; i++) {
                result[i] = y0[i] + t * (y1[i] - y0[i]);
            }
            return result;
        }

        /** @return number of output columns per row, or -1 if no entries exist yet. */
        public int getColumnCount() {
            return colums;
        }

        /** @return number of rows in the table. */
        public int size() {
            return map.size();
        }

        /** Removes all entries. */
        public void clear() {
            map.clear();
            colums = -1;
        }
    }