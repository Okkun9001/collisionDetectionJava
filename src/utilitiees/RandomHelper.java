package utilitiees;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Random;

import javafx.scene.paint.Color;
import physics.Math2D;
import physics.Vector2D;

public abstract class RandomHelper {
    

    /**
     * Returns a random integer between min and max.
     * @param min inclusive
     * @param max exclusive
     * @return random int
     */
    public static int RandomInt(int min, int max){
        if(min > max){ throw new IllegalArgumentException("Min value greater than max value."); }
        Random random = new Random();
        return random.nextInt(max - min) + min;
    }

    public static double RandomDouble(double min, double max){ 
        if(min > max){ throw new IllegalArgumentException("Min value greater than max value."); }
        return Math.random()*(max - min) + min; }

    public static Color RandomColor() {
        int r = RandomInt(0, 256);
        int g = RandomInt(0, 256);
        int b = RandomInt(0, 256);
        return Color.rgb(r, g, b);
    }

    public static boolean RandomBoolean() { return Math.random() < 0.5; };

    /**
     * Generates a random Vector2D with x and y coordinates between -x and x, -y and y.
     * @param x
     * @param y
     * @return Vector2D
     */
    public static Vector2D RandomVector2D(double x, double y){
        return new Vector2D(RandomDouble(-x, x), RandomDouble(-y, y));
    }

    /**
     * Generates a random polygon with N vertices sorted around the centroid.
     * @param N number of vertices
     * @param x vertex x coordinate between -x and x
     * @param y vertex y coordinate between -y and y
     * @return array of Vector2D around the centroid
     */
    public static Vector2D[] RandomPolygon(int N, int x, int y) {
        if (N < 3) {
            throw new IllegalArgumentException("A polygon must have at least 3 vertices.");
        }
        Vector2D[] points = new Vector2D[N];

        // Step 1: Generate N random points
        for (int i = 0; i < N; i++) {
            points[i] = RandomVector2D(x, y);
        }
        // Step 2: Find the centroid of these points
        Vector2D centroid = Math2D.FindArithmeticMean(points);

        // Step 3: Sort the points by polar angle with respect to the centroid
        points = SortByPolarAngle(points, centroid);

        return points;
    }

    private static Vector2D[] SortByPolarAngle(Vector2D[] points, Vector2D centroid) {
        List<Vector2D> sortedPoints = new ArrayList<>();
        for (Vector2D point : points) {
            sortedPoints.add(point);
        }
        Collections.sort(sortedPoints, new Comparator<Vector2D>() {
            @Override
            public int compare(Vector2D p1, Vector2D p2) {
                double angle1 = Math.atan2(p1.y - centroid.y, p1.x - centroid.x);
                double angle2 = Math.atan2(p2.y - centroid.y, p2.x - centroid.x);
                return Double.compare(angle1, angle2);
            }
        });

        return sortedPoints.toArray(new Vector2D[sortedPoints.size()]);
    }

    public static Vector2D[] RandomTriangle(double minAngleDegrees, int xBound, int yBound) {
        if (minAngleDegrees <= 0 || minAngleDegrees >= 60) {
            throw new IllegalArgumentException("Minimum angle must be between 0 and 60 degrees.");
        }

        double minAngleRadians = Math.toRadians(minAngleDegrees);
        Vector2D[] points = new Vector2D[3];

        while (true) {
            // Step 1: Generate 3 random points
            for (int i = 0; i < 3; i++) {
                points[i] = RandomVector2D(xBound, yBound);
            }

            // Step 2: Calculate all angles of the triangle
            double angleA = calculateAngle(points[1], points[0], points[2]);
            double angleB = calculateAngle(points[0], points[1], points[2]);
            double angleC = calculateAngle(points[0], points[2], points[1]);

            // Step 3: Check if all angles are greater than or equal to the minimum angle
            if (angleA >= minAngleRadians && angleB >= minAngleRadians && angleC >= minAngleRadians) {
                return points;
            }
        }
    }

    private static double calculateAngle(Vector2D a, Vector2D b, Vector2D c) {
        Vector2D ab = b.subtract(a);
        Vector2D cb = b.subtract(c);
        return ab.getAngle(cb);
    }
}
