package utilitiees;

import physics.Vector2D;

public abstract class Vector2DConverter {
    
    public static double[][] toDoubleArray(Vector2D[] vector){
        double[][] result = new double[2][vector.length];
        for(int i = 0; i < vector.length; i++){
            result[0][i] = vector[i].x;
            result[1][i] = vector[i].y;
        }
        return result;
    }

    public static double[][] toDoubleArray(Vector2D[] vector, double scale){
        double[][] result = new double[2][vector.length];
        for(int i = 0; i < vector.length; i++){
            result[0][i] = vector[i].x*scale;
            result[1][i] = vector[i].y*scale;
        }
        return result;
    }
}
