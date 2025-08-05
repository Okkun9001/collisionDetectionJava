package physics;

import java.util.ArrayList;
import java.util.List;

public abstract class PolygonHandler {

    static List<Vector2D[]> returnShapes = new ArrayList<>();

    static Vector2D[] polyVerteces;

    static List<Integer[]> shapesByClockwiseIndex = new ArrayList<>();

    public static int[][] DecomposePolygon(Vector2D[] verteces){
        returnShapes.clear();
        shapesByClockwiseIndex.clear();
        polyVerteces = verteces;
        Integer[] shape = new Integer[verteces.length];
        for(int i=0; i< verteces.length; i++){
            shape[i] = i;
        }
        splitPolygonRecurse(shape);

        int[][] shapesIndexes = new int[shapesByClockwiseIndex.size()][];
        for(int i=0; i<shapesByClockwiseIndex.size(); i++){
            shapesIndexes[i] = new int[shapesByClockwiseIndex.get(i).length];
            for(int j=0; j<shapesByClockwiseIndex.get(i).length; j++){
                shapesIndexes[i][j] = shapesByClockwiseIndex.get(i)[j];
            }
        }

        return shapesIndexes;
    }

    public static boolean splitPolygonRecurse(Integer[] indexes){

        List<Integer> concaveEdges = isConcave(indexes);        
        
        if(concaveEdges.size() != 0){
            for(int concaveEdge : concaveEdges){
                int i = concaveEdge;
                int prevI = (i+indexes.length-1) % indexes.length;
                int nextI = (i+1) % indexes.length;
                for(int j=0; j<indexes.length; j++){
                    //Check splits with all other edges except the current edge and its neighbors
                    if(j != i && j != prevI && j != nextI){
                        int startIndex = i;
                        int endIndex = j;
                        
                        if(!isValidSplit(indexes, startIndex, endIndex)){
                            continue;
                        }
                        
                        //CREATE NEW POLYGONS
                        Integer[] poly1 = createPolygon(indexes, startIndex, endIndex);
                        Integer[] poly2 = createPolygon(indexes, endIndex, startIndex);
                        boolean poly1Convex = splitPolygonRecurse(poly1); //Split recursively if not convex
                        boolean poly2Convex = splitPolygonRecurse(poly2); //Split recursively if not convex
                        
                        if(poly1Convex && poly2Convex){
                            return true;
                        }
                        returnShapes.clear();
                    }
                }
            }
        } else {
            if(indexes.length > 2){
                shapesByClockwiseIndex.add(indexes);
                return true;
            }
        }
        return false;
    }

    private static Integer[] createPolygon(Integer[] indexes, int startIndex, int endIndex) {
        List<Integer> polygon = new ArrayList<>();
        for (int i = startIndex; i != endIndex; i = (i + 1) % indexes.length) {
            polygon.add(indexes[i]);
        }
        polygon.add(indexes[endIndex]);
        return polygon.toArray(new Integer[0]);
    }

    private static boolean isValidSplit(Integer[] indexes, int startIndex, int endIndex) {

        Vector2D dir = polyVerteces[indexes[endIndex]].subtract(polyVerteces[indexes[startIndex]]);
        Vector2D pStart = polyVerteces[indexes[startIndex]].add(dir.multiply(0.01));
        Vector2D pEnd = polyVerteces[indexes[endIndex]].add(dir.multiply(-0.01));

        // Check if both points are inside the polygon
        if (!isPointInPolygon(indexes, pStart) || !isPointInPolygon(indexes, pEnd)) {
            return false;
        }
        
        // Check if the line intersects any polygon edges
        Line splitLine = new Line(polyVerteces[indexes[startIndex]], polyVerteces[indexes[endIndex]]);
        for (int i = 0; i < indexes.length; i++) {
            int nextI = (i + 1) % indexes.length;
            if (i == startIndex || i == endIndex || nextI == startIndex || nextI == endIndex) {
                continue;
            }
            Line edgeLine = new Line(polyVerteces[indexes[i]], polyVerteces[indexes[nextI]]);
            if (findIntersection(splitLine, edgeLine) != null) {
                return false;
            }
        }

        return true;
    }

    //RAYCASTING - how many times a ray, casted from the point crosses the edges of the polygon
    private static boolean isPointInPolygon(Integer[] indexes, Vector2D point) {
        int crossings = 0;
        for (int i = 0; i < indexes.length; i++) {
            Vector2D v1 = polyVerteces[indexes[i]];
            Vector2D v2 = polyVerteces[indexes[(i + 1) % indexes.length]];
            if (((v1.y > point.y) != (v2.y > point.y)) &&
                (point.x < (v2.x - v1.x) * (point.y - v1.y) / (v2.y - v1.y) + v1.x)) {
                crossings++;
            }
        }
        return (crossings % 2 != 0);

    }
    

    public static boolean isConvex(Integer[] verteces){
        return isConcave(verteces) == null && verteces.length > 2;
    }

    public static List<Integer> isConcave(Integer[] indexes){

        if(indexes.length < 4){
            return new ArrayList<>();
        }

        List<Integer> concaveEdges = new ArrayList<>();

        for(int i = 0; i < indexes.length; i++){
            
            int a = i;
            int b = (i-1+indexes.length) % indexes.length;
            int c = (i+1) % indexes.length;

            Vector2D A = polyVerteces[indexes[a]];
            Vector2D B = polyVerteces[indexes[b]];
            Vector2D C = polyVerteces[indexes[c]];
            
            Vector2D AB = B.subtract(A);
            Vector2D AC = C.subtract(A);

            
            if((int)AB.crossProduct(AC) > 0){
                concaveEdges.add(i);
            }else{
                continue;
            }
        }
        return concaveEdges;
    }

    private static class Line {
        Vector2D s, e;

        Line(Vector2D s, Vector2D e) {
            this.s = s;
            this.e = e;
        }
    }

    private static Vector2D findIntersection(Line l1, Line l2) {
        double a1 = l1.e.y - l1.s.y;
        double b1 = l1.s.x - l1.e.x;
        double c1 = a1 * l1.s.x + b1 * l1.s.y;

        double a2 = l2.e.y - l2.s.y;
        double b2 = l2.s.x - l2.e.x;
        double c2 = a2 * l2.s.x + b2 * l2.s.y;

        double delta = a1 * b2 - a2 * b1;
        if (delta == 0) {
            return null; // Lines are parallel
        }

        double x = (b2 * c1 - b1 * c2) / delta;
        double y = (a1 * c2 - a2 * c1) / delta;

        if (isBetween(l1.s.x, l1.e.x, x) && isBetween(l1.s.y, l1.e.y, y) &&
            isBetween(l2.s.x, l2.e.x, x) && isBetween(l2.s.y, l2.e.y, y)) {
            return new Vector2D(x, y);
        }
        return null;
    }

    private static boolean isBetween(double a, double b, double value) {
        return (value >= Math.min(a, b) && value <= Math.max(a, b));
    }


    //EAR CLIPPING
    public static int[] Triangulate(Vector2D[] verteces){

        if(verteces == null || verteces.length < 3){
            return null;
        }

        List<Integer> indices = new ArrayList<>();
        for(int i = 0; i < verteces.length; i++){
            indices.add(i);
        }

        int[] triangles = new int[(verteces.length-2)*3];
        int triangleIndex = 0;

        while (indices.size() > 3){
            for(int i = 0; i < indices.size(); i++){

                int prevI = (i+indices.size()-1) % indices.size();
                int nextI = (i+1) % indices.size();

                int a = indices.get(i);
                int b = indices.get(prevI);
                int c = indices.get(nextI);

                Vector2D A = verteces[a];
                Vector2D B = verteces[b];
                Vector2D C = verteces[c];
                
                Vector2D AB = B.subtract(A);
                Vector2D AC = C.subtract(A);

                if((int)AB.crossProduct(AC) > 0){
                    continue;
                }
                boolean isEar = true;

                for(int j = 0; j < verteces.length; j++){
                    if(j == a || j == b || j == c){
                        continue;
                    }

                    Vector2D p = verteces[j];
                    if(PointInTriangle(p, B, A, C)){
                        isEar = false;
                        break;
                    }
                    
                }

                if(isEar){
                    triangles[(triangleIndex*3)] = b;
                    triangles[(triangleIndex*3) + 1] = a;
                    triangles[(triangleIndex*3) + 2] = c;
                    triangleIndex++;
                    indices.remove(i);
                    break;
                }
                
            }
        }
        triangles[triangles.length-3] = indices.get(0);
        triangles[triangles.length-2] = indices.get(1);
        triangles[triangles.length-1] = indices.get(2);



        return triangles;
    }

    public static boolean PointInTriangle(Vector2D p, Vector2D A, Vector2D B, Vector2D C){

        Vector2D AB = B.subtract(A);
        Vector2D BC = C.subtract(B);
        Vector2D CA = A.subtract(C);

        Vector2D AP = p.subtract(A);
        Vector2D BP = p.subtract(B);
        Vector2D CP = p.subtract(C);

        double crossABP = AB.crossProduct(AP);
        double crossBCP = BC.crossProduct(BP);
        double crossCAP = CA.crossProduct(CP);

        if(crossABP > .0 || crossBCP > .0 || crossCAP > .0){
            return false;
        }

        return true;
    }


}
