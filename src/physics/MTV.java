package physics;

public class MTV implements Comparable<MTV> {
    
    private double depth;           public double depth() { return depth; }
    private Vector2D normal;        public Vector2D normal() { return normal; } 
                                    public void setNormal(Vector2D normal) { this.normal = normal; }

                                    public boolean isColliding() { return depth > 0; }
                                    public boolean isNull() { return depth == 0 && normal.equals(Vector2D.Null()); }

    public MTV(double depth, Vector2D normal){
        this.depth = depth;
        this.normal = normal;
    }

    public static MTV Null(){
        return new MTV(0, Vector2D.Null());
    }

    public static MTV Max(){
        return new MTV(Double.MAX_VALUE, Vector2D.Null());
    }

    @Override
    public int compareTo(MTV o) {
        return Double.compare(this.depth, o.depth);
    }
}
