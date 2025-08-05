package physics;

public final class Transform2D {
    

    private double PositionX;       public double getPositionX() { return PositionX; }
    private double PositionY;       public double getPositionY() { return PositionY; }
    private double Sin;             public double getSin() { return Sin; }
    private double Cos;             public double getCos() { return Cos; }

    public static final Transform2D Zero = new Transform2D(0, 0, 0);

    public Transform2D(Vector2D position, double angle){
        this.PositionX = position.x;
        this.PositionY = position.y;
        this.Sin = Math.sin(angle);
        this.Cos = Math.cos(angle);
    }

    public Transform2D(double x, double y, double angle){
        this.PositionX = x;
        this.PositionY = y;
        this.Sin = Math.sin(angle);
        this.Cos = Math.cos(angle);
    }
}
