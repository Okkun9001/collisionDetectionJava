package physics;

import javafx.scene.canvas.GraphicsContext;
import javafx.scene.paint.Color;

public class RigidBody2D {

    public enum ShapeType {
        // enum body goes here
        CIRCLE(0),
        BOX(1),
        POLYGON(2);
    
        private final int value;
        private ShapeType(int value) { this.value = value; }
        public ShapeType getShape(int value) {
            switch(value) {
                case 0: return CIRCLE;
                case 1: return BOX;
                case 2: return POLYGON;
                default: return null;
            }
        }
        public int getValue() { return value; }
    }
    
    private Vector2D position;      public Vector2D getPosition() { return position; }
    private Vector2D centroid;      public Vector2D getCentroid() { return position.add(centroid); }
    private Vector2D linearVelocity;    public Vector2D getLinVelocity() { return linearVelocity; }
                                        public void setLinVelocity(Vector2D linearVel) { linearVelocity = linearVel; }
    private double angle;
    private double angularVelocity; public double getAngVelocity() { return angularVelocity; }
                                    public void setAngVelocity(double angularVel) { angularVelocity = angularVel; }
    private double staticFriction;  public double getStaticFriction() { return staticFriction; }
    private double dynamicFriction; public double getDynamicFriction() { return dynamicFriction; }

    private Vector2D force;         public Vector2D getForce() { return force; }
                                    
    private ShapeType shapeType;    public ShapeType getShapeType() { return shapeType; }
                                    public boolean is(ShapeType type) { return shapeType == type; }
    private double density;         public double getDensity() { return density; }
    private double mass;            public double getMass() { return mass; }
    private double massReciprocal; public double getMassReciprocal() { return massReciprocal; }
    private double restitution;     public double getRestitution() { return restitution; }
    private double area;            public double getArea() { return area; }
    private double inertia;         public double getInertia() { return inertia; }
    private double inverseInertia;  public double getInverseInertia() { return inverseInertia; }
    private boolean isStatic;       public boolean isStatic() { return isStatic; }
    private double radius;          public double getRadius() { return radius; }
    private double width;           public double getWidth() { return width; }
    private double height;          public double getHeight() { return height; }

    private Vector2D[] vertices;    public Vector2D[] getVertices() { return vertices; }
    private int[] triangles;        public int[] getTriangles() { return triangles; }
    private int[][] shapes;         public int[][] getShapes() { return shapes; }
    private Vector2D[] transfomedVertices;

    private boolean transformUpdateRequired;



    private RigidBody2D(Vector2D position, double density, double mass, double inertia, double restitution, double area,  
                                double angle, double angularVelocity, boolean isStatic, double radius, 
                                double width, double height, Vector2D[] vertices, int[][] shapes, ShapeType shapeType) {
        System.out.println();
        this.position = position;
        this.linearVelocity = Vector2D.Null();
        this.angle = .0;
        this.angularVelocity = .0;
        this.staticFriction = 0.4;
        this.dynamicFriction = 0.2;
        this.force = Vector2D.Null();

        this.shapeType = shapeType;
        this.density = density;
        this.mass = mass;
        this.restitution = restitution;
        this.area = area;
        this.inertia = inertia;
        this.isStatic = isStatic;
        this.radius = radius;
        this.width = width;
        this.height = height;

        if(this.shapeType == ShapeType.BOX){
            this.vertices = CreateVertices(width, height);
            this.triangles = CreateBoxTriangles();
            this.transfomedVertices = new Vector2D[4];
            // this.centroid = new Vector2D(width/2,height/2).subtract(position);
        }else if(this.shapeType == ShapeType.CIRCLE){
            this.vertices = null;
            this.triangles = null;
            this.transfomedVertices = null;
        }else if(this.shapeType == ShapeType.POLYGON){
            this.vertices = vertices;
            this.shapes = shapes;
            this.transfomedVertices = new Vector2D[vertices.length];
            this.centroid = Math2D.FindPolygonCentroid(vertices, area);
            
            if(!isStatic){
                SetOriginToCentroid(centroid);
                this.position = this.position.add(centroid);
            }
        }

        System.out.println("Position: " + position);
        if(!isStatic){
            this.massReciprocal = 1.0 / mass;
            this.inverseInertia = 1.0 / inertia;

        }else{
            this.massReciprocal = 0;
            this.inverseInertia = 0;
        }
        this.transformUpdateRequired = true;
        setCentroid();
    }

    private void setCentroid() {
        switch ( shapeType) {
            case ShapeType.CIRCLE:
                centroid = new Vector2D(0,0);
                break;
            case ShapeType.BOX:
                centroid = new Vector2D(width/2, height/2);
                break;
            case ShapeType.POLYGON:
                centroid = Math2D.FindPolygonCentroid(vertices, area).subtract(position);
                break;
            default:
                break;
        }
    }
    private void SetOriginToCentroid(Vector2D centroid){
        for(int i=0; i<vertices.length; i++){
            vertices[i] = vertices[i].subtract(centroid);
        }
    }

    protected void Step(double dt, Vector2D gravity) {
            
            if(isStatic){ return; }

            //force = mass * acceleration
            //acceleration = force / mass
            // Vector2D acceleration = force.multiply(massReciprocal);
            // this.linearVelocity = this.linearVelocity.add(acceleration);

            // this.linearVelocity = this.linearVelocity.add(gravity.multiply(dt));
            this.position = this.position.add(this.linearVelocity.multiply(dt));
            
            this.angle += (this.angularVelocity * dt);

            this.force = Vector2D.Null();
            this.transformUpdateRequired = true;
    }

    public AABB getAABB(){
        if(shapeType == null){ throw new IllegalArgumentException("Shape type is null"); }
        if(shapeType == ShapeType.CIRCLE){
            double radius = this.radius;
            Vector2D min = new Vector2D(position.x - radius, position.y - radius);
            Vector2D max = new Vector2D(position.x + radius, position.y + radius);
            return new AABB(min, max);
        }else if(shapeType == ShapeType.BOX){
            Vector2D[] vertices = getTransformedVertices();
            return fromPolygon(vertices);
        }
        else if(shapeType == ShapeType.POLYGON){
            Vector2D[] vertices = getTransformedVertices();
            return fromPolygon(vertices);
        }else{
            throw new IllegalArgumentException("Invalid shape type");
        }
    }

    private AABB fromPolygon(Vector2D[] vertices){
        double minX = Double.MAX_VALUE;
        double minY = Double.MAX_VALUE;
        double maxX = Double.MIN_VALUE;
        double maxY = Double.MIN_VALUE;
        for(int i=0; i<vertices.length;i++){
            Vector2D vertex = vertices[i];
            if(vertex.x < minX){ minX = vertex.x; }
            if(vertex.y < minY){ minY = vertex.y; }
            if(vertex.x > maxX){ maxX = vertex.x; }
            if(vertex.y > maxY) {maxY = vertex.y; }
        }
        return new AABB(minX, minY, maxX, maxY);
    }

    public Vector2D[] getTransformedVertices() { 
        if(transformUpdateRequired){
            Transform2D transform = new Transform2D(this.position, this.angle);
            for(int i=0; i<vertices.length; i++){
                transfomedVertices[i] = Vector2D.Transform(vertices[i], transform);
            }
        }
        transformUpdateRequired = false;
        return transfomedVertices; 
    }

    private static int[] CreateBoxTriangles(){
        int[] triangles = new int[6];
        triangles[0] = 0;
        triangles[1] = 1;
        triangles[2] = 2;
        triangles[3] = 0;
        triangles[4] = 2;
        triangles[5] = 3;
        return triangles;
    }

    private static Vector2D[] CreateVertices(double width, double height){
        double left = -width/2;
        double right = left + width;
        double top = -height/2;
        double bottom = top + height;
        Vector2D[] vertices = new Vector2D[4];
        vertices[0] = new Vector2D(left, top);
        vertices[1] = new Vector2D(right, top);
        vertices[2] = new Vector2D(right, bottom);
        vertices[3] = new Vector2D(left, bottom);
        return vertices;
    }

    public void Move(Vector2D amount) {
        this.position = this.position.add(amount);
        this.transformUpdateRequired = true;
    }

    public void MoveTo(Vector2D position) {
        this.position = position;
        this.transformUpdateRequired = true;
    }

    public void Rotate(double amount) {
        this.angle += amount;
        this.transformUpdateRequired = true;
    }

    public void RotateTo(double angle) {
        this.angle = angle;
        this.transformUpdateRequired = true;
    }

    public void ApplyForce(Vector2D force) {
        this.force = new Vector2D(force);
    }

    public static RigidBody2D CreateCircleBody(Vector2D position, double density, double restitution, boolean isStatic, double radius) {
        
        RigidBody2D body = null;

        double area = Math.PI * radius * radius;
        double mass = area * density;
        if(area < World2D.MIN_BODY_SIZE){ throw new IllegalArgumentException("Circle area is too small"); }
        if(area > World2D.MAX_BODY_SIZE){ throw new IllegalArgumentException("Circle area is too large"); }
        if(density < World2D.MIN_BODY_DENSITY){ throw new IllegalArgumentException("Circle density is too small"); }
        if(density > World2D.MAX_BODY_DENSITY){ throw new IllegalArgumentException("Circle density is too large"); }
        restitution = Math2D.Clamp(restitution, 0, 1);
        double inertia = 0.5 * mass * radius * radius;
     
        body = new RigidBody2D(position, density, mass, inertia, restitution, area, 0, 0, isStatic, radius, 0, 0, null,null, ShapeType.CIRCLE);
        return body;
    }

    public static RigidBody2D CreateBoxBody(Vector2D position, double density, double restitution, boolean isStatic, double width, double height) {
        
        RigidBody2D body = null;

        double area = width * height;
        double mass = area * density;
        if(area < World2D.MIN_BODY_SIZE){ throw new IllegalArgumentException("Area is too small"); }
        if(area > World2D.MAX_BODY_SIZE){ throw new IllegalArgumentException("Area is too large"); }
        if(density < World2D.MIN_BODY_DENSITY){ throw new IllegalArgumentException("Density is too small"); }
        if(density > World2D.MAX_BODY_DENSITY){ throw new IllegalArgumentException("Density is too large"); }
        restitution = Math2D.Clamp(restitution, 0, 1);
        double inertia = (mass * (width*width + height*height))/12.0;
     
        body = new RigidBody2D(position, density, mass, inertia, restitution, area, 0, 0, isStatic, 0, width,height, null, null, ShapeType.BOX);
        return body;
    }

    public static RigidBody2D CreatePolygonBody(Vector2D position, double density, double restitution, boolean isStatic, Vector2D[] vertices) {
        
        RigidBody2D body = null;

        int[][] shapes = PolygonHandler.DecomposePolygon(vertices);
        double area = Math2D.PolygonArea(vertices, shapes);
        double mass = area * density;
        if(area < World2D.MIN_BODY_SIZE){ throw new IllegalArgumentException("Area is too small: " + area); }
        if(area > World2D.MAX_BODY_SIZE){ throw new IllegalArgumentException("Area is too large: " + area); }
        if(density < World2D.MIN_BODY_DENSITY){ throw new IllegalArgumentException("Density is too small: " + density); }
        if(density > World2D.MAX_BODY_DENSITY){ throw new IllegalArgumentException("Density is too large: " + density); }
        restitution = Math2D.Clamp(restitution, 0, 1);
        //TODO: adapt for general polygons
        double inertia = Math2D.TriangleInertia(vertices[0],vertices[1],vertices[2], mass);
     
        body = new RigidBody2D(position, density, mass, inertia, restitution, area, 0, 0, isStatic, 0, 0, 0, vertices, shapes, ShapeType.POLYGON);
        return body;
    }


    public void draw(GraphicsContext gc, double scale) {
        if(shapeType == ShapeType.CIRCLE){
            
            double diam = radius * 2;
            gc.fillOval((position.x - radius) * scale, (position.y - radius) * scale, diam * scale, diam * scale);
            gc.strokeOval((position.x - radius) * scale, (position.y - radius) * scale, diam * scale, diam * scale);

            
            
            //Centroid
            gc.setFill(Color.BLUE);
            gc.fillOval(getCentroid().x*scale, getCentroid().y*scale, 3, 3);
            //Position
            // gc.setFill(Color.RED);
            // gc.fillOval(position.x*scale, position.y*scale, 3, 3);
        }else if(shapeType == ShapeType.BOX){
            
            Vector2D[] vertices = getTransformedVertices();
            double[] xPoints = new double[vertices.length];
            double[] yPoints = new double[vertices.length];
            for(int i=0; i<vertices.length; i++){
                xPoints[i] = vertices[i].x*scale;
                yPoints[i] = vertices[i].y*scale;
            }
            gc.fillPolygon(xPoints, yPoints, vertices.length);
            gc.strokePolygon(xPoints, yPoints, vertices.length);

            
            //Centroid
            gc.setFill(Color.BLUE);
            gc.fillOval(getCentroid().x*scale, getCentroid().y*scale, 3, 3);
            //Position
            gc.setFill(Color.RED);
            gc.fillOval(position.x*scale, position.y*scale, 3, 3);
            
        }else if(shapeType == ShapeType.POLYGON){
            
            Vector2D[] vertices = getTransformedVertices();
            double[] xPoints = new double[vertices.length];
            double[] yPoints = new double[vertices.length];
            for(int i=0; i<vertices.length; i++){
                xPoints[i] = vertices[i].x*scale;
                yPoints[i] = vertices[i].y*scale;
            }
            gc.fillPolygon(xPoints, yPoints, vertices.length);
            gc.strokePolygon(xPoints, yPoints, vertices.length);

            //Centroid
            gc.setFill(Color.BLUE);
            gc.fillOval(getCentroid().x*scale, getCentroid().y*scale, 3, 3);
            //Position
            gc.setFill(Color.RED);
            gc.fillOval(position.x*scale, position.y*scale, 3, 3);
        }
    }
}
