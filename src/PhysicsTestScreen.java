import java.util.ArrayList;
import java.util.List;

import javafx.animation.AnimationTimer;
import javafx.scene.canvas.Canvas;
import javafx.scene.canvas.GraphicsContext;
import javafx.scene.input.KeyEvent;
import javafx.scene.input.MouseEvent;
import javafx.scene.layout.Pane;
import javafx.scene.paint.Color;
import javafx.scene.text.Font;
import physics.AABB;
import physics.CollisionManifold2D;
import physics.Entity;
import physics.RigidBody2D;
import physics.Vector2D;
import physics.World2D;
import physics.RigidBody2D.ShapeType;
import utilitiees.RandomHelper;
import utilitiees.Stopwatch;

public class PhysicsTestScreen extends Pane {

    private static Canvas canvas = new Canvas(1200, 800);
    public static GraphicsContext gc = canvas.getGraphicsContext2D();

    public static final int ZOOM = 15;
    
    double width = canvas.getWidth()/ZOOM;
    double height = canvas.getHeight()/ZOOM;
    double padding;

    private World2D world;
    private Stopwatch watch;

    private List<Entity> entities;

    private InputHandler inputH = new InputHandler();
    RigidBody2D bodyToControl;

    //DIAGNOSTICS
    private double totalWorldStepTime = 0;
    private int totalBodyCount = 0;
    private int totalSampleCount = 0;
    private Stopwatch sampleTimer;

    private String worldStepTimeString = "";
    private String bodyCountString = "";

    public PhysicsTestScreen() {
        setPrefSize(1200, 800);
        setStyle("-fx-background-color: #0e1713;");
        addEventHandler(KeyEvent.ANY, inputH);
        addEventHandler(MouseEvent.ANY, inputH);
        this.getChildren().add(canvas);
        initializeObjects();
        startLoop();
    }

    private void initializeObjects() {
        world = new World2D();
        watch = new Stopwatch();
        sampleTimer = new Stopwatch();
        //createRandomBodies(23);
        
        entities = new ArrayList<>();
        padding = width * 0.1;

        double right = (width/2)-padding;
        double left = -right;
        double bottom = height-3;
        Vector2D[] groundV = new Vector2D[]{new Vector2D(left, bottom-10), new Vector2D(left+3, bottom-10), new Vector2D(left+3, bottom-3), new Vector2D(right-3, bottom-3),
                                             new Vector2D(right-3, bottom-10), new Vector2D(right, bottom-10), new Vector2D(right, bottom), new Vector2D(left, bottom)};

        Vector2D[] groundSlope = new Vector2D[]{new Vector2D(left-padding, bottom-10), new Vector2D(left+3, bottom-3), new Vector2D(right-3, bottom-3),
                                                new Vector2D(right+padding, bottom-10), new Vector2D(right, bottom), new Vector2D(left, bottom)};
        
        RigidBody2D ground = RigidBody2D.CreatePolygonBody(new Vector2D(width/2,0), 1, 0.5, true, groundSlope);
        world.AddBody(ground);
        entities.add(new Entity(ground, Color.GREEN, Color.WHITE));


        Vector2D[] ledge = new Vector2D[]{new Vector2D(0, 0), new Vector2D(26, 5), new Vector2D(25, 8), new Vector2D(-1, 3)};

        RigidBody2D ledge1 = RigidBody2D.CreatePolygonBody(new Vector2D(5, 20), 1, 0.5, true, ledge);
        world.AddBody(ledge1);
        entities.add(new Entity(ledge1, Color.YELLOWGREEN, Color.WHITE));

        bodyToControl = createRandomBox(new Vector2D(10, 10));

        // Vector2D[] triangle = new Vector2D[]{new Vector2D(0, 0), new Vector2D(4, 0), new Vector2D(3, -2)};
        // Math2D.TriangleInertia(triangle[0], triangle[1], triangle[2], 1);

    }

    public void startLoop(){
        new AnimationTimer() {
            private long lastUpdate = 0;
            @Override
            public void handle(long now) {
                if(lastUpdate == 0){ lastUpdate = now; }
                long elapsedNanoSeconds = now - lastUpdate;
                double elapsedSeconds = elapsedNanoSeconds / 1_000_000_000.0;
                update(elapsedSeconds);
                lastUpdate = now;
                redraw();
            }
        }.start();
    }

    private void update(double elapsedSeconds) {


        int dx = 0;
        int dy = 0;
        double moveSpeed = 2;
        if(inputH.upPressed){ dy = -1; }
        if(inputH.downPressed){ dy = 1; }
        if(inputH.leftPressed){ dx = -1; }
        if(inputH.rightPressed){ dx = 1; }
        if(dx != 0 || dy != 0){
            Vector2D velocity = new Vector2D(dx, dy).normalize().multiply(moveSpeed/10);
            bodyToControl.Move(velocity);
        }

        //Add a box
        if(inputH.mouseClickedLeft){
            createRandomBox(inputH.getMousePosition().multiply(1./ZOOM));
            inputH.setLeftClick(false);
        }
        //Add a circle
        else if(inputH.mouseClickedRight){
            createRandomCircle(inputH.getMousePosition().multiply(1./ZOOM));
            inputH.setRightClick(false);
        }
        //Add a polygon
        else if(inputH.spacePressed){
            createRandomPolygon();
            inputH.setSpacePressed(false);
        }
        if(inputH.bPressed){
            System.out.println(world.bodyCount()-1);
            System.out.println("Step time: " + watch.elapsed("ms") + "ms");
            inputH.setBPressed(false);
        }

        if(sampleTimer.elapsed("s") >= 1){
            double value = totalWorldStepTime/totalSampleCount;
            double scale = Math.pow(10, 4);
            double roundedValue = Math.round(value * scale) / scale;
            worldStepTimeString = "World step time: " + roundedValue + "ms";
            value = totalBodyCount/totalSampleCount;
            roundedValue = Math.round(value * scale) / scale;
            bodyCountString = "Body count: " + roundedValue;
            totalWorldStepTime = 0;
            totalBodyCount = 0;
            totalSampleCount = 0;
            sampleTimer.reset();
        }

        watch.reset();
        this.world.Step(elapsedSeconds, 64);
        watch.stop();

        totalWorldStepTime += watch.elapsed("ms");
        totalBodyCount += world.bodyCount();
        totalSampleCount++;

        for(int i=0; i < this.world.bodyCount(); i++){
            RigidBody2D body = world.GetBody(i);
            AABB bodyBound = body.getAABB();
            if(bodyBound.min().y > height){
                world.RemoveBody(body);
                entities.remove(i);
            }
        }
        //WrapScreen(); 
    }

    private void redraw() {
        gc.clearRect(0, 0, 1200, 800);
        draw(gc);
    }

    private void draw(GraphicsContext gc) {
        
        for(int i=0; i < this.entities.size(); i++){
            entities.get(i).draw(gc, ZOOM);
            //entities.get(i).body.getAABB().draw(gc, ZOOM);
        }
        // List<CollisionManifold2D> cpList = world.contactList();
        // for(int i = 0; i < cpList.size(); i++){
        //     CollisionManifold2D cp = cpList.get(i);
        //     cp.draw(gc, ZOOM);
        // }
        gc.setFill(Color.WHITE);
        gc.setFont(new Font(15));
        gc.fillText(bodyCountString, 10, 25);
        gc.fillText(worldStepTimeString, 10, 45);
    }

    public void WrapScreen(){
       
        for(int i=0; i < this.world.bodyCount(); i++){
            RigidBody2D body = world.GetBody(i);

            if(body.getPosition().x < 0)    { body.MoveTo(body.getPosition().add(new Vector2D(width, 0))); }
            if(body.getPosition().x > width)    { body.MoveTo(body.getPosition().subtract(new Vector2D(width, 0))); }
            if(body.getPosition().y < 0)    { body.MoveTo(body.getPosition().add(new Vector2D(0, height))); }
            if(body.getPosition().y > height)    { body.MoveTo(body.getPosition().subtract(new Vector2D(0, height))); }
        }
    }

    private void createRandomCircle(Vector2D mousePosition) {
        double radius = RandomHelper.RandomDouble(0.5, 2);

        RigidBody2D body = RigidBody2D.CreateCircleBody(new Vector2D(mousePosition.x, mousePosition.y), 0.85, .6
        , false, radius);
        world.AddBody(body);
        entities.add(new Entity(body));
    }

    private RigidBody2D createRandomBox(Vector2D position){

        double width = RandomHelper.RandomDouble(1, 3);
        double height = RandomHelper.RandomDouble(1, 3);

        RigidBody2D body = RigidBody2D.CreateBoxBody(new Vector2D(position.x, position.y), 0.85, .6 , false, width, height);
        world.AddBody(body);
        entities.add(new Entity(body));
        return body;
    }

    private void createRandomPolygon(){

        //tester
        // Vector2D[] polygon = new Vector2D[]{
        //     new Vector2D(0, 0),
        //     new Vector2D(4, 0),
        //     new Vector2D(4, 3),
        //     new Vector2D(2, 2),
        //     new Vector2D(0, 4)
        // };

        //SQUARETEST
        // Vector2D[] square = new Vector2D[]{
        //     new Vector2D(0, 0),
        //     new Vector2D(4, 0),
        //     new Vector2D(4, 4),
        //     new Vector2D(0, 4)
        // };
        Vector2D[] triangle = RandomHelper.RandomTriangle(30,2,2);

        Vector2D[] vertices = new Vector2D[RandomHelper.RandomInt(5, 10)];
        vertices = RandomHelper.RandomPolygon(vertices.length, 2, 2);
        double posX = RandomHelper.RandomDouble(padding, width - padding);
        double posY = RandomHelper.RandomDouble(padding, height - padding);
        
        RigidBody2D body = RigidBody2D.CreatePolygonBody(new Vector2D(posX, posY), 3., .5, false, vertices);
        world.AddBody(body);
        entities.add(new Entity(body));
    }

    @SuppressWarnings("unused")
    private void createRandomBodies(int bodycount){
        int bodyCount = bodycount;
        for (int i = 0; i < bodyCount; i++) {
            int type = RandomHelper.RandomInt(0, 3);
            
            RigidBody2D body = null;
        
            double x = RandomHelper.RandomDouble(padding, width - padding);
            double y = RandomHelper.RandomDouble(padding, height - padding);

            boolean isStatic = RandomHelper.RandomBoolean();
            if(i==0){ isStatic = false; }

            if(type == ShapeType.CIRCLE.getValue()){
                body = RigidBody2D.CreateCircleBody(new Vector2D(x, y), 2., .5, isStatic, 1.5);
                if(body == null) throw new NullPointerException("Invalid body");
            }
            else if(type == ShapeType.BOX.getValue()){

                body = RigidBody2D.CreateBoxBody(new Vector2D(x, y), 2., .5, isStatic, 2.658, 2.658);
            }
            else if(type == ShapeType.POLYGON.getValue()){

                Vector2D[] cornerpiece = new Vector2D[]{new Vector2D(0, 0), new Vector2D(2, 0), new Vector2D(2, 8.66), new Vector2D(10.66, 8.66), new Vector2D(10.66,10.66), new Vector2D(0, 10.66)};

                Vector2D[] v623 = new Vector2D[]{new Vector2D(0, 16), new Vector2D(3, 10), new Vector2D(6, 13)};
                body = RigidBody2D.CreatePolygonBody(new Vector2D(x, y), 2., .5, isStatic, cornerpiece);
            }
            else{
                throw new IllegalArgumentException("Invalid shape type");
            }

            
            world.AddBody(body);
            if(isStatic){
                entities.add(new Entity(body, Color.GRAY, Color.WHITE));
            }
            else{
                entities.add(new Entity(body));
            }
        }
    }
}
