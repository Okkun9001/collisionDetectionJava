package physics;

import javafx.scene.canvas.GraphicsContext;
import javafx.scene.paint.Color;
import utilitiees.RandomHelper;

public class Entity {
    
    public RigidBody2D body;
    private Color color;
    private Color outlineColor;


    public Entity(RigidBody2D body){
        this.body = body;
        this.color = RandomHelper.RandomColor();
        this.outlineColor = Color.WHITE;
    }

    public Entity(RigidBody2D body, Color color){
        this.body = body;
        this.color = color;
        this.outlineColor = RandomHelper.RandomColor();
    }

    public Entity(RigidBody2D body, Color color, Color outlineColor){
        this.body = body;
        this.color = color;
        this.outlineColor = outlineColor;
    }

    public void draw(GraphicsContext gc, double scale){
        gc.setFill(color);
        gc.setStroke(outlineColor);
        body.draw(gc, scale);
    }
}
