package physics;

import javafx.scene.canvas.GraphicsContext;
import javafx.scene.paint.Color;

public class AABB {
    
    private Vector2D min, max;              public Vector2D min() { return min; }
                                            public Vector2D max() { return max; }
    

    public AABB(Vector2D min, Vector2D max) {
        this.min = min;
        this.max = max;
    }

    public AABB(double minX, double minY, double maxX, double maxY){
        this.min = new Vector2D(minX, minY);
        this.max = new Vector2D(maxX, maxY);
    }

    public void draw(GraphicsContext gc, double scale){
        gc.setLineWidth(0.5);
        gc.setStroke(Color.WHITE);
        gc.strokeRect(min.x*scale, min.y*scale, max.x*scale - min.x*scale, max.y*scale - min.y*scale);
    }
}
