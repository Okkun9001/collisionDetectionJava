package physics;

import javafx.scene.canvas.GraphicsContext;
import javafx.scene.paint.Color;

public class CollisionManifold2D {
    
    private RigidBody2D bodyA, bodyB;           public RigidBody2D A() { return bodyA; }
                                                public RigidBody2D B() { return bodyB; }
    private MTV mtv;                            public MTV mtv() { return mtv; }
    private Vector2D[] contacts;                public Vector2D contact1() { return contacts[0]; }
                                                public Vector2D contact2() { return contacts[1]; }
                                                public Vector2D[] contacts() { return contacts; }
    private int contactCount;                   public int contactCount() { return contactCount; }

    public CollisionManifold2D(RigidBody2D bodyA, RigidBody2D bodyB, MTV mtv, Vector2D contact1, Vector2D contact2, int contactCount){
        this.bodyA = bodyA;
        this.bodyB = bodyB;
        this.mtv = mtv;
        this.contactCount = contactCount;
        if(contactCount > 1){
            this.contacts = new Vector2D[2];
            this.contacts[0] = contact1;
            this.contacts[1] = contact2;
        }
        else if(contactCount == 1){
            this.contacts = new Vector2D[1];
            this.contacts[0] = contact1;
        }
    }

    public CollisionManifold2D(RigidBody2D bodyA, RigidBody2D bodyB, MTV mtv, CP contactPoints){
        this.bodyA = bodyA;
        this.bodyB = bodyB;
        this.mtv = mtv;
        this.contactCount = contactPoints.count();
        this.contacts = new Vector2D[contactCount];
        for(int i=0; i<contactCount; i++){
            this.contacts[i] = contactPoints.get(i);
        }
    }

    public void draw(GraphicsContext gc, double scale){
        gc.setLineWidth(0.5);
        gc.setFill(Color.RED);
        for(int i=0; i<contactCount; i++){
            Vector2D cp = i==0 ? contacts[0] : contacts[1];
            gc.fillRect(cp.x*scale-2, cp.y*scale-2, 4, 4);
            gc.setStroke(Color.WHITE);
            gc.strokeRect(cp.x*scale-2, cp.y*scale-2, 4, 4);
        }
    }
}
