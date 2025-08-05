package physics;

import java.util.ArrayList;
import java.util.List;

public class World2D {

    public enum CollisionType{
        STANDARD,
        ROTATION,
        ROTATION_FRICTION
    }
    
    public static final double MIN_BODY_SIZE = 0.01*0.01;
    public static final double MAX_BODY_SIZE = 64*64;
    public static final double MIN_BODY_DENSITY = 0.5; //g/cm^3
    public static final double MAX_BODY_DENSITY = 21.4;
    public static final int MIN_ITERATIONS = 1;
    public static final int MAX_ITERATIONS = 128;
    public CollisionType collisionType;

    private Vector2D gravity;
    private List<RigidBody2D> bodyList;                 public int bodyCount() { return bodyList.size(); }
    private List<CollisionManifold2D> contactList;      public List<CollisionManifold2D> contactList() { return contactList; }

    List<Vector2D> impulseList = new ArrayList<>();
    List<Vector2D> frictionImpulseList = new ArrayList<>();
    List<Vector2D> r1List = new ArrayList<>();
    List<Vector2D> r2List = new ArrayList<>();
    List<Double> jValues = new ArrayList<>();

    private List<Integer[]> contactPairs;

    public World2D(){
        this.gravity = new Vector2D(0, 9.81);
        this.bodyList = new ArrayList<>();
        this.contactList = new ArrayList<>();
        this.contactPairs = new ArrayList<>();
        collisionType = CollisionType.STANDARD;
    }

    public void AddBody(RigidBody2D body){
        this.bodyList.add(body);
    }

    public boolean RemoveBody(RigidBody2D body){
        return this.bodyList.remove(body);
    }

    public RigidBody2D GetBody(int index){
        if(index < 0 || index >= this.bodyList.size()){ throw new IndexOutOfBoundsException("Invalid index"); }
        return this.bodyList.get(index);
    }

    public void Step(double dt, int iterations){
        
        int itrations = Math2D.Clamp(iterations, MIN_ITERATIONS, MAX_ITERATIONS);

        for(int it=0; it<itrations; it++){
            contactPairs.clear();
            contactList.clear();
            //MOVEMENT STEP
            MovementStep((double)dt/itrations, it);
            //COLLISION STEP
            BroadPhase();
            NarrowPhase();
            
        }
    }

    private void BroadPhase(){
        for(int i=0; i < bodyList.size()-1; i++){
            RigidBody2D body1 = bodyList.get(i);
            AABB aabb1 = body1.getAABB();
            for(int j = i+1; j < bodyList.size(); j++){
                RigidBody2D body2 = bodyList.get(j);
                AABB aabb2 = body2.getAABB();

                if(body1.isStatic() && body2.isStatic()){ continue; } //DONT RESOLVE STATIC STATIC COLLISIONS
                
                if(!CollisionDetector2D.IntersectAABBs(aabb1, aabb2)){continue;}

                this.contactPairs.add(new Integer[]{i, j});
            }
        }
    }

    private void NarrowPhase(){
        for(int i=0; i<contactPairs.size(); i++){

            RigidBody2D body1 = bodyList.get(contactPairs.get(i)[0]);
            RigidBody2D body2 = bodyList.get(contactPairs.get(i)[1]);

            MTV mtv = CollisionDetector2D.Collide(body1, body2);
            //RESOLVE COLLISION
            if(mtv.isColliding()){
                SparateBodies(body1, body2, mtv);
                
                CP cp = CollisionDetector2D.FindContactPoints(body1, body2);
                CollisionManifold2D manifold = new CollisionManifold2D(body1, body2, mtv, cp.get(0), cp.get(1), cp.count());

                switch (collisionType) {
                    case CollisionType.STANDARD:
                        ResolveCollisionBasic(manifold);
                        break;
                    case CollisionType.ROTATION:
                        ResolveCollisionWithRotation(manifold);
                        break;
                    case CollisionType.ROTATION_FRICTION:
                        ResolveCollisionWithRotationAndFriction(manifold);
                        break;
                    default:
                        break;
                }



                contactList.add(manifold);
            }  

        }
    }

    public void MovementStep(double dt, int last){
        for(RigidBody2D body : bodyList){
            body.Step(dt, gravity);
        }
    }

    private void SparateBodies(RigidBody2D body1, RigidBody2D body2, MTV mtv){
        if(body1.isStatic()){
            body2.Move(mtv.normal().multiply(mtv.depth()));
        }
        else if(body2.isStatic()){
            body1.Move(mtv.normal().multiply(-mtv.depth()));
        }
        else{
            body1.Move(mtv.normal().multiply(-mtv.depth()/2.));
            body2.Move(mtv.normal().multiply(mtv.depth()/2.));
        }
    }

    @SuppressWarnings("unused")
    private void ResolveCollisionBasic(CollisionManifold2D manifold){

        RigidBody2D body1 = manifold.A();
        RigidBody2D body2 = manifold.B();
        MTV mtv = manifold.mtv();

        // Calculate relative velocity
        Vector2D body1LinVelocity = body1.getLinVelocity();
        Vector2D body2LinVelocity = body2.getLinVelocity();
        Vector2D relativeVel = body2LinVelocity.subtract(body1LinVelocity);

        if(relativeVel.dotProduct(mtv.normal()) > 0){
            return;
        }

        // Calculate restitution and impulse
        double e = Math.min(body1.getRestitution(), body2.getRestitution());
        double numerator = relativeVel.multiply((-(1.0+e))).dotProduct(mtv.normal());
        double denominator= (body1.getMassReciprocal() + body2.getMassReciprocal());
        double j = numerator / denominator;
        
        // Apply impulse to velocities
        Vector2D resolve1 = body1LinVelocity.subtract(mtv.normal().multiply(j * body1.getMassReciprocal()));
        Vector2D resolve2 = body2LinVelocity.add(mtv.normal().multiply(j * body2.getMassReciprocal()));

        // Apply threshold to handle very low velocities
        double velocityThreshold = 0.01;
        if (resolve1.getMagnitude() < velocityThreshold) {
            resolve1 = new Vector2D(0, 0);
        }
        if (resolve2.getMagnitude() < velocityThreshold) {
            resolve2 = new Vector2D(0, 0);
        }
        body1.setLinVelocity(resolve1);
        body2.setLinVelocity(resolve2);
    }

    public void ResolveCollisionWithRotation(CollisionManifold2D manifold){

        RigidBody2D body1 = manifold.A();
        RigidBody2D body2 = manifold.B();
        MTV mtv = manifold.mtv();
        Vector2D[] cp = manifold.contacts();

        double e = Math.min(body1.getRestitution(), body2.getRestitution());

        List<Vector2D> impulseList = new ArrayList<>();
        List<Vector2D> r1List = new ArrayList<>();
        List<Vector2D> r2List = new ArrayList<>();

        for(int i=0; i<cp.length; i++){

            Vector2D r1 = cp[i].subtract(body1.getPosition());
            Vector2D r2 = cp[i].subtract(body2.getPosition());

            Vector2D r1Perp = r1.getNormal();
            Vector2D r2Perp = r2.getNormal();

            Vector2D angularLinVel1 = r1Perp.multiply(body1.getAngVelocity());
            Vector2D angularLinVel2 = r2Perp.multiply(body2.getAngVelocity());

            Vector2D body1LinVelocity = body1.getLinVelocity().add(angularLinVel1);
            Vector2D body2LinVelocity = body2.getLinVelocity().add(angularLinVel2);
            Vector2D relativeVel = body2LinVelocity.subtract(body1LinVelocity);

            double contactVelMagnitude =relativeVel.dotProduct(mtv.normal());

            if((contactVelMagnitude) > 0){
                //TODO: this happens when bodies are contained in eachother, so handle it in collision detection
                continue;
            }

            double r1PerpDotN = r1Perp.dotProduct(mtv.normal());
            double r2PerpDotN = r2Perp.dotProduct(mtv.normal());

            double numerator = -(1.0+e)*contactVelMagnitude;
            double denominator= (body1.getMassReciprocal() + body2.getMassReciprocal()) 
                                    + (r1PerpDotN*r1PerpDotN*body1.getInverseInertia()) 
                                    + (r2PerpDotN*r2PerpDotN*body2.getInverseInertia());
            double j = numerator / denominator;
            j /= cp.length;

            Vector2D impulse = mtv.normal().multiply(j);
            impulseList.add(impulse);
            r1List.add(r1);
            r2List.add(r2);
        }

        for(int i=0; i<impulseList.size(); i++){
            
            Vector2D impulse = impulseList.get(i);
            if(impulse == null){ throw new NullPointerException("Impulse is null"); }
            // Apply impulse to velocities
            Vector2D resolve1 = body1.getLinVelocity().subtract(impulse.multiply(body1.getMassReciprocal()));
            Vector2D resolve2 = body2.getLinVelocity().add(impulse.multiply(body2.getMassReciprocal()));
            // Apply threshold to handle very low velocities
            double velocityThreshold = 0.01;
            if (resolve1.getMagnitude() < velocityThreshold) {
                resolve1 = new Vector2D(0, 0);
            }
            if (resolve2.getMagnitude() < velocityThreshold) {
                resolve2 = new Vector2D(0, 0);
            }

            // Calculate new angular velocities
            Vector2D r1 = r1List.get(i);
            double b1AngVel = body1.getAngVelocity();
            Vector2D r2 = r2List.get(i);
            double b2AngVel = body2.getAngVelocity();
            
            //Set new velocities
            body1.setLinVelocity(resolve1);
            body1.setAngVelocity(b1AngVel - r1.crossProduct(impulse) * body1.getInverseInertia());
            body2.setLinVelocity(resolve2);
            body2.setAngVelocity(b2AngVel + r2.crossProduct(impulse) * body2.getInverseInertia());
            
            


            }
    }

    public void ResolveCollisionWithRotationAndFriction(CollisionManifold2D manifold){

        RigidBody2D body1 = manifold.A();
        RigidBody2D body2 = manifold.B();
        MTV mtv = manifold.mtv();
        Vector2D[] cp = manifold.contacts();

        double e = Math.min(body1.getRestitution(), body2.getRestitution());
        double sf = (body1.getStaticFriction() + body2.getStaticFriction())/2;
        double df = (body1.getDynamicFriction() + body2.getDynamicFriction()/2);

        impulseList = new ArrayList<>();
        frictionImpulseList = new ArrayList<>();
        r1List = new ArrayList<>();
        r2List = new ArrayList<>();
        jValues = new ArrayList<>();

        //Angular velocity and linear velocity
        for(int i=0; i<cp.length; i++){

            Vector2D r1 = cp[i].subtract(body1.getPosition());
            Vector2D r2 = cp[i].subtract(body2.getPosition());

            Vector2D r1Perp = r1.getNormal();
            Vector2D r2Perp = r2.getNormal();

            Vector2D angularLinVel1 = r1Perp.multiply(body1.getAngVelocity());
            Vector2D angularLinVel2 = r2Perp.multiply(body2.getAngVelocity());

            Vector2D body1LinVelocity = body1.getLinVelocity().add(angularLinVel1);
            Vector2D body2LinVelocity = body2.getLinVelocity().add(angularLinVel2);
            Vector2D relativeVel = body2LinVelocity.subtract(body1LinVelocity);

            double contactVelMagnitude =relativeVel.dotProduct(mtv.normal());

            if((contactVelMagnitude) > 0){
                //TODO: this happens when bodies are contained in eachother, so handle it in collision detection
                continue;
            }

            double r1PerpDotN = r1Perp.dotProduct(mtv.normal());
            double r2PerpDotN = r2Perp.dotProduct(mtv.normal());

            double numerator = -(1.0+e)*contactVelMagnitude;
            double denominator= (body1.getMassReciprocal() + body2.getMassReciprocal()) 
                                    + (r1PerpDotN*r1PerpDotN*body1.getInverseInertia()) 
                                    + (r2PerpDotN*r2PerpDotN*body2.getInverseInertia());
            double j = numerator / denominator;
            j /= cp.length;            

            
            Vector2D impulse = mtv.normal().multiply(j);
            impulseList.add(impulse);
            r1List.add(r1);
            r2List.add(r2);
            if(j == 0){ System.out.println(impulse); }
            jValues.add(j);
        }

        for(int i=0; i<impulseList.size(); i++){
            
            Vector2D impulse = impulseList.get(i);
            if(impulse == null){ throw new NullPointerException("Impulse is null"); }
            // Apply impulse to velocities
            Vector2D resolve1 = body1.getLinVelocity().subtract(impulse.multiply(body1.getMassReciprocal()));
            Vector2D resolve2 = body2.getLinVelocity().add(impulse.multiply(body2.getMassReciprocal()));
            // Apply threshold to handle very low velocities
            double velocityThreshold = 0.01;
            if (resolve1.getMagnitude() < velocityThreshold) {
                resolve1 = new Vector2D(0, 0);
            }
            if (resolve2.getMagnitude() < velocityThreshold) {
                resolve2 = new Vector2D(0, 0);
            }

            // Calculate new angular velocities
            Vector2D r1 = r1List.get(i);
            double b1AngVel = body1.getAngVelocity();
            Vector2D r2 = r2List.get(i);
            double b2AngVel = body2.getAngVelocity();
            
            //Set new velocities
            body1.setLinVelocity(resolve1);
            body1.setAngVelocity(b1AngVel - r1.crossProduct(impulse) * body1.getInverseInertia());
            body2.setLinVelocity(resolve2);
            body2.setAngVelocity(b2AngVel + r2.crossProduct(impulse) * body2.getInverseInertia());

        }

        for(int i=0; i<impulseList.size(); i++){

            Vector2D r1 = cp[i].subtract(body1.getPosition());
            Vector2D r2 = cp[i].subtract(body2.getPosition());

            Vector2D r1Perp = r1.getNormal();
            Vector2D r2Perp = r2.getNormal();

            Vector2D angularLinVel1 = r1Perp.multiply(body1.getAngVelocity());
            Vector2D angularLinVel2 = r2Perp.multiply(body2.getAngVelocity());

            Vector2D body1LinVelocity = body1.getLinVelocity().add(angularLinVel1);
            Vector2D body2LinVelocity = body2.getLinVelocity().add(angularLinVel2);
            Vector2D relativeVel = body2LinVelocity.subtract(body1LinVelocity);


            //================================================================================================

            Vector2D tangent = relativeVel.subtract(mtv.normal().multiply(relativeVel.dotProduct(mtv.normal())));

            if(tangent.equals(Vector2D.Null())){ continue; }
            // Calculate impulse
            tangent = tangent.normalize();
            
            double r1PerpDotT = r1Perp.dotProduct(tangent);
            double r2PerpDotT = r2Perp.dotProduct(tangent);

            double contactVelMagnitude =relativeVel.dotProduct(tangent);
            double numerator = -contactVelMagnitude;
            double denominator= (body1.getMassReciprocal() + body2.getMassReciprocal()) 
                                    + (r1PerpDotT*r1PerpDotT*body1.getInverseInertia()) 
                                    + (r2PerpDotT*r2PerpDotT*body2.getInverseInertia());
            double jt = numerator / denominator;
            jt /= cp.length;
            Vector2D frictionImpulse;

            double j = jValues.get(i);

            if(Math.abs(jt)<= j * sf){
                frictionImpulse = tangent.multiply(jt);
            }else{
                frictionImpulse = tangent.multiply(-j * df);
            }

            frictionImpulseList.add(frictionImpulse);
            r1List.add(r1);
            r2List.add(r2);
        }

        for(int i=0; i<frictionImpulseList.size(); i++){
            
            Vector2D frictionImpulse = frictionImpulseList.get(i);
            if(frictionImpulse == null){ throw new NullPointerException("Impulse is null"); }
            // Apply impulse to velocities
            Vector2D resolve1 = body1.getLinVelocity().subtract(frictionImpulse.multiply(body1.getMassReciprocal()));
            Vector2D resolve2 = body2.getLinVelocity().add(frictionImpulse.multiply(body2.getMassReciprocal()));
            // Apply threshold to handle very low velocities
            double velocityThreshold = 0.01;
            if (resolve1.getMagnitude() < velocityThreshold) {
                resolve1 = new Vector2D(0, 0);
            }
            if (resolve2.getMagnitude() < velocityThreshold) {
                resolve2 = new Vector2D(0, 0);
            }

            // Calculate new angular velocities
            Vector2D r1 = r1List.get(i);
            double b1AngVel = body1.getAngVelocity();
            Vector2D r2 = r2List.get(i);
            double b2AngVel = body2.getAngVelocity();
            
            //Set new velocities
            body1.setLinVelocity(resolve1);
            body1.setAngVelocity(b1AngVel - r1.crossProduct(frictionImpulse) * body1.getInverseInertia());
            body2.setLinVelocity(resolve2);
            body2.setAngVelocity(b2AngVel + r2.crossProduct(frictionImpulse) * body2.getInverseInertia());

        }
    }
}
