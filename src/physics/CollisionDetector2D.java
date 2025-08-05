package physics;

import physics.RigidBody2D.ShapeType;

public class CollisionDetector2D {

    public static boolean IntersectAABBs(AABB aabb1, AABB aabb2){
        return (aabb1.min().x < aabb2.max().x && aabb1.max().x > aabb2.min().x) &&
               (aabb1.min().y < aabb2.max().y && aabb1.max().y > aabb2.min().y);
    }

    public static CP FindContactPoints(RigidBody2D bodyA, RigidBody2D bodyB){
        if(bodyA.is(ShapeType.CIRCLE)){
            if(bodyB.is(ShapeType.CIRCLE)){
                return new CP(FindContactPoint(bodyA.getPosition(), bodyA.getRadius(), bodyB.getPosition()));
            }
            else if(bodyB.is(ShapeType.BOX)){
                return new CP(FindContactPoint(bodyA.getPosition(), bodyA.getRadius(), bodyB.getTransformedVertices(), bodyB.getPosition()));
            }
            else if(bodyB.is(ShapeType.POLYGON)){
                return new CP(FindContactPoint(bodyA.getPosition(), bodyA.getRadius(), bodyB.getTransformedVertices(), bodyB.getPosition()));
            }
        }
        else if(bodyA.is(ShapeType.BOX)){
            if(bodyB.is(ShapeType.BOX)){
                return new CP(FindContactPoints(bodyA.getTransformedVertices(), bodyB.getTransformedVertices()));
            }
            else if(bodyB.is(ShapeType.CIRCLE)){
                return new CP(FindContactPoint(bodyB.getPosition(), bodyB.getRadius(), bodyA.getTransformedVertices(), bodyA.getPosition()));
            }
            else if(bodyB.is(ShapeType.POLYGON)){
                return new CP(FindContactPoints(bodyA.getTransformedVertices(), bodyB.getTransformedVertices()));
            }
        }
        else if(bodyA.is(ShapeType.POLYGON)){
            if(bodyB.is(ShapeType.POLYGON)){
                return new CP(FindContactPoints(bodyA.getTransformedVertices(), bodyB.getTransformedVertices()));
            }
            else if(bodyB.is(ShapeType.BOX)){
                return new CP(FindContactPoints(bodyA.getTransformedVertices(), bodyB.getTransformedVertices()));
            }
            else if(bodyB.is(ShapeType.CIRCLE)){
                return new CP(FindContactPoint(bodyB.getPosition(), bodyB.getRadius(), bodyA.getTransformedVertices(), bodyA.getPosition()));
            }
        }
        else{
            throw new IllegalArgumentException("Unsupported shape type");
        }
        return new CP(new Vector2D[0]);
    }

    public static Vector2D[] FindContactPoints(Vector2D[] verticesA, Vector2D[] verticesB){

        double minDSq = Double.MAX_VALUE;
        Vector2D[] contactPoints = new Vector2D[1];

        for(int i=0; i<verticesA.length; i++){
            Vector2D p = verticesA[i];
            for(int j=0; j<verticesB.length; j++){
                Vector2D a = verticesB[j];
                Vector2D b = verticesB[(j+1)%verticesB.length];

                Vector2D cp = Math2D.PointSegmentDist(p, a, b);
                double dSq = Vector2D.DistanceSquared(p, cp);

                if( Math2D.equal(dSq, minDSq, Math2D.EPSILON)){
                    if(!cp.equals(contactPoints[0])){
                        Vector2D[] temp = new Vector2D[2];
                        temp[0] = contactPoints[0];
                        temp[1] = cp;
                        contactPoints = temp;
                    }
                }
                else if(dSq < minDSq){
                    minDSq = dSq;
                    contactPoints = new Vector2D[]{cp};
                }
            }
        }

        for(int i=0; i<verticesB.length; i++){
            Vector2D p = verticesB[i];
            for(int j=0; j<verticesA.length; j++){
                Vector2D a = verticesA[j];
                Vector2D b = verticesA[(j+1)%verticesA.length];

                Vector2D cp = Math2D.PointSegmentDist(p, a, b);
                double dSq = Vector2D.DistanceSquared(p, cp);

                if( Math2D.equal(dSq, minDSq, Math2D.EPSILON)){
                    if(!cp.equals(contactPoints[0])){
                        Vector2D[] temp = new Vector2D[2];
                        temp[0] = contactPoints[0];
                        temp[1] = cp;
                        contactPoints = temp;
                    }
                }
                else if(dSq < minDSq){
                    minDSq = dSq;
                    contactPoints = new Vector2D[]{cp};
                }
            }
        }

        return contactPoints;
    }

    public static Vector2D FindContactPoint(Vector2D centerC, double radiusC,Vector2D[] vertices, Vector2D centerP){
        
        double minDSq = Double.MAX_VALUE;
        Vector2D cp = Vector2D.Null();

        for(int i=0; i<vertices.length; i++){
            Vector2D p1 = vertices[i];
            Vector2D p2 = vertices[(i+1)%vertices.length];
            
            Vector2D candidate = Math2D.PointSegmentDist(centerC, p1, p2);
            double dSq = Vector2D.DistanceSquared(centerC, candidate);

            if(dSq < minDSq){
                minDSq = dSq;
                cp = candidate;
            }
        }

        return cp;
    }

    private static Vector2D FindContactPoint(Vector2D centerA, double radiusA, Vector2D centerB){
        Vector2D direction = centerB.subtract(centerA);
        direction = direction.normalize();
        return centerA.add(direction.multiply(radiusA));
    }

    public static MTV Collide(RigidBody2D body1, RigidBody2D body2){
        ShapeType type1 = body1.getShapeType();
        ShapeType type2 = body2.getShapeType();

        if(type1 == ShapeType.CIRCLE){
            if(type2 == ShapeType.BOX){
                MTV mtv = IntersectCircleConvex(body1.getPosition(), body1.getRadius(), body2.getTransformedVertices(), body2.getPosition());
                mtv.setNormal(mtv.normal().multiply(-1));
                return mtv;
            }
            else if(type2 == ShapeType.CIRCLE){
                return IntersectCircles(body1.getPosition(), body1.getRadius(), body2.getPosition(), body2.getRadius());
            }
            else if(type2 == ShapeType.POLYGON){
                MTV mtv = IntersectConcaveCircle(body2.getTransformedVertices(), body2.getShapes(), body1.getPosition(), body1.getRadius());
                mtv.setNormal(mtv.normal().multiply(-1));
                return mtv;
            }
        }

        if(type1 == ShapeType.BOX){
            if(type2 == ShapeType.BOX){
                return IntersectConvexes(body1.getTransformedVertices(),body1.getPosition(), body2.getTransformedVertices(), body2.getPosition());
            }
            else if(type2 == ShapeType.CIRCLE){
                return IntersectCircleConvex(body2.getPosition(), body2.getRadius(), body1.getTransformedVertices(), body1.getPosition());
            }
            else if(type2 == ShapeType.POLYGON){
                MTV mtv = IntersectConcaveConvex(body2.getTransformedVertices(), body2.getShapes(), body1.getTransformedVertices(), body1.getPosition());
                mtv.setNormal(mtv.normal().multiply(-1));
                return mtv;
            }
        }

        if(type1 == ShapeType.POLYGON){
            if(type2 == ShapeType.POLYGON){
                return IntersectConcaves(body1.getTransformedVertices(), body1.getShapes(), body2.getTransformedVertices(), body2.getShapes());
            }
            else if(type2 == ShapeType.BOX){
                return IntersectConcaveConvex(body1.getTransformedVertices(), body1.getShapes(), body2.getTransformedVertices(), body2.getPosition());
            }
            else if(type2 == ShapeType.CIRCLE){
                return IntersectConcaveCircle(body1.getTransformedVertices(), body1.getShapes(), body2.getPosition(), body2.getRadius());
            }
        }
        return new MTV(0, Vector2D.Null());
    }

    public static MTV IntersectConcaveCircle(Vector2D[] vertices, int[][] shapes, Vector2D center, double radius){

        MTV mtv = MTV.Null();
        for(int i=0; i<shapes.length; i++){
            Vector2D[] shape = new Vector2D[shapes[i].length];
            for(int j=0; j<shapes[i].length; j++){
                shape[j] = vertices[shapes[i][j]];
            }

            MTV newMTV = IntersectCircleConvex(center, radius, shape, Math2D.FindArithmeticMean(shape));
            if(newMTV.isColliding()){
                if(mtv.isNull()){
                    mtv = newMTV;
                }else{
                    mtv = mtv.compareTo(newMTV)==1 ? newMTV : mtv;
                }
            }
        }
        return mtv;
    }

    public static MTV IntersectConcaveConvex(Vector2D[] verticesA, int[][] shapesA, Vector2D[] verticesB, Vector2D centereB){

        MTV mtv = MTV.Null();
        //Get shape of concave object
        for(int i=0; i<shapesA.length; i++){
            Vector2D[] shapeA = new Vector2D[shapesA[i].length];
            for(int j=0; j<shapesA[i].length; j++){
                shapeA[j] = verticesA[shapesA[i][j]];
            }

            MTV newMTV = IntersectConvexes(shapeA, Math2D.FindArithmeticMean(shapeA), verticesB, centereB);
            //If return value is not null, then there is a collision
            if(newMTV.isColliding()){
                //Override MTV accordingly
                if(mtv.isNull()){
                    mtv = newMTV;
                }else{
                    mtv = mtv.compareTo(newMTV)==1 ? newMTV : mtv;
                }
            }
        }
        return mtv;
    }

    public static MTV IntersectConcaves(Vector2D[] verticesA, int[][] shapesA, Vector2D[] verticesB, int[][] shapesB){

        MTV mtv = MTV.Null();
        
        //Get shape of first object
        for(int i=0; i<shapesA.length; i++){
            Vector2D[] shapeA = new Vector2D[shapesA[i].length];
            for(int j=0; j<shapesA[i].length; j++){
                shapeA[j] = verticesA[shapesA[i][j]];
            }

            //Check for all shapes of object 2
            for(int j=0; j<shapesB.length; j++){
                Vector2D[] shapeB = new Vector2D[shapesB[j].length];
                for(int k=0; k<shapesB[j].length; k++){
                    shapeB[k] = verticesB[shapesB[j][k]];
                }

                MTV newMTV = IntersectConvexes(shapeA, Math2D.FindArithmeticMean(shapeA), shapeB, Math2D.FindArithmeticMean(shapeB));
                //If return value is not null, then there is a collision
                if(newMTV.isColliding()){
                    //Override MTV accordingly
                    if(mtv.isNull()){
                        mtv = newMTV;
                    }else{
                        mtv = mtv.compareTo(newMTV)==1 ? newMTV : mtv;
                    }
                }
            }

        }
        return mtv;
    }

    public static MTV IntersectCircleConvex(Vector2D circleCenter, double radius, Vector2D[] vertices, Vector2D polyCenter){

        Vector2D normal = Vector2D.Null();
        double depth = Double.MAX_VALUE;

        Vector2D axis = Vector2D.Null();
        Vector2D proj1 = Vector2D.Null();
        Vector2D proj2 = Vector2D.Null();

        //PROJECTING ONTO POLYGON'S AXIS
        for(int i = 0; i < vertices.length; i++){
            Vector2D p1 = vertices[i];
            Vector2D p2 = vertices[(i+1)%vertices.length];

            Vector2D edge = p2.subtract(p1);
            axis = new Vector2D(-edge.y, edge.x);
            axis = axis.normalize();

            proj1 = project(vertices, axis);
            proj2 = projectCircle(circleCenter, radius, axis);

            if(proj1.x >= proj2.y || proj2.x >= proj1.y){
                return new MTV(0, Vector2D.Null());
            }

            double axisDepth = Math.min(proj2.y-proj1.x, proj1.y-proj2.x);
            if(axisDepth < depth){
                depth = axisDepth;
                normal = axis;
            }
        }

        //PROJECTING ONTO CIRCLE'S AXIS
        int index = FindClosesPointOnPolygon(vertices, circleCenter);
        Vector2D closestPoint = new Vector2D(vertices[index]);
        axis = closestPoint.subtract(circleCenter);
        axis = axis.normalize();

        proj1 = project(vertices, axis);
        proj2 = projectCircle(circleCenter, radius, axis);

        if(proj1.x >= proj2.y || proj2.x >= proj1.y){
            return new MTV(0, Vector2D.Null());
        }

        double axisDepth = Math.min(proj2.y-proj1.x, proj1.y-proj2.x);
        if(axisDepth < depth){
            depth = axisDepth;
            normal = axis;
        }

        Vector2D direction = circleCenter.subtract(polyCenter);

        if(direction.dotProduct(normal) < 0){
            normal = normal.multiply(-1);
        }
        return new MTV(depth, normal);
    }

    private static int FindClosesPointOnPolygon(Vector2D[] vertices, Vector2D point) {
        int index = -1;
        double minDistance = Double.MAX_VALUE;

        for(int i = 0; i < vertices.length; i++){
            double distance = Vector2D.Distance(vertices[i], point);
            if(distance < minDistance){
                minDistance = distance;
                index = i;
            }
        }
        return index;
    }

    private static Vector2D projectCircle(Vector2D center, double radius, Vector2D axis) {
        
        Vector2D dir = axis.normalize();
        Vector2D dirRadius = dir.multiply(radius);
        Vector2D p1 = center.add(dirRadius);
        Vector2D p2 = center.subtract(dirRadius);

        double min = p1.dotProduct(axis);
        double max = p2.dotProduct(axis);

        if(min > max){
            double temp = min;
            min = max;
            max = temp;
        }
        return new Vector2D(min, max);
    }

    /** @return the direction to Move bodyB to resolve the collision */
    public static MTV IntersectCircles(Vector2D centerA, double radiusA, Vector2D centerB, double radiusB){

        Vector2D normal = Vector2D.Null();
        double depth = 0;

        double distance = Vector2D.Distance(centerA, centerB);
        double radiusSum = radiusA + radiusB;
        if(distance >= radiusSum){
            return new MTV(0, Vector2D.Null());
        }
        normal = centerB.subtract(centerA).normalize();
        depth = radiusSum - distance;
        return new MTV(depth, normal);

    }

    public static MTV IntersectConvexes(Vector2D[] verticesA, Vector2D centerA, Vector2D[] verticesB, Vector2D centerB){

        Vector2D normal = Vector2D.Null();
        double depth = Double.MAX_VALUE;

        for(int i = 0; i < verticesA.length; i++){
            Vector2D p1 = verticesA[i];
            Vector2D p2 = verticesA[(i+1)%verticesA.length];
            Vector2D edge = p2.subtract(p1);
            Vector2D axis = edge.getNormal();
            axis = axis.normalize();

            Vector2D proj1 = project(verticesA, axis);
            Vector2D proj2 = project(verticesB, axis);

            
            // (proj1.x < proj2.y && proj2.x < proj1.y) 
            //         ==  (proj1.x >= proj2.y || proj2.x >= proj1.y)
            if(!(proj1.x < proj2.y && proj2.x < proj1.y)){
                return MTV.Null();
            }

            double axisDepth = Math.min(proj2.y-proj1.x, proj1.y-proj2.x);
            if(axisDepth < depth){
                depth = axisDepth;
                normal = axis;
            }
        }

        for(int i = 0; i < verticesB.length; i++){
            Vector2D p1 = verticesB[i];
            Vector2D p2 = verticesB[(i+1)%verticesB.length];
            Vector2D edge = p2.subtract(p1);
            Vector2D axis = edge.getNormal();
            axis = axis.normalize();

            Vector2D proj1 = project(verticesA, axis);
            Vector2D proj2 = project(verticesB, axis);

            if(!(proj1.x < proj2.y && proj2.x < proj1.y)){     
                return MTV.Null();
            }
            
            double axisDepth = Math.min(proj2.y-proj1.x, proj1.y-proj2.x);
            if(axisDepth < depth){
                depth = axisDepth;
                normal = axis;
            }
        }

        Vector2D vAB = centerB.subtract(centerA);

        if(vAB.dotProduct(normal) < 0){
            normal = normal.multiply(-1);
        }

        return new MTV(depth, normal);
    }    

    private static Vector2D project(Vector2D[] vertices, Vector2D axis) {
        
        double min = Double.MAX_VALUE;
        double max = Double.MAX_VALUE * -1;

        for(int i = 0; i < vertices.length; i++){
            Vector2D point = vertices[i];
            double projection = axis.dotProduct(point);
            if(projection < min){
                min = projection;
            }
            if(projection > max){
                max = projection;
            }
        }
        return new Vector2D(min, max);
    }
}
