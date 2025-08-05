package physics;

public class CP {
    
    private Vector2D[] contactPoints;           public Vector2D[] contactPoints() { return contactPoints; }
    private int contactCount;                                     public int count() { return contactCount; }

    public CP(Vector2D[] contactPoints){
        this.contactCount = contactPoints.length;
        this.contactPoints = contactPoints;
    }

    public CP(Vector2D contactPoint) {
        this.contactCount = 1;
        this.contactPoints = new Vector2D[]{contactPoint};
    }

    public Vector2D get(int i){
        if(i >= contactCount) return null;
        return contactPoints[i];
    }
}
