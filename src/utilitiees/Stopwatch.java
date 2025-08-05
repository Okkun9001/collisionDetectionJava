package utilitiees;

/**
 * Stopwatch class to measure elapsed time in nanoseconds.
 */
public class Stopwatch {
    
    private boolean running;
    private long creationTime;
    private long start;
    private long elapsed;

    public Stopwatch(){
        creationTime = System.nanoTime(); // 1 sec = 1000 ms
        start();
    }

    public void start() {
       if(running){
           throw new IllegalStateException("Stopwatch is already running");
       }
        start = System.nanoTime();
        running = true;
    }
    
    public void stop() {
        if(!running){
            throw new IllegalStateException("Stopwatch is not running");
        }
        elapsed = System.nanoTime() - start;
        running = false;
    }
    
    public void reset() {
        start = System.nanoTime();
        running = true;
    }

    /**
     * Returns the elapsed time in chosen scale.
     * @param scale
     * @return
     */
    public double elapsed(String scale) {
        if(running){
            elapsed = System.nanoTime() - start; 
        }
        switch(scale){
            case "ns":
                return elapsed;
            case "ms":
                return elapsed / 1_000_000.;
            case "s":
                return elapsed / 1_000_000_000.;
            default:
                throw new IllegalArgumentException("Invalid scale");
        }
    }

    public long runTime(){ return System.nanoTime() - creationTime; }

    public boolean isRunning(){ return running; }
}
