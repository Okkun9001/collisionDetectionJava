import javafx.application.Application;
import javafx.scene.Scene;
import javafx.stage.Stage;

public class App extends Application{
    public static void main(String[] args) { launch(args); }

    @Override
    public void start(Stage primStage) throws Exception {
        

        PhysicsTestScreen physics = new PhysicsTestScreen();
        Scene scene = new Scene(physics);
        physics.setFocusTraversable(true);
        physics.requestFocus();
        primStage.setScene(scene);
        primStage.show();
    }
}
