

import javafx.event.EventHandler;
import javafx.scene.input.InputEvent;
import javafx.scene.input.KeyEvent;
import javafx.scene.input.MouseEvent;
import physics.Vector2D;

public class InputHandler implements EventHandler<InputEvent>{

    public boolean upPressed, downPressed, leftPressed, rightPressed;
    public boolean spacePressed;
    public boolean rPressed, bPressed;
    public boolean mouseClickedLeft, mouseClickedRight;

    private Vector2D mousePosition;

    @Override
    public void handle(InputEvent event) {
        switch (event.getEventType().getName()) {
            case "KEY_PRESSED":
                keyPressed((KeyEvent)event);
                break;
            case "KEY_RELEASED":
                keyReleased((KeyEvent)event);
                break;
            case "MOUSE_CLICKED":
                mouseClicked((MouseEvent)event);
                break;
            default:
                break;
        }
    }

    private void mouseClicked(MouseEvent event) {
        switch (event.getButton()) {
            case PRIMARY:
                mousePosition = new Vector2D(event.getX(), event.getY());
                mouseClickedLeft = true;
                break;
            case SECONDARY:
                mousePosition = new Vector2D(event.getX(), event.getY());
                mouseClickedRight = true;    
                break;
        
            default:
                break;
        }
        
    }

    public void keyPressed(KeyEvent e) {
        switch (e.getCode()) {
            case W:
                upPressed = true;
                break;
            case S:
                downPressed = true;
                break;
            case A:
                leftPressed = true;
                break;
            case D:
                rightPressed = true;
                break;
            case SPACE:
                spacePressed = true;
                break;
            case R:
                rPressed = true;
                break;
            case B:
                bPressed = true;
                break;
            default:
                break;
        }
    }

    public void keyReleased(KeyEvent e) {
        
        switch (e.getCode()) {
            case W:
                upPressed = false;
                break;
            case S:
                downPressed = false;
                break;
            case A:
                leftPressed = false;
                break;
            case D:
                rightPressed = false;
                break;
            case R:
                rPressed = false;
                break;
            case SPACE:
                spacePressed = false;
                break;
            case B:
                bPressed = false;
                break;
            default:
                break;
        }
        
    }
    

    public boolean isPressed(String key) {
        switch (key) {
            case "UP":
                return upPressed;
            case "DOWN":
                return downPressed;
            case "LEFT":
                return leftPressed;
            case "RIGHT":
                return rightPressed;
            default:
                return false;
        }
    }
    
    public Vector2D getMousePosition() { return mousePosition; }
    public void setLeftClick(boolean b) { mouseClickedLeft = b; }
    public void setRightClick(boolean b) { mouseClickedRight = b; }
    public void setSpacePressed(boolean b) { spacePressed = b; }
    public void setBPressed(boolean b) { bPressed = b; }

}
