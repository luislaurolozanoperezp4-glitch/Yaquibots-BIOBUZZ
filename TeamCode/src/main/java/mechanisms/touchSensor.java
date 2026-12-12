package mechanisms;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.TouchSensor;

public class touchSensor
{
    private TouchSensor touchSensor;

    public void init(HardwareMap hwMap)
    {
        touchSensor = hwMap.get(TouchSensor.class, "touchSensor");
    }

    public boolean isTouchSensorPressed()
    {
        return touchSensor.isPressed();
    }
}