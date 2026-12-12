package mechanisms;

import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class colorSensor
{
    private ColorSensor colorSensor;

    public void init(HardwareMap hwMap)
    {
        colorSensor = hwMap.get(ColorSensor.class, "colorSensor");
    }

    public int getRed()
    {
        return colorSensor.red();
    }

    public int getGreen()
    {
        return colorSensor.green();
    }

    public int getBlue()
    {
        return colorSensor.blue();
    }
}