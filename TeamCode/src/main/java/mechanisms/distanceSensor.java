package mechanisms;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class distanceSensor
{
    private DistanceSensor distanceSensor;

    public void init(HardwareMap hwMap)
    {
        distanceSensor = hwMap.get(DistanceSensor.class, "distanceSensor");
    }

    public double getDistance()
    {
        return distanceSensor.getDistance(DistanceUnit.CM);
    }
}
