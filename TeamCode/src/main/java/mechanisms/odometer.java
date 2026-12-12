package mechanisms;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class odometer
{
    private DcMotorEx encoder;

    public void init(HardwareMap hwMap)
    {
        encoder = hwMap.get(DcMotorEx.class, "encoder");
    }

    public int getTicks()
    {
        return encoder.getCurrentPosition();
    }
}
