package org.firstinspires.ftc.teamcode.robotTests.util;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;
import org.firstinspires.ftc.teamcode.util.tuning.TuningMath.Plateau;
class FlywheelPlateauTest {
    @Test void acceptsQuantizedSteadySpeed() {
        Plateau p = new Plateau();
        for (int i=0;i<80;i++) p.add(i%2==0 ? 2560 : 2630, 0.85, i>=40);
        assertTrue(p.usable()); assertEquals(2595,p.meanRPM());
    }
    @Test void rejectsRampOscillationLowSpeedAndMissingHalf() {
        Plateau ramp=new Plateau(), oscillation=new Plateau(), slow=new Plateau(), missing=new Plateau();
        for(int i=0;i<80;i++) {
            ramp.add(1500+i*10,0.5,i>=40);
            oscillation.add(i%2==0?1500:2500,0.5,i>=40);
            slow.add(70,0.2,i>=40);
            missing.add(2000,0.5,true);
        }
        assertFalse(ramp.usable()); assertFalse(oscillation.usable());
        assertFalse(slow.usable()); assertFalse(missing.usable());
    }
}
