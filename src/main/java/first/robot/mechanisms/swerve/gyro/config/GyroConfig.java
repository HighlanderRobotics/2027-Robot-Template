package first.robot.mechanisms.swerve.gyro.config;

import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.Pigeon3Configuration;

public class GyroConfig {
    /**
     * Allows us to pattern match on a finitie possible number of configuration wrappers
     * GyroConfigWrapper
     */
    public static sealed interface GyroConfigWrapper permits Pigeon2ConfigWrapper, Pigeon3ConfigWrapper {}

    
    public static record Pigeon2ConfigWrapper(Pigeon2Configuration inner) implements GyroConfigWrapper {}

    public static record Pigeon3ConfigWrapper(Pigeon3Configuration inner) implements GyroConfigWrapper {}
    
    // Add more if needed
}

