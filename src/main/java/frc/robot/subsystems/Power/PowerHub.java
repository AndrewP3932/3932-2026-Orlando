package frc.robot.subsystems.Power;

import edu.wpi.first.wpilibj.PowerDistribution;
import edu.wpi.first.wpilibj.PowerDistribution.ModuleType;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class PowerHub extends SubsystemBase {
  private final String SYSTEM_NAME = "PowerHub";
  private boolean showCurrents = false;
  private final int POWER_CANBUS_ID = 19;
  private final PowerDistribution m_pdh;

  boolean m_logPower = false;

  public PowerHub(boolean logPower) {
    setName(SYSTEM_NAME);
    m_logPower = logPower;
    m_pdh = new PowerDistribution(POWER_CANBUS_ID, ModuleType.kRev);
  }

  @Override
  public void periodic() {
    double voltage = m_pdh.getVoltage();
    SmartDashboard.putNumber("Voltage", voltage);

    // double temperature = m_pdh.getTemperature();
    // SmartDashboard.putNumber("Temperature", temperature);

    // Read and display the total current of all channels
    double totalCurrent = m_pdh.getTotalCurrent();
    SmartDashboard.putNumber("Total Current", totalCurrent);

    // Read and display currents for individual channels (example: channels 0 to 23 for PDH)
    // Adjust the channel numbers based on your setup

    if (m_logPower) {
      for (int channel = 0; channel < 24; channel++) {
        double channelCurrent = m_pdh.getCurrent(channel);
        if (showCurrents && channelCurrent > .01) {
          SmartDashboard.putNumber("Port:" + channel, channelCurrent);
        }
      }
    }
  }
}
