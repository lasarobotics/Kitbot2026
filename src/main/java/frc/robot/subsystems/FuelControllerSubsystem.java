package frc.robot.subsystems;

import static edu.wpi.first.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import frc.robot.Constants;
import frc.robot.fsm.StateMachine;
import frc.robot.fsm.SystemState;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;

public class FuelControllerSubsystem extends StateMachine {

  public enum FuelControllerStates implements SystemState {
    REST {
      @Override
      public void initialize() {
        getInstance().stopMotors();
      }

      @Override
      public SystemState nextState() {
        if (getInstance().m_shouldShoot.getAsBoolean()) {
          return SHOOTING;
        } else if (getInstance().m_shouldIntake.getAsBoolean()) {
          return INTAKING;
        } else if (getInstance().m_shouldReverse.getAsBoolean()) {
          return REVERSING;
        } else {
          return this;
        }
      }
    },

    SHOOTING {
      @Override
      public void initialize() {
        getInstance().runShooter();
      }

      @Override
      public void execute() {
        if (getInstance().atShootingSpeed()) {
          getInstance().runIndexer();
        } else {
          getInstance().stopIndexer();
        }
      }

      @Override
      public SystemState nextState() {
        if (getInstance().m_shouldShoot.getAsBoolean()) {
          return this;
        } else if (getInstance().m_shouldIntake.getAsBoolean()) {
          return INTAKING;
        } else if (getInstance().m_shouldReverse.getAsBoolean()) {
          return REVERSING;
        } else {
          return REST;
        }
      }
    },

    INTAKING {
      @Override
      public void initialize() {
        getInstance().setMotorsIntake();
      }

      @Override
      public SystemState nextState() {
        if (getInstance().m_shouldShoot.getAsBoolean()) {
          return SHOOTING;
        } else if (getInstance().m_shouldIntake.getAsBoolean()) {
          return this;
        } else if (getInstance().m_shouldReverse.getAsBoolean()) {
          return REVERSING;
        } else {
          return REST;
        }
      }
    },

    REVERSING {
      @Override
      public void initialize() {
        getInstance().setMotorsReverse();
      }

      @Override
      public SystemState nextState() {
        if (getInstance().m_shouldShoot.getAsBoolean()) {
          return SHOOTING;
        } else if (getInstance().m_shouldIntake.getAsBoolean()) {
          return INTAKING;
        } else if (getInstance().m_shouldReverse.getAsBoolean()) {
          return this;
        } else {
          return REST;
        }
      }
    }
  }

  private static FuelControllerSubsystem s_fuelControllerSubsystem;
  TalonFX m_shooterIntakeMotor;
  TalonFX m_indexerMotor;

  VelocityVoltage m_shooterIntakeRequest;
  VelocityVoltage m_indexerRequest;

  BooleanSupplier m_shouldShoot;
  BooleanSupplier m_shouldIntake;
  BooleanSupplier m_shouldReverse;

  public static FuelControllerSubsystem getInstance() {
    if (s_fuelControllerSubsystem == null) {
      s_fuelControllerSubsystem = new FuelControllerSubsystem();
    }
    return s_fuelControllerSubsystem;
  }

  public FuelControllerSubsystem() {
    super(FuelControllerStates.REST);
    m_shooterIntakeMotor = new TalonFX(30);
    m_indexerMotor = new TalonFX(31);

    m_shooterIntakeRequest = new VelocityVoltage(0);
    m_indexerRequest = new VelocityVoltage(0);

    TalonFXConfiguration shooterIntakeConfig = new TalonFXConfiguration();
    TalonFXConfiguration indexerConfig = new TalonFXConfiguration();

    m_shooterIntakeMotor.getConfigurator().apply(shooterIntakeConfig);
    m_indexerMotor.getConfigurator().apply(indexerConfig);
  }

  public void configureBindings(
      BooleanSupplier shouldShoot, BooleanSupplier shouldIntake, BooleanSupplier shouldReverse) {
    m_shouldShoot = shouldShoot;
    m_shouldIntake = shouldIntake;
    m_shouldReverse = shouldReverse;
  }

  @Override
  public void periodic() {

    Logger.recordOutput("FuelControllerSubsystem/atShootingSpeed", atShootingSpeed());
    Logger.recordOutput(
        "FuelControllerSubsystem/shooterSpeed",
        m_shooterIntakeMotor.getVelocity().getValue().in(RotationsPerSecond));
    Logger.recordOutput(
        "FuelControllerSubsystem/indexerSpeed",
        m_indexerMotor.getVelocity().getValue().in(RotationsPerSecond));

    Logger.recordOutput("FuelControllerSubsystem/State", getState().toString());
  }

  private boolean atShootingSpeed() {
    return m_shooterIntakeMotor
        .getVelocity()
        .isNear(
            Constants.FuelController.SHOOTING_SHOOTER_SPEED,
            Constants.FuelController.SHOOTER_SPEED_ERROR_TOLERANCE);
  }

  private void runShooter() {
    m_shooterIntakeMotor.setControl(
        m_shooterIntakeRequest.withVelocity(Constants.FuelController.SHOOTING_SHOOTER_SPEED));
  }

  private void runIndexer() {
    m_indexerMotor.setControl(
        m_indexerRequest.withVelocity(Constants.FuelController.SHOOTING_INDEXER_SPEED));
  }

  private void setMotorsIntake() {
    m_shooterIntakeMotor.setControl(
        m_shooterIntakeRequest.withVelocity(
            Constants.FuelController.INTAKING_SHOOTER_SPEED)); // 30 rps
    m_indexerMotor.setControl(
        m_indexerRequest.withVelocity(Constants.FuelController.INTAKING_INDEXER_SPEED)); // 40 rps
  }

  private void setMotorsReverse() {
    m_shooterIntakeMotor.setControl(
        m_shooterIntakeRequest.withVelocity(
            Constants.FuelController.REVERSING_SHOOTER_SPEED)); // -30 rps
    m_indexerMotor.setControl(
        m_indexerRequest.withVelocity(Constants.FuelController.REVERSING_INDEXER_SPEED)); // -30 rps
  }

  private void stopMotors() {
    stopShooter();
    stopIndexer();
  }

  private void stopShooter() {
    m_shooterIntakeMotor.stopMotor();
  }

  private void stopIndexer() {
    m_indexerMotor.stopMotor();
  }
}
