/*----------------------------------------------------------------------------*/
/* Copyright (c) 2018-2019 FIRST. All Rights Reserved.                        */
/* Open Source Software - may be modified and shared by FRC teams. The code   */
/* must be accompanied by the FIRST BSD license file in the root directory of */
/* the project.                                                               */
/*----------------------------------------------------------------------------*/

package org.carlmontrobotics.lib199;

import org.carlmontrobotics.lib199.sim.MockSparkFlex;
import org.carlmontrobotics.lib199.sim.MockSparkMax;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfigAccessor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;

import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.bus.CANPort;

/**
 * Add your docs here.
 */
public class MotorControllerFactory {
  /**
   * This class returns a SparkBase, initialized to either a SparkMax or SparkFlex depending on the {@link MotorConfig#controllerType}.
   * Note that SparkBase lacks some of the functionality of SparkMax and SparkFlex, use {@link MotorControllerFactory#createSparkMax(CANPort,  int, MotorConfig)} or {@link MotorControllerFactory#createSparkFlex(CANPort,  int, MotorConfig)} to get a SparkMax or SparkFlex object.
   * To use the configAccessor, use {@link MotorControllerFactory#getConfigAccessor(SparkBase)}
   * 
   * @param canPort the CAN port to use for the motor controller
   * @param id the port of the motor controller
   * @param motorConfig the motor configuration to use
   */
  public static SparkBase createSpark(CANPort canPort, int id, MotorConfig motorConfig) {
    return createSpark(canPort, id, motorConfig, sparkConfig(motorConfig));
  }
  /**
   * This class returns a SparkBase, initialized to either a SparkMax or SparkFlex depending on the {@link MotorConfig#controllerType}.
   * Note that SparkBase lacks some of the functionality of SparkMax and SparkFlex, use {@link MotorControllerFactory#createSparkMax(CANPort,  int, MotorConfig, SparkBaseConfig)} or {@link MotorControllerFactory#createSparkFlex(CANPort,  int, MotorConfig, SparkBaseConfig)} to get a SparkMax or SparkFlex object.
   * To use the configAccessor, use {@link MotorControllerFactory#getConfigAccessor(SparkBase)}
   * 
   * @param canPort the CAN port to use for the motor controller
   * @param id the port of the motor controller
   * @param motorConfig the motor configuration to use
   * @param config the custom SparkBase configuration to apply instead of the default for the motorConfig
   */
  public static SparkBase createSpark(CANPort canPort, int id, MotorConfig motorConfig, SparkBaseConfig config) {
    switch(motorConfig.controllerType){
      case SPARK_MAX:
        return createSparkMax(canPort, id, motorConfig, config);
      case SPARK_FLEX:
        return createSparkFlex(canPort, id, motorConfig, config);
      default:
        return null;
    }
  }
  
  /**
   * Create a default sparkMax controller (NEO or 550).
   * 
   * @param canPort the CAN port to use for the motor controller
   * @param id the port of the motor controller
   * @param motorConfig either MotorConfig.NEO or MotorConfig.NEO_550
   */
  public static SparkMax createSparkMax(CANPort canPort, int id, MotorConfig motorConfig) {
    return createSparkMax(canPort, id, motorConfig, sparkConfig(motorConfig));
  }
  /**
   * Create a sparkMax controller (NEO or 550) with custom settings.
   * 
   * @param canPort the CAN port to use for the motor controller
   * @param id the port of the motor controller
   * @param motorConfig either MotorConfig.NEO or MotorConfig.NEO_550
   * @param config the custom config to set
   */
  public static SparkMax createSparkMax(CANPort canPort, int id, MotorConfig motorConfig, SparkBaseConfig config) {
    SparkMax spark;
    if (RobotBase.isReal()) {
      spark = new SparkMax(canPort, id, SparkLowLevel.MotorType.kBrushless);
    } else {
      spark = MockSparkMax.createMockSparkMax(canPort, id, SparkLowLevel.MotorType.kBrushless, MockSparkMax.NEOType.NEO);
    }
    MotorErrors.reportError(spark.configure(
      config, 
      ResetMode.kResetSafeParameters,
      PersistMode.kPersistParameters
    ));
    MotorErrors.reportSparkTemp(spark, motorConfig.temperatureLimitCelsius);
    MotorErrors.checkSparkErrors(spark);

    return spark;
  }

  /**
   * Create a default SparkFlex-Vortex controller.  
   * 
   * @param canPort the CAN port to use for the motor controller
   * @param id the port of the motor controller
   * @param motorConfig the config for the specific type of motor (ex: MotorConfig.NEO, MotorConfig.NEO_VORTEX, etc)
   */
  public static SparkFlex createSparkFlex(CANPort canPort, int id, MotorConfig motorConfig) {
    return createSparkFlex(canPort, id, motorConfig, sparkConfig(motorConfig));
  }
  /**
   * Create a sparkFlex controller (VORTEX) with custom settings.
   * 
   * @param canPort the CAN port to use for the motor controller
   * @param motorConfig the config for the specific type of motor (ex: MotorConfig.NEO, MotorConfig.NEO_VORTEX, etc)
   * @param id the port of the motor controller
   * @param config the custom config to set
   */
  public static SparkFlex createSparkFlex(CANPort canPort, int id, MotorConfig motorConfig, SparkBaseConfig config) {
    SparkFlex spark;
    if (RobotBase.isReal()) {
      spark = new SparkFlex(canPort, id, SparkLowLevel.MotorType.kBrushless);
    } else {
      spark = MockSparkFlex.createMockSparkFlex(canPort, id, SparkLowLevel.MotorType.kBrushless);
    }
    MotorErrors.reportError(spark.configure(
      config, 
      ResetMode.kResetSafeParameters,
      PersistMode.kPersistParameters
    ));

    MotorErrors.reportSparkTemp(spark, motorConfig.temperatureLimitCelsius);
    MotorErrors.checkSparkErrors(spark);

    return spark;
  }

  public static SparkBaseConfigAccessor getConfigAccessor(SparkBase motor){
    switch(getControllerType(motor)){
      case SPARK_MAX:
        return ((SparkMax)motor).configAccessor;
      case SPARK_FLEX:
        return ((SparkFlex)motor).configAccessor;
      default:
        return null;
    }
  }
  public static SparkBaseConfig createConfig(MotorControllerType type) {
    SparkBaseConfig config = null;
    switch(type){
      case SPARK_MAX:
        config = new SparkMaxConfig();
        break;
      case SPARK_FLEX:
        config = new SparkFlexConfig();
        break;
    }    
    return config;
  }

  public static MotorControllerType getControllerType(SparkBase motor){
    if(motor instanceof SparkMax){
      return MotorControllerType.SPARK_MAX;
    }else if(motor instanceof SparkFlex){
      return MotorControllerType.SPARK_FLEX;
    }
    return null;
  }
  
  /**
   * Creates a motor config object for the given motor type. 
   * 
   * @param motorConfig the config for the specific type of motor (ex: MotorConfig.NEO, MotorConfig.NEO_VORTEX, etc) 
    *
   */
  public static SparkBaseConfig sparkConfig(MotorConfig motorConfig){
    SparkBaseConfig config = motorConfig.controllerType.createConfig();
    //configs that apply to all motors
    config.idleMode(IdleMode.kBrake);
    config.voltageCompensation(12);
    config.smartCurrentLimit(motorConfig.currentLimitAmps); 
    config.closedLoop
      .minOutput(-1)
      .maxOutput(1)
      .pid(0,0,0);

    return config;
  }
}
