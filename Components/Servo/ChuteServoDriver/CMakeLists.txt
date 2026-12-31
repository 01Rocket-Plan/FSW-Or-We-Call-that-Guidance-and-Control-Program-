# ChuteServoDriver — US parachute SG90 (formal model/role in ServoTypes; core ChuteCore)
set(SOURCE_FILES
  "${CMAKE_CURRENT_LIST_DIR}/ChuteServoDriver.fpp"
  "${CMAKE_CURRENT_LIST_DIR}/ChuteServoDriver.cpp"
)
set(MOD_DEPS
  RocketTypes
  Components_Servo_Pwm
  Components_Servo_ServoTypes
  Components_Servo_ChuteCore
)
register_fprime_module()
