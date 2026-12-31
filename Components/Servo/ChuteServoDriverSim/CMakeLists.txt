# ChuteServoDriverSim — Sim shell for ChuteServoDriver (0x3280)
set(SOURCE_FILES
  "${CMAKE_CURRENT_LIST_DIR}/ChuteServoDriverSim.fpp"
  "${CMAKE_CURRENT_LIST_DIR}/ChuteServoDriverSim.cpp"
)
set(MOD_DEPS
  RocketTypes
  Components_Servo_ServoTypes
  Components_Servo_ChuteCore
  Components_Servo_ModelCores
)
register_fprime_module()
