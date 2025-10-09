px4_add_module(
  MODULE ganyu_control
  MAIN   ganyu_control
  SRCS
    controller.cpp
    controller.h
  STACK_MAIN 1800
)
