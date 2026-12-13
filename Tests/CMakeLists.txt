cmake_minimum_required(VERSION 3.10)
project(AutomatedTests C)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)


#################################################################
# Unity testing framework Library
#################################################################
file(GLOB_RECURSE UNITY_SOURCES CONFIGURE_DEPENDS "../Unity/*.c")
add_library(unity_library STATIC ${UNITY_SOURCES})
target_include_directories(unity_library PUBLIC
../Unity
)
#################################################################


#################################################################
# Source Code 
#################################################################
#file(GLOB_RECURSE DRIVER_SOURCES CONFIGURE_DEPENDS "../Drivers/*.c")
#add_library(drivers_library STATIC ${DRIVER_SOURCES})
#target_include_directories(drivers_library PUBLIC
    #    ../include
    #    ../STM32F042/CMSIS/Include
    #    ../STM32F042/CMSIS/Device/ST/STM32F0xx/Include
    #)
#################################################################


#################################################################
# setup Unit Test Library (Get Mocks) 
#################################################################
file(GLOB_RECURSE MOCKS_SOURCES CONFIGURE_DEPENDS "Mocks.c")
add_library(mocks_library STATIC ${MOCKS_SOURCES})
target_include_directories(mocks_library PUBLIC
    "Mocks.h"
)
#################################################################


#################################################################
# setup Unit Test executables 
#################################################################
set(UNITTEST_FILES
    UT_UART
)

foreach(UNITTEST_NAME ${UNITTEST_FILES})
    add_executable(Run_${UNITTEST_NAME} Unittest/${UNITTEST_NAME}.c)
    target_link_libraries(Run_${UNITTEST_NAME}
        unity_library
        mocks_library
    )
endforeach()
#################################################################











