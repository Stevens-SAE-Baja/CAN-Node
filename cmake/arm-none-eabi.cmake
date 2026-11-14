set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

set(ARM_TOOLCHAIN_PATH "" CACHE PATH "Directory containing arm-none-eabi-gcc (empty = use PATH)")
if(ARM_TOOLCHAIN_PATH)
    set(_P "${ARM_TOOLCHAIN_PATH}/")
endif()

set(CMAKE_C_COMPILER   ${_P}arm-none-eabi-gcc)
set(CMAKE_ASM_COMPILER ${_P}arm-none-eabi-gcc)
set(CMAKE_OBJCOPY      ${_P}arm-none-eabi-objcopy CACHE FILEPATH "")
set(CMAKE_SIZE         ${_P}arm-none-eabi-size CACHE FILEPATH "")

set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
