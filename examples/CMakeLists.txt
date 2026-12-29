cmake_minimum_required(VERSION 3.16)
project(CoreScalarDEM_Examples VERSION 1.0.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

# Point to the public headers and your decrypted AES-256 evaluation/commercial binary
set(CS_DEM_INCLUDE_DIR "${CMAKE_CURRENT_LIST_DIR}/../include" CACHE PATH "Path to CoreScalar DEM public headers")
set(CS_DEM_LIB_PATH "" CACHE FILEPATH "Path to prebuilt libcs_dem_cpu.so / libcs_dem_pro.a / cs_dem.lib")

if(NOT CS_DEM_LIB_PATH)
    message(FATAL_ERROR
        "Please pass -DCS_DEM_LIB_PATH=/path/to/libcs_dem_cpu.so (or .a/.lib).\n"
        "To request an AES-256 encrypted evaluation binary, contact k.jung@corescalar.com."
    )
endif()

add_library(corescalar_dem_sdk UNKNOWN IMPORTED)
set_target_properties(corescalar_dem_sdk PROPERTIES
    IMPORTED_LOCATION "${CS_DEM_LIB_PATH}"
    INTERFACE_INCLUDE_DIRECTORIES "${CS_DEM_INCLUDE_DIR}"
)

foreach(ex_name ex01_hopper_discharge ex02_rotating_drum ex03_gripper_cosim)
    add_executable(${ex_name} "${CMAKE_CURRENT_LIST_DIR}/${ex_name}.c")
    target_link_libraries(${ex_name} PRIVATE corescalar_dem_sdk)
    if(UNIX AND NOT APPLE)
        target_link_libraries(${ex_name} PRIVATE m)
    endif()
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${ex_name} PRIVATE -O3 -fno-fast-math -Wall -Wextra -Werror -pedantic)
    endif()
endforeach()
