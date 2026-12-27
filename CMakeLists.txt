cmake_minimum_required(VERSION 3.20)
project(robotics_engineering_portfolio VERSION 1.0.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(PORTFOLIO_EMBEDDED_DRIVERS_ONLY
       "Build only the portable C driver library for a bare-metal cross toolchain"
       OFF)

add_library(embedded_drivers STATIC src/embedded.c)
target_include_directories(embedded_drivers PUBLIC include)

if(PORTFOLIO_EMBEDDED_DRIVERS_ONLY)
  return()
endif()

find_package(Threads REQUIRED)

add_library(robotics_core STATIC
  src/robotics.cpp
  src/electronics.cpp
  src/firmware.cpp
  src/protocols.cpp
)
target_include_directories(robotics_core PUBLIC include)

add_library(linux_gpio STATIC src/linux_gpio.cpp)
target_include_directories(linux_gpio PUBLIC include)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(embedded_drivers PRIVATE -Wall -Wextra -Wpedantic)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(robotics_core PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_options(linux_gpio PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(portfolio_demo apps/portfolio_demo.cpp)
target_link_libraries(portfolio_demo PRIVATE robotics_core embedded_drivers linux_gpio)

add_executable(portfolio_tests tests/test_main.cpp)
target_link_libraries(portfolio_tests PRIVATE robotics_core embedded_drivers linux_gpio Threads::Threads)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(portfolio_tests PRIVATE -Wall -Wextra -Wpedantic)
endif()

enable_testing()
add_test(NAME portfolio_tests COMMAND portfolio_tests)
