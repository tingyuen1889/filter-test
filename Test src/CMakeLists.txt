cmake_minimum_required(VERSION 3.16)

project(KF LANGUAGES CXX)

# Use C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Paths
set(SRC_DIR      ${CMAKE_SOURCE_DIR}/src)
set(INCLUDE_DIR  ${CMAKE_SOURCE_DIR}/include)
# Local Eigen include (header-only)
# Adjust if your Eigen headers are in a different folder
set(EIGEN_INCLUDE_DIR "D:/eigen-5.0.1/Eigen")

# Output to Test src/output
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/output)

# Executable
add_executable(KF
    ${SRC_DIR}/KF.cpp
)

# Include directories
# - Project headers
# - Local Eigen headers
# Note: Eigen is header-only, no linking required.
target_include_directories(KF PRIVATE
    ${INCLUDE_DIR}
    ${EIGEN_INCLUDE_DIR}
)

# Optional: stricter warnings (enable if needed)
if (MSVC)
    target_compile_options(KF PRIVATE /W4)
else()
    target_compile_options(KF PRIVATE -Wall -Wextra -Wpedantic)
endif()
