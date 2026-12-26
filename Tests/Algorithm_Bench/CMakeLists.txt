cmake_minimum_required(VERSION 3.22)
project(H7_Algorithm_Bench LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
get_filename_component(BSP_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(ALGORITHM "${BSP_ROOT}/User_File/Middleware/Algorithm")
set(MODULE_SOURCES
    Policy/alg_policy SysID/alg_sysid_excitation
    Basic/alg_basic Matrix/alg_matrix Quaternion/alg_quaternion Complex/alg_complex
    FSM/alg_fsm Queue/alg_queue Pulse/alg_pulse Slope/alg_slope Trajectory/alg_trajectory
    SMC/alg_smc Fuzzy/alg_fuzzy Filter/AlphaBeta/alg_filter_alpha_beta
    Filter/IIR/alg_filter_iir Filter/Frequency/alg_filter_frequency
    Filter/OneEuro/alg_filter_one_euro Filter/Polynomial/alg_filter_polynomial
    Filter/VQF/alg_filter_vqf)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-Wall -Wextra)
endif()
add_library(bench_algorithms STATIC)
target_include_directories(bench_algorithms PUBLIC "${BSP_ROOT}/Tests/Boundary/stubs"
    "${ALGORITHM}/LQR" "${ALGORITHM}/MPC" "${ALGORITHM}/CBF" "${ALGORITHM}/QP")
foreach(stem IN LISTS MODULE_SOURCES)
    get_filename_component(folder "${stem}" DIRECTORY)
    target_sources(bench_algorithms PRIVATE "${ALGORITHM}/${stem}.cpp")
    target_include_directories(bench_algorithms PUBLIC "${ALGORITHM}/${folder}")
endforeach()

enable_testing()
foreach(suite test_modern_control test_mpc_conic test_qp_daqp test_mpc_daqp test_filters_and_shaping test_math_and_containers
              test_policy_and_sysid)
    add_executable(${suite} ${suite}.cpp)
    target_link_libraries(${suite} PRIVATE bench_algorithms)
    add_test(NAME ${suite} COMMAND ${suite} "${CMAKE_CURRENT_BINARY_DIR}/${suite}.json")
endforeach()
add_executable(vqf_cli_runner vqf_cli_runner.cpp)
target_link_libraries(vqf_cli_runner PRIVATE bench_algorithms)

# Test a declared public overload in isolation so a missing symbol cannot suppress other regressions.
file(GENERATE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/quaternion_link_probe.cpp" CONTENT [=[
#include "alg_quaternion.h"
int main()
{
    Class_Matrix_f32<3, 1> zero;
    return Namespace_ALG_Quaternion::From_Euler_Angle(zero).Get_Real() == 1.0f ? 0 : 1;
}
]=])
add_executable(quaternion_link_probe EXCLUDE_FROM_ALL "${CMAKE_CURRENT_BINARY_DIR}/quaternion_link_probe.cpp")
target_link_libraries(quaternion_link_probe PRIVATE bench_algorithms)
