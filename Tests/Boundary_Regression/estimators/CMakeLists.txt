add_library(boundary_estimation STATIC
    ${ALGORITHM}/Basic/alg_basic.cpp
    ${ALGORITHM}/Matrix/alg_matrix.cpp
    ${ALGORITHM}/Quaternion/alg_quaternion.cpp
    ${ALGORITHM}/PID/alg_pid.cpp
    ${ALGORITHM}/Filter/Kalman/alg_filter_kalman.cpp
    ${ALGORITHM}/Filter/EKF/alg_filter_ekf.cpp
    ${ALGORITHM}/Filter/VQF/alg_filter_vqf.cpp
    ${ALGORITHM}/Filter/IIR/alg_filter_iir.cpp
    ${ALGORITHM}/Filter/Polynomial/alg_filter_polynomial.cpp)
target_include_directories(boundary_estimation PUBLIC
    ${BSP_ROOT}/Tests/Boundary/stubs
    ${ALGORITHM}/Basic ${ALGORITHM}/Matrix ${ALGORITHM}/Quaternion
    ${ALGORITHM}/PID ${ALGORITHM}/Filter/Kalman ${ALGORITHM}/Filter/EKF
    ${ALGORITHM}/Filter/VQF ${ALGORITHM}/Filter/IIR ${ALGORITHM}/Filter/Polynomial)

foreach(module pid_boundary kalman_ekf_boundary vqf_numerical)
    add_executable(${module} ${module}.cpp)
    target_link_libraries(${module} PRIVATE boundary_estimation)
    add_test(NAME ${module} COMMAND ${module})
endforeach()

add_test(NAME pid_invalid_period_strict COMMAND pid_boundary 301)
add_test(NAME iir_invalid_frequency_strict COMMAND pid_boundary 305)
add_test(NAME ekf_missing_state_model_strict COMMAND kalman_ekf_boundary 302)
add_test(NAME ekf_invalid_period_strict COMMAND kalman_ekf_boundary 307)
add_test(NAME vqf_cancelled_gravity_strict COMMAND vqf_numerical 303)
add_test(NAME quaternion_zero_division_strict COMMAND vqf_numerical 304)
add_test(NAME vqf_invalid_period_strict COMMAND vqf_numerical 306)
add_test(NAME quaternion_x_basis_strict COMMAND vqf_numerical 308)
