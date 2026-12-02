add_library(audit_estimation STATIC
    ${ALGORITHM}/Basic/alg_basic.cpp
    ${ALGORITHM}/Matrix/alg_matrix.cpp
    ${ALGORITHM}/Quaternion/alg_quaternion.cpp
    ${ALGORITHM}/PID/alg_pid.cpp
    ${ALGORITHM}/Filter/Kalman/alg_filter_kalman.cpp
    ${ALGORITHM}/Filter/EKF/alg_filter_ekf.cpp
    ${ALGORITHM}/Filter/VQF/alg_filter_vqf.cpp
    ${ALGORITHM}/Filter/IIR/alg_filter_iir.cpp
    ${ALGORITHM}/Filter/Polynomial/alg_filter_polynomial.cpp)
target_include_directories(audit_estimation PUBLIC
    ${BSP_ROOT}/Tests/Boundary/stubs
    ${ALGORITHM}/Basic ${ALGORITHM}/Matrix ${ALGORITHM}/Quaternion
    ${ALGORITHM}/PID ${ALGORITHM}/Filter/Kalman ${ALGORITHM}/Filter/EKF
    ${ALGORITHM}/Filter/VQF ${ALGORITHM}/Filter/IIR ${ALGORITHM}/Filter/Polynomial)

foreach(module pid_boundary kalman_ekf_boundary vqf_numerical)
    add_executable(${module} ${module}.cpp)
    target_link_libraries(${module} PRIVATE audit_estimation)
    add_test(NAME ${module} COMMAND ${module})
endforeach()
