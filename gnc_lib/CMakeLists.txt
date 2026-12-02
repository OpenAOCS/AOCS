add_library(gnc_lib STATIC
    main.cpp
    src/conversions/frames/FK5.cpp
    src/navigation/navigation.cpp
    src/navigation/orbit_determination.cpp
)
aocs_enable_clang_tidy(gnc_lib "${CMAKE_CURRENT_SOURCE_DIR}/.clang-tidy")

target_include_directories(gnc_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/shared
    ${PROJECT_SOURCE_DIR}/sim/include
)

target_link_libraries(gnc_lib PUBLIC aocs_eigen)

target_compile_definitions(gnc_lib PRIVATE EIGEN_NO_MALLOC)

set(CMAKE_CXX_FLAGS "-O2 -Wall -Wextra -Wpedantic")
