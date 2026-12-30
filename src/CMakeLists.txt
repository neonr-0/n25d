add_library(n25d STATIC n25d.c n25dfile.c n25dphysics.c)
target_include_directories(n25d PUBLIC
    ${CMAKE_SOURCE_DIR}/headers)
