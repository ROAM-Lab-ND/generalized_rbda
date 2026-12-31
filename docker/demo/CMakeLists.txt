# Extra programs for the replication; they link the library built in /src/build.
cmake_minimum_required(VERSION 3.13)
project(grbda_demo CXX)
set(CMAKE_CXX_STANDARD 17)
# -O1 and an eager compiler garbage collector: the CasADi + Pinocchio files need over 6 GB with -O3.
# NDEBUG as in the authors' Release build: pinocchioBenchmark.cpp:144 breaks an Eigen assertion.
# The benchmark metric (CasADi instructions) does not depend on the C++ optimisation level.
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O1 -DNDEBUG -w --param ggc-min-expand=20 --param ggc-min-heapsize=65536")
set(ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)
include_directories(${ROOT}/include ${ROOT}/build /usr/include/eigen3 /usr/local/include
  /usr/local/include/urdfdom_headers /usr/local/include/urdfdom
  ${ROOT}/UnitTests/googletest-src/googletest/include)
link_directories(/usr/local/lib)
set(LIBS ${ROOT}/build/libgrbda.a casadi urdfdom_model console_bridge)

add_executable(dump_states dump_states.cpp)
target_link_libraries(dump_states ${LIBS})
# Fig. 13: own driver of the library's leg model
add_executable(fig13 fig13.cpp)
target_link_libraries(fig13 ${LIBS})
# authors' current benchmark, sources unchanged
add_executable(pinocchio_benchmark ${ROOT}/Benchmarking/src/pinocchioBenchmark.cpp
  ${ROOT}/Benchmarking/src/pinocchioHelpers.cpp)
target_link_libraries(pinocchio_benchmark gmock_main gmock gtest pinocchio_parsers ${LIBS} pthread)
target_link_directories(pinocchio_benchmark PRIVATE ${ROOT}/build/lib)
