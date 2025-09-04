cmake_minimum_required(VERSION 3.5 FATAL_ERROR)

project(PCL_TEST)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(PCL 1.14 REQUIRED COMPONENTS io registration filters kdtree search)

include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})
#add_definitions( -DPCL_NO_PRECOMPILE )

find_package(Boost REQUIRED COMPONENTS program_options)

#add_subdirectory("PATH/polyscope" "polyscope")
add_subdirectory("D:/MANO/Programos_Libraries_ir_Instalai/C_headers/polyscope" "polyscope")

add_executable (alignment_FPFH alignment_FPFH.cpp)

target_link_libraries (alignment_FPFH ${PCL_LIBRARIES} polyscope Boost::program_options)
