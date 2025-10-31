cmake_minimum_required(VERSION 3.10)

# 设置项目名称
project(rslidar_component_example)

# 设置 C++ 标准
set(CMAKE_CXX_STANDARD 14)

include_directories(${CMAKE_CURRENT_LIST_DIR})

##########################################################
# For PC 
include_directories(${CMAKE_CURRENT_LIST_DIR})
include_directories(${CMAKE_CURRENT_LIST_DIR}/proto)
include_directories(/usr/include)
include_directories(/usr/local/include/cyber)
include_directories(/home/zhoubingying/CyberRT/install/include)
include_directories(/home/zhoubingying/CyberRT/custom_proto/src)
include_directories(/usr/include/gstreamer-1.0)
include_directories(/usr/include/glib-2.0)
include_directories(/usr/include/glib-2.0/glib)
include_directories(/usr/include/glib-2.0/include)
include_directories(/usr/include/glib-2.0/glib/include)
include_directories(/home/zhoubingying/CyberRT)
include_directories(/usr/include/opencv4)
include_directories(/usr/include/opencv4/opencv2)
link_directories(/usr/local/lib)
link_directories(/home/zhoubingying/CyberRT/install/lib)
link_directories(/usr/lib/x86_64-linux-gnu)
set(GLOBAL_PROTO_SRCS_DIR /home/zhoubingying/CyberRT)
###########################################################

##################################################################
# For Arm
# include_directories(/usr/include)
# include_directories(/usr/local/include)
# include_directories(/usr/local/include/ec)
# include_directories(/usr/include/x86_64-linux-gnu)
# link_directories(/usr/lib)
# link_directories(/usr/local/lib)
# link_directories(/usr/lib/x86_64-linux-gnu)
##################################################################


# 获取所有proto文件
file(GLOB PROTO_FILES ${CMAKE_CURRENT_LIST_DIR}/proto/*.proto)

# 生成protobuf源文件
execute_process(
     COMMAND /usr/local/bin/protoc --proto_path=${CMAKE_CURRENT_LIST_DIR}/proto --cpp_out=${CMAKE_CURRENT_LIST_DIR}/proto ${PROTO_FILES}
)

include_directories(${CMAKE_CURRENT_LIST_DIR}/proto)

# proto.*
set(PROTO_SRCS_DIR ${CMAKE_CURRENT_LIST_DIR}/proto)

add_library(rslidar_component SHARED ${CMAKE_CURRENT_LIST_DIR}/rslidar_component.cc ${PROTO_SRCS_DIR}/rslidar.pb.cc ${PROTO_SRCS_DIR}/rs.pb.cc)
target_link_libraries(rslidar_component
    libfastrtps.so
    libfastcdr.so
    libcyber.so 
    libglog.so
    libgflags.so
    libprotobuf.so
    libbvar.so
    pcap
)

add_library(benchmark_point_cloud_reader_component SHARED ${CMAKE_CURRENT_LIST_DIR}/benchmark_point_cloud_reader_component.cc ${PROTO_SRCS_DIR}/rslidar.pb.cc ${PROTO_SRCS_DIR}/rs.pb.cc)
target_link_libraries(benchmark_point_cloud_reader_component
    libfastrtps.so
    libfastcdr.so
    libcyber.so 
    libglog.so
    libgflags.so
    libprotobuf.so
    libbvar.so
    pcap
)

install(TARGETS rslidar_component
    RUNTIME DESTINATION /opt/apollo/neo/lib
    LIBRARY DESTINATION /opt/apollo/neo/lib
    ARCHIVE DESTINATION /opt/apollo/neo/lib/static)


install(TARGETS benchmark_point_cloud_reader_component
    RUNTIME DESTINATION /opt/apollo/neo/lib
    LIBRARY DESTINATION /opt/apollo/neo/lib
    ARCHIVE DESTINATION /opt/apollo/neo/lib/static)

install(DIRECTORY conf/ DESTINATION /apollo/modules/rslidar/conf)
install(DIRECTORY dag/ DESTINATION /apollo/modules/rslidar/dag)
install(DIRECTORY launch/ DESTINATION /apollo/modules/rslidar/launch)
install(DIRECTORY data/ DESTINATION /apollo/modules/rslidar/data)
#install(DIRECTORY record DESTINATION ~/rslidar/data)
