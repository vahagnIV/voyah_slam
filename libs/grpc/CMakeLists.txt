# voyah_grpc: the gRPC event observer (server) and its C++ client. Optional:
# added by libs/CMakeLists.txt only with VOYAHSLAM_WITH_GRPC (Conan option
# with_grpc). Namespace voyahslam::remote, proto package voyahslam.remote.v1.
# gRPC, protobuf, libpng and libjpeg-turbo are PRIVATE: no public header of
# this library includes them.
add_library(voyah_grpc
    proto/voyahslam/remote/v1/slam_observer.proto
    src/atlas_mirror.cpp
    src/event_codec.cpp
    src/event_hub.cpp
    src/image_codec.cpp
    src/image_downscale.cpp
    src/image_hub.cpp
    src/image_store.cpp
    src/measurement_codec.cpp
    src/observer_client.cpp
    src/observer_server.cpp
    src/snapshot_builder.cpp
    src/stream_options.cpp
)

voyah_optimize_target(voyah_grpc)

# An EventType (or a wire enum mirrored by a switch) that the codec does not
# handle is a build error, not a silent gap.
target_compile_options(voyah_grpc PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Werror=switch>)

set(VOYAHSLAM_GRPC_GEN_DIR ${CMAKE_CURRENT_BINARY_DIR}/gen)
file(MAKE_DIRECTORY ${VOYAHSLAM_GRPC_GEN_DIR})

# protoc output (messages, then the service stubs) goes to a private gen
# directory; protobuf_generate adds the generated sources to the target.
protobuf_generate(
    TARGET voyah_grpc
    LANGUAGE cpp
    PROTOC_OUT_DIR ${VOYAHSLAM_GRPC_GEN_DIR}
    IMPORT_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/proto
)
protobuf_generate(
    TARGET voyah_grpc
    LANGUAGE grpc
    GENERATE_EXTENSIONS .grpc.pb.h .grpc.pb.cc
    PLUGIN "protoc-gen-grpc=${VOYAHSLAM_GRPC_CPP_PLUGIN}"
    PROTOC_OUT_DIR ${VOYAHSLAM_GRPC_GEN_DIR}
    IMPORT_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/proto
)

target_include_directories(voyah_grpc
    PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
           $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src
    PRIVATE ${VOYAHSLAM_GRPC_GEN_DIR}
)

target_compile_definitions(voyah_grpc
    PRIVATE VOYAHSLAM_VERSION_STRING="${PROJECT_VERSION}"
)

target_link_libraries(voyah_grpc
    PUBLIC voyah_slam
    PRIVATE gRPC::grpc++
    PRIVATE protobuf::libprotobuf
    # Only src/image_codec.cpp includes the libpng and TurboJPEG headers (D-16).
    PRIVATE PNG::PNG
    PRIVATE libjpeg-turbo::libjpeg-turbo
)

if(VOYAHSLAM_BUILD_TESTS)
    add_subdirectory(tests)
endif()
