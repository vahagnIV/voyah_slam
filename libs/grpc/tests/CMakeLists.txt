# Unit tests of voyah_grpc. The tests may use the generated protobuf types and
# the private sources (event_hub.h, event_codec.h).
voyah_add_test_binary(voyah_grpc_tests
    LABEL unit
    SOURCES
        atomic_shared_ptr_test.cpp
        codec_test.cpp
        codec_validation_test.cpp
        image_codec_test.cpp
        image_codec_validation_test.cpp
        image_downscale_test.cpp
        image_lookup_test.cpp
        image_stream_test.cpp
        observer_server_test.cpp
        session_fan_out_test.cpp
        session_overflow_test.cpp
        snapshot_test.cpp
        stream_options_test.cpp
    LIBS
        voyah_grpc
        voyah_test_support
)

target_include_directories(voyah_grpc_tests
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}
    PRIVATE ${VOYAHSLAM_GRPC_GEN_DIR}
)
target_link_libraries(voyah_grpc_tests
    PRIVATE gRPC::grpc++
    PRIVATE protobuf::libprotobuf
)
# The Hello of a stream carries the project version.
target_compile_definitions(voyah_grpc_tests
    PRIVATE VOYAHSLAM_VERSION_STRING="${PROJECT_VERSION}"
)

# Integration tests: a real SLAM run on the synthetic stereo sequence, watched by
# remote clients over loopback TCP (GrpcObserverTest.*). Run by check_all, not by
# check; no dataset.
voyah_add_test_binary(voyah_grpc_integration_tests
    LABEL integration
    SOURCES
        integration/grpc_observer_test.cpp
    LIBS
        voyah_grpc
        voyah_test_support
)

target_include_directories(voyah_grpc_integration_tests
    # test_access.h (TrackerTestAccess::Atlas / ::ProcessPending).
    PRIVATE ${PROJECT_SOURCE_DIR}/libs/slam/tests
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}
    PRIVATE ${VOYAHSLAM_GRPC_GEN_DIR}
)
target_link_libraries(voyah_grpc_integration_tests
    PRIVATE gRPC::grpc++
    PRIVATE protobuf::libprotobuf
)
