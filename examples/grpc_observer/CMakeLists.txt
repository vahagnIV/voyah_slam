# A console client of the gRPC observer (see DESIGN "Example Applications").
# Built only in a with_grpc build (examples/CMakeLists.txt).
set(VOYAH_APP_NODISCARD_OPTIONS $<$<CXX_COMPILER_ID:GNU,Clang>:-Werror=unused-result>)

add_executable(grpc_observer_monitor
    grpc_observer_monitor.cpp
)
target_compile_options(grpc_observer_monitor PRIVATE ${VOYAH_APP_NODISCARD_OPTIONS})
target_link_libraries(grpc_observer_monitor
    PRIVATE voyah_grpc
)
