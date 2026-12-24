# Tests against pymodbus, as server and as client in each frame format. uv downloads pymodbus in the
# version named in test_interop.py on the first run.
find_program(UV uv REQUIRED)

add_executable(peer peer.c)
target_compile_definitions(peer PRIVATE _POSIX_C_SOURCE=200809L)
target_link_libraries(peer PRIVATE pl::modbus pl_modbus_warnings)

foreach(role IN ITEMS server client)
    foreach(format IN ITEMS rtu ascii tcp)
        add_test(NAME test_interop_${role}_${format}
                 COMMAND ${UV} run --quiet --script ${CMAKE_CURRENT_SOURCE_DIR}/test_interop.py
                         $<TARGET_FILE:peer> ${role} ${format})
    endforeach()
endforeach()
