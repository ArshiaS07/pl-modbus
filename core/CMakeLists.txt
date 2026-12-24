# Server and client for all frame formats. A format that is not used is not linked.
add_library(pl_modbus STATIC
    pl_modbus_ascii.c
    pl_modbus_channel.c
    pl_modbus_client.c
    pl_modbus_rtu.c
    pl_modbus_server.c
    pl_modbus_tcp.c)
add_library(pl::modbus ALIAS pl_modbus)
target_include_directories(pl_modbus PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_features(pl_modbus PUBLIC c_std_11)
target_link_libraries(pl_modbus PRIVATE pl::byteorder pl::crc pl_modbus_warnings)

if(PROJECT_IS_TOP_LEVEL)
    pl_modbus_check_headers(pl::modbus pl_modbus.h pl_modbus_server.h pl_modbus_client.h)
endif()

if(PL_MODBUS_BUILD_TESTS)
    pl_modbus_add_test(test_pl_modbus_server LIBRARIES pl::modbus)
    pl_modbus_add_test(test_pl_modbus_client LIBRARIES pl::modbus)
    pl_modbus_add_test(test_pl_modbus_rtu LIBRARIES pl::modbus pl::crc)
    pl_modbus_add_test(test_pl_modbus_loopback LIBRARIES pl::modbus)
    pl_modbus_add_test(test_pl_modbus_exchanges LIBRARIES pl::modbus pl::byteorder)
    pl_modbus_embed(test_pl_modbus_exchanges ${PROJECT_SOURCE_DIR}/vectors/exchanges.txt)
    pl_modbus_add_test(test_pl_modbus_streams LIBRARIES pl::modbus)
    pl_modbus_embed(test_pl_modbus_streams ${PROJECT_SOURCE_DIR}/vectors/streams.txt)
    pl_modbus_add_assert_test(test_pl_modbus_asserts LIBRARIES pl::modbus
        CASES buffer_too_small server_unit_0 server_unit_248 commit_too_long consume_too_long
              read_count_0 read_count_126 read_broadcast write_count_124 read_write_count_122
              diagnostics_broadcast custom_function_128 custom_data_253 objects_missing
              objects_order objects_too_long)
endif()
