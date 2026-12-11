cmake_minimum_required(VERSION 3.16)
project(librinmedia C)

# Standalone build for the allocation-free C surface of librinmedia.
# The C++ session/service layer is intentionally not part of this
# target: it is built by the owning RinOS media targets with their
# configured runtime and FFmpeg dependencies. This target exists so
# the portable C codecs and container helpers can be built and
# tested on any host toolchain.
add_library(rinmedia STATIC
    rinmedia_aac.c
    rinmedia_aac_decode.c
    rinmedia_aac_encode.c
    rinmedia_capabilities.c
    rinmedia_demux.c
    rinmedia_flac.c
    rinmedia_h264_decode.c
    rinmedia_h264_encode.c
    rinmedia_mp4_mux.c
    rinmedia_pcm.c
)
target_include_directories(rinmedia PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_features(rinmedia PUBLIC c_std_11)
if(UNIX)
    target_link_libraries(rinmedia PUBLIC m)
endif()

include(CTest)
if(BUILD_TESTING)
    add_executable(test_h264_encode tests/test_h264_encode.c)
    target_link_libraries(test_h264_encode PRIVATE rinmedia)
    add_test(NAME h264_encode COMMAND test_h264_encode)
    add_executable(test_h264_ratectl tests/test_h264_ratectl.c)
    target_link_libraries(test_h264_ratectl PRIVATE rinmedia)
    add_test(NAME h264_ratectl COMMAND test_h264_ratectl)
    add_executable(test_h264_aq tests/test_h264_aq.c)
    target_link_libraries(test_h264_aq PRIVATE rinmedia)
    add_test(NAME h264_aq COMMAND test_h264_aq
             ${CMAKE_CURRENT_BINARY_DIR})
    add_executable(test_h264_rcmodes tests/test_h264_rcmodes.c)
    target_link_libraries(test_h264_rcmodes PRIVATE rinmedia)
    add_test(NAME h264_rcmodes COMMAND test_h264_rcmodes)
    add_executable(test_h264_cabac tests/test_h264_cabac.c)
    target_link_libraries(test_h264_cabac PRIVATE rinmedia m)
    add_test(NAME h264_cabac COMMAND test_h264_cabac)
    add_executable(test_h264_lookahead tests/test_h264_lookahead.c)
    target_link_libraries(test_h264_lookahead PRIVATE rinmedia m)
    add_test(NAME h264_lookahead COMMAND test_h264_lookahead)
    add_executable(test_h264_partitions tests/test_h264_partitions.c)
    target_link_libraries(test_h264_partitions PRIVATE rinmedia m)
    add_test(NAME h264_partitions COMMAND test_h264_partitions)
    add_executable(test_h264_bframes tests/test_h264_bframes.c)
    target_link_libraries(test_h264_bframes PRIVATE rinmedia m)
    add_test(NAME h264_bframes COMMAND test_h264_bframes)
    add_executable(test_h264_bencode tests/test_h264_bencode.c)
    target_link_libraries(test_h264_bencode PRIVATE rinmedia m)
    add_test(NAME h264_bencode COMMAND test_h264_bencode)
    add_executable(test_h264_decode tests/test_h264_decode.c)
    target_link_libraries(test_h264_decode PRIVATE rinmedia)
    add_test(NAME h264_decode COMMAND test_h264_decode
             ${CMAKE_CURRENT_BINARY_DIR})
    add_executable(test_mp4_mux tests/test_mp4_mux.c)
    target_link_libraries(test_mp4_mux PRIVATE rinmedia)
    add_test(NAME mp4_mux COMMAND test_mp4_mux
             ${CMAKE_CURRENT_BINARY_DIR}/test_mp4_mux.mp4
             ${CMAKE_CURRENT_BINARY_DIR}/test_mp4_mux_av.mp4
             ${CMAKE_CURRENT_BINARY_DIR}/test_mp4_mux_aac.mp4)
    add_executable(test_mp4_frag tests/test_mp4_frag.c)
    target_link_libraries(test_mp4_frag PRIVATE rinmedia)
    add_test(NAME mp4_frag COMMAND test_mp4_frag
             ${CMAKE_CURRENT_BINARY_DIR}/test_mp4_frag.mp4)
    add_executable(test_mp4_long tests/test_mp4_long.c)
    target_link_libraries(test_mp4_long PRIVATE rinmedia)
    add_test(NAME mp4_long COMMAND test_mp4_long
             ${CMAKE_CURRENT_BINARY_DIR}/test_mp4_long_real.mp4
             ${CMAKE_CURRENT_BINARY_DIR}/test_mp4_long_big.mp4)
    add_executable(test_mp4_cts tests/test_mp4_cts.c)
    target_link_libraries(test_mp4_cts PRIVATE rinmedia)
    add_test(NAME mp4_cts COMMAND test_mp4_cts
             ${CMAKE_CURRENT_BINARY_DIR}/test_mp4_cts.mp4
             ${CMAKE_CURRENT_BINARY_DIR}/test_mp4_cts_frag.mp4)
    add_executable(test_aac_decode tests/test_aac_decode.c)
    target_link_libraries(test_aac_decode PRIVATE rinmedia)
    add_test(NAME aac_decode COMMAND test_aac_decode
             ${CMAKE_CURRENT_BINARY_DIR})
    add_executable(test_aac_encode tests/test_aac_encode.c)
    target_link_libraries(test_aac_encode PRIVATE rinmedia)
    add_test(NAME aac_encode COMMAND test_aac_encode
             ${CMAKE_CURRENT_BINARY_DIR})
    add_executable(test_flac_decode tests/test_flac_decode.c)
    target_link_libraries(test_flac_decode PRIVATE rinmedia)
    add_test(NAME flac_decode COMMAND test_flac_decode)
endif()
