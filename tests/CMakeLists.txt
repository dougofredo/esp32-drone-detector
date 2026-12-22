cmake_minimum_required(VERSION 3.16)
project(odid_parser_tests C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

add_executable(test_odid_parser
    test_odid_parser.c
    ../components/odid_parser/src/odid_parser.c
    ../components/odid_parser/src/drone_tracker.c
)

target_include_directories(test_odid_parser PRIVATE
    ../components/odid_parser/include
)

target_compile_options(test_odid_parser PRIVATE
    -Wall -Wextra -Werror -Wpedantic
)

target_link_libraries(test_odid_parser PRIVATE m)

add_executable(test_ocusync_dsp
    test_ocusync_dsp.c
    ../components/ocusync_dsp/src/ocusync_dsp.c
)

target_include_directories(test_ocusync_dsp PRIVATE
    ../components/ocusync_dsp/include
)

target_compile_options(test_ocusync_dsp PRIVATE
    -Wall -Wextra -Werror -Wpedantic
)

target_link_libraries(test_ocusync_dsp PRIVATE m)
