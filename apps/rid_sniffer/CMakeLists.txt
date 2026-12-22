cmake_minimum_required(VERSION 3.16)

# Include shared components (e.g. odid_parser) from repo root
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../components")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(rid_sniffer)
