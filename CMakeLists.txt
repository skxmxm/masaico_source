cmake_minimum_required(VERSION 3.22)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(mosaico_source)

# espressif/bmi270_sensor 0.4.1 only ships prebuilt libraries up to IDF 6.2.
# Fall back to the 6.2 archive when building on newer IDF versions (e.g. 6.3).
if(TARGET bmi270_lib)
    get_target_property(_bmi270_loc bmi270_lib IMPORTED_LOCATION)
    if(_bmi270_loc AND NOT EXISTS "${_bmi270_loc}")
        idf_component_get_property(_bmi270_dir espressif__bmi270_sensor COMPONENT_DIR)
        set(_bmi270_fallback "${_bmi270_dir}/6.2/${IDF_TARGET}/libbmi270_sensor.a")
        if(EXISTS "${_bmi270_fallback}")
            message(STATUS "bmi270_sensor: ${_bmi270_loc} not found, falling back to ${_bmi270_fallback}")
            set_target_properties(bmi270_lib PROPERTIES IMPORTED_LOCATION "${_bmi270_fallback}")
        endif()
    endif()
endif()
