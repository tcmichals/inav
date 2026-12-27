# @impl [SPEC-IR-01] [SPEC-IR-02] docs/SPECIFICATION.md
# Included by INAV's own build right after project(). Changes which files are compiled; changes no INAV file.
# Left out, and what takes their place, are listed in patches/README.md.
enable_language(CXX)
function(inav_real_apply)
    get_target_property(files SITL.elf SOURCES)
    set(gone_files scheduler/scheduler.c)
    set(ours ${INAV_REAL_DIR}/src/scheduler_abx.c)
    if(INAV_OWN_SCHEDULER)
        set(gone_files)
        set(ours ${INAV_REAL_DIR}/src/scheduler_own.c)
        target_link_options(SITL.elf PRIVATE -Wl,--wrap=serialProxyProcess)
    endif()
    foreach(gone ${gone_files})
        set(before "${files}")
        list(FILTER files EXCLUDE REGEX "(^|/)${gone}$")
        if("${before}" STREQUAL "${files}")
            message(FATAL_ERROR "INAV no longer has ${gone}")
        endif()
    endforeach()
    list(FILTER files EXCLUDE REGEX "target/SITL/config\\.c$")
    set_target_properties(SITL.elf PROPERTIES SOURCES "${files}")
    target_sources(SITL.elf PRIVATE ${ours} ${INAV_REAL_DIR}/src/inav_glue.c ${INAV_REAL_DIR}/src/gyro_filters_inav.c ${INAV_REAL_DIR}/src/blackbox_to_recording.c ${INAV_REAL_DIR}/src/settings_file_inav.c ${INAV_REAL_DIR}/src/ground_ports.c)
    target_include_directories(SITL.elf PRIVATE ${INAV_REAL_DIR}/src)
    target_link_libraries(SITL.elf PRIVATE ${INAV_REAL_LIBS} stdc++)
    # Link-time optimization ignores --wrap without a word: INAV then runs on its own fake sensors (found 2026-12-26).
    set_target_properties(SITL.elf PROPERTIES INTERPROCEDURAL_OPTIMIZATION OFF)
    foreach(f fakeGyroDetect fakeAccDetect fakeMagDetect gpsFakeHandle writeMotors lockMainPID clock_gettime usleep gyroInit gyroFilter gyroUpdateDynamicLpf send mspFcProcessCommand compassUpdate isHardwareHealthy adcGetChannel calculateThrottleCompensationFactor
            configFileSetPath config_streamer_impl_unlock config_streamer_impl_lock config_streamer_impl_write_word systemReset bind
            blackboxWrite blackboxPrint blackboxDeviceFlush blackboxDeviceFlushForce blackboxDeviceOpen blackboxDeviceClose isBlackboxDeviceWorking blackboxReplenishHeaderBudget)
        target_link_options(SITL.elf PRIVATE -Wl,--wrap=${f})
    endforeach()
endfunction()
cmake_language(DEFER DIRECTORY ${CMAKE_SOURCE_DIR} CALL inav_real_apply)
