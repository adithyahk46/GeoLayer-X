function(glx_configure_qt_deployment)
    if(NOT WIN32 OR NOT GLX_DEPLOY_QT)
        return()
    endif()

    set(_qt_bin_dirs "")

    if(TARGET Qt${QT_VERSION_MAJOR}::qmake)
        get_target_property(_qmake Qt${QT_VERSION_MAJOR}::qmake LOCATION)
        if(_qmake)
            get_filename_component(_qt_bin_dir "${_qmake}" DIRECTORY)
            list(APPEND _qt_bin_dirs "${_qt_bin_dir}")
        endif()
    endif()

    if(TARGET Qt${QT_VERSION_MAJOR}::Core)
        get_target_property(_qt_core Qt${QT_VERSION_MAJOR}::Core LOCATION)
        if(_qt_core)
            get_filename_component(_qt_core_dir "${_qt_core}" DIRECTORY)
            get_filename_component(_qt_prefix "${_qt_core_dir}" DIRECTORY)
            list(APPEND _qt_bin_dirs "${_qt_prefix}/bin")
        endif()
    endif()

    foreach(_prefix IN LISTS CMAKE_PREFIX_PATH)
        list(APPEND _qt_bin_dirs "${_prefix}/bin")
        list(APPEND _qt_bin_dirs
            "${_prefix}/tools/Qt6/bin"
            "${_prefix}/tools/qt6/bin"
            "${_prefix}/tools/Qt6"
        )
    endforeach()

    find_program(WINDEPLOYQT_EXECUTABLE
        NAMES windeployqt windeployqt.exe windeployqt6 windeployqt6.exe
        HINTS ${_qt_bin_dirs}
        DOC "Path to Qt windeployqt"
    )

    if(NOT WINDEPLOYQT_EXECUTABLE)
        message(WARNING "GLX_DEPLOY_QT is enabled, but windeployqt could not be found")
        return()
    endif()

    set(_deploy_targets)
    foreach(_target GeoLayer-X glx_app glx_core)
        if(TARGET ${_target})
            list(APPEND _deploy_targets "$<TARGET_FILE:${_target}>")
        endif()
    endforeach()

    if(NOT _deploy_targets)
        message(WARNING "No GeoLayer-X deployment targets are available")
        return()
    endif()

    set(_qt_deploy_dir "${CMAKE_OUTPUT_DIR}/apps/qt")
    set(_windeployqt_args
        --verbose 1
        --dir "${_qt_deploy_dir}"
        --no-translations
        --no-compiler-runtime
        --no-system-d3d-compiler
        --qmldir "${CMAKE_SOURCE_DIR}/src/app"
    )
    set(_qt_skipped_plugin_types qmltooling,generic,platforminputcontexts)
    set(_post_deploy_commands)

    if(QT_VERSION_MAJOR EQUAL 6)
        string(APPEND _qt_skipped_plugin_types ",vectorimageformats")
        list(APPEND _windeployqt_args
            --exclude-plugins qicns,qico,qtga,qtiff,qwbmp,qsqlibase,qsqlmimer,qsqloci,qsqlodbc,qsqlpsql,qopensslbackend
            --no-quickcontrols2fluentwinui3styleimpl
            --no-quickcontrols2imagine
            --no-quickcontrols2imaginestyleimpl
            --no-quickcontrols2universal
            --no-quickcontrols2universalstyleimpl
            --no-quickcontrols2windowsstyleimpl
            --no-lottie
            --no-lottievectorimagegeneratorInternal
            --no-quickvectorimage
            --no-quickvectorimagegeneratorInternal
        )

        foreach(_style FluentWinUI3 Imagine Universal Windows)
            list(APPEND _post_deploy_commands
                COMMAND "${CMAKE_COMMAND}" -E remove_directory
                        "${_qt_deploy_dir}/qml/QtQuick/Controls/${_style}"
            )
        endforeach()
    endif()

    list(APPEND _windeployqt_args
        --skip-plugin-types "${_qt_skipped_plugin_types}"
    )

    add_custom_command(
        TARGET GeoLayer-X
        POST_BUILD
        COMMAND "${CMAKE_COMMAND}" -E remove_directory "${_qt_deploy_dir}"
        COMMAND "${WINDEPLOYQT_EXECUTABLE}"
                ${_windeployqt_args}
                ${_deploy_targets}
        ${_post_deploy_commands}
        COMMENT "Deploying Qt runtime dependencies"
    )

    message(STATUS "Qt deployment: ${WINDEPLOYQT_EXECUTABLE}")
endfunction()
