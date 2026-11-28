cmake_minimum_required(VERSION 3.16)

project(SerialMonitor VERSION 0.1 LANGUAGES CXX)

# Windows resources (the app icon) are compiled by windres/rc, which needs
# its own language enabled - project() above only asks for CXX.
if(WIN32)
    enable_language(RC)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# AUTOMOC laesst CMake den Meta-Object-Compiler (moc) automatisch ueber
# Header mit Q_OBJECT laufen. Ohne das funktionieren Signals/Slots nicht.
set(CMAKE_AUTOMOC ON)

# Sucht die Qt6-Komponenten. SerialPort ist das Modul fuer QSerialPort,
# Concurrent fuer den Port-Scan im Hintergrund-Thread.
find_package(Qt6 REQUIRED COMPONENTS Widgets SerialPort Network Concurrent OpenGLWidgets)

add_executable(SerialMonitor
    main.cpp
    mainwindow.cpp
    mainwindow.h
    lampicon.h
    appicon.h
    titlebar.h
    xcpclient.cpp
    xcpclient.h
    xcppanel.cpp
    xcppanel.h
    a2lmodel.cpp
    a2lmodel.h
    plotwidget.cpp
    plotwidget.h
    mf4writer.cpp
    mf4writer.h
    plotpane.cpp
    plotpane.h
    systemfooter.cpp
    systemfooter.h
    attitudeview.cpp
    attitudeview.h
    attitudeglwidget.cpp
    attitudeglwidget.h
    positionmath.cpp
    positionmath.h
    positionview.cpp
    positionview.h
    diagmath.cpp
    diagmath.h
    motorview.cpp
    motorview.h
    motormath.h
    ctrlview.cpp
    ctrlview.h
    ctrlmath.h
    daqmath.h
    $<$<BOOL:${WIN32}>:app.rc>
)

# windres resolves the ICON path against its include dirs, so point it at the
# source dir where aui.ico lives.
target_include_directories(SerialMonitor PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

# Regenerates the committed aui.ico from appicon.h. Deliberately not part of
# ALL: it renders text and therefore needs Qt's GUI stack at build time, which
# a plain build should not depend on. Run it by hand after changing the badge:
#     cmake --build build --target aui-icon
if(WIN32)
    add_executable(mkicon EXCLUDE_FROM_ALL tools/mkicon.cpp appicon.h)
    target_include_directories(mkicon PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(mkicon PRIVATE Qt6::Gui)

    add_custom_target(aui-icon
        COMMAND mkicon ${CMAKE_CURRENT_SOURCE_DIR}/aui.ico
        DEPENDS mkicon
        COMMENT "Rendering aui.ico from appicon.h")
endif()

# Baut die exe als GUI-Anwendung (Windows-Subsystem) statt als Konsolen-
# Programm. Ohne das oeffnet Windows beim Start zusaetzlich ein Terminal.
# Qt liefert dafuer ueber Qt6::EntryPointPrivate das passende WinMain.
set_target_properties(SerialMonitor PROPERTIES WIN32_EXECUTABLE ON)

target_link_libraries(SerialMonitor PRIVATE
    Qt6::Widgets
    Qt6::SerialPort
    Qt6::Network
    Qt6::Concurrent
    Qt6::OpenGLWidgets
)

# dwmapi liefert DwmSetWindowAttribute fuer die eingefaerbte Titelleiste.
if(WIN32)
    target_link_libraries(SerialMonitor PRIVATE dwmapi)
endif()

# Headless, automated evidence for SWE1-GUI-001 (vv: unit): runs the
# handedness self-check without a display, a GL context or a QApplication --
# see tools/attitude_selfcheck_main.cpp. EXCLUDE_FROM_ALL like mkicon above: a
# plain `cmake --build build` builds only the app; build.bat and CI build and
# run this target explicitly as a separate, deliberate step.
enable_testing()
add_executable(attitude_selfcheck EXCLUDE_FROM_ALL
    tools/attitude_selfcheck_main.cpp
    attitudeglwidget.cpp
    attitudeglwidget.h
)
target_include_directories(attitude_selfcheck PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(attitude_selfcheck PRIVATE Qt6::Widgets Qt6::OpenGLWidgets)
add_test(NAME attitude_selfcheck COMMAND attitude_selfcheck)

# Supporting unit-level evidence for SWE1-GUI-006/-007/-008 (vv: PIL -- the bench
# acceptance is the qualifying level for the item; this self-check covers
# only the pure logic underneath it): runs the position panel's window
# scaling, the NED sign flip, the trail age-fade, the live/stale gate and the
# anchoring truth table without a display or a QApplication -- see
# tools/position_selfcheck_main.cpp. Deliberately links only positionmath.cpp,
# not positionview.cpp, so this stays independent of the A2L/XCP/QWidget
# machinery, same isolation attitude_selfcheck gives the handedness math.
add_executable(position_selfcheck EXCLUDE_FROM_ALL
    tools/position_selfcheck_main.cpp
    positionmath.cpp
    positionmath.h
)
target_include_directories(position_selfcheck PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(position_selfcheck PRIVATE Qt6::Core)
add_test(NAME position_selfcheck COMMAND position_selfcheck)

# Supporting unit-level evidence for the Diagnostics tab's multi-word
# grouping (dispatched alongside SWE1-GUI-007's GNSS-trust amendment, fw
# navDiag word at the Xcp_Fusion tail): runs buildDiagWordGroups() -- the
# word-label derivation, the no-A2L fallback, and a real two-word A2L fixture
# parsed through A2lModel::parseMeasurements -- without a display or a
# QApplication -- see tools/diag_selfcheck_main.cpp. Links a2lmodel.cpp too
# (the real parsing path is part of what this proves), not xcppanel.cpp, so
# this stays independent of the QTableWidget/XCP machinery.
add_executable(diag_selfcheck EXCLUDE_FROM_ALL
    tools/diag_selfcheck_main.cpp
    diagmath.cpp
    diagmath.h
    a2lmodel.cpp
    a2lmodel.h
)
target_include_directories(diag_selfcheck PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(diag_selfcheck PRIVATE Qt6::Core)
add_test(NAME diag_selfcheck COMMAND diag_selfcheck)

# Pure logic of the Motors tab (slider <-> DShot mapping: never 1..47 on the
# wire, STOP position, bar scaling) -- header-only motormath.h, no display, no
# QApplication. Same isolation as position_selfcheck.
add_executable(motor_selfcheck EXCLUDE_FROM_ALL
    tools/motor_selfcheck_main.cpp
    motormath.h
)
target_include_directories(motor_selfcheck PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(motor_selfcheck PRIVATE Qt6::Core)
add_test(NAME motor_selfcheck COMMAND motor_selfcheck)

# Widget-level safety self-check of the Motors tab: MotorView on the offscreen
# platform with a synthetic A2L and synthetic read-backs (no XCP, no board).
# Links motorview.cpp + a2lmodel.cpp, not xcppanel.cpp.
add_executable(motor_view_selfcheck EXCLUDE_FROM_ALL
    tools/motor_view_selfcheck_main.cpp
    motorview.cpp
    motorview.h
    motormath.h
    a2lmodel.cpp
    a2lmodel.h
)
target_include_directories(motor_view_selfcheck PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(motor_view_selfcheck PRIVATE Qt6::Widgets Qt6::Network)
add_test(NAME motor_view_selfcheck COMMAND motor_view_selfcheck)

# XCP transport queue (Coalesce / Priority / purgeWrites, DISARM purge) and the
# Motors read-back parser, tested without a socket: the friend
# XcpClientTestAccess drives XcpClient's private queue.
add_executable(xcp_queue_selfcheck EXCLUDE_FROM_ALL
    tools/xcp_queue_selfcheck_main.cpp
    xcpclient.cpp
    xcpclient.h
    motorproto.h
    a2lmodel.h
)
target_include_directories(xcp_queue_selfcheck PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(xcp_queue_selfcheck PRIVATE Qt6::Core Qt6::Network)
add_test(NAME xcp_queue_selfcheck COMMAND xcp_queue_selfcheck)

# Pure logic of the flight-controller panel (CAL_ctrl* read-back windows and
# parser, calibration read chunks for the 148 B Xcp_Cal block, CtrlStatus decode,
# write gates, yaw unwrap) -- header-only ctrlmath.h, no display, no QApplication.
add_executable(ctrl_selfcheck EXCLUDE_FROM_ALL
    tools/ctrl_selfcheck_main.cpp
    ctrlmath.h
)
target_include_directories(ctrl_selfcheck PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(ctrl_selfcheck PRIVATE Qt6::Core)
add_test(NAME ctrl_selfcheck COMMAND ctrl_selfcheck)

# Widget-level self-check of the controller panel (Attitude tab): CtrlView on the
# offscreen platform with a synthetic A2L and synthetic read-backs (no XCP, no
# board). Links ctrlview.cpp + plotwidget.cpp + a2lmodel.cpp, not xcppanel.cpp.
add_executable(ctrl_view_selfcheck EXCLUDE_FROM_ALL
    tools/ctrl_view_selfcheck_main.cpp
    ctrlview.cpp
    ctrlview.h
    ctrlmath.h
    motormath.h
    plotwidget.cpp
    plotwidget.h
    a2lmodel.cpp
    a2lmodel.h
)
target_include_directories(ctrl_view_selfcheck PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_definitions(ctrl_view_selfcheck PRIVATE AURIXGUI_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(ctrl_view_selfcheck PRIVATE Qt6::Widgets Qt6::Network)
add_test(NAME ctrl_view_selfcheck COMMAND ctrl_view_selfcheck)

# Pure logic of the DAQ stream handling (display throttle, NavTickMs time base,
# lost/duplicated sample detector) -- header-only daqmath.h, no display, no
# QApplication. Same isolation as ctrl_selfcheck.
add_executable(daq_selfcheck EXCLUDE_FROM_ALL
    tools/daq_selfcheck_main.cpp
    daqmath.h
)
target_include_directories(daq_selfcheck PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(daq_selfcheck PRIVATE Qt6::Core)
add_test(NAME daq_selfcheck COMMAND daq_selfcheck)
