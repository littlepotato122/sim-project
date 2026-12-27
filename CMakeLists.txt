cmake_minimum_required(VERSION 3.22)
project(sim_platform VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

option(CUAS_ENABLE_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
option(CUAS_BUILD_TESTS "Build GoogleTest suite" ON)
option(CUAS_BUILD_SERVER "Build HTTP/WebSocket simulation server" ON)

if(MSVC)
    add_compile_options(/utf-8 /W4 /permissive-)
    add_compile_definitions(NOMINMAX WIN32_LEAN_AND_MEAN _CRT_SECURE_NO_WARNINGS)
else()
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(CUAS_ENABLE_SANITIZERS)
    if(MSVC)
        add_compile_options(/fsanitize=address)
    else()
        add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -g)
        add_link_options(-fsanitize=address,undefined)
    endif()
endif()

include(FetchContent)
find_package(Threads REQUIRED)

# Eigen3
find_package(Eigen3 3.4 QUIET NO_MODULE)
if(NOT Eigen3_FOUND)
    message(STATUS "Eigen3 not found locally, fetching via FetchContent...")
    FetchContent_Declare(
        eigen
        GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
        GIT_TAG 3.4.0
        GIT_SHALLOW TRUE
    )
    set(EIGEN_BUILD_DOC OFF CACHE BOOL "" FORCE)
    set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
    set(EIGEN_BUILD_PKGCONFIG OFF CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(eigen)
endif()

# nlohmann_json
find_package(nlohmann_json 3.11 QUIET)
if(NOT nlohmann_json_FOUND)
    message(STATUS "nlohmann_json not found locally, fetching via FetchContent...")
    FetchContent_Declare(
        nlohmann_json
        GIT_REPOSITORY https://github.com/nlohmann/json.git
        GIT_TAG v3.11.3
        GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(nlohmann_json)
endif()

# SQLite3
find_package(SQLite3 QUIET)
if(NOT SQLite3_FOUND)
    message(STATUS "SQLite3 not found locally, fetching amalgamation...")
    FetchContent_Declare(
        sqlite3_amalgamation
        URL https://www.sqlite.org/2024/sqlite-amalgamation-3460100.zip
    )
    FetchContent_MakeAvailable(sqlite3_amalgamation)
    add_library(sqlite3_lib STATIC "${sqlite3_amalgamation_SOURCE_DIR}/sqlite3.c")
    target_include_directories(sqlite3_lib PUBLIC "${sqlite3_amalgamation_SOURCE_DIR}")
    if(NOT WIN32)
        target_link_libraries(sqlite3_lib PUBLIC ${CMAKE_DL_LIBS} Threads::Threads)
    endif()
    add_library(SQLite::SQLite3 ALIAS sqlite3_lib)
endif()

# ---------------------------------------------------------------------------
# sim_core: Business-agnostic pure C++20 simulation kernel
# ---------------------------------------------------------------------------
add_library(sim_core STATIC
    engine/sim_core/src/coordinates.cpp
    engine/sim_core/src/spatial_world.cpp
    engine/sim_core/src/entity.cpp
    engine/sim_core/src/sim_engine.cpp
    engine/sim_core/src/telemetry.cpp
    engine/sim_core/src/sim_facade.cpp
)
target_include_directories(sim_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/engine/sim_core/include
)
target_link_libraries(sim_core PUBLIC
    Eigen3::Eigen
    nlohmann_json::nlohmann_json
    Threads::Threads
)

# ---------------------------------------------------------------------------
# cuas_plugin: C-UAS engagement-level models registered into sim_core
# ---------------------------------------------------------------------------
add_library(cuas_plugin STATIC
    engine/plugins/cuas/src/platform_movers.cpp
    engine/plugins/cuas/src/uav_movers.cpp
    engine/plugins/cuas/src/missile_mover.cpp
    engine/plugins/cuas/src/radar_sensor.cpp
    engine/plugins/cuas/src/eoir_sensor.cpp
    engine/plugins/cuas/src/decision_assigner.cpp
    engine/plugins/cuas/src/effectors.cpp
    engine/plugins/cuas/src/uav_vulnerability.cpp
    engine/plugins/cuas/src/cuas_plugin.cpp
)
target_include_directories(cuas_plugin PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/engine/plugins/cuas/include
)
target_link_libraries(cuas_plugin PUBLIC sim_core)

# ---------------------------------------------------------------------------
# sim_integration: External system adapters (Loopback, DIS IEEE 1278.1, Bridge)
# ---------------------------------------------------------------------------
add_library(sim_integration STATIC
    engine/integration/src/adapters.cpp
)
target_include_directories(sim_integration PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/engine/integration/include
)
target_link_libraries(sim_integration PUBLIC sim_core)

# ---------------------------------------------------------------------------
# sim_storage: IRepository abstraction + SQLite 3 WAL implementation
# ---------------------------------------------------------------------------
add_library(sim_storage STATIC
    engine/storage/src/sqlite_repository.cpp
)
target_include_directories(sim_storage PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/engine/storage/include
)
target_link_libraries(sim_storage PUBLIC sim_core SQLite::SQLite3)

# ---------------------------------------------------------------------------
# C++ In-process headless SDK example
# ---------------------------------------------------------------------------
add_executable(headless_example
    sdk/cpp/headless_example.cpp
)
target_link_libraries(headless_example PRIVATE sim_core cuas_plugin)

# ---------------------------------------------------------------------------
# cuas_server: Cross-platform HTTP REST + WebSocket server
# ---------------------------------------------------------------------------
if(CUAS_BUILD_SERVER)
    FetchContent_Declare(
        httplib
        GIT_REPOSITORY https://github.com/yhirose/cpp-httplib.git
        GIT_TAG v0.18.3
        GIT_SHALLOW TRUE
    )
    set(HTTPLIB_TEST OFF CACHE BOOL "" FORCE)
    set(HTTPLIB_INSTALL OFF CACHE BOOL "" FORCE)
    set(HTTPLIB_REQUIRE_OPENSSL OFF CACHE BOOL "" FORCE)
    set(HTTPLIB_USE_OPENSSL_IF_AVAILABLE OFF CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(httplib)

    FetchContent_Declare(
        ixwebsocket
        GIT_REPOSITORY https://github.com/machinezone/IXWebSocket.git
        GIT_TAG v11.4.5
        GIT_SHALLOW TRUE
    )
    set(USE_TLS OFF CACHE BOOL "" FORCE)
    set(USE_ZLIB OFF CACHE BOOL "" FORCE)
    set(IXWEBSOCKET_INSTALL OFF CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(ixwebsocket)

    add_executable(cuas_server
        engine/server/src/asset_manager.cpp
        engine/server/src/sim_session_manager.cpp
        engine/server/src/http_server.cpp
        engine/server/src/main.cpp
    )
    target_include_directories(cuas_server PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/engine/server/include
    )
    target_link_libraries(cuas_server PRIVATE
        sim_core
        cuas_plugin
        sim_integration
        sim_storage
        httplib::httplib
        ixwebsocket
    )
    if(WIN32)
        target_link_libraries(cuas_server PRIVATE ws2_32 crypt32)
    endif()
endif()

# ---------------------------------------------------------------------------
# GoogleTest suite
# ---------------------------------------------------------------------------
if(CUAS_BUILD_TESTS)
    enable_testing()
    find_package(GTest QUIET)
    if(NOT GTest_FOUND)
        message(STATUS "GTest not found locally, fetching via FetchContent...")
        FetchContent_Declare(
            googletest
            GIT_REPOSITORY https://github.com/google/googletest.git
            GIT_TAG v1.14.0
            GIT_SHALLOW TRUE
        )
        set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
        FetchContent_MakeAvailable(googletest)
    endif()

    add_executable(cuas_tests
        engine/tests/test_coordinates_and_spatial.cpp
        engine/tests/test_sensors_and_bda.cpp
        engine/tests/test_weapons_and_invariance.cpp
        engine/tests/test_storage_mc_and_integration.cpp
    )
    target_link_libraries(cuas_tests PRIVATE
        sim_core
        cuas_plugin
        sim_integration
        sim_storage
        GTest::gtest_main
    )
    include(GoogleTest)
    gtest_discover_tests(cuas_tests)
endif()
