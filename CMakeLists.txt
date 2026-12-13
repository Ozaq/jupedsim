################################################################################
# Project setup
################################################################################
# The library is built by maturin and Cargo (pyproject.toml, Cargo.toml). This file only drives
# the website and V+V targets, the tests of the script and website tooling, and the format and
# clang-tidy targets of the C++ glue in libcgal/. None of them builds the library.
cmake_minimum_required(VERSION 3.22 FATAL_ERROR)
# The nightly workflow reads the version from this line.
project(JuPedSim VERSION 2.0.0 LANGUAGES NONE)

# The version of the package is the one in python_bindings_jupedsim/Cargo.toml.
file(STRINGS ${PROJECT_SOURCE_DIR}/python_bindings_jupedsim/Cargo.toml cargo-version
     REGEX "^version = \"[0-9.]+\"$" LIMIT_COUNT 1)
if(NOT cargo-version STREQUAL "version = \"${PROJECT_VERSION}\"")
    message(FATAL_ERROR "The version in project() (${PROJECT_VERSION}) differs from the one in "
                        "python_bindings_jupedsim/Cargo.toml (${cargo-version})")
endif()

################################################################################
# Optional features
################################################################################
set(BUILD_WEBSITE OFF CACHE BOOL "Build the website (jupedsim.org/) with Sphinx")
if(DEFINED BUILD_SITE)
    message(WARNING "BUILD_SITE was renamed to BUILD_WEBSITE; the website targets are off until you configure with -DBUILD_WEBSITE=ON (and -UBUILD_SITE)")
endif()
message(STATUS "BUILD_WEBSITE=${BUILD_WEBSITE}")

set(BUILD_TESTS OFF CACHE BOOL "Create the targets scripttests and websitetoolingtests")
message(STATUS "BUILD_TESTS=${BUILD_TESTS}")

set(WITH_FORMAT OFF CACHE BOOL "Create format tools")
message(STATUS "WITH_FORMAT=${WITH_FORMAT}")
if(WITH_FORMAT AND WIN32)
    message(FATAL_ERROR "Format target not supported on Windows")
endif()

if(BUILD_WEBSITE OR BUILD_TESTS)
    # The interpreter of the active virtual environment, if there is one.
    set(Python_FIND_VIRTUALENV "FIRST")
    find_package(Python COMPONENTS Interpreter REQUIRED)
endif()

################################################################################
# Testing
################################################################################
# The tests of the library are run directly: `cargo test --release --workspace`, and, after
# `maturin develop --release`, `pytest python_modules/jupedsim/tests
# python_modules/jupedsim_examples/tests`.
if(BUILD_TESTS)
    # jps_website_tooling (jupedsim.org/tools) does not import jupedsim. pytest reads
    # jupedsim.org/tools/pyproject.toml (pythonpath = ["."]), so the package needs no install.
    add_custom_target(websitetoolingtests
        COMMENT "Running jps_website_tooling tests"
        COMMAND ${Python_EXECUTABLE} -m pytest ${PROJECT_SOURCE_DIR}/jupedsim.org/tools/tests
                -q --basetemp=${PROJECT_BINARY_DIR}/websitetoolingtests-out
                --junit-xml=result-websitetoolingtests.xml
        USES_TERMINAL
    )
    add_custom_target(scripttests
        COMMENT "Running script self-tests"
        COMMAND ${Python_EXECUTABLE} ${PROJECT_SOURCE_DIR}/scripts/dxf2wkt.py --selftest
        USES_TERMINAL
    )
endif()

################################################################################
# Website
################################################################################
# The docs import jupedsim and the V+V runner runs it: the Python of the build needs it
# installed, for example with `maturin develop --release` in this directory. These targets do
# not build it.
if(BUILD_WEBSITE AND UNIX)
    configure_file(
        ${PROJECT_SOURCE_DIR}/cmake_templates/build-website.unix.in
        ${PROJECT_BINARY_DIR}/build-website
        @ONLY
    )
    add_custom_target(website
        COMMENT "Building website (www + docs, notebooks executed)"
        COMMAND ${PROJECT_BINARY_DIR}/build-website
        USES_TERMINAL
    )
    add_custom_target(website-fast
        COMMENT "Building website (www + docs, notebooks not executed)"
        COMMAND ${PROJECT_BINARY_DIR}/build-website --no-notebooks
        USES_TERMINAL
    )
    # The V+V report (jupedsim.org/vv) is not part of `website`: website-vv runs every V+V
    # notebook first (hours), website-vv-fast renders the report without results (every row
    # "Not run"). Both write <build>/website/vv/<version>/. Error rows are rendered like any
    # other outcome. The comparison with the expected outcomes is not part of the report; run
    # it on the results with
    #   python -m jupedsim.validation_verification --compare <build>/vv-run/website
    set(vv-results ${PROJECT_BINARY_DIR}/vv-run/website)
    add_custom_target(website-vv
        COMMENT "Building the V+V report (all V+V notebooks executed)"
        COMMAND ${Python_EXECUTABLE} -m jupedsim.validation_verification
                --out ${vv-results} --jobs 8
                --version v${PROJECT_VERSION}
        COMMAND ${PROJECT_BINARY_DIR}/build-website --target vv
                --vv-results ${vv-results}
        USES_TERMINAL
    )
    add_custom_target(website-vv-fast
        COMMENT "Building the V+V report (no V+V results, notebooks not executed)"
        COMMAND ${PROJECT_BINARY_DIR}/build-website --target vv
        USES_TERMINAL
    )
endif()

################################################################################
# Code formatting
################################################################################
if(UNIX AND WITH_FORMAT)
    set(clang-format-version 23)
    if(DEFINED ENV{CLANG_FORMAT})
        set(CLANG_FORMAT "$ENV{CLANG_FORMAT}")
        if(NOT EXISTS "${CLANG_FORMAT}")
            message(FATAL_ERROR "CLANG_FORMAT environment variable points to non-existent path: ${CLANG_FORMAT}")
        endif()
        message(STATUS "Using clang-format from CLANG_FORMAT env: ${CLANG_FORMAT}")
    else()
        find_program(CLANG_FORMAT
            NAMES
                clang-format-${clang-format-version}
                clang-format
            REQUIRED
        )
    endif()
    if(CLANG_FORMAT)
        execute_process(
            COMMAND ${CLANG_FORMAT} --version
            OUTPUT_VARIABLE version_string
            ERROR_QUIET
            OUTPUT_STRIP_TRAILING_WHITESPACE
        )
        if(version_string MATCHES "^.*clang-format version .*")
            string(REGEX REPLACE
                "^.*clang-format version ([.0-9]+).*"
                "\\1"
                version
                "${version_string}"
            )
            if(version MATCHES "^${clang-format-version}.*")
                message(STATUS "Found clang-format ${version}, add format-check and reformat targets")
                set(folders libcgal scripts/rust_port)
                add_custom_target(check-format
                    COMMENT "Checking format with clang-format"
                    COMMAND find ${folders}
                        -name '*.cpp'
                        -o -name '*.c'
                        -o -name '*.h'
                        -o -name '*.hpp' | xargs ${CLANG_FORMAT}
                        -n -Werror --style=file
                    WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
                )
                add_custom_target(reformat
                    COMMENT "Reformatting code with clang-format"
                    COMMAND find ${folders}
                        -name '*.cpp'
                        -o -name '*.c'
                        -o -name '*.h'
                        -o -name '*.hpp' | xargs ${CLANG_FORMAT}
                        -i --style=file
                    WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
                )
            else ()
                message(FATAL_ERROR "Could not create formatting target, clang-format version ${version} found, but ${clang-format-version} required")
            endif()
        else ()
            message(FATAL_ERROR "Could not create formatting target, clang-format ${version_string} does not yield a version number")
        endif()
    endif()
endif()

################################################################################
# clang-tidy (naming convention and the checks listed in .clang-tidy)
################################################################################
# Cargo compiles the glue, so there is no compile database. These targets get one by declaring
# the glue sources to CMake, with the headers that cxx generates from the Rust bridges.
set(WITH_TIDY OFF CACHE BOOL "Create clang-tidy targets (check-tidy, tidy-fix, check-includes, includes-fix) for libcgal/")
message(STATUS "WITH_TIDY=${WITH_TIDY}")
if(WITH_TIDY AND WIN32)
    message(FATAL_ERROR "clang-tidy targets not supported on Windows")
endif()
if(UNIX AND WITH_TIDY)
    enable_language(CXX)
    set(CMAKE_CXX_STANDARD 20)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
    set(CMAKE_CXX_EXTENSIONS OFF)
    set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

    # Building the crate writes the bridge headers into its OUT_DIR, whose name Cargo derives
    # from a hash. The build also checks the Rust side of the bridges.
    find_program(CARGO cargo REQUIRED)
    message(STATUS "Building cgal-glue for its generated headers (the first time takes minutes)")
    execute_process(
        COMMAND ${CARGO} build -p cgal-glue --locked --message-format=json
                --target-dir ${PROJECT_BINARY_DIR}/cargo
        WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
        OUTPUT_VARIABLE cargo-output
        RESULT_VARIABLE cargo-status
    )
    if(NOT cargo-status EQUAL 0)
        message(FATAL_ERROR "cargo build -p cgal-glue failed")
    endif()
    if(NOT cargo-output MATCHES "\"out_dir\":\"([^\"]*/build/cgal-glue-[^\"/]*/out)\"")
        message(FATAL_ERROR "cargo did not tell where cgal-glue generates its headers")
    endif()
    set(glue-out-dir ${CMAKE_MATCH_1})

    file(GLOB glue-sources CONFIGURE_DEPENDS ${PROJECT_SOURCE_DIR}/libcgal/src/*.cpp)
    file(GLOB glue-cgal-includes ${PROJECT_SOURCE_DIR}/third-party/cgal/*/include)
    # Never built: it exists to put the glue into the compile database.
    add_library(cgal_glue_tidy OBJECT EXCLUDE_FROM_ALL ${glue-sources})
    target_include_directories(cgal_glue_tidy PRIVATE
        ${glue-out-dir}/cxxbridge/include
        ${glue-out-dir}/cxxbridge/crate
    )
    target_include_directories(cgal_glue_tidy SYSTEM PRIVATE
        ${glue-cgal-includes}
        ${PROJECT_SOURCE_DIR}/third-party/boost-1.91.0/include
    )
    target_compile_definitions(cgal_glue_tidy PRIVATE NDEBUG CGAL_DISABLE_GMP=1)

    set(clang-tidy-version 23)
    if(DEFINED ENV{CLANG_TIDY})
        set(CLANG_TIDY "$ENV{CLANG_TIDY}")
        if(NOT EXISTS "${CLANG_TIDY}")
            message(FATAL_ERROR "CLANG_TIDY environment variable points to non-existent path: ${CLANG_TIDY}")
        endif()
        message(STATUS "Using clang-tidy from CLANG_TIDY env: ${CLANG_TIDY}")
    else()
        find_program(CLANG_TIDY
            NAMES
                clang-tidy-${clang-tidy-version}
                clang-tidy
            REQUIRED
        )
    endif()
    execute_process(
        COMMAND ${CLANG_TIDY} --version
        OUTPUT_VARIABLE version_string
        ERROR_QUIET
        OUTPUT_STRIP_TRAILING_WHITESPACE
    )
    if(NOT version_string MATCHES "LLVM version ([.0-9]+)")
        message(FATAL_ERROR "Could not create clang-tidy targets, clang-tidy ${version_string} does not yield a version number")
    endif()
    set(version ${CMAKE_MATCH_1})
    if(NOT version MATCHES "^${clang-tidy-version}\\.")
        message(FATAL_ERROR "Could not create clang-tidy targets, clang-tidy version ${version} found, but ${clang-tidy-version} required")
    endif()
    get_filename_component(clang-tidy-bindir "${CLANG_TIDY}" DIRECTORY)
    # The clang-tidy wheel from PyPI names it run-clang-tidy.py. NAMES_PER_DIR so that the one
    # next to clang-tidy wins over a plain run-clang-tidy of another LLVM version on the PATH.
    find_program(RUN_CLANG_TIDY
        NAMES run-clang-tidy-${clang-tidy-version} run-clang-tidy run-clang-tidy.py
        NAMES_PER_DIR
        HINTS ${clang-tidy-bindir}
        REQUIRED
    )
    find_program(CLANG_APPLY_REPLACEMENTS
        NAMES clang-apply-replacements-${clang-tidy-version} clang-apply-replacements
        HINTS ${clang-tidy-bindir}
        REQUIRED
    )
    message(STATUS "Found clang-tidy ${version}, add check-tidy and tidy-fix targets")
    # Only our own translation units and headers. The headers that cxx generates lie in the
    # build directory, which the .clang-tidy written below silences.
    set(tidy-filter "^${PROJECT_SOURCE_DIR}/libcgal/")
    set(tidy-common
        ${RUN_CLANG_TIDY}
        -clang-tidy-binary ${CLANG_TIDY}
        -clang-apply-replacements-binary ${CLANG_APPLY_REPLACEMENTS}
        -p ${PROJECT_BINARY_DIR}
        -quiet
        -header-filter ${tidy-filter}
    )
    file(WRITE ${PROJECT_BINARY_DIR}/.clang-tidy "---\n# Generated code is never checked.\nChecks: '-*'\n")
    # A non-Apple clang-tidy (e.g. Homebrew LLVM) does not find the macOS SDK when the
    # compile database names the system compiler, which finds it implicitly. An SDK newer
    # than the clang-tidy can need an older one (LLVM 21 could not parse NAN/INFINITY from
    # the macOS 27 SDK's math.h in -std=c++20); CLANG_TIDY_SYSROOT then selects an older SDK.
    if(APPLE)
        set(CLANG_TIDY_SYSROOT "" CACHE PATH
            "macOS SDK clang-tidy parses against (default: CMAKE_OSX_SYSROOT, else xcrun's SDK)")
        set(tidy-sysroot "${CLANG_TIDY_SYSROOT}")
        if(NOT tidy-sysroot AND IS_DIRECTORY "${CMAKE_OSX_SYSROOT}")
            set(tidy-sysroot "${CMAKE_OSX_SYSROOT}")
        endif()
        if(NOT tidy-sysroot)
            # CMAKE_OSX_SYSROOT may hold an SDK name (e.g. macosx) instead of a path.
            set(tidy-xcrun-sdk)
            if(CMAKE_OSX_SYSROOT)
                set(tidy-xcrun-sdk --sdk ${CMAKE_OSX_SYSROOT})
            endif()
            execute_process(
                COMMAND xcrun ${tidy-xcrun-sdk} --show-sdk-path
                OUTPUT_VARIABLE tidy-sysroot
                ERROR_QUIET
                OUTPUT_STRIP_TRAILING_WHITESPACE
            )
        endif()
        if(tidy-sysroot)
            list(APPEND tidy-common -extra-arg=-isysroot${tidy-sysroot})
        endif()
        message(STATUS "clang-tidy sysroot: ${tidy-sysroot} (override with CLANG_TIDY_SYSROOT)")
    endif()
    # No check list on this command line or any other: .clang-tidy decides what is checked.
    add_custom_target(check-tidy
        COMMENT "Checking naming and the checks listed in .clang-tidy"
        COMMAND ${tidy-common} "-warnings-as-errors=*" ${tidy-filter}
        WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
        USES_TERMINAL
        VERBATIM
    )
    # Fixes apply to warnings only, so this target must not turn them into errors.
    add_custom_target(tidy-fix
        COMMENT "Applying clang-tidy fixes (run reformat afterwards)"
        COMMAND ${tidy-common} -fix ${tidy-filter}
        WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
        USES_TERMINAL
        VERBATIM
    )
    # misc-include-cleaner only analyzes translation units; these targets cover the headers.
    find_program(CLANG_INCLUDE_CLEANER
        NAMES clang-include-cleaner-${clang-tidy-version} clang-include-cleaner
        HINTS ${clang-tidy-bindir}
        REQUIRED
    )
    set(include-cleaner-extra-arg "")
    if(tidy-sysroot)
        set(include-cleaner-extra-arg "-isysroot${tidy-sysroot}")
    endif()
    # Keep the ignore regex in step with .clang-tidy and .clangd.
    foreach(mode check fix)
        if(mode STREQUAL "check")
            set(target check-includes)
        else()
            set(target includes-fix)
        endif()
        add_custom_target(${target}
            COMMENT "Running clang-include-cleaner on headers (${mode})"
            COMMAND sh ${PROJECT_SOURCE_DIR}/scripts/include_cleaner.sh ${mode}
                ${CLANG_INCLUDE_CLEANER} ${PROJECT_BINARY_DIR} "third-party/.*"
                "${include-cleaner-extra-arg}"
                libcgal
            WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
            USES_TERMINAL
            VERBATIM
        )
    endforeach()
endif()
