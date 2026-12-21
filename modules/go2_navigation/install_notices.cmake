# Install the Go2 attribution index and its linked texts in one package-local tree.
# Capture the include directory here for builds using CMake before 3.17.
set(_spacemit_go2_notice_root "${CMAKE_CURRENT_LIST_DIR}")

# Preserve relative links when colcon installs packages into separate prefixes.
function(spacemit_install_go2_notices destination)
    set(pct "src/global/pct_global_planner")
    foreach(path IN ITEMS
        LICENSE
        NOTICE
        THIRD_PARTY_NOTICES.md
        LICENSES/GPL-3.0.txt
        LICENSES/cubes_mit.txt
        LICENSES/lbfgs_mit.txt
        "${pct}/LICENSE"
        "${pct}/NOTICE"
        "${pct}/pybind11_bsd.txt"
        "${pct}/vendor/pct/NOTICE")
        get_filename_component(parent "${path}" DIRECTORY)
        install(FILES "${_spacemit_go2_notice_root}/${path}"
            DESTINATION "${destination}/${parent}")
    endforeach()
endfunction()
