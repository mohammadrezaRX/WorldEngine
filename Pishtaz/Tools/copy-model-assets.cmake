if(NOT DEFINED ASSET_SOURCE_DIR OR NOT DEFINED ASSET_DESTINATION_DIR)
    message(FATAL_ERROR "Model asset source and destination directories are required.")
endif()

if(NOT EXISTS "${ASSET_SOURCE_DIR}")
    message(FATAL_ERROR "Required GLB model directory is missing: ${ASSET_SOURCE_DIR}")
endif()


set(REQUIRED_MODELS
    "Vehicles/race-car-red.glb"
    "Environment/tree-large.glb"
    "Environment/light-post-modern.glb"
    "Environment/billboard-low.glb"
    "Environment/grand-stand.glb"
    "Environment/pits-garage.glb"
    "Environment/banner-tower-green.glb"
    "Environment/banner-tower-red.glb"
    "Environment/barrier-wall.glb"
    "Environment/fence-straight.glb"
    "Environment/grand-stand-awning.glb"
    "Environment/grand-stand-covered.glb"
    "Environment/pits-office-roof.glb"
    "Environment/tent-long.glb"
    "Environment/tent.glb"
    "Environment/tree-pine.glb"
    "Environment/tree-small.glb"
)
foreach(MODEL IN LISTS REQUIRED_MODELS)
    if(NOT EXISTS "${ASSET_SOURCE_DIR}/${MODEL}")
        message(FATAL_ERROR "Required imported model is missing: ${ASSET_SOURCE_DIR}/${MODEL}")
    endif()
endforeach()

file(GLOB_RECURSE GLB_FILES "${ASSET_SOURCE_DIR}/*.glb")
if(NOT GLB_FILES)
    message(FATAL_ERROR "No GLB model files found in: ${ASSET_SOURCE_DIR}")
endif()

# Fail the build if Git LFS pointer text (or any truncated file) is about to
# be packaged as a model. A real GLB starts with the four bytes 'glTF'.
foreach(GLB_FILE IN LISTS GLB_FILES)
    file(SIZE "${GLB_FILE}" GLB_SIZE)
    if(GLB_SIZE LESS 20)
        message(FATAL_ERROR "GLB is too small; likely an unresolved Git LFS pointer: ${GLB_FILE}")
    endif()
    file(READ "${GLB_FILE}" GLB_MAGIC OFFSET 0 LIMIT 4 HEX)
    string(TOLOWER "${GLB_MAGIC}" GLB_MAGIC)
    if(NOT GLB_MAGIC STREQUAL "676c5446")
        message(FATAL_ERROR "Invalid GLB magic; refusing to package a Git LFS pointer or corrupt model: ${GLB_FILE}")
    endif()
    message(STATUS "Validated GLB: ${GLB_FILE} (${GLB_SIZE} bytes)")
endforeach()

file(MAKE_DIRECTORY "${ASSET_DESTINATION_DIR}")
file(COPY "${ASSET_SOURCE_DIR}/" DESTINATION "${ASSET_DESTINATION_DIR}")
message(STATUS "Validated and copied ${GLB_FILES} imported GLB model files into Android assets.")
