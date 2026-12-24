if(NOT DEFINED ASSET_SOURCE_DIR OR NOT DEFINED ASSET_DESTINATION_DIR)
    message(FATAL_ERROR "Model asset source and destination directories are required.")
endif()

if(NOT EXISTS "${ASSET_SOURCE_DIR}")
    message(FATAL_ERROR "Required GLB model directory is missing: ${ASSET_SOURCE_DIR}")
endif()

file(GLOB_RECURSE GLB_FILES CONFIGURE_DEPENDS "${ASSET_SOURCE_DIR}/*.glb")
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
