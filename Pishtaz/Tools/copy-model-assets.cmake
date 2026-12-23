if(NOT DEFINED ASSET_SOURCE_DIR OR NOT DEFINED ASSET_DESTINATION_DIR)
    message(FATAL_ERROR "Model asset source and destination directories are required.")
endif()

if(NOT EXISTS "${ASSET_SOURCE_DIR}")
    message(FATAL_ERROR "Required imported GLB model directory is missing: ${ASSET_SOURCE_DIR}")
endif()

set(REQUIRED_MODELS
    "Vehicles/race-car-red.glb"
    "Environment/tree-large.glb"
    "Environment/light-post-modern.glb"
    "Environment/billboard-low.glb"
    "Environment/grand-stand.glb"
    "Environment/pits-garage.glb"
)

foreach(MODEL IN LISTS REQUIRED_MODELS)
    if(NOT EXISTS "${ASSET_SOURCE_DIR}/${MODEL}")
        message(FATAL_ERROR "Required imported model is missing: ${ASSET_SOURCE_DIR}/${MODEL}")
    endif()
endforeach()

file(MAKE_DIRECTORY "${ASSET_DESTINATION_DIR}")
file(COPY "${ASSET_SOURCE_DIR}/" DESTINATION "${ASSET_DESTINATION_DIR}")
message(STATUS "All required imported GLB models copied into Android assets.")
