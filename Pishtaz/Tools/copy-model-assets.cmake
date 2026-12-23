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
    "Environment/road-corner-large.glb"
)

foreach(MODEL IN LISTS REQUIRED_MODELS)
    if(NOT EXISTS "${ASSET_SOURCE_DIR}/${MODEL}")
        message(FATAL_ERROR "Required imported model is missing: ${ASSET_SOURCE_DIR}/${MODEL}")
    endif()
endforeach()

file(MAKE_DIRECTORY "${ASSET_DESTINATION_DIR}")
file(COPY "${ASSET_SOURCE_DIR}/" DESTINATION "${ASSET_DESTINATION_DIR}")
message(STATUS "All required imported GLB models copied into Android assets.")
