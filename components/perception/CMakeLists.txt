idf_component_register(
    SRCS "occupancy.cpp" "occupancy_grid.cpp" "map_builder.cpp" "deskew.cpp" "scan_assembler.cpp"
    INCLUDE_DIRS "include" "."
    REQUIRES core config estimation
)