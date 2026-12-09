idf_component_register(
    SRCS "occupancy.cpp" "occupancy_grid.cpp" "map_builder.cpp" "deskew.cpp" "scan_assembler.cpp" "cube_complete.cpp" "corner_fit.cpp" "sonar_fusion.cpp" "wall_fix.cpp" "sonar_placer.cpp" "sonar_grow.cpp" "maze_evidence.cpp" "wall_fit.cpp" "tiles.cpp" "line_position.cpp" "line_events.cpp"
    INCLUDE_DIRS "include" "."
    REQUIRES core config estimation
)