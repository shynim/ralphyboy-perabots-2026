idf_component_register(
    SRCS "astar.cpp" "start_exit.cpp" "escape.cpp" "maze_model.cpp" "turns.cpp" "explorer.cpp"
    INCLUDE_DIRS "include" "."
    REQUIRES core config perception
)
