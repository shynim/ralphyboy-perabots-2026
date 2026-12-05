idf_component_register(
    SRCS "path_follower.cpp" "governor.cpp" "wheel_pi.cpp" "primitives.cpp" "trapezoid_profile.cpp"
    INCLUDE_DIRS "include"
    REQUIRES core config
)
