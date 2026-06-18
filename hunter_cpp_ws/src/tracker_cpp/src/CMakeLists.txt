# The whole project, built as one *library* (not an executable). A library is a
# bag of compiled code with no main(); tests and, later, the app link against it.
# It spans every layer below — geometry (pure math), control (the control law),
# hunt (the domain model + I/O boundary), app (validation + composition root).
#
# As you port more modules, add their .cpp files to this list. The .hpp files are
# listed too — the compiler ignores headers here, but doing so tells CLion/clangd
# "these headers belong to this target", which clears the IDE warning
# "file does not belong to any project target". Header-only modules (a .hpp with
# no matching .cpp) can still be listed here so the IDE sees them.
add_library(tracker_lib
    # geometry/ — pure spatial value types & math
    geometry/vec2.cpp
    geometry/vec2.hpp
    geometry/angles.cpp
    geometry/angles.hpp
    geometry/pose2d.cpp
    geometry/pose2d.hpp
    geometry/kinematics.cpp
    geometry/kinematics.hpp
    geometry/interval.hpp
    geometry/targets.cpp
    geometry/targets.hpp
    # control/ — the control law
    control/controller.cpp
    control/controller.hpp
    control/command.hpp
    control/control_params.hpp
    # hunt/ — the domain model (World) + its I/O boundary (TurtleIO)
    hunt/world.cpp
    hunt/world.hpp
    hunt/ports.hpp
    # app/ — validation + composition root
    app/config.cpp
    app/config.hpp
        app/Hunter.cpp
        app/Hunter.hpp
)

# PUBLIC include dir: anything that links tracker_lib (the tests) also gets this
# directory on its include path. Because it points at src/, every #include is
# written from the project root, e.g. #include "geometry/vec2.hpp" and
# #include "hunt/world.hpp" — the path names the layer the header lives in.
target_include_directories(tracker_lib
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}
)
