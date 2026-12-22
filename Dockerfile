# Replication image for "Optimal Task-Space Tracking With Minimum Manipulator
# Reconfiguration" (RA-L 2022). Runs the authors' main.m unmodified in GNU
# Octave; docker/standins replaces the few MATLAB Robotics System Toolbox
# functions it calls. CPU only, no display needed.
#
#   docker build -t minreconf:demo .
#   docker run --rm minreconf:demo                      # case study, [demo] RESULT
#   mkdir -p out
#   docker run --rm -v "$PWD/out:/out" -e OUT_DIR=/out --user "$(id -u):$(id -g)" minreconf:demo
#                                                       # keep log, figure, trajectory
#   docker run --rm minreconf:demo docker/crosscheck/crosscheck.sh
#                                                       # stand-ins vs Pinocchio and Coal
#   docker run --rm -e TURN=1 minreconf:demo            # opposite 180 deg turn (see transformtraj.m)
FROM gnuoctave/octave:11.1.0

RUN apt-get update \
 && apt-get install -y --no-install-recommends python3-venv \
 && rm -rf /var/lib/apt/lists/*

# Only for the optional cross-check of the stand-ins. The UR5 URDF is from
# ur_description (BSD, see docker/LICENSE.ur_description).
RUN python3 -m venv /opt/crosscheck \
 && /opt/crosscheck/bin/pip install --no-cache-dir pin==4.1.0 coal==3.0.3
ADD --chmod=644 --checksum=sha256:cede880fc2a987ef9dd23bbcda3e0ad1e7b1df8b58d638d100cfbff8ebc806cb \
    https://raw.githubusercontent.com/Gepetto/example-robot-data/8f5f4206ef32a3604d3c8f615e11e0c5554fc2dd/robots/ur_description/urdf/ur5_robot.urdf \
    /opt/crosscheck/ur5_robot.urdf

WORKDIR /opt/minreconf
COPY *.m src/
COPY @WaypointStates src/@WaypointStates
COPY atomFunctions src/atomFunctions
COPY manipulator src/manipulator
COPY visualization src/visualization
COPY docker docker

ENV HOME=/tmp
USER ubuntu
CMD ["docker/run_demo.sh"]
