# CAD2SLAM (RAL 2025) -- headless replication image (ROS 1 Noetic / catkin, CPU only)
#
# Build:
#   docker build --progress=plain -t osrr/martin-bayon__cad2slam:demo .
# Run the default demo (rebuild + optimise the CAD->SLAM graph of the "demo"
# environment, then the paper's Experiment 1 P2P evaluation on the bundled maps):
#   docker run --rm --cpus=3 --name osrr_cad2slam osrr/martin-bayon__cad2slam:demo
# Other environments / all runs (envs: demo diag eiii-0 eiii-3 mic; RUNS=all|N):
#   docker run --rm --cpus=3 -e ENVS="demo diag eiii-0 eiii-3 mic" -e RUNS=all \
#       -v $PWD/out:/out osrr/martin-bayon__cad2slam:demo
# Upstream tools (interactive OpenCV GUIs, need X11):
#   launch_correspondence_finder / launch_projector <conf>  in /home/martin/workspace/devel/lib/cad2slam
#
# The upstream apps hard-code root_directory=/home/martin/workspace/src/cad2slam/config/,
# so the catkin workspace is placed at /home/martin/workspace.
FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        git build-essential cmake python3-catkin-tools \
        libeigen3-dev libsuitesparse-dev libopencv-dev libyaml-cpp-dev \
        libboost-filesystem-dev libboost-system-dev \
        libqglviewer-dev-qt5 freeglut3-dev libglew-dev qtbase5-dev \
        gnuplot-nox ghostscript \
    && rm -rf /var/lib/apt/lists/*

# srrg2 dependencies (public GitLab mirrors of the Sapienza SRRG group), pinned
ARG SRRG_CMAKE_COMMIT=9fdadb87f36ef35b74179069691e83bb4008ccfa
ARG SRRG2_CORE_COMMIT=c747aa8
ARG SRRG2_SOLVER_COMMIT=eb34f22
ARG SRRG2_NAV2D_COMMIT=b025c624e6cca58e1c0ba786e26cd950ffd65ee8
WORKDIR /home/martin/workspace/src
RUN git clone https://gitlab.com/srrg-software/srrg_cmake_modules.git && git -C srrg_cmake_modules checkout ${SRRG_CMAKE_COMMIT} \
 && git clone https://gitlab.com/srrg-software/srrg2_core.git && git -C srrg2_core checkout ${SRRG2_CORE_COMMIT} \
 && git clone https://gitlab.com/srrg-software/srrg2_solver.git && git -C srrg2_solver checkout ${SRRG2_SOLVER_COMMIT} \
 && git clone https://gitlab.com/srrg-software/srrg2_navigation_2d.git && git -C srrg2_navigation_2d checkout ${SRRG2_NAV2D_COMMIT} \
 && for d in srrg2_core/srrg2_core_ros srrg2_solver/srrg2_solver_calib_addons srrg2_solver/srrg2_solver_experiments \
             srrg2_solver/srrg2_solver_extras srrg2_solver/srrg2_solver_gui srrg2_solver/srrg2_solver_star \
             srrg2_navigation_2d/srrg2_map_server srrg2_navigation_2d/srrg2_navigation_2d_msgs \
             srrg2_navigation_2d/srrg2_navigation_2d_ros ; do touch $d/CATKIN_IGNORE; done

WORKDIR /home/martin/workspace
RUN . /opt/ros/noetic/setup.sh && catkin init && catkin config --extend /opt/ros/noetic \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DSRRG_COMPILE_TESTS=OFF -DSRRG_COMPILE_EXAMPLES=OFF \
 && catkin build -j3 -p1 --no-status srrg_cmake_modules srrg2_core srrg2_solver srrg2_navigation_2d

# CAD2SLAM itself (+ the headless demo app and an OpenCV-GUI stub, from docker/)
COPY . /home/martin/workspace/src/cad2slam
RUN mkdir -p /opt/cad2slam_demo && cp -r /home/martin/workspace/src/cad2slam/docker/demo/* /opt/cad2slam_demo/ \
 && touch /home/martin/workspace/src/cad2slam/docker/CATKIN_IGNORE \
 && . /opt/ros/noetic/setup.sh && catkin build -j3 -p1 --no-status cad2slam \
 && . devel/setup.sh && bash /opt/cad2slam_demo/build_demo.sh

WORKDIR /home/martin/workspace/src/cad2slam/config
ENV ENVS=demo RUNS=2 OUT=/out
CMD ["bash", "/opt/cad2slam_demo/run_demo.sh"]
