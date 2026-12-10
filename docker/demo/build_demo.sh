#!/bin/bash
# Builds the headless demo app against the catkin devel space (called from the Dockerfile).
set -e
WS=/home/martin/workspace
SRC=$WS/src
D=/opt/cad2slam_demo
INC="-I$SRC/cad2slam/src -I$SRC/srrg2_core/srrg2_core/src -I$SRC/srrg2_solver/srrg2_solver/src \
     -I$SRC/srrg2_navigation_2d/srrg2_navigation_2d/src -I/usr/include/eigen3 -I/usr/include/opencv4 -I/usr/include/suitesparse"
LIBS="-L$WS/devel/lib -Wl,--no-as-needed -Wl,-rpath,$WS/devel/lib -lcad2slam_library -lsrrg2_solver_types2d_library \
      -lsrrg2_solver_types_common_library -lsrrg2_solver_core_library -lsrrg2_navigation_2d_library \
      -lsrrg2_messages_library -lsrrg2_config_library -lsrrg2_property_library -lsrrg2_boss_library \
      -lsrrg2_system_utils_library $(ls $WS/devel/lib | sed -n 's/^lib\(srrg2_.*_library\)\.so$/-l\1/p' | tr '\n' ' ') \
      -lopencv_core -lopencv_imgproc -lopencv_imgcodecs -lopencv_highgui -lyaml-cpp -lboost_filesystem -lpthread -fopenmp"
g++ -std=c++17 -O2 -fPIC -shared -o $D/libcv_gui_stub.so $D/cv_gui_stub.cpp -I/usr/include/opencv4
g++ -std=c++17 -O2 -fopenmp -D__host__= -D__device__= $INC -o $D/cad2slam_demo $D/cad2slam_demo.cpp $LIBS

g++ -std=c++17 -O2 -o $D/make_white $D/make_white.cpp -I/usr/include/opencv4 -lopencv_core -lopencv_imgcodecs
MAPS=$SRC/cad2slam/config/data/maps
# self-check on the pair the authors did publish
$D/make_white $MAPS/demo_slam.png /tmp/demo_slam_white_check.png
[ -f $MAPS/eiii-0_slam_white.png ] || $D/make_white $MAPS/eiii-0_slam.png $MAPS/eiii-0_slam_white.png
[ -f $MAPS/mic_slam_white_2.png ]  || $D/make_white $MAPS/mic_slam.png $MAPS/mic_slam_white_2.png
echo "[build_demo] OK"
