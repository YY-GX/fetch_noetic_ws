git clone https://github.com/ros-planning/moveit.git
git clone https://github.com/ros-planning/geometric_shapes.git
git clone https://github.com/ros/common_msgs.git
git clone --branch noetic-devel https://github.com/wg-perception/object_recognition_msgs.git
git clone https://github.com/ros-planning/srdfdom.git
git clone --branch noetic-devel https://github.com/PickNikRobotics/rosparam_shortcuts.git
git clone https://github.com/ros-planning/moveit_msgs.git
vim moveit_core/CMakeLists.txt
add -> PATHS ~/path/to/workspace/src at the end of find_package()


git clone https://github.com/nlohmann/json.git
cd json
mkdir build
cd build
cmake ..
make
sudo make install

git clone https://github.com/pantor/ruckig.git
vim ruckig/include/ruckig/calculator_cloud.hpp
#include <json/json.hpp> -> #include "json.hpp"

git clone --branch ros1 https://github.com/ZebraDevs/fetch_ros.git
remove 4.2 from OpenCV 4.2 requires
sudo apt-get install ros-melodic-trac-ik

git clone https://github.com/ros-planning/moveit_task_constructor.git
vim moveit_task_constructor/core/package.xml
comment out <!--test_depend>moveit_planners</test_depend-->
