# FAST-LIO2 with two init knobs for the swaying sim robot (env vars, defaults = upstream):
#   FASTLIO_INIT_COUNT  IMU samples averaged at start for gravity + gyro bias (upstream 10)
#   FASTLIO_ZERO_BG=1   start with zero gyro bias instead of the start-up mean (sim IMU has none)
FROM isaac-test/fastlio:humble
RUN cd /ws/src/FAST_LIO/src \
 && sed -i 's/#define MAX_INI_COUNT (10)/#include <cstdlib>\n#define MAX_INI_COUNT (std::getenv("FASTLIO_INIT_COUNT") ? std::atoi(std::getenv("FASTLIO_INIT_COUNT")) : 10)/' IMU_Processing.hpp \
 && sed -i 's/  init_state.bg  = mean_gyr;/  init_state.bg  = (std::getenv("FASTLIO_ZERO_BG") ? V3D(0, 0, 0) : mean_gyr);/' IMU_Processing.hpp \
 && grep -n "FASTLIO_" IMU_Processing.hpp \
 && cd /ws && . /opt/ros/humble/setup.sh && . install/setup.sh && colcon build --packages-select fast_lio --cmake-args -DCMAKE_BUILD_TYPE=Release 2>&1 | tail -3
