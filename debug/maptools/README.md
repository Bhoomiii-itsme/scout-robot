# Map-quality tools (4 Dec 2026)

Read-only tools used to find why the RTAB-Map map smeared. Never open the LIVE `~/.ros/rtabmap.db`
(even a read-only reader made rtabmap die with "database is locked"); work on a copy.

| script | runs on | what it does |
|---|---|---|
| `probe_map.py [s]` | container, stack DDS env | topic rates, header delays, EKF yaw drift at rest, gyro bias, camera tilt (accelerometer), floor-plane fit |
| `yawint.py [s]` | container | integrates the yaw gyro on `/camera/imu` and `/camera/imu_unbiased` |
| `ekfcmp.py [s]` | container | yaw drift of `/odometry/filtered` vs a test EKF on `/test/odometry/filtered` |
| `yawcheck.py DB` | host | per map node: odometry yaw change vs camera rotation (ORB + essential matrix) |
| `floorh.py DB ids..` | host | camera height/pitch above the floor from depth stored in a DB (RVL decoder) |
| `dbrecover.py SRC DST` | host | copy every readable row of a half-written DB copy |
| `dbsub.py SRC DST a b` | host | keep only nodes a..b |
| `rp.sh NAME [--Param value]` | container | replay a DB with `rp_tool` -> NAME_map.pgm |
| `mapstat.py NAME..` | host | occupied/free cells, loop closures, ms/node; writes NAME_map.png |

`rp_tool` = rtabmap-reprocess built from the container's rtabmap source (the build has BUILD_TOOLS=OFF).
It is deliberately NOT named rtabmap*, because `stack.sh down` pkills anything matching "rtabmap".

    g++ -O1 -std=c++17 /opt/src/rtabmap/tools/Reprocess/main.cpp -o rp_tool -I/usr/local/include/rtabmap-0.21 \
      $(pkg-config --cflags --libs opencv4) -I/usr/include/pcl-1.10 -I/usr/include/eigen3 \
      -lrtabmap_core -lrtabmap_utilite -lpcl_io -lpcl_common -lpcl_octree

Container DDS env: `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file:///workspace/debug/cyclonedds_localhost.xml`.
