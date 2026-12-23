#!/bin/bash
pkill -9 -f "gz sim|arducopter|sim_vehicle|sar_swarm" 2>/dev/null
sleep 0.5

# Locate the folder where these 4 project files are stored
PROJ_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
GZ_MODELS="$HOME/drone_swarm/ardupilot_gazebo/models"
GZ_WORLDS="$HOME/drone_swarm/ardupilot_gazebo/worlds"

# Auto-generate iris_0..iris_3 on any fresh PC if missing
for i in 0 1 2 3; do
  if [ ! -d "$GZ_MODELS/iris_$i" ]; then
    echo "Generating iris_$i model on port $((9002 + i*10))..."
    cp -r "$GZ_MODELS/iris_with_ardupilot" "$GZ_MODELS/iris_$i"
    sed -i "s/iris_with_ardupilot/iris_$i/g" "$GZ_MODELS/iris_$i/model.config" "$GZ_MODELS/iris_$i/model.sdf"
    sed -i "s/9002/$((9002 + i*10))/g" "$GZ_MODELS/iris_$i/model.sdf"
  fi
done

# Sync your swarm_4.sdf world file into Gazebo's worlds folder
cp -f "$PROJ_DIR/swarm_4.sdf" "$GZ_WORLDS/swarm_4.sdf"

# Set Gazebo Harmonic plugin and model resource paths
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/drone_swarm/ardupilot_gazebo/build:${GZ_SIM_SYSTEM_PLUGIN_PATH}
export GZ_SIM_RESOURCE_PATH=$GZ_MODELS:$GZ_WORLDS:${GZ_SIM_RESOURCE_PATH}

# 1. Launch Gazebo
echo "1. Launching Gazebo (swarm_4.sdf)..."
nohup gz sim -r --render-engine ogre swarm_4.sdf > "$PROJ_DIR/gz.log" 2>&1 &
sleep 8
gz service -s /world/iris_runway/control --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean --timeout 2000 --req "pause: false" >/dev/null 2>&1

# 2. Launch 4 ArduCopter SITL instances with fast_swarm.parm
echo "2. Launching 4 ArduCopter SITL instances..."
BIN="$HOME/drone_swarm/ardupilot/build/sitl/bin/arducopter"
DEF="$HOME/drone_swarm/ardupilot/Tools/autotest/default_params/copter.parm,$HOME/drone_swarm/ardupilot/Tools/autotest/default_params/gazebo-iris.parm,$PROJ_DIR/fast_swarm.parm"

for i in 0 1 2 3; do
  mkdir -p "$PROJ_DIR/sitl_work/drone_$i"
  cd "$PROJ_DIR/sitl_work/drone_$i"
  nohup $BIN --model JSON --speedup 1 --sysid $((i+1)) --slave 0 --defaults $DEF --sim-address=127.0.0.1 -I$i > "$PROJ_DIR/sitl_$i.log" 2>&1 &
done

# 3. Wait for EKF3/GPS and run the Python swarm controller
echo "3. Waiting 6s for GPS & EKF initialization..."
sleep 6
echo "4. Starting Search, Rescue & Aid Delivery Swarm..."
python3 -u "$PROJ_DIR/sar_swarm.py"

