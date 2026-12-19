#!/usr/bin/env bash
# 一键在 PC 端（Ubuntu 20.04 + ROS Noetic）启动 TurtleBot3 导航（对应 PDF 第 5 页）
#
# 用法：
#   chmod +x start_tb3_nav.sh
#   ./start_tb3_nav.sh                     # 默认使用 ~/mymap.yaml
#   ./start_tb3_nav.sh ~/其他地图.yaml     # 指定地图 yaml 文件
#
# 可选参数/环境变量：
#   --ssh-robot        若已配置 PC->树莓派免密 SSH，可自动在后台启动树莓派端 bringup
#   TB3_IP=...         树莓派 IP（仅 --ssh-robot 时使用，默认 192.168.43.74）
#   TB3_USER=...       树莓派用户（仅 --ssh-robot 时使用，默认 attb3）
#   TURTLEBOT3_MODEL   覆盖模型（如 burger / waffle_pi；默认读取 ~/.bashrc 中配置）
#
# 注意：PDF 第 5 页写的 "turtlebot_navigation" 少了一个 3，正确包名是 turtlebot3_navigation。

set -euo pipefail

AUTO_SSH_ROBOT=0
MAP_ARG=""
for arg in "$@"; do
  case "$arg" in
    --ssh-robot)
      AUTO_SSH_ROBOT=1
      ;;
    -h|--help)
      sed -n '2,15p' "$0" | sed 's/^# \{0,1\}//'
      exit 0
      ;;
    *)
      if [[ -z "$MAP_ARG" ]]; then
        MAP_ARG="$arg"
      else
        echo "[错误] 无法识别多余参数: $arg"
        exit 1
      fi
      ;;
  esac
done

TB3_IP="${TB3_IP:-192.168.43.74}"
TB3_USER="${TB3_USER:-attb3}"
MAP_ARG="${MAP_ARG:-$HOME/mymap.yaml}"

# 展开 ~ 并转换为绝对路径
MAP_ARG="${MAP_ARG/#\~/$HOME}"
if command -v realpath >/dev/null 2>&1; then
  MAP_FILE="$(realpath -m "$MAP_ARG")"
else
  MAP_FILE="$(readlink -f "$MAP_ARG" 2>/dev/null || echo "$MAP_ARG")"
fi

echo "========================================================"
echo "  第 1 步：加载 ROS Noetic 环境并检查地图与功能包"
echo "========================================================"
if [[ ! -f /opt/ros/noetic/setup.bash ]]; then
  echo "[错误] 未找到 /opt/ros/noetic/setup.bash，请确认你在 Ubuntu 20.04（ROS Noetic）上运行此脚本。"
  exit 1
fi
# ROS setup.bash 内部可能引用未定义变量，加载时临时关闭 -u
set +u
source /opt/ros/noetic/setup.bash
if [[ -f "$HOME/catkin_ws/devel/setup.bash" ]]; then
  source "$HOME/catkin_ws/devel/setup.bash"
fi

# 非交互脚本里 source ~/.bashrc 会提前 return，因此直接提取 TB3 配置块/变量
if [[ -f "$HOME/.bashrc" ]]; then
  eval "$(awk '
    /^# >>> TB3_NETWORK_SETUP >>>$/ { in_block = 1; next }
    /^# <<< TB3_NETWORK_SETUP <<<$/ { in_block = 0; next }
    in_block && /^export (ROS_MASTER_URI|ROS_HOSTNAME|ROS_IP)=/ { print }
  ' "$HOME/.bashrc")"
  if [[ -z "${TURTLEBOT3_MODEL:-}" ]]; then
    eval "$(awk '
      /^# >>> TB3_NETWORK_SETUP >>>$/ { in_block = 1; next }
      /^# <<< TB3_NETWORK_SETUP <<<$/ { in_block = 0; next }
      in_block && /^export TURTLEBOT3_MODEL=/ { print }
    ' "$HOME/.bashrc")"
  fi
fi
set -u

if [[ -z "${ROS_MASTER_URI:-}" || -z "${ROS_HOSTNAME:-}" ]]; then
  echo "[错误] 未在环境变量或 ~/.bashrc 的 TB3_NETWORK_SETUP 配置块中找到 ROS_MASTER_URI / ROS_HOSTNAME。"
  echo "请先运行 ./setup_tb3_network.sh 完成网络配置。"
  exit 1
fi
export TURTLEBOT3_MODEL="${TURTLEBOT3_MODEL:-waffle_pi}"

if [[ ! -f "$MAP_FILE" ]]; then
  echo "[错误] 找不到地图文件：$MAP_FILE"
  echo "请先检查建图保存的位置，例如："
  echo "  find ~ -maxdepth 3 -name '*.yaml' 2>/dev/null"
  echo "然后指定路径运行："
  echo "  ./start_tb3_nav.sh /路径/到/你的地图.yaml"
  exit 1
fi

MAP_DIR="$(dirname "$MAP_FILE")"
IMG_ENTRY="$(awk -F: '/^[[:space:]]*image[[:space:]]*:/ {sub(/^[[:space:]]+|[[:space:]]+$/, "", $2); print $2; exit}' "$MAP_FILE" || true)"
if [[ -z "$IMG_ENTRY" ]]; then
  echo "[错误] 地图 yaml 中未找到 image 字段：$MAP_FILE"
  exit 1
fi
if [[ "$IMG_ENTRY" = /* ]]; then
  IMG_PATH="$IMG_ENTRY"
else
  IMG_PATH="${MAP_DIR}/${IMG_ENTRY}"
fi
if [[ ! -f "$IMG_PATH" ]]; then
  echo "[错误] 地图 yaml 引用的图片文件不存在：$IMG_PATH"
  exit 1
fi

if ! rospack find turtlebot3_navigation >/dev/null 2>&1; then
  echo "[错误] 未安装 turtlebot3_navigation 功能包！"
  echo "请在 Ubuntu 20.04 上执行安装后再重跑："
  echo "  sudo apt update && sudo apt install -y ros-noetic-turtlebot3-navigation ros-noetic-map-server ros-noetic-amcl ros-noetic-move-base ros-noetic-dwa-local-planner"
  exit 1
fi

echo "  ROS_MASTER_URI   : $ROS_MASTER_URI"
echo "  ROS_HOSTNAME     : $ROS_HOSTNAME"
echo "  TURTLEBOT3_MODEL : $TURTLEBOT3_MODEL"
echo "  地图 yaml        : $MAP_FILE"
echo "  地图图像         : $IMG_PATH"
echo "  [OK] 环境、地图与 turtlebot3_navigation 检查通过"

ROSCORE_PID=""
REMOTE_STARTED=0
cleanup() {
  echo ""
  echo "正在清理本次脚本启动的进程..."
  if [[ "$REMOTE_STARTED" -eq 1 ]]; then
    ssh -o BatchMode=yes -o ConnectTimeout=3 "${TB3_USER}@${TB3_IP}" \
      "pkill -INT -f turtlebot3_robot.launch || true" >/dev/null 2>&1 || true
    echo "  [OK] 已通知树莓派停止 turtlebot3_robot.launch"
  fi
  if [[ -n "$ROSCORE_PID" ]] && kill -0 "$ROSCORE_PID" 2>/dev/null; then
    kill -INT "$ROSCORE_PID" 2>/dev/null || true
    wait "$ROSCORE_PID" 2>/dev/null || true
    echo "  [OK] 已停止本脚本启动的 roscore"
  fi
}
trap cleanup EXIT INT TERM

echo ""
echo "========================================================"
echo "  第 2 步：启动 / 检测 roscore"
echo "========================================================"
if rosnode list >/dev/null 2>&1; then
  echo "  [OK] 检测到已有 roscore 在运行，直接复用"
else
  roscore >/tmp/tb3_nav_roscore.log 2>&1 &
  ROSCORE_PID=$!
  echo "  已启动 roscore (PID=$ROSCORE_PID)，日志：/tmp/tb3_nav_roscore.log"
  MASTER_READY=0
  for _ in $(seq 1 20); do
    if ! kill -0 "$ROSCORE_PID" 2>/dev/null; then
      echo "[错误] roscore 启动失败，日志如下："
      cat /tmp/tb3_nav_roscore.log
      exit 1
    fi
    if rosnode list >/dev/null 2>&1; then
      MASTER_READY=1
      break
    fi
    sleep 0.5
  done
  if [[ "$MASTER_READY" -ne 1 ]]; then
    echo "[错误] 等待 roscore 就绪超时，请检查 /tmp/tb3_nav_roscore.log"
    exit 1
  fi
  echo "  [OK] roscore 已就绪"
fi

echo ""
echo "========================================================"
echo "  第 3 步：等待机器人端（/scan 与 /odom）上线"
echo "========================================================"
has_robot_topics() {
  local topics
  topics="$(rostopic list 2>/dev/null || true)"
  grep -qx "/scan" <<< "$topics" && grep -qx "/odom" <<< "$topics"
}

if has_robot_topics; then
  echo "  [OK] 已检测到 /scan 和 /odom，机器人端已上线"
else
  if [[ "$AUTO_SSH_ROBOT" -eq 1 ]]; then
    if ssh -o BatchMode=yes -o ConnectTimeout=3 "${TB3_USER}@${TB3_IP}" "echo OK" >/dev/null 2>&1; then
      echo "  通过免密 SSH 在树莓派后台启动 turtlebot3_robot.launch ..."
      ssh -o BatchMode=yes "${TB3_USER}@${TB3_IP}" \
        "nohup bash -ic 'roslaunch turtlebot3_bringup turtlebot3_robot.launch' > /tmp/tb3_robot_nav.log 2>&1 < /dev/null &"
      REMOTE_STARTED=1
    else
      echo "  [提示] 未配置免密 SSH，请在你已打开的树莓派 SSH 终端手动运行下面命令。"
    fi
  fi

  if ! has_robot_topics; then
    echo "  请在【已连接树莓派的 SSH 终端】中执行："
    echo ""
    echo "    roslaunch turtlebot3_bringup turtlebot3_robot.launch"
    echo ""
    echo "  （若提示找不到 ROS_MASTER_URI 或需重载环境，先执行 source ~/.bashrc）"
    echo "  脚本正在自动等待 /scan 和 /odom 出现...（按 Ctrl+C 取消）"
    while ! has_robot_topics; do
      sleep 1
    done
    echo "  [OK] 检测到 /scan 和 /odom 已上线！"
  fi
fi

# 简单验证数据是否真的能跨网收到（排查 ufw 防火墙）
if ! timeout 6 rostopic echo -n 1 /odom >/dev/null 2>&1; then
  echo "  [警告] 已看到 /odom 话题名，但 6 秒内未收到数据！"
  echo "         常见原因：PC 端防火墙拦截。若等下 RViz 无激光点，请尝试：sudo ufw disable"
else
  echo "  [OK] 已成功收到跨机 /odom 数据"
fi

if ! timeout 6 rostopic echo -n 1 /scan >/dev/null 2>&1; then
  echo "  [警告] 6 秒内未收到 /scan 雷达数据，请确认树莓派雷达已转动且未报错。"
else
  echo "  [OK] 已成功收到跨机 /scan 数据"
fi

echo ""
echo "========================================================"
echo "  第 4 步：启动 TurtleBot3 导航与 RViz"
echo "========================================================"
echo "  操作提示："
echo "    1. 确认小车已放在地面上，周围无跌落风险；"
echo "    2. RViz 打开后，先点击顶部【2D Pose Estimate】，"
echo "       按小车在场地中的实际位置和朝向拖动绿色箭头对齐；"
echo "    3. 再点击顶部【2D Nav Goal】，在地图上点击/拖动目标点即可自动导航；"
echo "    4. 按 Ctrl+C 退出导航（会自动关闭本脚本启动的 roscore）。"
echo ""

roslaunch turtlebot3_navigation turtlebot3_navigation.launch map_file:="$MAP_FILE"
