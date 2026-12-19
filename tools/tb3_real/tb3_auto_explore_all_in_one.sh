#!/usr/bin/env bash
# TurtleBot3 (30cm 正方体) auto_explore 实机一体化总控脚本（Ubuntu 20.04 + ROS Noetic PC 端）
#
# 功能：
#   setup : 解压 auto_explore_tb3_30cm.tar.gz -> 装依赖 -> catkin_make -> 写 ~/.bashrc -> 跑单元测试
#   run   : 校时 -> 冲突检查 -> 起 roscore -> 等树莓派上线 -> 查电池/雷达 -> 起探索+RViz -> check_setup 自检 -> 确认后启动探索
#   all   : 自动判断是否需要 setup（压缩包变化或未编译时自动执行），然后直接进入 run（默认）
#
# 用法：
#   chmod +x tb3_auto_explore_all_in_one.sh
#   ./tb3_auto_explore_all_in_one.sh                       # 默认 all：首次自动部署并运行（限时 120s）
#   ./tb3_auto_explore_all_in_one.sh setup                 # 只部署/编译
#   ./tb3_auto_explore_all_in_one.sh run                   # 只运行
#
# 常用选项：
#   --time-limit 180          探索限时秒数（含返航，0=不限时，默认 120）
#   --strategy utility|tour   探索策略（开阔小场用 utility，多隔断用 tour，默认 tour）
#   --model waffle_pi|burger  覆盖 URDF 模型（默认读取 ~/.bashrc 的 TURTLEBOT3_MODEL）
#   --reference-area 20       场地可通行面积 m^2（>0 时 CSV 增加覆盖率百分比）
#   --save-prefix ~/xxx       最终地图保存前缀（默认 ~/explore_logs/real_test）
#   --tb3-ip 192.168.43.74    树莓派 IP（默认 192.168.43.74，仅 --ssh-robot / 提示用）
#   --tb3-user attb3          树莓派用户（默认 attb3）
#   --archive /path/to.tar.gz 指定压缩包路径（默认同目录 auto_explore_tb3_30cm.tar.gz）
#   --force-setup             强制重新解压与编译
#   --with-sim                setup 时额外安装 Gazebo 仿真包
#   --no-ntp                  跳过 PC 端 ntpdate 校时
#   --no-rviz                 不启动 RViz
#   --ssh-robot               若已配免密 SSH，自动在树莓派关省电并后台启动 bringup
#   --auto-start              跳过人工确认回车，自检完成后直接启动探索（请确保场地安全）

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ARCHIVE="${ARCHIVE:-${SCRIPT_DIR}/auto_explore_tb3_30cm.tar.gz}"
WS_DIR="$HOME/explore_ws"
STAMP_FILE="$HOME/.explore_ws_pkg.sha256"

MODE="all"
TIME_LIMIT="120"
STRATEGY="tour"
MODEL_OVERRIDE=""
REF_AREA="0.0"
SAVE_PREFIX="$HOME/explore_logs/real_test"
TB3_IP="192.168.43.74"
TB3_USER="attb3"
FORCE_SETUP=0
WITH_SIM=0
DO_NTP=1
USE_RVIZ=true
SSH_ROBOT=0
AUTO_START=0

usage() {
  sed -n '2,29p' "$0" | sed 's/^# \{0,1\}//'
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    all|setup|run)
      MODE="$1"; shift ;;
    --time-limit)
      TIME_LIMIT="$2"; shift 2 ;;
    --strategy)
      STRATEGY="$2"; shift 2 ;;
    --model)
      MODEL_OVERRIDE="$2"; shift 2 ;;
    --reference-area)
      REF_AREA="$2"; shift 2 ;;
    --save-prefix)
      SAVE_PREFIX="${2/#\~/$HOME}"; shift 2 ;;
    --tb3-ip)
      TB3_IP="$2"; shift 2 ;;
    --tb3-user)
      TB3_USER="$2"; shift 2 ;;
    --archive)
      ARCHIVE="${2/#\~/$HOME}"; shift 2 ;;
    --force-setup)
      FORCE_SETUP=1; shift ;;
    --with-sim)
      WITH_SIM=1; shift ;;
    --no-ntp)
      DO_NTP=0; shift ;;
    --no-rviz)
      USE_RVIZ=false; shift ;;
    --ssh-robot)
      SSH_ROBOT=1; shift ;;
    --auto-start)
      AUTO_START=1; shift ;;
    -h|--help)
      usage; exit 0 ;;
    *)
      echo "[错误] 未知参数：$1"
      usage
      exit 1 ;;
  esac
done

if [[ ! "$STRATEGY" =~ ^(tour|utility|greedy|nearest)$ ]]; then
  echo "[错误] 无效策略：$STRATEGY（可选：tour / utility / greedy / nearest）"
  exit 1
fi
if [[ -n "$MODEL_OVERRIDE" && ! "$MODEL_OVERRIDE" =~ ^(burger|waffle|waffle_pi)$ ]]; then
  echo "[错误] 无效模型：$MODEL_OVERRIDE（可选：burger / waffle / waffle_pi）"
  exit 1
fi

check_noetic_host() {
  if [[ ! -f /opt/ros/noetic/setup.bash ]]; then
    echo "[错误] 未找到 /opt/ros/noetic/setup.bash，请在 Ubuntu 20.04（ROS Noetic）上运行。"
    exit 1
  fi
}

calc_sha256() {
  if command -v sha256sum >/dev/null 2>&1; then
    sha256sum "$1" | awk '{print $1}'
  else
    echo ""
  fi
}

do_setup() {
  echo "========================================================"
  echo "  [SETUP] 部署并编译 auto_explore（30cm 实机优化版）"
  echo "========================================================"
  check_noetic_host

  local codename
  codename="$(lsb_release -cs 2>/dev/null || echo unknown)"
  if [[ "$codename" != "focal" ]]; then
    echo "[警告] 当前系统代号为 ${codename}（预期 focal / Ubuntu 20.04），尝试继续。"
  fi

  if [[ ! -f "$ARCHIVE" ]]; then
    echo "[错误] 找不到压缩包：$ARCHIVE"
    echo "请将 auto_explore_tb3_30cm.tar.gz 与本脚本放在同一目录，或通过 --archive 指定。"
    exit 1
  fi

  if [[ -d "$WS_DIR" ]]; then
    local backup="${WS_DIR}.bak.$(date +%Y%m%d_%H%M%S)"
    mv "$WS_DIR" "$backup"
    echo "  [提示] 已将旧工作空间备份到：$backup"
  fi

  tar -xzf "$ARCHIVE" -C "$HOME"
  if [[ ! -d "$WS_DIR/src/auto_explore" ]]; then
    echo "[错误] 解压后未找到 $WS_DIR/src/auto_explore，请确认压缩包完整。"
    exit 1
  fi
  echo "  [OK] 已解压到 $WS_DIR"

  echo "  正在安装 ROS Noetic 与 Python 依赖..."
  sudo apt-get update
  sudo apt-get install -y \
    ntpdate \
    ros-noetic-slam-toolbox \
    ros-noetic-move-base \
    ros-noetic-global-planner \
    ros-noetic-dwa-local-planner \
    ros-noetic-map-server \
    ros-noetic-tf2-ros \
    ros-noetic-rviz \
    ros-noetic-explore-lite \
    ros-noetic-teleop-twist-keyboard \
    ros-noetic-turtlebot3-bringup \
    ros-noetic-turtlebot3-description \
    python3-numpy \
    python3-scipy \
    python3-matplotlib \
    python3-pytest \
    python3-nose

  if [[ "$WITH_SIM" -eq 1 ]]; then
    sudo apt-get install -y ros-noetic-turtlebot3 ros-noetic-turtlebot3-simulations || \
      echo "  [警告] Gazebo 仿真包安装失败，不影响实机运行。"
  fi

  chmod +x "$WS_DIR"/src/auto_explore/scripts/*.py
  chmod +x "$WS_DIR"/setup_ubuntu.sh 2>/dev/null || true

  set +u
  source /opt/ros/noetic/setup.bash
  set -u

  (cd "$WS_DIR" && catkin_make -DCMAKE_BUILD_TYPE=Release)
  echo "  [OK] catkin_make 编译完成"

  # 幂等写入 ~/.bashrc（不影响 TB3_NETWORK_SETUP）
  local bashrc="$HOME/.bashrc"
  touch "$bashrc"
  local tmp_rc
  tmp_rc="$(mktemp)"
  awk '
    /^# >>> AUTO_EXPLORE_WS >>>$/ { in_block = 1; next }
    /^# <<< AUTO_EXPLORE_WS <<<$/ { in_block = 0; next }
    in_block { next }
    { print $0 }
  ' "$bashrc" > "$tmp_rc"
  cat >> "$tmp_rc" <<EOF

# >>> AUTO_EXPLORE_WS >>>
if [ -f "$WS_DIR/devel/setup.bash" ]; then
  source "$WS_DIR/devel/setup.bash"
fi
# <<< AUTO_EXPLORE_WS <<<
EOF
  mv "$tmp_rc" "$bashrc"

  set +u
  source "$WS_DIR/devel/setup.bash"
  set -u

  python3 -m pytest "$WS_DIR/src/auto_explore/test"

  local hash
  hash="$(calc_sha256 "$ARCHIVE")"
  if [[ -n "$hash" ]]; then
    echo "$hash" > "$STAMP_FILE"
  fi
  echo "  [OK] 部署与单元测试全部通过！（下次新终端会自动 source devel/setup.bash）"
}

load_ros_env() {
  check_noetic_host
  if [[ ! -f "$WS_DIR/devel/setup.bash" ]]; then
    echo "[错误] 尚未编译 $WS_DIR，请先执行：$0 setup"
    exit 1
  fi
  set +u
  source /opt/ros/noetic/setup.bash
  source "$WS_DIR/devel/setup.bash"
  set -u

  # 非交互脚本里 source ~/.bashrc 会提前 return，因此直接提取 TB3_NETWORK_SETUP 托管块
  if [[ -f "$HOME/.bashrc" ]]; then
    eval "$(awk '
      /^# >>> TB3_NETWORK_SETUP >>>$/ { in_block = 1; next }
      /^# <<< TB3_NETWORK_SETUP <<<$/ { in_block = 0; next }
      in_block && /^export (ROS_MASTER_URI|ROS_HOSTNAME|ROS_IP|TURTLEBOT3_MODEL)=/ { print }
    ' "$HOME/.bashrc")"
  fi

  if [[ -n "$MODEL_OVERRIDE" ]]; then
    export TURTLEBOT3_MODEL="$MODEL_OVERRIDE"
  fi
  export TURTLEBOT3_MODEL="${TURTLEBOT3_MODEL:-waffle_pi}"

  if [[ -z "${ROS_MASTER_URI:-}" || -z "${ROS_HOSTNAME:-}" ]]; then
    echo "[错误] 未在 ~/.bashrc 的 TB3_NETWORK_SETUP 块或环境变量中找到 ROS_MASTER_URI / ROS_HOSTNAME。"
    echo "请先运行 setup_tb3_network.sh 完成双机网络配置。"
    exit 1
  fi
}

ROSCORE_PID=""
LAUNCH_PID=""
REMOTE_STARTED=0

cleanup() {
  set +e
  echo ""
  echo "正在安全停止本次脚本启动的 ROS 进程..."
  if [[ -n "$LAUNCH_PID" ]] && kill -0 "$LAUNCH_PID" 2>/dev/null; then
    kill -INT "$LAUNCH_PID" 2>/dev/null || true
    for _ in $(seq 1 10); do
      kill -0 "$LAUNCH_PID" 2>/dev/null || break
      sleep 0.5
    done
    kill "$LAUNCH_PID" 2>/dev/null || true
    echo "  [OK] 已停止 explore_turtlebot3_real.launch"
  fi
  if [[ "$REMOTE_STARTED" -eq 1 ]]; then
    ssh -o BatchMode=yes -o ConnectTimeout=3 "${TB3_USER}@${TB3_IP}" \
      "pkill -INT -f turtlebot3_robot.launch || true" >/dev/null 2>&1 || true
    echo "  [OK] 已通知树莓派停止 turtlebot3_robot.launch"
  fi
  if [[ -n "$ROSCORE_PID" ]] && kill -0 "$ROSCORE_PID" 2>/dev/null; then
    kill -INT "$ROSCORE_PID" 2>/dev/null || true
    wait "$ROSCORE_PID" 2>/dev/null || true
    echo "  [OK] 已停止本次启动的 roscore"
  fi
}

has_robot_topics() {
  local topics
  topics="$(rostopic list 2>/dev/null || true)"
  grep -qx "/scan" <<< "$topics" && grep -qx "/odom" <<< "$topics"
}

do_run() {
  load_ros_env
  mkdir -p "$HOME/explore_logs" "$(dirname "$SAVE_PREFIX")"
  trap cleanup EXIT INT TERM

  echo ""
  echo "========================================================"
  echo "  [RUN 1/6] 环境检查与 PC 端校时"
  echo "========================================================"
  echo "  ROS_MASTER_URI   : $ROS_MASTER_URI"
  echo "  ROS_HOSTNAME     : $ROS_HOSTNAME"
  echo "  TURTLEBOT3_MODEL : $TURTLEBOT3_MODEL"
  echo "  strategy         : $STRATEGY"
  echo "  time_limit       : ${TIME_LIMIT}s"
  echo "  save_map_prefix  : $SAVE_PREFIX"

  if [[ "$DO_NTP" -eq 1 ]] && command -v ntpdate >/dev/null 2>&1; then
    echo "  正在执行 PC 端校时 (ntpdate)..."
    sudo ntpdate -u ntp.ubuntu.com || echo "  [警告] ntpdate 校时失败，请确认外网连通（或加 --no-ntp 跳过）"
  fi

  if command -v ufw >/dev/null 2>&1; then
    local ufw_state
    ufw_state="$(sudo -n ufw status 2>/dev/null | head -n 1 || true)"
    if echo "$ufw_state" | grep -qi "active"; then
      echo "  [警告] ufw 防火墙已开启，如收不到跨机 /scan 或 /odom 请执行：sudo ufw disable"
    fi
  fi

  echo ""
  echo "========================================================"
  echo "  [RUN 2/6] 启动 / 检测 roscore 并检查节点冲突"
  echo "========================================================"
  if rosnode list >/dev/null 2>&1; then
    echo "  [OK] 检测到已有 roscore 在运行，复用"
    local nodes
    nodes="$(rosnode list 2>/dev/null || true)"
    for bad in /amcl /turtlebot3_slam_gmapping /slam_toolbox /move_base /explore_server; do
      if grep -qx "$bad" <<< "$nodes"; then
        echo "[错误] 检测到旧节点仍在运行：$bad"
        echo "请先在对应终端按 Ctrl+C 关掉之前的 gmapping / turtlebot3_navigation / 探索进程，再重跑本脚本。"
        exit 1
      fi
    done
  else
    roscore >/tmp/tb3_explore_roscore.log 2>&1 &
    ROSCORE_PID=$!
    echo "  已启动 roscore (PID=$ROSCORE_PID)，日志：/tmp/tb3_explore_roscore.log"
    local ready=0
    for _ in $(seq 1 20); do
      if ! kill -0 "$ROSCORE_PID" 2>/dev/null; then
        echo "[错误] roscore 启动失败："
        cat /tmp/tb3_explore_roscore.log
        exit 1
      fi
      if rosnode list >/dev/null 2>&1; then
        ready=1; break
      fi
      sleep 0.5
    done
    if [[ "$ready" -ne 1 ]]; then
      echo "[错误] 等待 roscore 就绪超时"
      exit 1
    fi
    echo "  [OK] roscore 已就绪"
  fi

  echo ""
  echo "========================================================"
  echo "  [RUN 3/6] 等待树莓派端（/scan 与 /odom）上线"
  echo "========================================================"
  if has_robot_topics; then
    echo "  [OK] 已检测到 /scan 与 /odom"
  else
    if [[ "$SSH_ROBOT" -eq 1 ]]; then
      if ssh -o BatchMode=yes -o ConnectTimeout=3 "${TB3_USER}@${TB3_IP}" "echo OK" >/dev/null 2>&1; then
        echo "  通过免密 SSH 在树莓派关闭 Wi-Fi 省电并启动 turtlebot3_robot.launch ..."
        ssh -o BatchMode=yes "${TB3_USER}@${TB3_IP}" \
          "sudo -n iw dev wlan0 set power_save off 2>/dev/null || true; nohup bash -ic 'roslaunch turtlebot3_bringup turtlebot3_robot.launch' > /tmp/tb3_robot_explore.log 2>&1 < /dev/null &"
        REMOTE_STARTED=1
      else
        echo "  [提示] 未配置免密 SSH，请在你打开的树莓派 SSH 终端手动运行下面命令。"
      fi
    fi

    if ! has_robot_topics; then
      echo "  请在【树莓派 SSH 终端】依次执行："
      echo ""
      echo "    sudo iw dev wlan0 set power_save off"
      echo "    roslaunch turtlebot3_bringup turtlebot3_robot.launch"
      echo ""
      echo "  正在自动等待 /scan 和 /odom 出现...（按 Ctrl+C 取消）"
      while ! has_robot_topics; do
        sleep 1
      done
      echo "  [OK] /scan 与 /odom 已上线！"
    fi
  fi

  echo ""
  echo "========================================================"
  echo "  [RUN 4/6] 安全检查（电池电压 / 力矩 / 雷达自遮挡）"
  echo "========================================================"
  local batt_info
  batt_info="$(python3 - <<'PY' || true
import rospy
from turtlebot3_msgs.msg import SensorState
try:
    rospy.init_node("tb3_preflight_batt", anonymous=True, disable_signals=True)
    m = rospy.wait_for_message("/sensor_state", SensorState, timeout=5.0)
    print("%.2f %s" % (m.battery, "True" if m.torque else "False"))
except Exception:
    print("UNKNOWN UNKNOWN")
PY
)"
  local batt_v torque_ok
  batt_v="$(awk '{print $1}' <<< "$batt_info")"
  torque_ok="$(awk '{print $2}' <<< "$batt_info")"
  echo "  电池电压 : ${batt_v} V"
  echo "  电机力矩 : ${torque_ok}"

  if [[ "$batt_v" != "UNKNOWN" ]]; then
    local low_batt
    low_batt="$(python3 -c "print(1 if float('$batt_v') < 11.2 else 0)" 2>/dev/null || echo 0)"
    if [[ "$low_batt" -eq 1 ]]; then
      echo "  [警告] 电池电压低于 11.2 V！继续跑可能触发欠压保护、损坏电池或重启树莓派！"
      if [[ "$AUTO_START" -eq 0 ]]; then
        read -r -p "  仍要继续测试吗？(强烈建议先充电) [y/N]: " ans
        if [[ ! "$ans" =~ ^[yY]$ ]]; then
          echo "  已安全取消，请先充电后再运行。"
          exit 0
        fi
      fi
    fi
  fi
  if [[ "$torque_ok" = "False" ]]; then
    echo "  [警告] 当前电机力矩为 False（未上力矩），小车可能不动！"
  fi

  python3 - <<'PY' || true
import rospy
from sensor_msgs.msg import LaserScan
try:
    rospy.init_node("tb3_preflight_scan", anonymous=True, disable_signals=True)
    m = rospy.wait_for_message("/scan", LaserScan, timeout=6.0)
    vals = sorted(r for r in m.ranges if m.range_min < r < m.range_max)
    close = [r for r in vals if r < 0.22]
    nearest = "%.3f m" % vals[0] if vals else "无有效点"
    print("  雷达 /scan: frame=%s, 有效束=%d/%d, 最近点=%s, <0.22m点数=%d"
          % (m.header.frame_id, len(vals), len(m.ranges), nearest, len(close)))
    if len(close) >= 5:
        print("  [警告] 发现 %d 个 <0.22m 近点，可能扫到了 30cm 车身/柱子或墙太近！" % len(close))
except Exception as e:
    print("  [警告] 6s 内未收到 /scan 实际数据（排查 ufw 防火墙或雷达报错）：%s" % e)
PY

  echo ""
  echo "========================================================"
  echo "  [RUN 5/6] 启动 explore_turtlebot3_real.launch 并自检"
  echo "========================================================"
  roslaunch auto_explore explore_turtlebot3_real.launch \
    model:="$TURTLEBOT3_MODEL" \
    max_laser_range:=3.5 \
    strategy:="$STRATEGY" \
    reference_area:="$REF_AREA" \
    rviz:="$USE_RVIZ" \
    >/tmp/tb3_explore_launch.log 2>&1 &
  LAUNCH_PID=$!
  echo "  已启动 explore_turtlebot3_real.launch (PID=$LAUNCH_PID)，日志：/tmp/tb3_explore_launch.log"

  echo "  等待 slam_toolbox、move_base、explore_server 就绪（最多 35 秒）..."
  local stack_ok=0
  for i in $(seq 1 35); do
    if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
      echo "[错误] explore_turtlebot3_real.launch 提前退出，日志最后 40 行："
      tail -n 40 /tmp/tb3_explore_launch.log
      exit 1
    fi
    local cur_nodes cur_topics
    cur_nodes="$(rosnode list 2>/dev/null || true)"
    cur_topics="$(rostopic list 2>/dev/null || true)"
    if grep -qx "/move_base" <<< "$cur_nodes" \
      && grep -qx "/explore_server" <<< "$cur_nodes" \
      && grep -qx "/map" <<< "$cur_topics"; then
      stack_ok=1
      echo "  [OK] 核心节点与 /map 已就绪（用时 ${i}s）"
      break
    fi
    sleep 1
  done
  if [[ "$stack_ok" -ne 1 ]]; then
    echo "  [警告] 等待超时，查看 /tmp/tb3_explore_launch.log 最后 25 行："
    tail -n 25 /tmp/tb3_explore_launch.log
  fi

  echo ""
  echo "--- 运行 check_setup.py _full:=true ---"
  rosrun auto_explore check_setup.py _full:=true || true

  echo ""
  echo "========================================================"
  echo "  [RUN 6/6] 准备开始自主探索建图"
  echo "========================================================"
  echo "  日志与逐帧地图将保存到：~/explore_logs/real_<时间>/"
  echo "  最终地图将保存到：${SAVE_PREFIX}.pgm / .yaml / .png"
  echo "  完整启动日志：/tmp/tb3_explore_launch.log"
  echo ""

  if [[ "$AUTO_START" -eq 0 ]]; then
    echo "  请确认以下 3 项再按【回车】开始（按 Ctrl+C 取消）："
    echo "    1. 小车在地面上，四周至少 0.5 m 无障碍；"
    echo "    2. RViz 中已看到初始地图与激光点（若无画面请检查 /tmp/tb3_explore_launch.log）；"
    echo "    3. 人守在车旁，随时准备 Ctrl+C 停车或拿起小车/断电。"
    read -r -p "  >>> 按回车启动 start_explore.py（限时 ${TIME_LIMIT}s，完成后自动返航）... " _
  fi

  rosrun auto_explore start_explore.py \
    _time_limit:="$TIME_LIMIT" \
    _return_home:=true \
    _save_map_prefix:="$SAVE_PREFIX"

  echo ""
  echo "探索任务已结束！按 Ctrl+C 退出（并自动关闭 RViz / slam_toolbox / roscore）..."
  wait "$LAUNCH_PID" || true
}

case "$MODE" in
  setup)
    do_setup
    ;;
  run)
    do_run
    ;;
  all)
    NEED_SETUP=0
    if [[ "$FORCE_SETUP" -eq 1 ]] || [[ ! -f "$WS_DIR/devel/setup.bash" ]]; then
      NEED_SETUP=1
    elif [[ -f "$ARCHIVE" ]]; then
      CUR_HASH="$(calc_sha256 "$ARCHIVE")"
      OLD_HASH="$(cat "$STAMP_FILE" 2>/dev/null || echo "")"
      if [[ -n "$CUR_HASH" && "$CUR_HASH" != "$OLD_HASH" ]]; then
        echo "[提示] 检测到新版压缩包，将自动重新部署编译..."
        NEED_SETUP=1
      fi
    fi
    if [[ "$NEED_SETUP" -eq 1 ]]; then
      do_setup
    else
      echo "[OK] 检测到 $WS_DIR 已是当前压缩包版本，跳过重复编译（如需重装可加 --force-setup）"
    fi
    do_run
    ;;
esac
