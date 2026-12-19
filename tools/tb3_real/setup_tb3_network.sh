#!/usr/bin/env bash
# 自动完成 TurtleBot3 跨机网络配置的前三步：
#   1. 自动检测 Ubuntu 20.04 PC 端主机名与同网段 IP，并测试与树莓派的连通性
#   2. 配置 PC 端 /etc/hosts 和 ~/.bashrc（幂等更新、自动备份），检查 ufw 防火墙
#   3. 通过一次交互式 SSH 登录树莓派，启用 ssh 开机自启、更新 /etc/hosts 与 ~/.bashrc、必要时校时并打印自检信息
#
# 用法：
#   chmod +x setup_tb3_network.sh
#   ./setup_tb3_network.sh                          # 默认：树莓派 IP=192.168.43.74，模型=waffle_pi
#   ./setup_tb3_network.sh 192.168.43.xx            # 指定树莓派新 IP
#   ./setup_tb3_network.sh 192.168.43.xx burger     # 指定树莓派 IP 与型号（burger / waffle / waffle_pi）
#
# 可选环境变量：TB3_USER (默认 attb3)、TB3_HOST (默认 attb3-desktop)、PC_IP (默认自动探测)

set -euo pipefail

TB3_IP="${1:-192.168.43.74}"
TB3_MODEL="${2:-waffle_pi}"
TB3_USER="${TB3_USER:-attb3}"
TB3_HOST="${TB3_HOST:-attb3-desktop}"

if [[ ! "$TB3_MODEL" =~ ^(burger|waffle|waffle_pi)$ ]]; then
  echo "[错误] 不支持的 TURTLEBOT3_MODEL: $TB3_MODEL（可选：burger / waffle / waffle_pi）"
  exit 1
fi

echo "========================================================"
echo "  第 1 步：检测 PC 端信息并验证与树莓派的连通性"
echo "========================================================"
PC_HOST="$(hostname)"

if [[ -z "${PC_IP:-}" ]]; then
  PC_IP="$(ip route get "$TB3_IP" 2>/dev/null | awk '{for(i=1;i<=NF;i++) if($i=="src"){print $(i+1); exit}}' || true)"
fi
if [[ -z "${PC_IP:-}" ]]; then
  PC_IP="$(hostname -I 2>/dev/null | awk '{print $1}' || true)"
fi

if [[ -z "${PC_IP:-}" ]]; then
  echo "[错误] 未能自动获取本机 IP，请检查 Wi-Fi 连接，或手动指定：PC_IP=你的IP ./setup_tb3_network.sh $TB3_IP $TB3_MODEL"
  exit 1
fi

echo "  PC 主机名   : $PC_HOST"
echo "  PC IP       : $PC_IP"
echo "  树莓派用户  : $TB3_USER"
echo "  树莓派主机名: $TB3_HOST"
echo "  树莓派 IP   : $TB3_IP"
echo "  小车模型    : $TB3_MODEL"

if ! ping -c 3 -W 3 "$TB3_IP" >/dev/null 2>&1; then
  echo "[错误] 无法 ping 通树莓派 ($TB3_IP)。"
  echo "请确认："
  echo "  1) 本机与树莓派连在同一个手机热点 / 路由器下；"
  echo "  2) 若树莓派 IP 已变化，请传入新 IP：./setup_tb3_network.sh <新IP> $TB3_MODEL"
  exit 1
fi
echo "  [OK] ping $TB3_IP 成功"

echo ""
echo "========================================================"
echo "  第 2 步：配置 PC 端 (/etc/hosts & ~/.bashrc)"
echo "========================================================"
# 备份 /etc/hosts（仅首次）
if [[ ! -f /etc/hosts.bak.tb3 ]]; then
  sudo cp /etc/hosts /etc/hosts.bak.tb3
  echo "  [OK] 已备份 /etc/hosts -> /etc/hosts.bak.tb3"
fi

# 幂等更新 /etc/hosts 中的树莓派条目
TMP_HOSTS="$(mktemp)"
awk -v host="$TB3_HOST" '
  {
    skip = 0
    for (i = 2; i <= NF; i++) {
      if ($i == host) { skip = 1; break }
    }
    if (!skip) print $0
  }
' /etc/hosts > "$TMP_HOSTS"
printf "%s\t%s\n" "$TB3_IP" "$TB3_HOST" >> "$TMP_HOSTS"
sudo tee /etc/hosts < "$TMP_HOSTS" >/dev/null
rm -f "$TMP_HOSTS"
echo "  [OK] 已更新 PC 端 /etc/hosts：$TB3_IP  $TB3_HOST"

# 备份并幂等更新 ~/.bashrc
BASHRC="$HOME/.bashrc"
touch "$BASHRC"
BACKUP_RC="$HOME/.bashrc.bak.$(date +%Y%m%d_%H%M%S)"
cp "$BASHRC" "$BACKUP_RC"

TMP_RC="$(mktemp)"
awk '
  /^# >>> TB3_NETWORK_SETUP >>>$/ { in_block = 1; next }
  /^# <<< TB3_NETWORK_SETUP <<<$/ { in_block = 0; next }
  in_block { next }
  /^[[:space:]]*export[[:space:]]+(ROS_MASTER_URI|ROS_HOSTNAME|ROS_IP|TURTLEBOT3_MODEL)=/ {
    print "# [old] " $0
    next
  }
  { print $0 }
' "$BASHRC" > "$TMP_RC"

cat >> "$TMP_RC" <<EOF

# >>> TB3_NETWORK_SETUP >>>
export ROS_MASTER_URI=http://${PC_IP}:11311
export ROS_HOSTNAME=${PC_IP}
export TURTLEBOT3_MODEL=${TB3_MODEL}
# <<< TB3_NETWORK_SETUP <<<
EOF

mv "$TMP_RC" "$BASHRC"
echo "  [OK] 已备份 ~/.bashrc -> $BACKUP_RC"
echo "  [OK] 已更新 PC 端 ~/.bashrc："
echo "       ROS_MASTER_URI=http://${PC_IP}:11311"
echo "       ROS_HOSTNAME=${PC_IP}"
echo "       TURTLEBOT3_MODEL=${TB3_MODEL}"

# 检查防火墙状态
if command -v ufw >/dev/null 2>&1; then
  UFW_STATUS="$(sudo ufw status 2>/dev/null | head -n 1 || true)"
  echo "  [检查] 防火墙状态: ${UFW_STATUS:-未知}"
  if echo "$UFW_STATUS" | grep -qi "active"; then
    echo "  [警告] ufw 防火墙当前已开启！若后面 ROS 跨机收不到 /scan 或 /odom，请执行：sudo ufw disable"
  fi
fi

echo ""
echo "========================================================"
echo "  第 3 步：通过 SSH 配置树莓派 (${TB3_USER}@${TB3_IP})"
echo "  （将提示输入树莓派 SSH 登录密码与 sudo 密码）"
echo "========================================================"

read -r -d '' REMOTE_SCRIPT <<EOF || true
#!/usr/bin/env bash
set -euo pipefail

PC_IP="${PC_IP}"
PC_HOST="${PC_HOST}"
TB3_IP="${TB3_IP}"
TB3_MODEL="${TB3_MODEL}"

echo "--- [树莓派] 1/4 开启 SSH 开机自启 ---"
sudo systemctl enable ssh >/dev/null 2>&1 || sudo systemctl enable ssh
echo "  [OK] ssh is-enabled: \$(systemctl is-enabled ssh || true)"

echo "--- [树莓派] 2/4 更新 /etc/hosts ---"
if [[ ! -f /etc/hosts.bak.tb3 ]]; then
  sudo cp /etc/hosts /etc/hosts.bak.tb3
fi
TMP_HOSTS="\$(mktemp)"
awk -v host="\$PC_HOST" '
  {
    skip = 0
    for (i = 2; i <= NF; i++) {
      if (\$i == host) { skip = 1; break }
    }
    if (!skip) print \$0
  }
' /etc/hosts > "\$TMP_HOSTS"
printf "%s\t%s\n" "\$PC_IP" "\$PC_HOST" >> "\$TMP_HOSTS"
sudo tee /etc/hosts < "\$TMP_HOSTS" >/dev/null
rm -f "\$TMP_HOSTS"
echo "  [OK] 已写入: \$PC_IP  \$PC_HOST"

echo "--- [树莓派] 3/4 更新 ~/.bashrc ---"
BASHRC="\$HOME/.bashrc"
touch "\$BASHRC"
cp "\$BASHRC" "\$HOME/.bashrc.bak.\$(date +%Y%m%d_%H%M%S)"
TMP_RC="\$(mktemp)"
awk '
  /^# >>> TB3_NETWORK_SETUP >>>$/ { in_block = 1; next }
  /^# <<< TB3_NETWORK_SETUP <<<$/ { in_block = 0; next }
  in_block { next }
  /^[[:space:]]*export[[:space:]]+(ROS_MASTER_URI|ROS_HOSTNAME|ROS_IP|TURTLEBOT3_MODEL)=/ {
    print "# [old] " \$0
    next
  }
  { print \$0 }
' "\$BASHRC" > "\$TMP_RC"

cat >> "\$TMP_RC" <<INNER_EOF

# >>> TB3_NETWORK_SETUP >>>
export ROS_MASTER_URI=http://\${PC_IP}:11311
export ROS_HOSTNAME=\${TB3_IP}
export TURTLEBOT3_MODEL=\${TB3_MODEL}
# <<< TB3_NETWORK_SETUP <<<
INNER_EOF

mv "\$TMP_RC" "\$BASHRC"
echo "  [OK] 已更新树莓派 ~/.bashrc："
echo "       ROS_MASTER_URI=http://\${PC_IP}:11311"
echo "       ROS_HOSTNAME=\${TB3_IP}"
echo "       TURTLEBOT3_MODEL=\${TB3_MODEL}"

echo "--- [树莓派] 4/4 检查系统时间与硬件串口 ---"
CUR_YEAR="\$(date +%Y)"
if [[ "\$CUR_YEAR" -lt 2024 ]]; then
  echo "  [提示] 检测到年份为 \$CUR_YEAR，正在执行 ntpdate 校时..."
  sudo ntpdate ntp.ubuntu.com || echo "  [警告] ntpdate 校时失败，请检查树莓派外网连接"
fi

echo "  hostname   : \$(hostname)"
echo "  date       : \$(date)"
echo "  ssh enabled: \$(systemctl is-enabled ssh || true)"
echo "  /etc/hosts :"
grep -F "\$PC_HOST" /etc/hosts | sed 's/^/    /'
echo "  串口设备   :"
ls -1 /dev/ttyACM* /dev/ttyUSB* 2>/dev/null | sed 's/^/    /' || echo "    [警告] 未检测到 /dev/ttyACM* 或 /dev/ttyUSB*"
EOF

B64_SCRIPT="$(printf '%s\n' "$REMOTE_SCRIPT" | base64 | tr -d '\n')"
ssh -t -o StrictHostKeyChecking=accept-new "${TB3_USER}@${TB3_IP}" \
  "echo '${B64_SCRIPT}' | base64 -d > /tmp/tb3_remote_setup.sh && bash /tmp/tb3_remote_setup.sh && rm -f /tmp/tb3_remote_setup.sh"

echo ""
echo "========================================================"
echo "  前三步配置完成！"
echo "========================================================"
echo "请先在当前 20.04 终端执行以下命令使环境变量生效："
echo ""
echo "  source ~/.bashrc"
echo ""
echo "然后按 PDF 第 4 步启动联调与建图："
echo "  1) 20.04 终端 1 : roscore"
echo "  2) 树莓派 SSH   : rostopic list   # 看到 /rosout 与 /rosout_agg 即成功"
echo "                    roslaunch turtlebot3_bringup turtlebot3_robot.launch"
echo "  3) 20.04 终端 2 : roslaunch turtlebot3_teleop turtlebot3_teleop_key.launch"
echo "  4) 20.04 终端 3 : roslaunch turtlebot3_slam turtlebot3_slam.launch slam_methods:=gmapping"
echo "  5) 保存地图     : cd ~ && rosrun map_server map_saver -f mymap"
echo ""
echo "提示：若建图时发现模型尺寸/里程计比例不对，可用 burger 重跑："
echo "  ./setup_tb3_network.sh ${TB3_IP} burger"
