#!/usr/bin/env bash
# 从实机 (rc@RC.local) 拉取 legged_controller_node 运行日志与二进制遥测文件。
# 控制器在机载端生成 log/legged_<时间戳>.{log,bin}；本脚本仅拉取 legged_* 文件，忽略 colcon 构建日志。
set -euo pipefail

DOG="rc@RC.local"
DOG_LOG="~/Desktop/legged/log/"
LOCAL_LOG="$HOME/legged_control/legged/log/"

mkdir -p "$LOCAL_LOG"
rsync -avz \
  --include='legged_*.log' --include='legged_*.bin' --exclude='*' \
  -e "ssh -o BatchMode=yes" \
  "$DOG":"$DOG_LOG" "$LOCAL_LOG"

echo ""
echo "最新 5 个文本日志:"
ls -t "$LOCAL_LOG"legged_*.log 2>/dev/null | head -5 || echo "  (暂无)"
echo ""
echo "最新 5 个遥测二进制文件 (MTTL v5, 32B Header + N*256B Record):"
ls -t "$LOCAL_LOG"legged_*.bin 2>/dev/null | head -5 || echo "  (暂无)"
echo ""
echo "查看文本日志: tail -40 $LOCAL_LOG<最新>.log"
