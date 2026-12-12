#!/usr/bin/env bash
# 停止 filter_start.sh 记录的进程组，并删除 PID 记录文件。
set -e

####################### 参数区 #######################
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PID_FILE="$SCRIPT_DIR/.filter.pids"

####################### 环境变量区 #######################

####################### 通用函数区 #######################

####################### 启动区 #######################
if [[ -f "$PID_FILE" ]]; then
  while IFS= read -r pid; do
    kill -TERM -- "-$pid" 2>/dev/null || true
  done < <(awk '{ lines[NR] = $0 } END { for (i = NR; i > 0; --i) print lines[i] }' "$PID_FILE")
  rm -- "$PID_FILE"
fi
