#!/usr/bin/env bash
# 在当前终端执行 source scripts/activate-jj.sh。
_jj_ur3_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$_jj_ur3_root/config/jj-ur3.env"
source "$_jj_ur3_root/scripts/activate-isaac.sh"
unset _jj_ur3_root
