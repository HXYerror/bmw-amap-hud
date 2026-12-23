#!/bin/zsh
set -euo pipefail
setopt nonomatch

SCRIPT_DIR="${0:A:h}"
SRC="${SCRIPT_DIR}/store-packages/dist/mgu-repo/xu-amap-tools"

USB_ROOT="${MGU_USB_MOUNT:-${1:-}}"
if [[ -z "$USB_ROOT" ]]; then
  for vol in /Volumes/*(N/); do
    if [[ -d "$vol/mgu-repo" ]]; then
      USB_ROOT="$vol"
      break
    fi
  done
fi
if [[ -z "$USB_ROOT" && -d "/Volumes/MUSIC" ]]; then
  USB_ROOT="/Volumes/MUSIC"
fi

if [[ -z "$USB_ROOT" || ! -d "$USB_ROOT" ]]; then
  echo "错误: 未检测到已挂载的 U 盘 (可通过 MGU_USB_MOUNT=/Volumes/<USB> 或传入参数指定)" >&2
  exit 1
fi

DST="${USB_ROOT}/mgu-repo/xu-amap-tools"

mkdir -p "$DST"
rm -f "${USB_ROOT}/STOP_CAPTURE" "${USB_ROOT}/STOP_CAPTURE.txt" "${USB_ROOT}"/._STOP_CAPTURE*
rm -f "$DST"/* "$DST"/._*
cp "$SRC"/* "$DST"/
dot_clean -m "$DST" || true
sync

echo "=== 已成功写入 U 盘 ${DST} ==="
ls -lh "$DST"
shasum -a 256 "$DST"/*

if [[ "${MGU_KEEP_MOUNTED:-0}" != "1" ]]; then
  echo "=== 正在安全卸载 U 盘 (${USB_ROOT}) 以强制 ExFAT 刷盘落盘 ==="
  diskutil unmount "$USB_ROOT"
  echo "=== U 盘已安全卸载，现在可以直接拔下上车 ==="
fi
