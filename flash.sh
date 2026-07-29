#!/bin/bash
# Wheeebo リモコンテストモード（ジョイスティックチェック）USB書き込みヘルパー
# （exFAT対策込み）
# 使い方:
#   ./flash.sh remote     # リモコンをUSB接続して実行
#   ./flash.sh drone      # ドローンをUSB接続して実行
#   ./flash.sh remote /dev/cu.usbserial-XXXX   # ポート指定する場合
#
# ⚠️ これはリモコン単体でのジョイスティック評価用テストファーム。
#    パーティションは v1.8.0 と同一（1.81MB app0/app1）にしてあるので、
#    評価が終わったらこのままWi-Fi OTAで本番 v1.8.0 の .bin に書き戻せます。
#    (リモコンは電源ボタン3秒長押しで「リモコンテストモード」に入ります)
set -eu

ENV="${1:?usage: ./flash.sh <remote|drone> [upload_port]}"
if [ "$ENV" != "remote" ] && [ "$ENV" != "drone" ]; then
  echo "error: 第1引数は remote か drone" >&2
  exit 1
fi

cd "$(dirname "$0")"

# exFAT上のmacOSメタファイル(._*)を掃除（これがビルドを壊す）
find . -name '._*' -delete 2>/dev/null || true

echo ">>> [joystick-check] $ENV をビルドしてUSB書き込みします..."
if [ "${2:-}" != "" ]; then
  COPYFILE_DISABLE=1 pio run -e "$ENV" -t upload --upload-port "$2"
else
  COPYFILE_DISABLE=1 pio run -e "$ENV" -t upload
fi

echo ">>> 完了。シリアルを見るには: pio device monitor -b 115200"
