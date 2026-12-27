#!/usr/bin/env bash
# git に入れていないデータ (お題, 歌の音源など) を Google Drive から取得する.
# 事前に rclone config で「gdrive」という名前のリモートを作っておく (README.md の「データのダウンロード」).
set -euo pipefail

# Google Drive の kashiwagi_private_data フォルダの ID (URL の folders/ の後ろ)
FOLDER_ID="1jEO6HQmwTkWsPd-t8JAMIqA-gqoXfYR6"

if ! command -v rclone > /dev/null; then
  echo "rclone が見つかりません. README.md の「データのダウンロード」を見て入れてください" >&2
  exit 1
fi
if ! rclone listremotes | grep -qx "gdrive:"; then
  echo "rclone に gdrive が登録されていません. rclone config を実行してください" >&2
  exit 1
fi

cd "$(dirname "$0")/.."
mkdir -p data/tmp
# フォルダ構成はこのパッケージと同じ. 手元のほうが新しいファイルは上書きしない
rclone copy gdrive: . --drive-root-folder-id "$FOLDER_ID" --drive-skip-gdocs --update --progress "$@"
