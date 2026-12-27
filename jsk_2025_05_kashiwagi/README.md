# 日常的に子どもと遊ぶインタラクションデモ　 (jsk_2025_05_kashiwagi)

おしゃべりや歌のほか、トーキングゲームやしりとりなどができます。
現状，ロボット「柏木さん」でできるように実装しています。

- はじめて動かす → [起動方法](#起動方法)
- 遊び方を知りたい → [遊び方](#遊び方)
- 新しい PC に環境を作る → [環境構築](#環境構築-2026年12月暫定)

# 起動方法

環境構築が済んだ PC で、ターミナルを分けて上から順に実行します。

```bash
roscd jsk_2025_05_kashiwagi

bash bash/k0-prepare.sh   # 1. スピーカーの音量設定と VOICEVOX（音声合成）
bash bash/k1-bringup.sh   # 2. ロボット本体
bash bash/k2-modules.sh   # 3. モジュール
bash bash/k3-main.sh      # 4. メインプログラム（会話・ゲームすべて）
```

起動したら「**おはよう**」か「**柏木さん**」と話しかけます。返事をしたら準備完了です。

必要なときだけ使うもの:

| コマンド | 用途 |
|---|---|
| `bash bash/k4-katakanashi.sh` | カタカナーシのお題を入力する |
| `bash bash/k5-httpserver.sh` | プロポーズゲームの画面を出す（ブラウザで `http://<ロボットのIP>:8000`） |
| `bash bash/key.sh` | 話しかける代わりにキーボードで入力する（声が認識されにくいとき） |
| `bash bash/log.sh` | rosbag を記録する（`~/ros/bags/` に保存） |

# 遊び方

## 基本

- 起きているとき（通常の状態）に合言葉を言うと、各モードに入ります。約5秒後に始まります。
- どのモードも「**おわり**」で通常の状態に戻ります。別のモードに移るときは、一度「おわり」と言います。
- カードは、貼ってある QR コードをカメラから **10cm 以内**に近づけて読ませます。
- 「おやすみ」で眠ります。眠っている間は「おはよう」などで起こすまで反応しません。

## モード一覧

挨拶，人への接近，カードゲームなどで遊ぶことができます。
![柏木さんと遊んでいるイメージ図](images/kashiwagi_playing_image.png)

| モード | 合言葉 | できること |
|---|---|---|
| [トーキングゲーム](#トーキングゲーム) | 「遊ぼう」 | 質問カードを見せると答える |
| [カタカナーシ](#カタカナーシ) | 「カタカナ」 | カタカナ語をカタカナを使わずに説明する |
| [プロポーズゲーム](#プロポーズゲーム) | 「プロポーズ」 | 言葉カードからプロポーズの言葉を作る |
| [アテッコ](#atekko) | 「あてっこ」 | 質問をしながら自分のお題を当てる |
| しりとり | 「しりとり」 | 声でしりとりをする |
| フリートーク | 「おしゃべり」 | 自由に会話する |
| 歌 | 「歌って」 | 曲名を言うと歌う（[詳細](src/node_scripts/sing/README.md)） |
| 見る | 「これ見て」 | カメラに映ったものの感想を言う |
| 移動 | 「おいで」 | 人を探して近づく。「止まって」で止まる |

このほか、「こんにちは」「かわいい」「ありがとう」「またね」などのあいさつに返事をします。
また，その他の日常的な仕草として，人の笑い声に反応して笑い声を出したり，声のする方向を向いたりすることができます。NFCタグを仕込んでいるクッションに座らせると，反応する機能などもあります。


## カードゲームモードでの遊び方

カードは各製品を使い、図のようにカードの裏面に番号の QR コードを貼っておきます。
[こちらのQRコード生成サイト](https://ja.qrcodechimp.com/qr-code-generator-for-text)を使うと，違和感のないようなデザイン性のあるQRコードを作成できます。
![カードにQRコードを貼ったイメージ](images/card_qr_code_sample.png)
QRコードのテンプレートは[Google Drive](https://docs.google.com/presentation/d/1mUCf6mvlif02R0DfAnh1NDS7Yg5nFCuS/edit?usp=sharing&ouid=107052880477564722204&rtpof=true&sd=true)に挙げています。

### トーキングゲーム

使うもの: [トーキングゲーム](https://tobiraco.co.jp/item/card/)（QRコード番号：1〜）、[佐藤です。好きなおにぎりの具は梅です。](https://www.gentosha-edu.co.jp/smp/book/b628835.html)（QRコード番号：200〜）

基本的にはカードに書かれているお題についてお話をするゲーム。

> #### 柏木さんの参加方法
> 1. 柏木さんに「遊ぼう」と言う。
> 2. 質問カードの QR コードを見せると、柏木さんが質問に答える。
> 3. ほかの人も順番に答え、次のカードを見せる。

### カタカナーシ

使うもの: [カタカナーシ](https://www.gentosha-edu.co.jp/smp/book/b450309.html)、`k4-katakanashi.sh`

基本的にはカタカナのお題について，カタカナを使わずに説明するゲーム。
例えば，「ロボット」というお題について，「動く機械の名前。人型のものや犬型のものもある。」などと説明できる。

> #### 柏木さんの参加方法
> 1. 柏木さんに「カタカナーシしよう」と言う。
> 2. 操作する人が `k4-katakanashi.sh` のターミナルにお題を入力する（参加者には見せない）。
> 3. 柏木さんの説明を聞いて、みんなでお題を当てる。
> 4. 当たらないときは `again` と入力すると、柏木さんが別の言い方で説明する。

### プロポーズゲーム

使うもの: [たった今考えたプロポーズの言葉を君に捧ぐよ。](https://www.clagla.jp/propose-series.html)、`k5-httpserver.sh`，柏木さんのプロポーズ表示用タブレット

与えられた単語カードから，プロポーズの言葉を即興で作るゲーム

> #### 柏木さんの参加方法
> 1. 柏木さんに「プロポーズのゲームしよう」と言う。
> 2. 言葉カードを6枚、1枚ずつ見せる。
> 3. 柏木さんが考え終わると、完成した言葉が[図](images/kashiwagi_propose_game_ui.png)のように画面に出る。
> 4. 「**柏木さんの番だよ**」と言うと、プロポーズする。

![プロポーズのゲームのときの柏木さんの回答表示UIイメージ](images/kashiwagi_propose_game_ui.png)

### ATEKKO

使うもの: [ATEKKO](https://jelly2games.com/atekko)

最初に各自テーマ（例：家具の名前，国名　など）に沿ってお題（例：家具の名前というテーマだったら「タンス」など）を考え，手元のホワイトボードに各自記入します。
サイコロを振って，出た目の数だけ，ホワイトボードを伏せた状態で回します。
回し終わったら，自分には見えない状態でホワイトボードをオープンして，自分の手元にあるお題が何かわからない状態で，他の人に質問しながら当てていくというゲームです。
柏木さんの分のお題は誰かが書いてあげて，柏木さんはお題を当てるという役割で参加することができます。

> #### 柏木さんの参加方法
> 1. 柏木さんに「あてっこしよう」と言う。
> 2. テーマカード（803〜832）を見せる。
> 3. 「**柏木さんの番だよ**」と言うと、柏木さんが質問する。
> 4. 答えのカードを見せる: はい（800）、いいえ（801）、わからない（802）、正解（700）。
> 5. 正解するまで 3〜4 を繰り返す。正解すると、次のテーマカード待ちになる。

カードの代わりに、キーボードでも入力できます。

```bash
rosrun jsk_2025_05_kashiwagi atekko_theme_hint_keyboard_input.py
```

# 環境構築 (2026年12月暫定)

> **Note**: 修正中

## 1. パフォーマンスとクロックの最大化 (reComputer mini J4012用)
reComputer mini J4012を使う場合、電力を最大まで使うモードにし、クロックも最大にする（そのままだと4コアだけど、これで8コアまであげられる）。

```bash
sudo nvpmodel -q
sudo nvpmodel -m 0

sudo tee /etc/systemd/system/jetson_clocks.service >/dev/null <<'EOF'
[Unit]
Description=Jetson Clocks Startup
After=nvpmodel.service

[Service]
Type=oneshot
ExecStart=/usr/bin/jetson_clocks

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable jetson_clocks.service
sudo reboot
```

## 2. リポジトリのクローン (`vcs import`)
ワークスペース（`ws`）の直下に以下の内容で `repos.yaml` を置く。

```yaml
repositories:
  jsk_demos:
    type: git
    url: git@github.com:sawada10/jsk_demos.git
    version: kashiwagi-call-person-name
  jsk_3rdparty:
    type: git
    url: git@github.com:sawada10/jsk_3rdparty.git
    version: kashiwagi
  audio_common:
    type: git
    url: https://github.com/iory/audio_common.git
    version: publish-playback-audio
  kashiwagi_kuromitsu:
    type: git
    url: https://github.com/a-ichikura/kashiwagi_kuromitsu.git
    version: kashiwagi
  realsense-ros:
    type: git
    url: https://github.com/IntelRealSense/realsense-ros.git
    version: ros1-legacy
  rcb4:
    type: git
    url: git@github.com:iory/rcb4.git
    version: v0.0.8
  riberry:
    type: git
    url: git@github.com:iory/riberry.git
    version: main
  modular_robot_model_zoo:
    type: git
    url: git@gitlab.jsk.imi.i.u-tokyo.ac.jp:sawada1/modular_robot_model_zoo.git
    version: add-kashiwagi-kuromitsu-models
```

ファイル配置後、以下のコマンドを実行してソースコードをインポートする。
```bash
vcs import src < repos.yaml
```

## 3. デバイス名の設定
ALSAとudevのルールを設定して反映させる。（※パスは実際の環境に合わせて読み替えること）

```bash
sudo cp /path/to/jsk_2025_05_kashiwagi/config/alsa_setting/90-kashiwagi.conf /etc/alsa/conf.d/
sudo cp /path/to/jsk_2025_05_kashiwagi/config/udev/99-kashiwagi.rules /usr/lib/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
```
また、以下はrespeakerの設定
```bash
sudo cp -f /path/to/respeaker_ros/config/60-respeaker.rules /etc/udev/rules.d/60-respeaker.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
sudo systemctl restart udev
```

## 4. 環境変数の設定
`~/.bashrc` にAPIキーなどの設定を書く。

```bash
export AZURE_OPENAI_KEY="xxxxxxxxxxxxxxxxxxxxxxx"
export AZURE_OPENAI_ENDPOINT="https://xxxxxxxxxxxxxxxxxx"
export AZURE_OPENAI_MODEL="xxxxxxxx"      # デプロイ名
export AZURE_OPENAI_KEY_2="xxxxxxxxxxxx"  # フリートーク（Realtime API）用

# VOICEVOXの設定
export VOICEVOX_DEFAULT_SPEAKER_ID=6 # デフォルトのスピーカーID。好みの音声に変更可能
export VOICEVOX_TEXTTOSPEECH_URL=10.10.10.10 # 別PCのDockerでVOICEVOXを動かす場合はそのIPを記述
export VOICEVOX_TEXTTOSPEECH_PORT=50021
export ROS_VOICEVOX_TEXTTOSPEECH_CACHE_ENABLED=True
```

## 5. データのダウンロード
カードゲームのお題や音源などは、都合上，git管理していない。Google Drive の `kashiwagi_private_data` フォルダ（限定共有）から、[rclone](https://rclone.org) でまとめて取得する。アクセス権がない場合はリクエストする。

最初の1回だけ、rclone を入れて Google アカウントでログインする。

```bash
sudo -v && curl https://rclone.org/install.sh | sudo bash
rclone config
```

`rclone config` では、次のように答える（ほかは Enter で既定値のまま）。

| 項目 | 答え |
|---|---|
| 最初のメニュー | `n`（New remote） |
| `name` | `gdrive` |
| `Storage` | `drive` |
| `scope` | `drive.readonly`（読み取り専用） |
| `Use web browser to automatically authenticate` | ブラウザのある PC なら `y`。SSH 先なら `n` を選び、表示されたコマンドをブラウザのある PC で実行する |

あとは次のコマンドで、全ファイルが正しい場所に入る。データを更新したいときも同じ。

```bash
bash bash/download_data.sh             # 取得する
bash bash/download_data.sh --dry-run   # 何が取得されるかだけ確認する
```

Drive のフォルダは、このパッケージと同じ構成にしておく。

| ファイル | 用途 |
|---|---|
| `src/node_scripts/talking_game.tsv` | トーキングゲームの質問と参考回答 |
| `src/node_scripts/propose_game/propose_game_word_card.json` | プロポーズゲームの言葉カード |
| `src/node_scripts/propose_game/propose_game_card_rules.json` | プロポーズゲームの基本カードと、言葉のつなげ方のルール |
| `src/node_scripts/kashiwagi_event.txt` | 最近の出来事（なくても動く） |
| `src/node_scripts/sing/my_songs/*.mp3`, `*.wav` | 歌、15:55 の時報 |
| `config/kashiwagi_realtime_instructions.txt` | フリートークの指示文 |

音声認識には Google Cloud の認証情報（JSON）も必要。パスは `launch/speech_recognition_ros_aec.launch` の `google_cloud_credentials_json` で指定する。鍵なので、共有リンクには置かない。

ローカルで動かす LLM は [Ollama](https://ollama.com) で入れる。

```bash
ollama pull gemma4:12b              # 音声認識の修正、曲名の推測
ollama pull gemma4:26b              # プロポーズゲーム
ollama pull qwen3-vl:2b-instruct    # カメラ画像の説明
```

## 6. ライブラリ等のインストール
pipをする前に仮想環境を作りactivateする。

```bash
source /path/to/jsk_2025_05_kashiwagi/.venv/bin/activate
cd /path/to/jsk_2025_05_kashiwagi
pip install -r requirements.txt
```

## 7. パッケージのビルド
必要なパッケージ（`voicevox`, `eye_display`, `jsk_2023_12_codesign`, `jsk_2025_05_kashiwagi`, `realsense2_camera`, `semi2024` など）をbuildする。

### ビルド時の注意点

* **voicevox のビルド**
  voicevoxのbuildは落ちることがあるので、以下で使用するコア数を制限する。
  ```bash
  catkin build voicevox -j3 --cmake-args
  ```

* **kxr_controller のビルド**
  kxr_controllerはそのままbuildすると通らないので、以下のオプションをつける。
  ```bash
  catkin build kxr_controller --cmake-args -DUSE_VIRTUALENV=OFF -DPYTHON_EXECUTABLE=$(which python)
  ```

* **依存パッケージの手動インストール**
  `package.xml` から入らないことがある（原因不明）ので、その場合は手動で入れる。
  ```bash
  sudo apt install ros-noetic-joint-trajectory-controller
  ```
