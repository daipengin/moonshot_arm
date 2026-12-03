# moonshot_arm — reBot アームの遠隔操作（Python）

白い **reBot Arm 102**（操作する側・リーダー）を手で動かすと、銀色の **reBot Arm B601-DM**（動く側・フォロワー）が同じように動く。
全7関節（台座・肩・肘・手首3軸・爪）に対応。白と銀を別々の PC につなぎ、ネットワーク越しに動かすこともできる。

- Python 3.12 + pyserial、[uv](https://docs.astral.sh/uv/) で環境を作る
- Windows で動作確認（2026-12-04、実機）

---

## 1. 必要なもの

| もの | つなぎ方 | 自動で見つける目印（USB VID:PID） |
|---|---|---|
| 銀色 B601-DM（Damiao モーター 7個） | Damiao USB-CAN アダプタ → PC（例: COM3）。アーム本体の電源も入れる | `2E88:4603` |
| 白い Arm 102（FashionStar サーボ 7個） | CH340 USB シリアル → PC（例: COM6/COM7） | `1A86:7523` |
| PC | git と uv が入っていること | |

COM 番号は差し直すと変わることがあるが、上の目印で自動的に見つけるので指定しなくてよい。

## 2. 新しい PC でのセットアップ（PC ごとに1回）

### 2-1. git と uv を入れる（入っていなければ）

PowerShell で：

```powershell
winget install --id Git.Git -e
winget install --id astral-sh.uv -e
```

入れたら PowerShell を**いったん閉じて開き直し**、`git --version` と `uv --version` で確認する。

初めて git を使う PC では、コミットに残す名前とメールを設定する（GitHub のアカウントに合わせる）：

```powershell
git config --global user.name "GitHubのユーザー名"
git config --global user.email "GitHubに登録したメール"
```

### 2-2. リポジトリを取得して環境を作る

置きたい場所（例: `Downloads\ムーンショット`）で：

```powershell
git clone https://github.com/daipengin/moonshot_arm.git rebot_arm
cd rebot_arm
uv sync
```

- このリポジトリは **Private**。clone のときにブラウザで GitHub のサインイン画面が出たら、リポジトリにアクセスできるアカウントでサインインする（ほかの人のアカウントで使うときは、先にオーナーが GitHub の Settings → Collaborators で招待しておく）。
- `uv sync` で Python 3.12 と pyserial が `.venv` に入る（Python を別に入れる必要はない）。
- 動作確認（ロボットなし）：`uv run python arm.py teleop --sim --seconds 3` が `result=complete` で終われば OK。

> 注意：コマンドは必ずこのフォルダ（`rebot_arm`）の中で実行する。別のフォルダ（Anaconda の環境が有効な場所など）で `uv run` すると、関係ないパッケージのエラーが出ることがある。

### 2-3. 更新を取り込む・変更を共有する

ほかの PC で変更されたものを取り込む（作業の前に毎回）：

```powershell
git pull
uv sync
```

この PC で変更したものを共有する：

```powershell
git add -A
git commit -m "何を変えたか"
git push
```

- `push` が `rejected` になったら、ほかの PC が先に push している。`git pull` してから、もう一度 `git push`。
- 2台で同じファイルの同じ所を変えると `pull` で衝突（conflict）になる。どちらか1台で変更してから、もう1台は `pull` してから変更すると起きにくい。
- `runs/`（実験ログ）と `.venv/` は共有しない（PC ごとに残る）。

## 3. まず接続を確かめる

```powershell
uv run python arm.py ports     # COM ポート一覧（B601 / Arm 102 を判別して表示）
uv run python arm.py status    # 銀の J1〜J7 の角度・トルク・状態
uv run python arm.py leader    # 白の ID 0〜6 の角度
```

`status` で 7 個とも数値が出て、status が `0`（無効）なら準備 OK。`no reply` のときは「8. 困ったとき」を見る。

## 4. 動かす（1台の PC に白と銀の両方をつなぐ場合）

### 全関節を連動させる

```powershell
uv run python arm.py teleop
```

1. 「爪の間に物や指がないことを確認し、Enter で校正」→ Enter。銀の爪がゆっくり閉じて「閉じた端」を測り、少し開いた位置で止まる。
2. 「白いアームを今の姿勢で持ち（爪は閉じきる）、Enter で開始」→ 白いアームを静止させて Enter。
3. 白を動かすと銀が追従する。**Ctrl+C で終了**：銀はゆっくり開始姿勢へ戻り、爪は開いてから力を抜く（無効化）。

| よく使うオプション | 意味 |
|---|---|
| `--seconds 30` | 30 秒で自動終了（既定 0 = Ctrl+C まで） |
| `--joints 1 2 3` | 指定した関節だけ連動。ほかの関節はその場で保持（自重で回らない） |
| `--no-hold` | 指定外の関節を保持せず無効のままにする |
| `--invert 4` | その関節の向きを反転 |
| `--range 20` | 各関節を開始位置 ±20° に制限（既定は制限なし） |
| `--dry-run` | 銀は動かさず、白を読んでログを取るだけ |
| `--yes` | 開始の Enter を省略 |

### 爪だけ連動させる

```powershell
uv run python arm.py gripper
```

またはエクスプローラーで `Start_Gripper.cmd` をダブルクリック。ほかの関節は無効のまま。

## 5. 2台の PC で動かす（白と銀を別々の PC につなぐ場合）

白いアームの PC が角度を UDP（ポート 50601、約50回/秒）で送り、銀のアームの PC がそれを受けて動かす。2台が同じネットワーク（LAN や VPN）で互いの IP に届く必要がある。

| 順番 | PC | コマンド |
|---|---|---|
| ① | **銀**のアームの PC | `uv run python arm.py teleop --remote`（または `Start_Teleop_Remote.cmd`）<br>最初に表示される「この PC の IP」を控える |
| ② | **白**のアームの PC | `uv run python arm.py leader-send --to <①のIP>`（または `Start_Leader_Send.cmd` をダブルクリックして IP を入力） |
| ③ | 銀のアームの PC | 爪の校正 → Enter で開始（1台のときと同じ。そのとき白いアームは止めておく） |

- 銀の PC は送信が届くまで最大 15 秒待つ。
- 爪だけなら `arm.py gripper --remote`。`--allow <白のPCのIP>` でその PC からのデータだけ受け付ける。ポートを変えるときは両方に `--net-port <番号>`。
- **通信が 2 秒途切れたら**（`--net-timeout 秒` で変更可）、銀はゆっくり開始姿勢へ戻って（爪は開いて）から無効化する。途切れている間、銀は最後に受け取った姿勢で止まっている。
- 終了時に受信パケット数と欠落数（lost）を表示。カクつくときは Wi-Fi より有線 LAN。
- 初回、銀の PC で Windows ファイアウォールの確認が出たら「許可」する（受信できないときは UDP 50601 の受信許可を確認）。
- 通信は暗号化・認証なし。信頼できるネットワークの中だけで使う。
- 1台で通信を試す：別々のターミナルで `arm.py leader-send --to 127.0.0.1 --sim` と `arm.py teleop --sim --remote`。

## 6. 安全のしくみ

**開始前**
- 銀の全関節が無効（status 0）、POS_VEL モード、静止していることを確認。満たさなければ動かさない。ドライブのモードやゲインは書き換えない。
- ドライブの通信タイムアウトを設定（PC からの指令が途切れたらドライブ側で止まる）。終了時に元に戻す（フラッシュには保存しない）。

**連動中に止まる条件と止まり方**

| 条件 | 止まり方 |
|---|---|
| Ctrl+C / 時間切れ | 全関節をゆっくり開始姿勢へ戻す → 爪は開く → 無効化 |
| トルクが関節ごとの上限を超えた | 同上 |
| 白の角度が1回で 45° 以上跳んだ（読み間違い） | 同上 |
| ネットワークが 2 秒途切れた（`--remote`、`--net-timeout` で変更可） | 同上 |
| ドライブ異常・USB 通信エラー | **すぐ無効化**（腕が自重で下がることがある） |

- 戻る途中で重さのためにトルクが大きくなったら（モーター上限の95%超）、その場で保持して待ち、1 秒続いたときだけ無効化する。
- 白のサーボは ±180° で値が折り返すが、つなげて連続した角度として扱う。

**関節ごとの設定**（`rebot/teleop.py` の `DEFAULT_MAP`）

| 銀 | 白の ID | 向き | 倍率 | 止めるトルク |
|---|---|---|---|---|
| J1 台座 | 0 | 逆 | 1 | 3 Nm |
| J2 肩 | 1 | 逆 | 1 | 20 Nm |
| J3 肘 | 2 | 同じ | 1 | 20 Nm |
| J4 手首 | 3 | 同じ | 1 | 5 Nm |
| J5 手首 | 4 | 同じ | 1 | 5 Nm |
| J6 手首 | 5 | 逆 | 1 | 3 Nm |
| J7 爪 | 6 | 逆 | 5.3 | 2 Nm（閉じる向きは「つかむ」、下記） |

角度範囲と速度の上限は外してある（白の角度へすぐ追従。ドライブの最高速度は J1〜J3 約 573°/s、J4〜J7 約 1719°/s）。モーター自体のトルク上限（TMAX）は J1〜J3 28 Nm、J4〜J7 10 Nm。

## 7. 爪（J7）について

- **校正（毎回最初）**：銀の爪を 40°/s で閉じ、トルクが 0.7 Nm を超えて 0.4 秒止まった所（または急に 2.1 Nm を超えた所）を「閉じた端」とする。開始位置はその 3° 手前。閉じた端が想定（−20〜50°）から外れたら誤検出とみなして中止。
- **電源を入れ直すと J7 の角度が 360° ずれることがある**が、校正でそのずれを差し引くので問題ない。
- **動く範囲**：閉じた端の 1° 手前 〜 290° 開いた所。さらに、校正結果に関係なく −265° より開く側には動かさない。
- **物をつかむ**：閉じる向きのトルクが 2 Nm を超えても止まらず、それ以上閉じないように指令を戻して約 2 Nm で握り続ける（画面に `(grip)` と出る）。白い爪を開くと離す。閉じる向きのトルクが 9 Nm を 0.5 秒超え続けたときだけ全体を止める。
- **終わるとき**：閉じた端から 280° 開いた位置まで開いてから無効化する。
- 白い爪は 閉じ 約 0° → 全開 約 +54°。それを 5.3 倍して銀の約 290° の行程に合わせている。
- 設定は `arm.py` の `CAL_*`・`START_BACKOFF_DEG`・`OPEN_LIMIT_DEG`・`END_OPEN_DEG`・`OPEN_ABS_MIN_DEG`。

## 8. 困ったとき

| 症状 | 原因と対処 |
|---|---|
| `status` が全部 `no reply` | 銀のアーム本体の電源が入っていない、または USB-CAN とモーターの間の CAN ケーブルが外れている |
| 一部の関節だけ `no reply` | その関節の手前のケーブルを確認（以前 J4〜J5 間で起きた） |
| `Preflight refused: ... must start disabled` | 前回の実行が残っている。`uv run python arm.py disable-all` |
| ポートが見つからない | `arm.py ports` で確認し、`--port COM5`（銀）/ `--leader-port COM7`（白）で指定 |
| 校正で「閉じた端が見つかりません」「想定範囲の外」 | 爪の間に物がないか確認して再実行。ログは `runs/move_J7_*` |
| 連動中に `STOP: J? torque ...` | その関節に負荷がかかりすぎた。ゆっくり動かすか、`DEFAULT_MAP` の上限を見直す |
| `--remote` でデータが届かない | 送信側の `--to` の IP、ファイアウォール（UDP 50601）、同じネットワークかを確認 |
| `uv run` で関係ないパッケージのエラー | このフォルダの中で実行する |

## 9. その他のコマンド

| やること | コマンド |
|---|---|
| 1関節のドライブ設定（レジスタ）を読む | `uv run python arm.py info --joint 1` |
| 1関節を少し動かして戻す（初回確認用） | `uv run python arm.py move --joint 1 --delta 2` |
| 片道だけ動かして止める | `uv run python arm.py move --joint 1 --delta 2 --no-return` |
| 全関節を無効化 | `uv run python arm.py disable-all` |
| 1関節だけ白に連動（旧方式） | `uv run python arm.py follow --joint 1 --leader-id 0 --range 10` |
| ロボットなしで試す | どのコマンドにも `--sim`（シミュレーター） |

`move` は実機では `MOVE` と入力するまで動かない（`--yes` で省略、10° 超は `--allow-large` が必要）。既定は 2°/s、追従誤差 1.0°・トルク 1.0 Nm で停止。

## 10. ログ

実行ごとに `runs/` に保存される（GitHub には載せない。PC ごとに残る）。

- `runs/teleop_<id>/samples.csv`：時刻ごとの白の角度・銀の指令/実測角・トルク
- `runs/teleop_<id>/summary.json`：結果・止まった理由
- `runs/move_J<関節>_<id>/`：校正や `move` のログ

## 11. ファイル構成

| ファイル | 内容 |
|---|---|
| `arm.py` | コマンドの入口（上の全コマンド） |
| `rebot/teleop.py` | 全関節の連動（関節ごとの設定 `DEFAULT_MAP`、安全停止、戻り動作、つかむ動作） |
| `rebot/net.py` | 2台 PC 間の UDP 送受信 |
| `rebot/b601.py` | 銀の角度換算と、安全付きの1関節移動 |
| `rebot/damiao.py` | Damiao USB-CAN の通信（フレーム、レジスタ読み書き、有効/無効、位置速度指令） |
| `rebot/arm102.py` | 白い Arm 102（FashionStar サーボ）の角度読み出し |
| `rebot/sim.py` | 実機なしで試すためのシミュレーター |
| `Start_*.cmd` | ダブルクリックで起動するためのファイル |

### Python から直接使う

```python
from rebot.damiao import DamiaoBus
from rebot.b601 import B601Arm, MoveConfig

with DamiaoBus.open() as bus:          # DamiaoBus.open("COM3") でも可
    arm = B601Arm(bus)
    print(arm.read_joint(1))           # 角度・速度・トルク・status
    res = arm.move_joint(1, MoveConfig(delta_deg=2.0, speed_deg_s=2.0))
    print(res.result, res.error)
```

## 12. 経緯メモ（2026-12-04 に実機で確かめたこと）

- 向き：J1・J2・J6・J7 は白と逆、J3・J4・J5 は同じ。
- 機械端：J2 約 +1.3°、J3 約 +4.9°、爪の閉じた端は約 +7〜22°（電源投入ごとに変わることがある）。
- 重い関節（J2・J3）はドライブの位置ゲインが低く、白より 10° 前後遅れて追従する。
- 爪の校正で、動き出しの摩擦（約 0.7 Nm）を閉じた端と誤認して開きすぎたことがあるため、「止まったこと」も判定条件にした。
- 白のサーボの ±180° の折り返しで指令が反対側へ跳んだことがあるため、角度をつなげて扱うようにした。
