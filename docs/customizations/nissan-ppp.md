# リーフIC: ProPILOT Parking中の制御抑止（実験版）

`leaf-custom`向けの個人用変更。対象は `NISSAN_LEAF_IC` のみ。

2026-12-05に `sunnypilot/sunnypilot:master` (`50f98e749`) へ移植（`leaf-custom-next`）。
opendbcは `5c82036a81b5598e376e7d4ebdcf6adc79844f91`、pandaは
`bb6cef0d604324b515f60f48cf1aba281b3f4e9d` のソースにPPP抑止差分を適用した。
旧版（`leaf-custom`）は `6f7a2c94c1` / opendbc `aa9bff6f5442` / panda `8a16e089b885` ベース。
opendbcには [Nissan ICBM対応 #342](https://github.com/sunnypilot/opendbc/pull/342) が含まれる。
両ディレクトリは通常ファイルとして保持しているため、今後も上流のサブモジュール更新を別途取り込む必要がある。
Bus 2 / `0x169` (LKAS) / byte 6 mask `0x20` を `PPP_ACTIVE_CANDIDATE` として読む。
この意味は実ログからの推定で、通常のProPILOTとの区別・実車動作はまだ検証していない。

## 動作

- 有効なPPPフレームを受信すると、OpenpilotとMADSをともにdisabledにし、再エンゲージを抑止する。
- CarControllerからの操舵・クルーズボタン（キャンセルを含む）・HUD送信を止める。
- Pandaも独立に判定し、ホスト送信を拒否する。PPPの有効フレームだけBus 2→0に転送する。抑止中の純正HUDとドライバーのボタンは転送する。
- PPPビットが0に戻っても抑止を維持する。正常な非PPP信号があり、クルーズが解除されている状態で、クルーズメインをOFF→ONすると再エンゲージ可能になる。SET/RESやブレーキ解除だけでは解除しない。
- 起動直後は信号を確認するまで抑止する。長さ・CRC・カウンター異常、100ms超の受信途絶では抑止を維持し、正常通信の復帰だけでは解除しない。カウンターは連続値、または1〜2フレームの欠落を許容する。
- `carStateSP`の欠落・異常でもSelfdriveD側を抑止する。このサービスの追加監視は対象車種だけ。
- 永続設定のMADSトグル自体は変更しない。実行状態をdisabledにし、解除時は1度だけ解除音を出す。

## CAN転送の処理順

FDCANは受信処理より先に転送を判断する。アドレスだけの転送判定に加え、実フレームの長さ・CRC・カウンター・PPPビットを検証する入口 `safety_fwd_hook_packet()` を追加し、`panda/board/drivers/fdcan.h` から呼ぶ。
最初のPPPフレームは状態確定に使い、次の有効フレームから転送する（100Hzで通常約10ms後）。終了フレームを直前のPPP状態で誤転送しない。これは自動駐車の正常動作を実車で保証するものではない。

## 二重化セーフティコアでの状態管理

このopendbcのセーフティコアは、状態を `SafetyCopy` の2つのコピー（`safety_a` / `safety_b`）に持ち、
rx・tx・転送・tickの各フックを両コピーで1回ずつ実行して結果を比較する（不一致は `safety_redundancy_fault`）。
pandaではこの2コピーだけがMPU保護領域（2KB）に置かれる。

- PPPの状態は `SafetyState.nissan_ppp`（12バイト、パディングなし）、有効フラグは `SafetySetup.nissan_ppp_interlock` に置く。
  各コピーは各フレームを1回だけ処理するので、カウンター検査が2回目の処理で重複と判定されることはない。
  モード切替時の状態リセットはコアの `set_safety_hooks` が行う。
- 時刻は `microsecond_timer_get()` ではなく、フック入口で1回だけ取得される `safety_ts` を使う（両コピーで同じ時刻）。
- 抑止 (`controls_blocked` フック) は各コピーの rx の最後と tx の最初で評価する。
  `controls_allowed` は `exit_controls()` 経由でだけ下げる（`test_globals.py` の制約）。
  旧版と違いtickでは評価しない。tickはコピー比較そのものなので、壊れたコピーのフックポインタを呼ばない
  （`TestSafetyRedundancy.test_state_mismatch`）。tx・rx・転送の判定はいずれもタイムアウトを先に評価するため、判定結果は変わらない。
- 転送判定 (`nissan_fwd_hook`, `fwd_packet_blocked`) は状態を書き換えない。`safety_fwd_hook_packet()` も両コピーで実行して比較し、入口で時刻を取得する。

## 配布ブランチと生成物

このブランチはフルソース構成。Cap'n Protoの生成ソースとPandaファームウェアは、更新したソースからビルドする。
ファームウェアを旧版のまま使うと純正PPPの転送ができないため、Pythonだけの部分適用はしない。
今回のリベースでは実機へのインストール・フラッシュは行っていない。

ファームウェア再生成（Python依存とArm GNU Toolchain 13.2.Rel1が必要）:

```sh
cd panda
PYTHONPATH=../opendbc_repo scons board/obj/panda_h7.bin.signed
```

Pandaの既存更新処理は接続した機器の署名と同梱ファームウェアを比較する。このPRの作成中に実機へのインストール・フラッシュは行っていない。

## 検証

```sh
PYTHONPATH=opendbc_repo:. python -m unittest \
  opendbc.sunnypilot.car.nissan.tests.test_parking \
  opendbc.safety.tests.test_nissan_parking \
  openpilot.sunnypilot.selfdrive.selfdrived.tests.test_parking

PYTHONPATH=opendbc_repo:. python -m unittest discover \
  -s opendbc_repo/opendbc/safety/tests -p 'test_*.py'
```

合成CANで開始・終了・手動再許可、MADSの各状態、クルーズによる再有効化、通信途絶、CRC/カウンター異常、誤Bus、タイマー周回、リレー故障と実機同順序の転送を検証する。
別途ローカルの実ログで、PPP候補24,105フレームのCRCとホスト/ファームウェアの抑止判定を照合した。実ログ・動画・アカウント情報はリポジトリに含めない。

未検証: 実車での純正PPPの開始・継続・完了・中断、通常ProPILOTでの候補ビット、装置上の画面・通信全体の動作。これらの確認が終わるまではDraftのままレビューする。
