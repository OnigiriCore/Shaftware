<img align="right" src="docs/icon.svg" width="104" alt="Shaftware">

# Shaftware

[![Virtual axes](https://github.com/OnigiriCore/Shaftware/actions/workflows/regression.yml/badge.svg?branch=main)](https://github.com/OnigiriCore/Shaftware/actions/workflows/regression.yml)

**dsPIC33AK 1個で、仮想モーター2軸を動かす。**

[English](README.md) · [配線と試験手順](docs/EV80L65A_TWINCAT_HIL_JA.md) · [100 kHz実験](docs/AK512_TIMER_100K_JA.md) · [PeripheralCore](third_party/PeripheralCore)

dsPIC33AK512MPS512とLAN9253で、EtherCATの指令受信から固定小数点FOC、三相RL負荷の応答までを追えます。標準構成はSM2の更新を受理するたびに仮想時間を1 ms進めます。タイマーで動かすRL40は別の構成です。

> **評価対象は仮想軸です。** 実モーター用の出力はありません。インバーターとモーターは接続せず、試験用イメージを実機に書き込まないでください。

## まずPCで2軸を試す

Linux、Python 3.10以降、Git、C11コンパイラを使います。取得後は基板もSSCも不要です。

```sh
git clone --recurse-submodules https://github.com/OnigiriCore/Shaftware.git
cd Shaftware
python3 -m unittest discover -s tests/ssc -v
python3 third_party/PeripheralCore/tools/mcu.py host
```

既存の作業ツリーなら、先に `git submodule update --init --recursive` を実行します。最初の試験はSPIの期限、FIFO、時刻、XMLとEEPROMの整合性を確認します。次の試験では、FOCの数値精度、LAN9253の転送、符号付きPDOの全65,536通りを確認できます。

## CSVから制御ゲインを作る

```sh
python3 tools/shaft_identify.py build/example.csv --demo --out build/fit
python3 tools/shaft_identify.py build/example.csv --out build/fit
```

1行目で模擬データを生成し、2行目で同じデータを再解析します。成功時の出力は `motors.json` と `shaft_rl.h` です。抵抗RとインダクタンスLd・Lqから帯域350 HzのQ15 PI係数を求めます。

入力CSVの列は `axis,dq,time_us,voltage_v,current_a` です。各軸のd・qごとに時刻0から25 µs間隔で128点以上を用意します。末尾の4分の1は検証用に残し、励振を変化させてください。仮想モデルは10 Aフルスケール、24 Vを想定しています。[入力条件と検証方法](README.md#rl40)も確認してください。

| RL40の制御ループ | 設定レート | 仮想1 msあたり |
|---|---:|---:|
| 電流 | 40 kHz | 40回 |
| 速度 | 10 kHz | 10回 |
| 位置 | 4 kHz | 4回 |

Host試験では125 µs間隔で800組のPDOを再生し、タイマーの周回、指令の途絶、再開、両軸の異常時動作を確認します。このレートはスケジュール上の設定値です。

## 2軸演算部のコードサイズ

dsPIC33AK512MPS512、XC-DSC 4.00、MP DFP 1.6.273で、同じRL40スケジューラとFOCをリンクしました。基準はPeripheralCoreの `c4c1edf4` です。

| 最適化 | 更新前 | 更新後 | 差分 |
|---|---:|---:|---:|
| `-O1` | 7,556 B | 7,544 B | −12 B |
| `-O3` | 9,788 B | 9,816 B | +28 B |

`XCDSC_ROOT` と `DSPIC33AK_MP_DFP_ROOT` を設定し、`python3 tools/check_rl40_target.py` でリンクとデバイス固有部のコンパイルを確認できます。表はSSCを含まない演算用ELFの実行セクション合計です。タイマー、SPI/DMA、PDIは別途コンパイルしています。実行時間と実機上の余裕は未測定です。

## EtherCATとの接続

- CSP・CSV・CSTを扱い、各軸は個別にQuick Stopできます。PDOは送受信それぞれ13バイト×2軸です。
- [SSCを使うHost試験](README.md#test-the-stack-on-the-host)には、正規に入手したBeckhoff SSC V5.13が別途必要です。SSCはリポジトリ外に展開します。
- [オフライン評価](README.md#build-an-offline-evaluation-set)のIDは試験用です。TwinCAT OP、実機タイミング、適合試験は未確認です。

[Apache-2.0](LICENSE) · [権利表示](NOTICE) · [配布条件](README.md#distribution)

SSC、ベンダーのツールやデバイスパック、生成したFWは同梱していません。各提供元の利用条件を確認してください。
