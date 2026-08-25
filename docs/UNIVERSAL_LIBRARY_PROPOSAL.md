# 汎用ライブラリ化（Universal DTOF LiDAR Library）への拡張構想

> [!NOTE]
> **【2026-08-26 状況更新】** 本構想の一部は実現済みです。ライブラリは `DTOFLaserSensor_RS485`(クラス名 `DTOFLaserSensor`)へ改名し、汎用の「RS485/1kHz級 DTOF レーザー測距センサ用ライブラリ」として再定義しました(下記候補の `DTOFLidar_RS485` を一旦採用後、単点センサをLiDARと呼ぶ違和感を避けるため LaserSensor に変更)。
> BOJKE BLR-4000-485 は**同一プロトコル**で動作することが実機確認されたため(下記 §3 ②の BOJKE 用プロファイル案は当時の仮説で、実際にはレジスタマップが異なりませんでした)、現時点ではプロファイル注入方式は**採用していません**(YAGNI)。今後、レジスタマップの異なる機種に対応する必要が生じた場合に、本構想のプロファイル注入設計を導入します。

このドキュメントは、Siman SDF-04D / Surertech BT08M だけでなく、BOJKE BL系列などの類似した RS485/Modbus 接続の中国製レーザー変位センサ群（Single-Point LiDAR based on DTOF）を全般的に扱える**ユニバーサル・ライブラリ**へ進化させるためのアイデアと設計案をメモしたものです。

## 1. ライブラリ名のアイデア

機能や技術仕様（DTOF、LiDAR、RS485）を強調したかっこいいネーミング案です。

* **`DTOFSinglePointLidar`**（技術仕様をストレートに表した硬派な名前。イチオシ）
* **`ModbusDTOFLidar`**（通信方式と計測方式の組み合わせ）
* **`UniversalDTOFLidar`**（汎用性をアピールしつつDTOFを強調）
* **`RS485SinglePointLidar`**（ハードウェア接続とセンサの種類が明確）

Arduino Library Manager での探しやすさを考慮すると `DTOFLidar_RS485` のような名前も実用的です。

## 2. アーキテクチャ設計案（プロファイル注入方式）

Modbusによる通信の「ガワ（CRC計算やフレームの送受信の仕組み）」は全メーカー共通ですが、メーカーや機種によって「レジスタのアドレス」や「ファンクションコード(FC)」が異なります。
これを解決するため、**レジスタ定義のみを構造体（プロファイル）として外出しにし、メインクラスの初期化時に注入する（Dependency Injection）設計**を採用します。

### メリット
* **コアロジックの肥大化防止**: 機種ごとの `if (model == A)` のような分岐が一切不要になり、バグの混入を防げます。
* **高い拡張性**: 新しい（未知の）センサを入手しても、ライブラリ本体を書き換えることなく、スケッチ側で数行のプロファイルを定義して渡すだけで即座に動かせます。

---

## 3. 実装コードのイメージ

### ① プロファイル定義の共通ヘッダ (`LidarProfile.h`)
```cpp
#pragma once
#include <stdint.h>

// センサ固有のレジスタマップとFCを定義する構造体
struct LidarProfile {
    const char* modelName;

    // 距離読み出し
    uint16_t regDistance;
    uint8_t  fcReadDistance;
    uint8_t  distanceRegCount;

    // ボーレート読み書き
    uint16_t regBaudRate;
    uint8_t  fcReadBaudRate;
    uint8_t  fcWriteBaudRate;

    // スレーブアドレス読み書き
    uint16_t regSlaveAddr;
    uint8_t  fcReadSlaveAddr;
    uint8_t  fcWriteSlaveAddr;
};
```

### ② 各メーカーの定義ファイル (`profiles/Surertech_BT08M.h` など)
```cpp
#pragma once
#include "LidarProfile.h"

// Surertech BT08M / Siman SDF-04D 用のプロファイル
constexpr LidarProfile PROFILE_SURERTECH_BT08M = {
    "Surertech BT08M-RS485",
    0x0000, 0x03, 1,     // 距離: Reg 0, FC 03, 1レジスタ
    0x0001, 0x03, 0x06,  // ボーレート: Reg 1, FC 03(読)/06(書)
    0x0002, 0x03, 0x06   // アドレス: Reg 2, FC 03(読)/06(書)
};

// BOJKE BL系列 用のプロファイル
constexpr LidarProfile PROFILE_BOJKE_BL = {
    "BOJKE BL-Series",
    0x0000, 0x04, 1,     // 距離: Reg 0, FC 04, 1レジスタ
    0x000E, 0x04, 0x10,  // ボーレート: Reg E, FC 04(読)/10(書)
    0x000F, 0x04, 0x10   // アドレス: 仮にReg Fとする
};
```

### ③ ライブラリの本体 (`DTOFSinglePointLidar.h`)
```cpp
#pragma once
#include <Arduino.h>
#include "LidarProfile.h"

class DTOFSinglePointLidar {
private:
    Stream& _serial;
    uint8_t _slaveId;
    const LidarProfile& _profile; // 注入されたプロファイルを保持

public:
    // コンストラクタ
    DTOFSinglePointLidar(Stream& serial, uint8_t slaveId, const LidarProfile& profile)
        : _serial(serial), _slaveId(slaveId), _profile(profile) {}

    // 距離の読み出し（どのセンサでも同じ関数を呼べる）
    int32_t readDistance() {
        uint8_t data[2];
        // プロファイルに定義されたアドレスとFCを使って動的に通信する
        if (modbusRead(_profile.regDistance, _profile.distanceRegCount, _profile.fcReadDistance, data)) {
            return (data[0] << 8) | data[1];
        }
        return -1;
    }

private:
    bool modbusRead(uint16_t reg, uint8_t count, uint8_t fc, uint8_t* outData) {
        // ここに共通のModbusフレーム生成・送受信・パース処理を書く
        return true;
    }
};
```

### ④ スケッチ側での使い方 (`main.ino`)
```cpp
#include <DTOFSinglePointLidar.h>
#include <profiles/Surertech_BT08M.h> // 使用するセンサのプロファイルをインクルード

// インスタンス作成時にプロファイルを渡すだけで準備完了
DTOFSinglePointLidar sensor(Serial1, 1, PROFILE_SURERTECH_BT08M);

void setup() {
    Serial.begin(115200);
    Serial1.begin(115200);
}

void loop() {
    // 操作方法は全機種共通
    int32_t dist = sensor.readDistance();
    Serial.println(dist);
    delay(100);
}
```
