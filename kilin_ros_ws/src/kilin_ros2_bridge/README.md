# Kilin ROS 2 Bridge

同一個 ROS 2 套件提供兩個執行檔。兩者都使用現有的 `kilin_msgs` 和四個 Topic，一次只啟動一個 Bridge。STM32 介面依據 [Kilin_LLC_nucleoH755 8d3711d 的 Ethernet v15](https://github.com/BioRoLa/Kilin_LLC_nucleoH755/blob/8d3711d/README.md#protocol-specification-v15-only)。

| 下位機 | 執行檔 | 啟動 Panel 與 Bridge |
|---|---|---|
| sbRIO | `kilin_ros2_bridge` | `ros2 launch kilin_panel launch.py` |
| STM32 | `kilin_stm32_bridge` | `ros2 launch kilin_panel stm32.launch.py` |

## 建置與啟動

使用 ROS 2 Humble、C++17、Linux 小端序主機。套件仍建置原有 sbRIO 執行檔，需要先依工作區說明安裝 gRPC 和 grpc_core。STM32 執行檔運行時不需啟動 gRPC Master。

```bash
cd ~/kilin_ws/kilin_ros_ws
source /opt/ros/humble/setup.bash
colcon build --packages-up-to kilin_panel kilin_ros2_bridge --cmake-args -DCMAKE_PREFIX_PATH="$HOME/kilin_ws/install/"
source install/setup.bash
```

先核對 [config/stm32.yaml](config/stm32.yaml) 中的 STM32 位址。使用一般安裝時，變更來源 YAML 後請重新建置，以更新 Launch 讀取的安裝副本。若只需啟動 Bridge 並直接讀取來源設定，可使用以下指令。

```bash
ros2 run kilin_ros2_bridge kilin_stm32_bridge --ros-args --params-file src/kilin_ros2_bridge/config/stm32.yaml
```

STM32 Launch 先啟動 Bridge，約一秒後開啟 Panel。任一程序結束，Launch 會一併關閉另一程序。單獨執行 Bridge 時，請自行結束該程序。不要同時啟動 sbRIO Bridge 或 STM32 repo 的 Python 控制面板。

**操作注意**　連線中採用最後命令保持。沒有 ROS 命令逾時，Controller 停止發布後，最後的馬達和電源請求仍會每週期重送。切換控制來源前請先發出明確的停止命令。正常結束 Bridge 時會嘗試送出一次全部 REST 及三路電源 OFF，不等待確認。網路中斷、程序被強制終止或 Relay 異常時，無法保證實體斷電。

## STM32 設定

| 參數 | 預設 | 用途 |
|---|---|---|
| `stm32_ip` | `192.168.0.154` | 開發者測試位址。實車使用 Router 分配給 STM32 的 IPv4 |
| `stm32_port` | 46001 | UDP 目的連接埠 |
| `local_ip` | `0.0.0.0` | Linux 選擇送出介面，亦可指定本機 IPv4 |
| `communication_hz` | 1000 | 送出完整馬達及電源命令的頻率，需滿足韌體命令期限 |
| `time_sync_hz` | 1 | UTC 同步頻率 |
| `feedback_timeout_ms` | 100 | 最後一筆有效 Ethernet 回授的逾時門檻 |
| `module_order` | [A, B, C, D] | Limb 1 到 4 依序使用的 ROS Module。A、B、C、D 各出現一次 |
| `hub_kt` | 0.375 | Hub 扭矩常數（N·m/A），必須為有限正數，與 STM32 的 SETTINGS.INI 一致 |

預設對應為 Limb 1 → A 左前、2 → B 右前、3 → C 左後、4 → D 右後。命令與回授共用對應表，Bridge 不額外反轉任何軸向。參考韌體的 live_hip_node() 將 Hip 3、4 對應至兩條 CAN 的 Node 2，軸向由下位機處理。實機需核對接線、前後方向及 MU150 符號。

## ROS 介面

| Topic | kilin_msgs 型別 | Bridge 行為 |
|---|---|---|
| `/motor/command` | MotorCmdStamped | 訂閱，更新全部 12 顆馬達目標 |
| `/power/command` | PowerCmdStamped | 訂閱，獨立更新三路電源 |
| `/motor/state` | MotorStateStamped | 每筆有效回授發布一次 |
| `/power/state` | PowerStateStamped | 每筆有效回授發布一次 |

四個 Topic 採用 Reliable、Volatile、Keep Last 10。兩筆 State 共用同一個 ROS 接收時間和遞增的 `header.seq`，方便 kilin_logger 配對。序號跨 Session 延續。回授速率跟隨 STM32，目標約 1 kHz。單一馬達或 ADC 樣本可能重複，沒有新封包就不發布。ROS 命令序號、UDP 命令序號、UDP 回授序號與時間同步序號各自獨立。

## UDP 與連線

同一個非阻塞 UDP Socket 收發以下小端序資料。定義見 [protocol_v15.hpp](include/kilin_ros2_bridge/protocol_v15.hpp)，ROS 訊息與封包的轉換見 [conversion.hpp](include/kilin_ros2_bridge/conversion.hpp)。此執行檔僅支援 v15，無法與 v13 韌體通訊。

| 用途 | Magic | Bytes | 內容 |
|---|---|---:|---|
| 命令 | `0x46434C4B` | 108 | 0–15 為 magic、session、sequence、rails 四個 uint32。16–107 為四組 23 B 馬達命令 |
| 回授 | `0x46464C4B` | 312 | 0–47 為 Header，48–103 為電源，104–311 為四組 52 B 馬達回授 |
| UTC 查詢 | `0x31474C4B` | 24 | magic、session、獨立序號、action 0、uint64 Unix 毫秒 |
| 記錄狀態 | `0x31534C4B` | 44 | 比對 Session、查詢序號、result 與 clock_valid |

1. STM32 需為 Running。Bridge 使用新的非零 Session，持續送全部 REST、電源 OFF。兩者可任意先後開機。連線前收到的 ROS 命令不保留。
2. 首次收到長度、Magic 和 Session 正確的回授後開始接收 ROS 命令。排程使用 monotonic clock，錯過週期直接跳過。重複和亂序的回授丟棄，分開統計序號缺口、CM4 tick 跳號、主機漏送週期及 CM7 發送錯誤。
3. 連線後立刻傳送系統 UTC 時間，之後每秒同步一次。不加時區偏移。此機制提供 SD 記錄時間，不改變 CM4 uptime 或 ROS 時鐘。同步失敗會警告，不中斷馬達通訊。Bridge 不送手動記錄 Start/Stop，板上若選擇自動記錄，完成同步後可能開始記錄。
4. 有效回授中斷達設定門檻時清空舊命令、電源請求、模式快取和切換狀態，重新建立 Socket 與 Session。連線恢復後等待新 ROS 命令。舊 Session 租期尚未結束時，下位機可能暫時不接受新 Session。

## 馬達命令

Offset 以每一組 Limb 的起點為基準。ROS 的角度使用 rad，Panel 的度數輸入由原有 GUI 轉成 rad。

| Offset | ROS 來源 | v15 值 |
|---|---|---|
| 0 | hip.motor_mode | 0 REST、2 Zero、3 Calibration、4 Position。ROS 6 轉 4 |
| 1–4 | hip.position | 機器人座標系絕對角，float32 rad |
| 5–10 | hip.kp、ki、kd | 依序 ×100、×1000、×1000，三個 uint16 |
| 11–12 | hip.torque | N·m ×1000，int16 |
| 13 | steering.motor_mode | 0、2、3、4 |
| 14–17 | steering.position | 絕對角正規化至 [0, 2π)，float32 rad |
| 18 | hub.motor_mode | 0、4、5、6、7 |
| 19–22 | Hub Target | 依模式選用 int32 或 float32 |

| Hub Mode | 來源 | 轉換 |
|---|---|---|
| 0 REST | 無 | 0 |
| 4 Position | position | rad ×18000/π，int32 cdeg |
| 5 Velocity | velocity | eRPM ×2π/600，float32 機械 rad/s |
| 6 Torque | torque | A × hub_kt，float32 N·m |
| 7 Brake | torque | A × hub_kt，負值歸零，float32 N·m |

整數欄位縮放後四捨五入。拒絕超出封包欄位範圍、非有限值、不支援的模式及不合法的校正組合，要求全組 REST 並警告，保留獨立電源請求。

- Hip Torque 使用 Position、零 PID 和前饋扭矩。ROS 6 會自動清零增益，ROS 4 保留指定的增益。兩者都使用原始 Hip 位置，需落在韌體允許範圍。舊 Panel 會將負 Hip 角包到 0～2π，實機請核對絕對角。
- Steering 動作前先 Set Zero。命令 −90° 對應 270°，360° 對應 0°。下位機使用絕對角，實機需確認跨過 0° 時的轉向與行程。
- Hub 切換模式時先送 REST，等待 CM4 已採用該命令、Ready 有效、Enabled 和 REST Pending 均清除。舊 Gateway 回報模式 255 時使用上述旗標判斷。多輪切換等整批確認後才送新模式。
- 校正時一次只選一顆 Hip 或 Steering，其餘全部 REST。Bridge 持續送出指定模式，操作員確認完成後需手動切回 REST 才能再次觸發。Hip 的模式 3 執行 MU150 歸零，Steering 執行 Hall 校正。

Hub 馬達已確認為 10 對磁極（20 極）。ROS 既有控制器輸出 RPM ×10，Bridge 將此值視為 eRPM，乘以 2π/600 換算為機械角速度 rad/s。

### 待下位機開發者確認

- 請確認 STM32 接收的 Hub 速度命令單位為 rad/s。
- Hub Torque、Brake 命令暫將 ROS 的 torque 視為 A。請確認上位機來源單位、板端 N·m 語意及兩端的 `hub_kt`。預設 1 A 對應 0.375 N·m，回授直接使用 N·m。
- Bridge 不套用台架上限。參考韌體的 Hub 位置、速度、電流限制分別為 ±360°、±200 eRPM、±1 A，煞車為 0～1 A。請確認實車韌體設定。
- 請核對 Hip、Steering、Hub 的實際接線皆為 ABCD，尤其是 Limb 2、3。參考版本的 README 接線表與 Hip 韌體映射不同。

## 馬達回授

每組 Limb 內，Hip 位於 0–15，MU150 差值 16–19，Steering 20–35，Hub 36–51。每顆馬達的 16 bytes 依序為 mode、flags、age_ms、position、velocity、effort。

| ROS 欄位 | 轉換 |
|---|---|
| motor_mode | 255 保留該馬達上次有效值，啟動／重連預設 REST。快取值無法證明目前模式 |
| error_code | Flags bit 2 Ready 為 1 時 NO_ERROR (0)，否則 TIMEOUT (1) |
| position | Hip、Steering 直接使用 rad，Hub 由 int32 cdeg ×π/18000 轉為 rad。回授不做正規化 |
| velocity | 三種馬達皆為 rad/s，bit 4 無效填 0 |
| torque | 三種馬達皆為 N·m，bit 5 無效填 0 |
| position_diff | Hip 差值直接使用 rad。其他為 0 |

Age 為 0xFFFF 表示無樣本，量測欄位填 0。Steering 與 Hub 共用 UART 回覆，Ready 不能保證 Hub 有新的量測。Hub 命令和回授的速度單位不同。

## 電源

`digital` 對應 5 V (bit 5)，`signal` 對應 12 V (bit 0)，`power` 對應 48 V (bit 1)。未使用的位元清零，忽略命令中的 clean、trigger、steering_cali。回授 clean 固定 false。

電源回授的前 8 bytes 為 rails、flags、trip、channels、age_ms 和 UART errors，接著是 24 個 int16，依序 I0、V0 至 I11、V11。只採用完整有效通道對，除以 100 得 A 及 V，缺值填 0。請核對實際 ADC 通道順序。Rails 僅表示下位機最後發出的請求，板端回覆也無法直接證明實體接點狀態。

## 後續驗證

先離線對照 v15 Python 範例的編碼、序號回繞、錯誤封包及斷線重連。再確認 Panel 和 Logger 配對、時間同步、1 kHz 長時間負載。實機上電與動作前，需核對上述電源、軸向、單位及韌體限制。編譯成功不代表已驗證通訊或硬體。
