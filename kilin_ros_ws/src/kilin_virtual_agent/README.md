# Kilin Virtual Agent

原本的 `kilin_virtual_agent` 使用 gRPC 模擬 sbRIO。`kilin_stm32_virtual_agent` 使用 Python 標準函式庫獨立解析 UDP v15，供正式 STM32 Bridge 做本機測試。

## 自動測試

在已建置的 ROS 2 Humble 工作區執行以下指令。測試不開啟 Panel，不需要硬體。

```bash
cd ~/kilin_ws/kilin_ros_ws
source install/setup.bash
colcon test --packages-select kilin_virtual_agent kilin_ros2_bridge \
  --return-code-on-test-failure --ctest-args -R '^(stm32_agent|test_conversion)$' -V
```

`test_conversion` 是 Bridge 的 GoogleTest。`stm32_agent` 包含模擬器單元測試和 ROS 2 整合測試。整合測試使用獨立 Topic 命名空間和臨時本機 UDP 埠，啟動正式 Bridge，驗證馬達、電源及 Hub 模式切換。

## 手動操作

```bash
ros2 launch kilin_virtual_agent stm32_virtual.launch.py
```

Launch 啟動模擬器、Bridge 和 Panel，將 Bridge 的本機與目標 IP 都覆蓋為 `127.0.0.1`，使用 UDP 46001。ROS 2 沿用啟動 Terminal 的網路設定，仍使用原本的四個 Topic。請勿同時在同一 ROS domain 啟動實車 Bridge 或其他控制來源。

模擬器收到全部 REST、電源關閉的新 Session 後，以 1 kHz 為目標週期回傳狀態。100 ms 未收到有效命令就暫停回授。時間同步只回覆查詢，不寫入系統時鐘或 SD 卡。

位置與扭矩直接回授，Hub 速度依實際經過時間積分，切換模式時模擬一個週期的 REST Pending。Set Zero 將位置清零，Hall 只回報模式。電源開關回傳請求值，通道 n（0～11）固定為 (10+n)/100 A 和 (1200+n)/100 V。這些數值只用於檢查欄位順序和縮放。未模擬實體動力學、電源保護或完整校正流程。
