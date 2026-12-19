# MAVLink 教學系列範例（PX4 v1.17.0 SITL 驗證）

這個資料夾收集「MAVLink 教學系列」各篇文章裡的範例程式，並用 GitHub Actions 在
PX4 v1.17.0 SITL（SIH 四軸，`sihsim_quadx`）上實際執行。

- 每個子資料夾對應一個主題，程式內容和文章裡的程式碼一致（檔名是這裡取的）。
- `ci/tests.py` 列出每支範例怎麼跑、對應哪篇文章；`ci/runner.py` 負責開 SITL、跑程式、收輸出。
- Workflow：`.github/workflows/mavlink-sitl-validation.yml`（全部範例）、
  `.github/workflows/sitl-tutorial-workflow.yml`（「SITL 測試環境深入」裡那份 workflow 原樣執行）。

本地跑法（已經編好 PX4 v1.17.0 SITL，`PX4_DIR` 指向 PX4-Autopilot）：

```bash
pip install pymavlink pytest pyulog mavsdk-grpc
python3 ci/runner.py basics
```
