# AMR ROS 2 系統架構與 Isaac Sim 模擬驗證

本 repository 整理本人於產業界任職期間（2025.05 起）參與之自主移動機器人（AMR）軟體系統架構，以及本人負責之項目。

> **說明**：本 repository 僅含架構說明，**不含任何公司程式碼、設定檔或內部資料**。圖中自研模組已改以功能描述命名，網路位址、版本編號、參數數值與產品型號均已移除。架構圖以 Mermaid 繪製，GitHub 會直接渲染。

## 目錄

1. [系統總覽：從車隊任務到底盤](#1-系統總覽從車隊任務到底盤)
2. [導航子系統（Nav2）](#2-導航子系統nav2)
3. [自動充電對位](#3-自動充電對位)
4. [Isaac Sim 模擬驗證架構](#4-isaac-sim-模擬驗證架構)
5. [本人負責項目](#5-本人負責項目)
6. [使用技術](#6-使用技術)

---

## 1. 系統總覽：從車隊任務到底盤

車隊管理系統（FMS）以 WebSocket 下達任務，任務管理節點解析後交由系統控制節點，分派為導航或充電對位。兩者輸出之速度指令先經速度仲裁節點（依優先權選擇指令，並以超音波觸發緊急停止），再透過 micro-ROS 傳送至 MCU 底盤。感測端包含前後兩組 2D 光達與前後兩組 RGB-D 相機；所有 ROS 2 節點於 Docker 容器內執行，每次任務自動錄製 rosbag 供事後分析。

```mermaid
flowchart TB
    FMS["車隊管理系統（FMS）"]
    subgraph CT["ROS 2 容器（Docker）"]
        TASK["任務管理<br/>任務狀態機"]
        SYS["系統控制<br/>任務分派與 API"]
        NAV["Nav2 導航<br/>BT・NavFn・MPPI・AMCL"]
        DOCK["自動充電對位<br/>AprilTag＋狀態機"]
        MERGE["光達掃描合併<br/>前後光達 → /scan"]
        CAM["相機避障<br/>點雲 → 虛擬掃描"]
        TAG["AprilTag 偵測<br/>充電座標記 → TF"]
        ARB["速度仲裁<br/>優先權＋超音波急停"]
        BRIDGE["下位機橋接<br/>micro-ROS"]
        POSE["里程計轉換<br/>odom → base_link TF"]
        REC["任務資料錄製<br/>rosbag"]
    end
    subgraph HW["車體硬體"]
        MCU["MCU 底盤<br/>馬達・里程計・超音波・電池"]
        LIDAR["前後 2D 光達"]
        RGBD["前後 RGB-D 相機"]
    end
    FMS -->|"WebSocket 任務"| TASK
    TASK -->|"任務指令"| SYS
    SYS -->|"navigate_to_pose"| NAV
    SYS -->|"充電任務"| DOCK
    LIDAR --> MERGE
    MERGE -->|"/scan"| NAV
    RGBD --> CAM
    CAM -->|"camera scan"| NAV
    RGBD --> TAG
    TAG -->|"tag TF"| DOCK
    NAV -->|"/cmd_vel_nav"| ARB
    DOCK -->|"/cmd_vel_dock"| ARB
    ARB -->|"/cmd_vel"| BRIDGE
    BRIDGE <-->|"micro-ROS 序列埠"| MCU
    BRIDGE -->|"/odom"| POSE
    POSE -->|"TF"| NAV
    TASK -.->|"開始／停止錄製"| REC
```

## 2. 導航子系統（Nav2）

行為樹（BT）協調全域規劃、路徑平滑、局部控制與恢復行為。全域規劃採用 NavFn；局部控制採用 MPPI，並以 RotationShim 於出發前先原地轉向至路徑方向。Costmap 融合靜態地圖、光達與相機障礙物、膨脹層及禁制區（keepout filter）；定位採用 AMCL 粒子濾波。控制器輸出經速度平滑器限制加減速後，送往速度仲裁節點。

```mermaid
flowchart LR
    GOAL["導航目標<br/>navigate_to_pose"] --> BT
    subgraph N2["Nav2（lifecycle 管理）"]
        BT["BT Navigator<br/>規劃・跟隨・恢復"]
        PLAN["Planner Server<br/>NavFn"]
        SMOOTH["Smoother Server"]
        CTRL["Controller Server<br/>MPPI＋RotationShim"]
        BEH["Behavior Server<br/>Spin・BackUp・Wait"]
        GC["Global Costmap<br/>地圖・障礙物・膨脹・禁制區"]
        LC["Local Costmap<br/>障礙物・膨脹・禁制區"]
        AMCL["AMCL<br/>粒子濾波定位"]
        MAP["Map Server<br/>地圖＋禁制區遮罩"]
        VS["Velocity Smoother<br/>加減速限制"]
    end
    SENS["光達 /scan<br/>相機虛擬掃描"]
    ODOM["/odom・TF"]
    ARB["速度仲裁"]
    BT -->|"compute_path"| PLAN
    BT -->|"smooth_path"| SMOOTH
    BT -->|"follow_path"| CTRL
    BT -->|"recovery"| BEH
    GC --> PLAN
    LC --> CTRL
    MAP -->|"地圖・keepout"| GC
    MAP -->|"keepout"| LC
    MAP --> AMCL
    SENS --> GC
    SENS --> LC
    SENS --> AMCL
    AMCL -->|"TF map → odom"| GC
    ODOM --> CTRL
    CTRL --> VS
    VS -->|"/cmd_vel_nav"| ARB
    ARB -.->|"緊急停止"| CTRL
```

## 3. 自動充電對位

系統控制下達充電任務後，對位服務以 10 Hz 週期執行對位狀態機，融合 AprilTag 估測之充電座位姿、後方超音波距離與電池狀態，輸出對位速度指令。若對位失敗，則透過 Nav2 精準導航回到充電座前方之起點重新對位（redock）；確認充電後，通知任務管理切換充電模式。

```mermaid
flowchart LR
    SYS["系統控制<br/>充電任務"] -->|"/docking_task"| MGR["對位任務管理"]
    MGR -->|"開始對位"| SVC["充電對位服務<br/>10 Hz"]
    SVC <-->|"觀測 → 狀態更新"| CORE["對位狀態機"]
    TAG["AprilTag 偵測"] -->|"充電座位姿 TF"| SVC
    TAG --> AXIS["充電座軸線估計"]
    AXIS -->|"對位參考點"| SVC
    MCU["MCU<br/>後方超音波・電池狀態"] --> SVC
    SVC -->|"/cmd_vel_dock"| ARB["速度仲裁"]
    SVC -.->|"redock"| NAV["Nav2 精準導航"]
    SVC -.->|"充電模式"| TASK["任務管理"]
```

```mermaid
stateDiagram-v2
    [*] --> SEARCHING : 收到充電任務
    SEARCHING --> APPROACH : 偵測到充電座標記
    APPROACH --> FINAL : 接近充電座
    FINAL --> WAIT_STATUS : 到位
    WAIT_STATUS --> [*] : 確認充電
    APPROACH --> REDOCK : 對位失敗
    FINAL --> REDOCK : 對位失敗
    WAIT_STATUS --> REDOCK : 未偵測到充電
    REDOCK --> SEARCHING : Nav2 精準導航回起點
```

## 4. Isaac Sim 模擬驗證架構

模擬以 NVIDIA Isaac Sim 取代車體硬體，實車之 ROS 2 程式原封不動執行（僅以模擬下位機取代 MCU），使模擬驗證之對象即為實際出貨之軟體。宿主機上之 ROS 2 中繼節點負責彌補模擬與實車之差異：重新標記光達時間戳記並遮除車身、模擬充電座接觸與後方超音波，以及（選用）底盤動態與里程計延遲模型。測試腳本可批次執行導航繞行與充電對位，並自動產出摘要、分析與 rosbag。

```mermaid
flowchart TB
    subgraph TOOLS["自動化腳本（開發者手動或每日排程）"]
        IMP["場景匯入<br/>組裝 stage・啟動模擬"]
        START["啟動腳本<br/>等待 /clock → 中繼 → 軟體堆疊"]
        BENCH["測試腳本<br/>導航繞行・充電對位"]
    end
    USD[("USD 資產<br/>車體・場域")]
    RPT[("測試報告<br/>摘要・分析・rosbag")]
    subgraph SC["Isaac Sim 容器（GPU）"]
        MOV["動態障礙物"]
        SIM["Isaac Sim<br/>物理・光達・相機・ROS 2 Bridge"]
    end
    subgraph RL["宿主機 ROS 2 中繼"]
        RST["光達時間戳記重標<br/>＋車身遮蔽"]
        DIO["充電座接觸<br/>＋後方超音波模擬"]
        BASE["底盤動態與里程計延遲模型<br/>（選用）"]
    end
    subgraph ST["ros2_amr 軟體堆疊（與實車相同）"]
        AMR["導航・充電對位・任務管理<br/>以模擬下位機取代 MCU"]
    end
    USD --> IMP
    IMP -->|"組裝並啟動"| SIM
    MOV --> SIM
    START -->|"依序啟動中繼與軟體堆疊"| AMR
    BENCH -->|"導航目標・對位任務"| AMR
    BENCH -->|"寫入"| RPT
    SIM -->|"前後光達原始掃描"| RST
    SIM -->|"充電座 TF"| DIO
    RST -->|"/scan"| AMR
    DIO -->|"超音波・充電接觸"| AMR
    SIM -->|"/clock・/odom・TF・相機"| AMR
    AMR -->|"/cmd_vel"| SIM
    AMR -.->|"/cmd_vel（選用）"| BASE
    BASE -.->|"加入延遲之指令"| SIM
```

## 5. 本人負責項目

| 項目 | 內容 | 對應架構 |
|---|---|---|
| 自動化模擬驗證 | 建立 Isaac Sim 自動化模擬驗證流程：模擬車執行與實車相同之 ROS 2 程式，並可由車隊管理系統派發任務；場景建置、多趟任務執行、資料錄製至比較報告產出均已自動化。 | 第 4 節 |
| 底盤動態建模 | 以階躍測試量測實車底盤之控制延遲（約 0.3 秒）、最低輪速與加減速限制，納入模擬底盤模型後，模擬得以重現實車之擺頭現象。 | 第 4 節：底盤動態模型 |
| 模擬光達修正 | 比對實車與模擬之光達資料，發現並修正模擬光達之近距離盲區。 | 第 4 節：光達中繼 |
| 定位誤差根因分析 | 以陀螺儀及另一套定位演算法交叉比對實車旋轉資料，查明光達時間戳記與實際掃描時間不一致之根因；修正後，旋轉後之角度偏差由約 3.2 度降至約 0.5 度。 | 第 1、2 節 |
| 導航功能開發 | Nav2 導航調校、地圖切換、禁制區與受阻脫困行為。 | 第 2 節 |
| 自動充電對位 | 參與 AprilTag 視覺充電對位移植至 ROS 2，修正定位濾波器之初始化缺陷，提升對位成功率。 | 第 3 節 |
| 新產品導入 | 參與新機型與 ROS 2 平台導入：訂定可量測之驗收規格，以 Git 子模組與 Docker 管理多機型軟體版本，執行出貨前測試。 | 全系統 |

## 6. 使用技術

ROS 2、Nav2（BT Navigator、NavFn、MPPI、AMCL、Costmap 2D）、NVIDIA Isaac Sim（USD）、micro-ROS、AprilTag、Intel RealSense、Docker、Git、Python、C++
