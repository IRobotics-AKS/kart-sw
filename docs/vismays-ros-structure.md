---
title: AKS ROS 2 Structure
--- 

```mermaid
flowchart LR
    subgraph Sensors
        IMU
        GNSS
        subgraph Cameras
            OAK_L[Oak-1 Left]
            OAK_R[Oak-1 Right]
            OAK_S[Oak-D Stereo]
        end
        subgraph Encoders
            ENC_S[Steer Encoder]
            ENC_D[Drive Encoder]
        end
    end
    subgraph Subsystems
        Perception
        StateEst[State Estimation]
        TrajGen[Trajectory Generation]
        Control
        MCU
    end

    GNSS -->|/sensors/gnss| StateEst
    IMU -->|/sensors/imu| StateEst
    ENC_S -->|/sensors/enc/steer| StateEst
    ENC_D -->|/sensors/enc/drive| StateEst
    OAK_S -->|/sensors/cam/stereo| Perception
    OAK_L -->|/sensors/cam/left| Perception
    OAK_R -->|/sensors/cam/right| Perception
    Perception --> StateEst
    StateEst -->|state/pose| TrajGen
    TrajGen --> Control
```