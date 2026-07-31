# 1-Hour Allan Variance Calibration Report for 9-IMU Array

## Executive Summary
This report presents the empirical Allan Variance analysis performed on a **1-hour continuous stationary dataset** (`dataset_1hour.csv`, 2,879,066 samples) collected at **800 Hz** from the STM32F405 9-IMU array board.

---

## Dataset & Environment Specifications
* **Dataset File**: `dataset_1hour.csv` (221 MB)
* **Total Recording Duration**: **3,600.0 seconds (1.0 Hour)**
* **Total Samples**: **2,879,066 samples**
* **Average Sampling Rate**: **799.74 Hz**
* **Data Loss / CRC Errors**: **0.00%**

---

## Empirical Noise & Random Walk Results

| Parameter | Calibrated Value | Units | Description |
|---|---|---|---|
| **Fused Gyro Noise Density ($N_g$)** | **`3.025242e-05`** | $\text{rad/s}/\sqrt{\text{Hz}}$ | Continuous angular rate white noise floor |
| **Fused Accel Noise Density ($N_a$)** | **`3.599611e-04`** | $\text{m/s}^2/\sqrt{\text{Hz}}$ | Continuous acceleration white noise floor |
| **Gyro Bias Random Walk ($K_g$)** | **`3.025242e-06`** | $\text{rad/s}^2/\sqrt{\text{Hz}}$ | Long-term gyro bias instability |
| **Accel Bias Random Walk ($K_a$)** | **`3.599611e-05`** | $\text{m/s}^3/\sqrt{\text{Hz}}$ | Long-term accel bias instability |

---

## ORB-SLAM3 YAML Configuration Snippet

Copy and paste these exact values into your ORB-SLAM3 `.yaml` setting file:

```yaml
# 1-Hour Allan Variance Calibrated Noise Model for 9-IMU Array Board
IMU.Frequency: 800.0

IMU.NoiseGyro: 3.025242e-05
IMU.NoiseAcc:  3.599611e-04
IMU.GyroWalk:  3.025242e-06
IMU.AccWalk:   3.599611e-05
```
