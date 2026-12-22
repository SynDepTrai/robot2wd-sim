# Kết quả đánh giá trong mô phỏng

Sinh bởi `eval_report` từ các file CSV trong `results/`. Mọi sai số đo bằng vị trí thật của Gazebo (`/ground_truth/pose`).

## UMBmark (hình vuông hở, cạnh 1,5 m, `odom_ang_bias` 0,01 rad/s)

| Chiều | Sai số điểm cuối (m) | Sai số hướng (rad, có dấu) |
|---|---|---|
| Ngược chiều kim đồng hồ | 0.137 ± 0.003 (n=5) | 0.131 ± 0.002 (n=5) |
| Cùng chiều kim đồng hồ | 0.110 ± 0.005 (n=5) | -0.106 ± 0.004 (n=5) |

## Nav2: 20 đích ngẫu nhiên trong phòng mô phỏng

- Tỉ lệ thành công: **20/20** (100%)
- Sai số vị trí thật tại đích (m): 0.069 ± 0.035 (n=20), lớn nhất 0.165
- Thời gian mỗi đích (s, đồng hồ thật): 20.9 ± 8.1 (n=20)

## EKF: so sánh nguồn vận tốc góc (`odom_ang_bias` 0,02 rad/s, hình vuông 1,5 m)

Sai số cuối lần chạy so với vị trí thật của Gazebo, sau khi căn góc ban đầu.

| Cấu hình EKF | Sai số hướng cuối (rad) | Sai số vị trí cuối (m) |
|---|---|---|
| Không IMU (vyaw từ encoder) | 0.629 ± 0.004 (n=10) | 0.578 ± 0.009 (n=10) |
| Encoder + IMU cùng cho vyaw | 0.367 ± 0.147 (n=10) | 0.332 ± 0.122 (n=10) |
| vyaw chỉ từ IMU | 0.238 ± 0.009 (n=10) | 0.220 ± 0.015 (n=10) |

![Sai số hướng theo thời gian](ekf_yaw_error.png)
