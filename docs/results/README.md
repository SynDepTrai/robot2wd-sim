# Phân tích kết quả mô phỏng

Số liệu: `report.md` (sinh bởi `scripts/run_eval_batch.sh`, ngày 2026-12-22, thông số xe thật; UMBmark 5 lần mỗi chiều, EKF 10 lần với 10 chuỗi nhiễu
khác nhau, Nav2 20 đích ngẫu nhiên). Chạy lại: `bash scripts/run_eval_batch.sh` (khoảng 1 giờ).

## Nav2

20/20 đích thành công, sai số vị trí thật tại đích 0,069 ± 0,035 m (lớn nhất 0,165 m), với dung sai đích của Nav2 là 0,10 m
theo ước lượng AMCL. Mô phỏng có giới hạn tốc độ từng bánh giống firmware (110,5 rpm).

## UMBmark

Sai số điểm cuối khác nhau giữa hai chiều (0,137 m ngược chiều kim đồng hồ, 0,110 m cùng chiều) và sai số hướng đổi dấu:
dấu hiệu của sai số hệ thống (độ lệch góc 0,01 rad/s đặt vào encoder mô phỏng, chỉ khi robot chuyển động), đúng như phương pháp
UMBmark dùng để phát hiện. Độ lệch giữa các lần chạy nhỏ (độ lệch chuẩn ≤ 0,005 m) vì nhiễu ngẫu nhiên nhỏ so với bias.

## EKF: nguồn vận tốc góc

Giả định của mô phỏng: encoder lệch 0,02 rad/s khi chuyển động; con quay (MPU6050) còn bias 0,003 rad/s sau khi firmware tự
hiệu chỉnh lúc khởi động, dấu +/- ngẫu nhiên mỗi lần chạy. Hình vuông 1,5 m, khoảng 80 s, 10 lần chạy.

| Cấu hình | Sai số hướng cuối (rad) |
|---|---|
| Không IMU | 0,629 ± 0,004 |
| Encoder + IMU cùng cho vận tốc góc (mặc định, như linorobot2) | 0,367 ± 0,147: hai nhóm, 0,28 (7 lần) và 0,58 (3 lần) |
| Vận tốc góc chỉ từ IMU | 0,238 ± 0,009 |

**Đọc kết quả:**
- **Chỉ từ IMU** tích luỹ trọn bias con quay: 0,003 rad/s × ~80 s ≈ 0,24 rad, đúng như đo được, và ổn định giữa các lần chạy.
- **Encoder + IMU** cho kết quả hai nhóm tuỳ dấu của bias con quay: cùng chiều với bias encoder thì hai lỗi cộng dồn (0,58),
  ngược chiều thì bù trừ một phần (0,28). EKF cân hai nguồn theo covariance, mà covariance chỉ mô tả nhiễu ngẫu nhiên chứ không
  mô tả bias, nên nó giữ lại một phần của **cả hai** bias.
- **Không IMU** chịu trọn bias encoder.

**Kết luận phụ thuộc giả định:** "chỉ từ IMU" thắng ở đây vì bias encoder giả định (0,02) lớn gấp gần 7 lần bias con quay (0,003).
Nếu sau khi hiệu chỉnh `COUNTS_PER_REV` và `LR_WHEELS_DISTANCE` bias encoder thật nhỏ hơn nhiều, hoặc MPU6050 trôi nhiều hơn khi
nóng lên, thứ tự có thể đảo ngược. Phiên bản trước của báo cáo (IMU không có bias) cho "chỉ từ IMU" gần như không sai (0,008 rad):
đó là kết quả quá lạc quan.

Biểu đồ `ekf_yaw_error.png`: sai số tăng gần tuyến tính theo thời gian ở cả ba cấu hình; hai nhóm màu xanh dương là hai trường hợp
dấu bias.

## Khuyến nghị cho robot thật

Giữ cấu hình mặc định (`ekf.yaml`, encoder + IMU) cho lần chạy đầu. Sau khi hiệu chỉnh encoder (`firmware/README.md`):
1. Đo bias thật của con quay: robot đứng yên vài phút, lấy trung bình `angular_velocity.z` trong `/imu/data`.
2. Chạy UMBmark thật (hình vuông 1,5 m cả hai chiều, đo điểm cuối bằng thước) với `ekf.yaml` và với cấu hình `ekf_imu_yaw`
   trong `config/ekf_compare.yaml`, rồi chọn cấu hình sai số nhỏ hơn.
3. Có thể điền bias đo được vào `imu_gyro_bias` và `odom_ang_bias` để mô phỏng khớp robot thật, rồi chạy lại `run_eval_batch.sh`.

Đây là một thí nghiệm có giá trị cho báo cáo đồ án: so sánh dự đoán của mô phỏng với đo đạc thật.
