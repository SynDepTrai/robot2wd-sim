# Phân tích kết quả mô phỏng

Số liệu: `report.md` (sinh bởi `scripts/run_eval_batch.sh`, ngày 2026-12-16; UMBmark 5 lần mỗi chiều, EKF 10 lần với 10 chuỗi nhiễu
khác nhau, Nav2 20 đích ngẫu nhiên). Chạy lại: `bash scripts/run_eval_batch.sh` (khoảng 1 giờ).

## Nav2

20/20 đích thành công, sai số vị trí thật tại đích 0,074 ± 0,031 m (lớn nhất 0,158 m), với dung sai đích của Nav2 là 0,10 m
theo ước lượng AMCL. Trong phòng mô phỏng, chuỗi AMCL + Nav2 với tốc độ 0,14 m/s làm việc ổn định.

## UMBmark

Sai số điểm cuối khác nhau rõ giữa hai chiều (0,094 m ngược chiều kim đồng hồ so với 0,153 m cùng chiều), và sai số hướng đổi dấu.
Đây là dấu hiệu của sai số hệ thống (ở đây là độ lệch góc 0,01 rad/s đặt vào encoder mô phỏng), đúng như phương pháp UMBmark
dùng để phát hiện. Độ lệch giữa các lần chạy rất nhỏ (≤ 0,003 m) vì nhiễu ngẫu nhiên của mô phỏng nhỏ so với bias.

## EKF: nguồn vận tốc góc

| Cấu hình | Sai số hướng cuối (rad) |
|---|---|
| Không IMU | 0,687 ± 0,005 |
| Encoder + IMU cùng cho vận tốc góc (cấu hình mặc định, như linorobot2) | 0,454 ± 0,006 |
| Vận tốc góc chỉ từ IMU | 0,008 ± 0,007 |

**Vì sao fuse cả hai nguồn chỉ cải thiện vừa phải:** EKF cân hai phép đo vận tốc góc theo covariance. Khi robot đi thẳng,
phương sai của encoder (~3,7e-5) và của con quay (2,5e-5, đã được điền đúng trong mô phỏng) xấp xỉ nhau, nên EKF lấy trung bình,
và một phần lớn bias của encoder vẫn còn (ở đây khoảng 2/3). Covariance chỉ mô tả nhiễu ngẫu nhiên, không mô tả bias.
Biểu đồ `ekf_yaw_error.png` cho thấy sai số tăng tuyến tính trên các cạnh thẳng của cả hai cấu hình có dùng encoder.

**Giới hạn của kết luận:** IMU mô phỏng **không có bias**, còn MPU6050 thật có gyro bias đáng kể và thay đổi theo nhiệt độ.
Vì vậy "vận tốc góc chỉ từ IMU" thắng tuyệt đối trong mô phỏng nhưng chưa chắc thắng trên robot thật.

## Khuyến nghị cho robot thật

Giữ cấu hình mặc định (`ekf.yaml`, encoder + IMU) cho lần chạy đầu. Sau khi hiệu chỉnh encoder (`firmware/README.md`), chạy UMBmark
thật: lái hình vuông 1,5 m theo cả hai chiều, đo điểm cuối bằng thước. Làm một lần với `ekf.yaml`, một lần với cấu hình `ekf_imu_yaw`
trong `config/ekf_compare.yaml`, rồi chọn cấu hình có sai số nhỏ hơn. Đây cũng là một thí nghiệm có giá trị cho báo cáo đồ án.
