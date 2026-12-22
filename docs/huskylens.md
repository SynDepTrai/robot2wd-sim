# HuskyLens: xác nhận trạm bằng tag

Robot dùng **HuskyLens thế hệ 1** (DFRobot SEN0305, chip K210) với thuật toán **Tag Recognition**. Khi tuần tra tới một trạm có
khai báo `tag`, robot đợi HuskyLens thấy đúng ID tag, xoay cho tag vào giữa ảnh, rồi mới tính là đã đến đúng trạm.
HuskyLens tự xử lý ảnh, Pi 4 chỉ đọc kết quả qua USB, nên không tốn CPU của Pi.

Giao thức lấy từ tài liệu chính thức `HUSKYLENS Protocol.md` (v0.5.1) và thư viện Arduino của DFRobot. Trong tài liệu, khung mẫu
`COMMAND_RETURN_ARROW` ghi checksum `0x5A` nhưng đúng phải là `0x59`; code dùng cách tính của thư viện C chính thức.

## Nối vào Raspberry Pi 4

Cắm cổng Micro-USB của HuskyLens vào một cổng USB của Pi (cáp **có truyền dữ liệu**). Cáp này cấp nguồn và truyền kết quả;
không dùng cổng Gravity 4 chân. Trên Pi, HuskyLens là một cổng nối tiếp qua chip CP2102N:

- Tốc độ **3000000 baud**, DTR và RTS phải **tắt** (node đã đặt sẵn).
- HuskyLens và bộ chuyển USB của RPLIDAR A1M8 **cùng mã USB 10c4:ea60**. Luật udev phân biệt bằng số serial của HuskyLens:
  `/dev/robot2wd_huskylens` và `/dev/robot2wd_lidar`. Thay HuskyLens khác thì sửa số serial trong `scripts/udev/99-robot2wd.rules`.

Lắp HuskyLens **thấp hơn mặt quét của LiDAR** (mũi tầng 1, trước trục bánh 17 cm, cao khoảng 8–9 cm) để không che LiDAR.

## Cài đặt trên HuskyLens (dùng nút và màn hình của nó)

1. General Settings → Protocol Type: giữ thiết lập đang dùng khi thử KNOCK thành công qua USB.
2. Chọn thuật toán **Tag Recognition**.
3. Học tag theo thứ tự: tag dán ở trạm 1 học đầu tiên (ID 1), trạm 2 là ID 2, v.v. Bật "Learn Multiple" để học nhiều tag.
   Tag là AprilTag in ra giấy; cạnh 10 cm là cỡ dùng trong mô phỏng.

## Chạy trên robot

```bash
ros2 run robot2wd_vision huskylens_node
```

Kiểm tra (đưa tag trước HuskyLens):

```bash
ros2 topic echo /huskylens/detections
```

`id` là ID tag; `bbox.center.position.x` là toạ độ pixel (ảnh 320 × 240). Không có HuskyLens thì node báo lỗi và tự thử lại mỗi 2 s.
Kiểm tra cổng bằng `ls -l /dev/robot2wd_huskylens`.

## Khai báo trạm trong waypoint

```yaml
waypoints:
  - {name: tram_1, x: 2.35, y: -0.5, yaw: 0.0, tag: 1}
  - {name: tram_2, x: -2.0, y: 2.35, yaw: 1.5708, tag: 2}
```

Đặt waypoint sao cho robot đứng trước tag trong tầm đọc (mô phỏng giả định 1,5 m và góc nhìn 60°) và quay mặt về phía tag.
Kết quả mỗi trạm: `tag=confirmed`, `tag=wrong:<ID thấy được>` (đến nhầm trạm), `tag=missing` (không thấy tag nào) hoặc `tag=skipped`
(không tới được trạm). Chỉ `confirmed` mới tính là thành công.

Tham số của `patrol`: `verify_tags` (mặc định true), `tag_timeout` (5 s chờ thấy tag), `align_to_tag` (true: xoay cho tag vào giữa ảnh).

## Mô phỏng

`huskylens_sim` phát cùng topic `/huskylens/detections` từ vị trí thật của robot trong Gazebo và vị trí tag trong
`src/robot2wd_vision/config/station_tags_sim.yaml`. Mô hình là camera lỗ kim, không mô phỏng che khuất, ánh sáng hay nhận nhầm.
Vị trí lắp, góc nhìn và tầm đọc nằm trong `robot_params.yaml` (`huskylens_*`, đều là giả định; đo lại khi có thiết bị).
