# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Claude Code (Claude Opus) | Đọc đề, tìm 4 lỗi cài sẵn B1–B4, viết các TODO trong `starter/`, soạn nháp báo cáo từ số liệu trong `results/` | (1) Bản đầu của `backproject` mất ký tự xuống dòng khi chèn mã, sinh ra dòng lệnh khó đọc; phát hiện khi đọc lại tệp và viết lại cho gọn. (2) Ước lượng d bằng fit Δu = a + b/Z cho −5,37 cm nhưng quét lưới ra −4,33 cm; kiểm tra lại thì đúng như GUIDE nói: fit bỏ qua 0,3 m giữa camera và LiDAR, nên phải tin kết quả quét lưới (RMS 0,056 px). |

Kết quả tự kiểm chứng: τ ước lượng = 99,25 ms. Kiểm độc lập bằng `world_shift` với τ = 0: độ dịch S1 = 0,1493 m ở v = 1,500 m/s → τ ≈ 99,5 ms; S2 = 0,0736 m ở v = 0,750 m/s → τ ≈ 98,2 ms. Hai cách đo (cost pixel và độ dịch trong {W}) khớp nhau trong 1,5 ms, và sau khi bù τ độ dịch còn < 1 mm. Ngoài ra chạy `python evaluate.py` trên P1, P2 công khai: Δθ ≤ 0,004°, Δd ≤ 0,07 cm, Δτ = 0 ms.

## Việc tốn nhiều thời gian nhất

CP5: viết đúng chuỗi {L} → {B} → {W} (pose lúc LiDAR đo) → {B} (pose lúc camera chụp) → {C} cho nhiều điểm cùng lúc, đặc biệt chiều ngược {W} → {B} cần Rᵀ (dùng `einsum("nji,nj->ni")` thay vì `"nij"`). Và hiểu vì sao τ theo calib ban đầu (116,75 ms) lệch 17,5 ms so với τ theo calib đã sửa: lệch yaw θ ≈ −1,31° khi quay 90°/s trông giống lệch thời gian θ/ω ≈ 14,6 ms.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Driver LiDAR gắn timestamp lúc nào (đầu vòng quét, cuối vòng quét hay lúc nhận gói) và camera có cung cấp thời điểm phơi sáng không. Sau đó cho robot quay tại chỗ trước một mốc cố định để đo τ, vì đứng yên không đo được τ và lệch yaw sẽ trộn vào τ nếu chưa hiệu chuẩn extrinsics trước.
