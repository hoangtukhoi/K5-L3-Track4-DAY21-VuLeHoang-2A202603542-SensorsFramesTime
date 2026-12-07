# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Sai extrinsics ᴮT_L (LiDAR lắp lệch góc yaw và/hoặc lệch ngang). Khi đứng yên pose không đổi nên độ trễ thời gian không gây lệch; chỉ còn lại sai số hình học. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Timestamp LiDAR lệch so với thời điểm đo thật (τ): ta dùng pose ở sai thời điểm nên tâm cọc bị đẩy một đoạn v·τ theo hướng chạy. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến d: Δu ≈ f·d/Z, giảm theo 1/Z (cọc xa lệch ít). Lệch xoay θ cho Δu ≈ f·tanθ gần như không đổi theo khoảng cách. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch thời gian τ: độ dịch ≈ v·τ, tỉ lệ thuận với vận tốc (1,5 m/s lệch gấp đôi 0,75 m/s); khi quay thì lệch theo ω·τ. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3 (quay tại chỗ): khi quay, cọc ở xa quét qua ảnh rất nhanh (ω·Z), nên sai τ một chút cũng gây lệch pixel lớn → đáy cost nhọn. S0 không đo được τ. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder: sai số tăng tuyến tính theo quãng đường; IMU tích phân hai lần bias nên sai số tăng theo t²; giữ mẫu GNSS cuối thì sai bằng cả quãng đường đã đi. |

## 2. Cảm biến (CP1)

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 29,99 | 2 khoảng: t = 11,773 s dài 66,8 ms; t = 16,407 s dài 66,9 ms (mỗi chỗ mất 1 khung) | — |
| LiDAR | 10,00 | không có | 94,9 |
| odom | 100,00 | không có | 9,8 |
| GNSS | 10,00 | 1 khoảng: t = 11,95 s dài 3,10 s (đi dưới mái che) | 2052,0 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 21,88, encoder 0,48, giữ mẫu GNSS cuối 45,00 (trung bình IMU + encoder: 11,18 — trộn đều làm kém đi so với encoder).

Trôi gyro khi đứng yên (S0, 0,20–4,80 s): bias ước lượng −0,01456 rad/s, yaw trôi −0,067 rad trong 4,6 s, ngoại suy 60 s là −50,1°.

Vì sao sai số vị trí của IMU tăng theo t²: gia tốc đo được có bias b không đổi. Tích phân một lần cho sai số vận tốc b·t, tích phân lần nữa cho sai số vị trí ½·b·t². Thời gian gấp đôi thì sai số gấp bốn: Δp(2t) = 4·Δp(t). Với 30 s, 21,88 m ứng với bias tương đương ≈ 2·21,88/30² ≈ 0,049 m/s². Encoder đo trực tiếp quãng đường nên sai số chỉ tích luỹ tuyến tính (trượt bánh, sai bán kính).

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 19,5–25,8 px theo u (RMS 21,53 px), dv < 0,16 px | Sai extrinsics ᴮT_L: LiDAR lắp lệch yaw θ và lệch ngang d | Ở S0 (đứng yên, τ không gây lệch) fit Δu = a + b/Z trên 6 cọc từ Z = 5,7 m đến 34,7 m (`fig_cp4_du_vs_Z.png`): cọc gần Δu = −25,8 px, cọc xa Δu = −19,5 px → có cả phần hằng số (xoay) lẫn phần 1/Z (tịnh tiến), kind = "both". Δv ≈ 0 xác nhận lệch chỉ theo yaw. | Fit: a = −18,32 px, b = −42,93 px·m. Sau quét lưới: θ = −1,312°, d = −4,33 cm; RMS tái chiếu trước/sau khi sửa: 21,53 / 0,056 px | ᴮT_L_mới = make_T(rot_z(θ)·R_cũ, t_cũ + (0, d, 0)) với θ, d ở cột bên; giữ nguyên ᴮT_C | Tệp calib (`T_B_L` trong `results/calib_corrected.json`), dùng tiếp ở Day 22 |
| Khi chạy: lệch 0,149 m theo hướng chạy ở 1,5 m/s (0,074 m ở 0,75 m/s) | Timestamp LiDAR trễ hơn thời điểm đo thật một khoảng τ (driver gắn stamp lúc nhận); nội suy pose ở sai thời điểm | (a) So độ dịch tâm cọc trong {W} ở S1 (1,5 m/s) và S2 (0,75 m/s) với τ = 0: tỉ số ≈ 2 → lệch tỉ lệ vận tốc, không phải hình học. (b) Đường cost theo τ (`fig_cp5_cost.png`): S0 phẳng, S3 đáy nhọn tại ≈ 100 ms. | τ = 99,25 ms; độ dịch ở S1/S2 = 0,1493 / 0,0736 m (tỉ số 2,03); từ độ dịch suy τ_S1 = 99,5 ms, τ_S2 = 98,2 ms. Sau khi bù τ: dx_S1 = 0,6 mm, dx_S2 = −0,7 mm; RMS S3 từ 163,5 px xuống 1,0 px | Lấy thời điểm đo thật = scan_stamp − τ; camera ghép theo t_meas (không theo t_recv) | Gốc: driver LiDAR gắn timestamp (nên gắn theo thời điểm bắt đầu quét / đồng bộ PTP). Tạm thời: trừ τ trong bước nội suy pose của pipeline |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? Dữ liệu chỉ so sánh điểm LiDAR với pixel camera, tức là chỉ ràng buộc phép biến đổi tương đối ᶜT_L = (ᴮT_C)⁻¹·ᴮT_L. Nếu nhân cùng một phép biến đổi bất kỳ X vào cả hai (ᴮT_L → X·ᴮT_L, ᴮT_C → X·ᴮT_C) thì ᶜT_L không đổi, nên mọi dữ liệu LiDAR–camera đều giống hệt nhau. Muốn tách cần một tham chiếu gắn với {B} (ví dụ odometry/IMU khi chạy, hoặc mốc đo trên thân xe). Vì vậy lab quy ước giữ ᴮT_C và dồn sai số vào ᴮT_L.
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Theo `curves` trong `results/cp5_time.json` (lưới −50…250 ms): **S0** dao động 0,82–0,96 px trên toàn dải (cực tiểu giả ở −42 ms) — robot đứng yên nên pose tại mọi thời điểm như nhau, τ không ảnh hưởng. **S2** (0,75 m/s) chỉ đi từ 1,40 px ở τ = 0 xuống 1,14 px, tối đa 1,66 px, cực tiểu rơi ở 136 ms — đáy rất thoải: chạy thẳng chậm, cọc phía trước gần như nằm trên trục chạy nên dịch dọc trục chỉ đổi Z, gần như không đổi u. **S1** (1,5 m/s) rõ hơn: 9,87 px ở τ = 0, cực tiểu 0,98 px tại 98 ms. **S3** (quay 90°/s): 163,5 px ở τ = 0, tối đa 259,8 px, cực tiểu 1,59 px tại 100 ms — sai τ 10 ms làm cọc lệch góc 0,9° ≈ 12,6 px nên đáy rất nhọn. Tổng: cực tiểu tại 100 ms trên lưới thô, tinh chỉnh ra 99,25 ms.
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Từ log đứng yên tìm được extrinsics tương đối ᶜT_L (θ, d) vì τ không gây lệch, và đo được bias gyro/độ trôi. Không tìm được τ (cost S0 phẳng) và không tách được ᴮT_L với ᴮT_C. Để hiệu chuẩn lại sau va chạm, log cần: một đoạn đứng yên có cọc ở nhiều khoảng cách (gần và xa, để tách θ và d), một đoạn quay tại chỗ (đo τ chính xác nhất), và đoạn chạy thẳng ở ít nhất hai vận tốc khác nhau (kiểm tra độ dịch tỉ lệ v để xác nhận τ, độc lập với lỗi hình học). Sau khi sửa, chạy lại để kiểm RMS S0 < 1 px, dx_S1 ≈ dx_S2 ≈ 0.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 116,75 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là 17,5 ms. Giải thích kết quả: với calib ban đầu, sai θ ≈ −1,31° làm mọi điểm LiDAR lệch một góc yaw cố định. Khi robot quay ở S3 (đoạn chi phối τ), một góc lệch yaw trông giống hệt việc dùng pose ở thời điểm khác: θ/ω = 1,31°/(90°/s) ≈ 14,6 ms, cùng cỡ với 17,5 ms đo được (phần còn lại do d và đóng góp của S1/S2). Nghĩa là lỗi hình học "rò" vào ước lượng thời gian; phải sửa extrinsics (CP4) trước rồi mới ước lượng τ. Với calib đã sửa, τ = 99,25 ms.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1`: "normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K (lỗi cài sẵn B1)" — (720; 400) không ra (0,1; 0,05) | Lấy cx = K[1, 2] và cy = K[0, 2] (đảo chỗ). Với ảnh vuông cx = cy nên test ảnh vuông không phát hiện được | x = (u − K[0, 2]) / K[0, 0], y = (v − K[1, 2]) / K[1, 1] |
| B2 `frames.chain` | `test_chain_order_b2`: "chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước (lỗi cài sẵn B2)"; ví dụ slide 36 cũng sai | Vòng lặp tính `out = T @ out`, cho ra C @ B @ A thay vì A @ B @ C | `out = out @ T` |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3`: "(1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}: kiểm lại bảng đổi trục (lỗi cài sẵn B3)"; định thức = −1 (phép phản xạ) | Hàng thứ hai là [1, 0, 0] (y_B = +x_C), sai dấu so với y_B = −x_C | Hàng thứ hai thành [−1, 0, 0]; det = +1 |
| B4 `timing.camera_time` | `test_camera_time_b4`: "ghép theo thời điểm đo, không theo lúc nhận (lỗi cài sẵn B4)" | Trả `t_recv` (lúc driver nhận ảnh, trễ 30 ms) thay vì `t_meas` (giữa phơi sáng); τ tìm được sẽ lệch thêm đúng 30 ms | Trả `cam["t_meas"]` |

## 6. Đối chiếu dự đoán

1. **Đúng.** Ở S0, Δu = −19,5…−25,8 px, Δv < 0,16 px; sửa ᴮT_L (θ = −1,312°, d = −4,33 cm) đưa RMS từ 21,53 px xuống 0,056 px, nên lệch khi đứng yên hoàn toàn do extrinsics.
2. **Đúng.** Với τ = 0, tâm cọc trong {W} dịch 0,149 m ở S1; sau khi bù τ = 99,25 ms còn 0,6 mm.
3. **Đúng.** Δu đổi từ −25,8 px (Z = 5,7 m) đến −19,5 px (Z = 34,7 m): phần b/Z = −42,9/Z px là lệch tịnh tiến, phần a = −18,3 px không đổi theo Z là lệch xoay. Lưu ý thêm: ước lượng d từ fit (−5,37 cm) lệch ~1 cm so với quét lưới (−4,33 cm) vì fit bỏ qua khoảng 0,3 m giữa camera và LiDAR theo x.
4. **Đúng.** Độ dịch 0,1493 m ở 1,5 m/s và 0,0736 m ở 0,75 m/s, tỉ số 2,03 ≈ tỉ số vận tốc.
5. **Đúng.** Cost S3 từ 163,5 px (τ = 0) xuống 1,59 px tại 100 ms — đáy nhọn nhất; S0 phẳng (0,82–0,96 px), S2 thoải (cực tiểu lệch tới 136 ms).
6. **Đúng.** Encoder sai 0,48 m, IMU 21,88 m, giữ GNSS cuối 45,0 m. Điều chưa dự đoán: lấy trung bình IMU + encoder (11,18 m) còn tệ hơn chỉ dùng encoder — trộn cảm biến phải có trọng số theo độ tin cậy.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,142 / 0,017 m (`results/cp5_deskew.json`, đoạn S3, trung vị trên 32 vòng quét).

Deskew sửa được gì, không sửa được gì: deskew đưa từng điểm về pose của robot tại đầu vòng quét (t0), nên sửa được méo do robot di chuyển/quay **trong** 100 ms của một vòng quét (ở S3, 90°/s × 0,1 s = 9° méo, làm tường cong). Nó không sửa được: (a) sai τ — nếu t0 sai thì cả vòng quét vẫn bị gán sai pose, chỉ thẳng lại tương đối; (b) sai extrinsics ᴮT_L; (c) sai số của chính odometry (trượt bánh) hay vật thể tự chuyển động trong cảnh; (d) lệch giữa các vòng quét với nhau.

## 8. Giới hạn

- Dữ liệu mô phỏng: cọc đứng yên thay người đi bộ, LiDAR đã phân đoạn sẵn, odometry gần như hoàn hảo (nhiễu 2 mm, 0,03°). Trên robot thật odom trôi và trượt bánh, nên τ và deskew sẽ kém chính xác hơn; cần ước lượng pose tốt hơn (fusion IMU + encoder).
- Chỉ mô phỏng lệch yaw và lệch ngang y; robot thật có thể lệch đủ 6 bậc tự do (pitch, roll, chiều cao), cần mô hình và lưới tìm kiếm đầy đủ hơn (hoặc tối ưu phi tuyến).
- τ được giả định hằng số; thực tế độ trễ driver dao động (jitter, tải CPU) và có thể trôi theo thời gian, cần đồng bộ phần cứng (PTP/PPS) thay vì chỉ bù hằng số.
- Camera không méo (dist = 0) và tâm cọc được đo chính xác; với ảnh thật cần hiệu chuẩn intrinsics và detector có sai số, làm RMS sau hiệu chỉnh lớn hơn 0,06 px rất nhiều.
- Kết luận về cách phân biệt nguyên nhân (gần/xa, nhanh/chậm, đứng yên/quay) vẫn đúng, nhưng ngưỡng số cụ thể không chuyển thẳng sang robot thật.
