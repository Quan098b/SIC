# Lỗi đã gặp – Robot SIC

Nhật ký các lỗi gặp phải khi lắp ráp và lập trình robot (Arduino Mega 2560, XY-160D, JGB37-520, CD74HC4067), kèm nguyên nhân, cách xử lý và trạng thái.
Mọi kết luận dưới đây đều dựa trên số liệu đo thật trên robot (Serial 115200; COM22, từ 21/11 là COM11). Cập nhật: 21/11/2026.

> **18/11/2026 – đã thay board Mega mới và đi dây lại.** Lỗi 1–16 thuộc board/sơ đồ cũ (chân D2–D10, D13, A1, D49/D51 cho nút… không còn đúng). Sơ đồ hiện tại xem mục *Sơ đồ chân board mới* bên dưới; lỗi mới từ #17.

## Tóm tắt

| # | Lỗi | Nguyên nhân | Trạng thái |
|---|---|---|---|
| 1 | Upload báo `could not open port 'COM22': Access is denied` | Serial Monitor đang giữ COM22 | ✅ Đóng Monitor trước khi nạp |
| 2 | VS Code gạch đỏ `uint8_t`, `Serial`, `Arduino.h not found`… | IntelliSense chưa nạp đường dẫn PlatformIO | ✅ Không ảnh hưởng build |
| 3 | 16 giá trị line lặp theo chu kỳ 4 | Dây S2/S3 của CD74HC4067 không có tác dụng (sơ đồ cũ D7/D8) | ✅ Đi dây lại S0–S3 = D2–D5 |
| 4 | Thanh line trước/sau bị đổi | Thanh TRƯỚC thực tế nối C8–C15, thanh SAU nối C0–C7 | ✅ Đổi nhãn trong code |
| 5 | Encoder 0 xung dù đã cấp PWM | Động cơ không quay: chân ENA1 bị kéo lên 5V; nghi nhầm IN2 (D7/D11) | ✅ ENA1 chuyển sang D8 |
| 6 | Lệnh `L` làm bánh phải quay, encoder phải đếm (và ngược lại) | Động cơ trái nối kênh B, động cơ phải nối kênh A | ✅ `LEFT_ON_CHANNEL_B = true` |
| 7 | Chạy `B` hai bánh quay ngược nhau | Động cơ phải lắp đối xứng | ✅ `MOTOR_R_REVERSE = true` |
| 8 | Đi tới mà encoder trái đếm âm | Encoder lắp đối xứng | ✅ `ENC_LEFT_SIGN = -1` |
| 9 | Hai bánh lệch tốc độ ~13–17 % ở cùng PWM | Khác biệt cơ khí giữa 2 động cơ | ✅ Đồng bộ `K`/`T` (lệch còn 0,03–0,09 %) |
| 10 | Hiệu chuẩn `K` lần đầu cho bảng sai (PWM cao mà tốc độ thấp hơn) | Đo khi động cơ còn đang tăng/giảm tốc (~1 s mới ổn định) | ✅ Mỗi mức PWM chạy riêng 1,9 s, đo từ 1,0 s |
| 11 | Bánh trái giật mỗi lần reset / nạp code | IN4 nối D13 trùng LED, bootloader nháy LED | ✅ IN4 chuyển sang A1 |
| 12 | Định dùng D45 làm ENA2 | D44–D46 thuộc Timer5 đang lấy mẫu encoder → không có PWM | ✅ Code chặn lúc biên dịch |
| 13 | Nút học mẫu D52/D53 không có log | Dây nút thực tế ở D49/D51 | ✅ Đổi chân nút |
| 14 | Nhấn nút "trước" lại học thanh SAU | Hai nút cắm đảo | ✅ `BUTTON_FRONT = 51`, `BUTTON_REAR = 49` |
| 15 | Chân D9 của Mega cũ hỏng | Bị ép với 5V nhiều lần trước khi có cơ chế bảo vệ | ✅ Đã thay board mới – D9 board mới bình thường |
| 16 | ENA2 bị kéo lên HIGH (động cơ trái bị khoá) | Dây ENA2 / XY-160D nối 5V (board cũ) | ✅ Board mới: ENA=D12, ENB=D11 chạy tốt, không còn `[BAO VE]` |
| 17 | **Thanh line nối C8–C15 không phản ứng với vạch đen** | Nghi dây/nguồn thanh đó | ⚠️ Tạm dùng thanh C0–C7 làm thanh TRƯỚC (`FRONT_BASE_CH = 0`) |
| 18 | **Mắt line trước phản ứng yếu / nhiễu** → hiệu chuẩn INVALID | Nghi khoảng cách thanh–mặt sàn / nguồn thanh | ❌ **Chưa xử lý phần cứng** – tạm bật `LF_TEST_MODE` |
| 19 | Gõ `F` trên Serial không chạy | Lệnh cần **Enter** (chỉ `S` không cần) | ✅ Không phải lỗi – ghi chú cách dùng |
| 20 | **Nhấn D36/D37 kết thúc ngay** (`sau 14 ms`, `4294967295 ms`) | Tràn số khi trừ thời gian (`now` cũ hơn mốc bắt đầu) | ✅ Đã sửa code – ⚠️ **chưa nạp / chưa thử lại** |
| 21 | Chế độ thử không bao giờ thấy line nếu nhấn D37 khi robot đang trên line | Mức "trắng" lấy lúc nhấn nút → lấy nhầm màu đen | ✅ Đã sửa code – ⚠️ **chưa nạp / chưa thử lại** |
| 22 | Bám line 10 s: bánh trái đếm gấp ~1,9 lần bánh phải | Chưa rõ (robot quay vòng hay động cơ lệch) | ❓ Chưa kiểm tra |
| 23 | **Hiệu chuẩn D36 INVALID dù đặt line che cả 8 mắt; D37 trên vạch đen bánh không quay** | Code cũ lấy MAX/MIN trong 1 lần đo → chỉ thấy đen thì "trắng" = đen; chế độ thử lấy số đọc lúc nhấn D37 làm "trắng" | ✅ Viết lại: hiệu chuẩn 2 bước ĐEN/TRẮNG – ⚠️ **chưa hiệu chuẩn / chạy thật** |
| 24 | **Qua mux CD74HC4067: S5–S7 kẹt cố định, S2 nhiễu ±150** (tối đa 4/8 mắt hợp lệ) | Mạch mux / dây vào mux (cùng module line nối thẳng thì 8/8) | ✅ Bỏ mux, nối thẳng chân analog |
| 25 | Hạ PWM 80 → 45 mà robot gần như không chậm lại | Bánh nhấc lên: PWM 80 ≈ 3600–4300 xung/s, PWM 45 vẫn ≈ 2900–3400 xung/s | ✅ Điều khiển theo **tốc độ encoder** – ⚠️ chưa đo trên sàn |
| 26 | PID cua ngược (thanh trước, rồi thanh sau khi chạy lùi) | Hướng lắp thanh (S1 nằm bên nào thân robot) | ✅ Cờ `LF_EYES_REVERSED` / `LF_REAR_EYES_REVERSED` |
| 27 | Upload báo `could not open port 'COM22': FileNotFoundError` | Board nhận ở **COM11** / USB tuột | ✅ `platformio.ini` đổi sang COM11 |

---

## Chi tiết

### 1. COM22 bị chiếm
- **Triệu chứng:** `could not open port 'COM22': PermissionError(13, 'Access is denied.')` khi upload.
- **Nguyên nhân:** một terminal VS Code vẫn chạy `pio device monitor` (có khi bị ẩn trong danh sách terminal).
- **Xử lý:** Ctrl+C hoặc đóng terminal Monitor rồi upload lại. Mỗi lần mở Monitor, bo cũng tự reset (mẫu line học trong RAM sẽ mất).

### 2. Gạch đỏ IntelliSense
- **Triệu chứng:** VS Code báo `Unknown type name 'uint8_t'`, `'Arduino.h' file not found`… nhưng `pio run` vẫn SUCCESS.
- **Xử lý:** Ctrl+Shift+P → *PlatformIO: Rebuild IntelliSense Index* / *Developer: Reload Window*. Luôn tin kết quả `pio run`.

### 3. CD74HC4067 lặp chu kỳ 4
- **Triệu chứng:** C0=C4=C8=C12 (≈79), C1=C5=C9=C13… chỉ có 4 giá trị khác nhau.
- **Phân tích:** chỉ bit S0, S1 đổi kênh; S2/S3 không có tác dụng. Chương trình test xuất D7/D8 LOW/HIGH, đọc lại đúng → lỗi nằm ở dây.
- **Xử lý:** đi dây lại S0=D2, S1=D3, S2=D4, S3=D5. Sau đó 16 kênh độc lập.

### 4. Thanh line trước/sau bị đổi
- **Phát hiện:** bỏ giấy trắng ở thanh trước thì C8–C15 thay đổi, C0–C7 đứng yên.
- **Xử lý:** code in `LINE TRUOC = C8..C15`, `LINE SAU = C0..C7`. Thứ tự S1→S8 (trái → phải) đã kiểm tra bằng cách che từng mắt.

### 5. Encoder 0 xung, động cơ không quay
- **Triệu chứng:** 15 lần chạy L/R/B (PWM 80 → 255) đều 0 xung.
- **Nguyên nhân tìm được:** lệnh `G` cho thấy ENA1 (D9) **ghi LOW nhưng đọc lại HIGH** → bị kéo lên 5V từ bên ngoài. Ngoài ra sơ đồ cũ ghi IN2 = D11, thực tế IN2 = D7.
- **Xử lý:** ENA1 chuyển sang D8; thêm **khoá bảo vệ chân**: lúc khởi động, chân nào ghi LOW mà đọc HIGH sẽ bị chuyển INPUT và khoá động cơ bên đó (`[BAO VE] ...`).

### 6–8. Trái/phải bị đổi, chiều quay, dấu encoder
- `L` (kênh A) làm encoder PHẢI đếm → động cơ trái thực tế ở kênh B: `LEFT_ON_CHANNEL_B = true`.
- `B`: bánh phải quay ngược → `MOTOR_R_REVERSE = true`.
- Đi tới: encoder trái đếm âm → `ENC_LEFT_SIGN = -1`. Hiện: đi tới cả hai encoder đều dương.

### 9–10. Lệch tốc độ, hiệu chuẩn K
- Cùng PWM 80, 2 s: TRÁI 9510 xung, PHẢI 8222 (lệch 13,5 %).
- Lần `K` đầu (mỗi mức 0,36 s) cho bảng sai vì động cơ cần ~1 s mới ổn định tốc độ. Sửa: mỗi mức chạy riêng 1,9 s, đo 1,0–1,9 s.
- Chạy đồng bộ `T`: lệch tổng xung còn −3 và −8 xung trên ~9270 (0,03–0,09 %).

### 11. Bánh trái giật khi reset
- Encoder trái đếm ~400 xung ngay sau mỗi lần reset, dù chưa có lệnh.
- Nguyên nhân: IN4 = D13 trùng LED "L"; bootloader nháy LED ~1 s đầu.
- Sau khi chuyển IN4 sang A1: 3 lần reset liên tiếp, encoder trái = 0.

### 12. Không dùng D44–D46 cho ENA
- Timer5 chạy chế độ CTC 20 kHz để lấy mẫu encoder (D22/D24/D26/D28 không có ngắt ngoài), nên `analogWrite` trên D44–D46 không ra PWM.
- `config.h` có `static_assert` chặn lúc biên dịch.

### 13–14. Nút học mẫu
- Nút thực tế nối D49/D51 (không phải D52/D53), và nút "trước" cắm D51.
- Code hiện tại: `BUTTON_FRONT = 51`, `BUTTON_REAR = 49`. Đã thử thật: mỗi lần nhấn chỉ học 1 lần, 3001 ms, ~510 lần đọc, VALID, MATCH sai số 0,05–0,09.

### 15. Chân D9 hỏng (board CŨ – đã thay)
- **Kiểm tra (board cũ):** rút hết dây khỏi D9, reset → D9 vẫn **ghi LOW mà đọc HIGH**.
- **Kết luận:** chân D9 của Mega **cũ** hỏng do bị ép với 5V khi còn làm ENA1.
- **Hiện tại:** đã thay Mega mới, **D9 board mới bình thường**. D2–D10 được để trống cho PWM động cơ sau này.

### 16. ENA2 bị kéo lên HIGH (board CŨ – đã hết)
- **Triệu chứng:** `[BAO VE] ENA2 (...): ghi LOW nhung doc lai HIGH` khi cắm dây ENA2 vào D10, D11 hoặc D9 → động cơ trái bị khoá.
- **Phân tích:** D10 và D11 tốt khi không cắm gì, chỉ bị kéo HIGH khi cắm dây ENA2 → nguồn 5V nằm ở **dây ENA2 hoặc trên XY-160D** (thường là jumper ENA→5V).
- **Hiện tại:** board mới, ENA = D12, ENB = D11 – lệnh `L`, `R`, `B` chạy đúng, không còn `[BAO VE]`.

---

## Sơ đồ chân board mới (18/11/2026)

| Khối | Chân |
|---|---|
| XY-160D kênh A (động cơ PHẢI) | ENA = **D12**, IN1 = D32, IN2 = D33 |
| XY-160D kênh B (động cơ TRÁI) | ENB = **D11**, IN3 = D34, IN4 = D35 |
| CD74HC4067 | S0 = D49, S1 = D51, S2 = D53, S3 = D52, SIG = A0 |
| Encoder TRÁI / PHẢI | C1 = D28, C2 = D22 / C1 = D26, C2 = D24 (đọc polling 20 kHz bằng Timer5) |
| Nút | **D36** = hiệu chuẩn line TRƯỚC (lưu EEPROM), **D37** = chạy / dừng bám line |
| Để trống | D2–D10 (PWM cho động cơ thêm sau này) |

Đã kiểm tra trên robot: `L`, `R`, `B` quay đúng chiều, encoder đếm dương khi đi tới, nút D36 hoạt động.

---

### 17. Thanh line C8–C15 không phản ứng
- **Triệu chứng:** đặt vạch đen dưới thanh nối kênh C8–C15, giá trị gần như không đổi; thanh C0–C7 thì có thay đổi.
- **Xử lý tạm:** dùng thanh **C0–C7 làm thanh TRƯỚC** (`FRONT_BASE_CH = 0`, `REAR_BASE_CH = 8`), tắt hiển thị thanh sau (`SHOW_REAR = false`).
- **Cần làm:** kiểm tra dây / nguồn / LED của thanh C8–C15.

### 18. Mắt line yếu / nhiễu – CHƯA XỬ LÝ
- **Số liệu hiệu chuẩn D36 (kéo qua vạch đen 4 s, ~730 lần đọc):**

  | Mắt | S1 | S2 | S3 | S4 | S5 | S6 | S7 | S8 |
  |---|---|---|---|---|---|---|---|---|
  | Chênh trắng–đen | 28–40 | ~260 | 84–122 | 17–60 | **4** | 35–66 | 43–96 | 33–65 |

  Cần ≥ 80 ở mọi mắt → **INVALID**.
- **Đứng yên (không đổi gì):** S2 dao động ~210–280, S3 ~60–110 → hai kênh C1, C2 rất nhiễu. S5 đứng yên ~860 (gần như không phản ứng).
- **Mức nền trôi:** S1 lúc ~27, lúc ~120, lúc ~277 tuỳ vị trí → độ cao thanh / ánh sáng không ổn định.
- **Có phản ứng với đen:** S1 tụt ~120 → 26, S3 ~250–400 → 155–176, S4 ~200–370 → 124 (giá trị **thấp hơn khi gặp đen**).
- **Nghi ngờ:** thanh quá xa mặt sàn (cần 3–8 mm), nguồn 5V của thanh, dây SIG/GND chung.
- **Xử lý tạm:** `LF_TEST_MODE = true` (xem #20, #21). Khi phần cứng ổn, đặt `false` để dùng hiệu chuẩn chặt.

### 19. Gõ `F` không chạy
- Mọi lệnh (trừ `S`) cần **Enter**. `S` dừng ngay không cần Enter. Nút D37 không cần gì.

### 20. Nhấn D36 / D37 kết thúc ngay – ĐÃ SỬA, CHƯA THỬ LẠI
- **Triệu chứng:** nhấn D37 → `[LF] DUNG (het thoi gian toi da) sau 14 ms`; nhấn D36 → `So lan doc = 0 trong 4294967295 ms`.
- **Nguyên nhân:** `loop()` lấy `now = millis()` **trước** khi xử lý nút; `lfStart()` / `lfCalibrateStart()` ghi mốc bằng `millis()` **mới hơn** → `now - mốc` âm, tràn `unsigned long` = 4294967295 → coi như hết giờ. Lệnh `F` qua Serial không bị vì được xử lý trước khi lấy `now`. Lỗi lộ rõ khi `lfStart()` đọc mức nền ~100 ms.
- **Sửa:** `lfUpdate()` luôn lấy `millis()` mới (`src/LineFollow.cpp`).
- **Trạng thái:** build OK, **chưa nạp** (Serial Monitor đang giữ COM22) → chưa xác nhận trên robot.

### 21. Chế độ thử không thấy line khi robot đang trên line – ĐÃ SỬA, CHƯA THỬ LẠI
- **Bản trước:** lúc nhấn D37 lấy mức nền từng mắt làm "trắng"; mắt nào tụt so với nền thì là đen. Nếu robot đang đứng trên vạch đen → nền = đen → không bao giờ thấy line.
- **Bản mới (`LF_TEST_MODE`):**
  - Mức trắng tham chiếu = **lớn nhất** của: hiệu chuẩn EEPROM, số đọc lúc nhấn D37, số đọc (đã làm mượt) khi chạy.
  - Thấy đen nếu tụt ≥ **30 %** mức trắng **và** ≥ 50 đơn vị; cần 3 chu kỳ 10 ms liên tiếp. **Bỏ qua S2** (quá nhiễu).
  - Thấy line → 2 bánh quay theo PD; mất line → bánh **dừng chờ** (không kết thúc). Tối đa 60 s / lần.
- **Đã thử bản trước (không có line):** bánh đứng yên, 0 xung – không báo nhầm. Bản mới **chưa nạp**.

### 22. Bánh trái đếm gấp ~1,9 lần bánh phải
- Lần chạy thử 10 s (đi thẳng khi không thấy line): `xung TRAI=48841 PHAI=25925`, PWM trung bình 2 bên ~80.
- Chưa kiểm tra: robot quay vòng trên sàn hay 2 động cơ lệch. Thử `B` / `K` / `T` để so sánh.

### 23. Hiệu chuẩn sai khi line che cả 8 mắt – ĐÃ VIẾT LẠI, CHƯA CHẠY THẬT
- **Triệu chứng:** đặt vạch đen che cả 8 mắt, nhấn D36 → chênh 4–60 → INVALID. Nhấn D37 khi đang trên vạch đen → bánh không quay.
- **Nguyên nhân trong code cũ:** (1) D36 lấy MAX làm trắng / MIN làm đen trong cùng 1 lần đo → nếu chỉ thấy đen thì "trắng" cũng là đen; (2) bắt buộc **mọi** mắt chênh ≥ 80; (3) chế độ thử lấy số đọc lúc nhấn D37 làm "trắng" → đang trên đen thì độ tụt = 0. Lỗi #21 là cách vá trước đó, đã bỏ.
- **Cách mới (`src/LineFollow.cpp`, EEPROM version 2 – dữ liệu cũ bị bỏ qua):**
  - **D36 lần 1** trên **vạch đen** → trung bình + lệch chuẩn 3 s, lưu EEPROM. **D36 lần 2** (trong 60 s) trên **nền trắng** → lưu EEPROM. Không suy diễn trắng từ đen, không dùng giá trị mặc định.
  - Mỗi mắt đánh giá riêng: loại nếu sát 0/1023, lệch chuẩn > 40, hoặc |trắng − đen| < 40 / < 4 × lệch chuẩn. Cần ≥ 3 mắt hợp lệ mới cho chạy.
  - Ngưỡng riêng từng mắt, hysteresis BẬT 60 % / TẮT 40 %, lọc EMA, xác nhận 3 chu kỳ 10 ms.
  - D37: mức trắng **chỉ** lấy từ hiệu chuẩn → đang trên vạch đen lúc nhấn vẫn thấy line và quay ngay. Vị trí có trọng số 8 mắt → PD. Chế độ thử: mất line → 2 bánh dừng chờ.
  - LineLearning không đồng thời điều khiển động cơ: `stopAll()` tắt ARM / auto-run trước khi hiệu chuẩn / chạy; `learnUpdate` bỏ qua khi `lfBusy()`.
- **Đã kiểm tra trên robot:** build + nạp OK; khởi động báo "phien ban cu -> hieu chuan lai"; `F` từ chối đúng khi chưa có mẫu. **Chưa** hiệu chuẩn 2 bước / chưa chạy bánh với code mới.

---

## Sơ đồ chân hiện tại (21/11/2026)

| Khối | Chân |
|---|---|
| XY-160D | ENA = **D4**, IN1 = D24, IN2 = D22 (kênh A, động cơ PHẢI) · ENB = **D7**, IN3 = D28, IN4 = D26 (kênh B, động cơ TRÁI) |
| Encoder | TRÁI C1 = D32, C2 = D30 · PHẢI C1 = D36, C2 = D34 (polling Timer5 20 kHz) |
| Line TRƯỚC | S1..S8 = **A0..A7** (nối thẳng, không mux) |
| Line SAU | S1..S8 = **A8..A15** |
| Nút | **D48** = lấy mẫu line TRƯỚC · **D52** = lấy mẫu line SAU (mỗi thanh: lần 1 trên ĐEN, lần 2 trên TRẮNG) · **D50** = chạy / dừng |
| USB | COM11 |

Module line: 8 kênh analog quang trở, đầu cắm 2 hàng `1 3 5 7 G` / `V+ 2 4 6 8` → cắm theo **số kênh** (1→A0/A8 …), không theo thứ tự chân vật lý.

### 24. Mux làm hỏng 4 mắt
- Qua CD74HC4067: S5–S7 đứng yên 806–866 dù trắng/đen, S2 nhiễu ±150 → 3–4/8 mắt hợp lệ sau 3 lần hiệu chuẩn.
- Nối thẳng cùng module vào chân analog: **8/8 hợp lệ**, chênh trắng–đen 196–339, nhiễu ±1–6 → lỗi ở mux / dây vào mux.

### 25. Bám line theo tốc độ encoder (2 vòng)
- Vòng ngoài PID theo vị trí line → tốc độ mục tiêu từng bánh (xung/s): TRÁI = nền + bù, PHẢI = nền − bù; vào cua nền giảm tới 50 %.
- Vòng trong PI từng bánh tự tìm PWM (trần 100). Muốn chậm/nhanh: chỉ đổi `LF_BASE_SPEED` (đang 1000 xung/s).
- Thanh nào **lấy mẫu xong (bước TRẮNG) cuối cùng** thì D50 bám line bằng thanh đó: TRƯỚC → tiến, SAU → **lùi**. Lưu EEPROM.
- Đã chạy thật: lùi theo thanh sau (sau khi đảo `LF_REAR_EYES_REVERSED`). **Chưa** chỉnh KP/KI/KD và tốc độ trên đường thật.

---

## Bài học / quy tắc an toàn

- **Luôn đọc lại chân** (lệnh `G`) khi động cơ không phản ứng – nhiều lỗi ở đây là dây, không phải code.
- **Không để chân Arduino xuất LOW chống lại 5V**: khoá bảo vệ lúc khởi động chỉ cho phép ~50 µs rồi chuyển chân sang INPUT.
- **Kê bánh khỏi mặt đất** khi nạp code / thử động cơ.
- **Không đặt lệnh Serial có chữ S** (S = dừng khẩn cấp tức thì): vì vậy dùng `A` / `N` thay cho "ARM" / "DISARM".
- Mẫu line (địa chỉ 0 / 128) và hiệu chuẩn bám line D36 (địa chỉ 256) **lưu EEPROM** có checksum. Bảng hiệu chuẩn `K` vẫn chỉ ở RAM – mất sau reset / mở Serial Monitor.
- **Mốc thời gian:** hàm nào ghi mốc bằng `millis()` thì hàm cập nhật phải so với `millis()` mới, không dùng `now` lấy từ đầu `loop()` (xem #20).
