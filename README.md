# FarmSync - Hệ thống giám sát môi trường và điều khiển vườn

FarmSync là firmware ESP32-C3 dành cho hệ thống giám sát môi trường, tưới cây và điều khiển ánh sáng. Firmware đọc dữ liệu cảm biến, hiển thị trên OLED, lưu cấu hình vào bộ nhớ ESP32, điều khiển relay theo cảm biến hoặc lịch và đồng bộ dữ liệu với Blynk.

Tài liệu tiếng Anh: [README.en.md](README.en.md)

## Tính năng

- Đo nhiệt độ, độ ẩm không khí bằng AHT20.
- Đo ánh sáng bằng BH1750.
- Đo áp suất và độ cao bằng BMP280.
- Đo mức mưa qua cảm biến mưa analog và digital.
- Đo độ ẩm đất qua ADC và quy đổi theo hai điểm hiệu chuẩn.
- Hiển thị 6 trang thông tin trên OLED SSD1306 128×64.
- Điều khiển đèn và máy bơm bằng hai relay.
- Ba chế độ vận hành:
  - **Auto theo cảm biến**: đèn theo lux, máy bơm theo độ ẩm đất.
  - **Auto theo lịch**: bật/tắt đèn và máy bơm theo giờ đã cài.
  - **Thủ công**: điều khiển trực tiếp từ OLED hoặc Blynk.
- Cài đặt thời gian, ngưỡng và chế độ trực tiếp trên OLED.
- Lưu chế độ tự động gần nhất, lịch và ngưỡng vào NVS/Preferences.
- Khởi động an toàn ở chế độ thủ công với cả hai relay tắt.
- Tự động lọc nhiễu ADC bằng median và EMA.
- Tự động chống rung relay với xác nhận nhiều mẫu và thời gian duy trì tối thiểu.
- Kết nối tối đa 3 mạng Wi-Fi, tự chuyển mạng và mở portal cấu hình khi mất kết nối.
- Đồng bộ thời gian qua DS3231 và NTP; múi giờ mặc định là UTC+7.
- Điều khiển và giám sát từ xa bằng Blynk.
- Hỗ trợ Blynk.Air OTA và hiển thị tiến trình cập nhật trên OLED.
- Chẩn đoán qua Serial ở tốc độ 115200 baud.
- Task watchdog, kiểm tra mức GPIO relay và tự khởi động lại sau 12 giờ hoạt động.

## Phần cứng

### Bo mạch chủ

- ESP32-C3 SuperMini hoặc bo ESP32-C3 tương thích.
- Arduino-ESP32 Core 2.x hoặc 3.x.
- USB CDC được dùng cho Serial khi chân GPIO20 làm nút NEXT.

### Linh kiện

| Linh kiện | Chức năng |
|---|---|
| SSD1306 128×64 | Màn hình OLED, địa chỉ I2C `0x3C` |
| AHT20 | Nhiệt độ và độ ẩm không khí |
| BH1750 | Cường độ ánh sáng |
| BMP280 | Áp suất và độ cao |
| DS3231 | RTC giữ giờ khi mất mạng/nguồn |
| Cảm biến mưa | Đầu ra analog và digital |
| Cảm biến độ ẩm đất | Đầu ra analog |
| 2 module relay | Điều khiển đèn và máy bơm |
| 3 nút nhấn | SELECT, PREV, NEXT |

### Sơ đồ chân

| Chức năng | GPIO |
|---|---:|
| I2C SDA | 1 |
| I2C SCL | 0 |
| Rain analog | 3 |
| Rain digital | 4 |
| Soil analog | 2 |
| Pump relay | 5 |
| Light relay | 6 |
| SELECT | 10 |
| PREV | 7 |
| NEXT | 20 |

Tất cả nút nhấn dùng `INPUT_PULLUP`; nhấn nút là mức LOW.

Relay mặc định là **active-low**. Khi dùng relay active-high, đổi:

```cpp
static constexpr bool RELAY_ACTIVE_LOW = false;
```

> Cảnh báo: relay và máy bơm có thể sử dụng điện áp dòng cao. Dùng nguồn phù hợp, nối chung mass và không cấp nguồn trực tiếp cho relay hoặc bơm từ chân GPIO.

## Thư viện cần cài

Cài các thư viện sau trong Arduino IDE:

- `Blynk` — BlynkSimpleEsp32_SSL
- `WiFiManager`
- `Adafruit GFX Library`
- `Adafruit SSD1306`
- `Adafruit AHTX0`
- `Adafruit BMP280 Library`
- `BH1750`
- `RTClib`

Firmware dùng các thư viện ESP32 tích hợp như `WiFi`, `Preferences`, `HTTPClient`, `Update` và `ESP Task WDT`.

## Cài đặt và nạp firmware

1. Cài Arduino IDE và thêm ESP32 Board Manager URL/pack của Espressif.
2. Cài `ESP32 by Espressif Systems`.
3. Cài toàn bộ thư viện ở mục trên.
4. Mở `DATN.ino`.
5. Chọn board ESP32-C3 phù hợp, ví dụ **ESP32C3 Dev Module**.
6. Bật USB CDC On Boot nếu board yêu cầu để Serial hoạt động qua USB.
7. Chọn đúng cổng COM/USB.
8. Nạp firmware.
9. Mở Serial Monitor ở 115200 baud.

## Cấu hình Wi-Fi

### Cách 1: Cấu hình qua portal

1. Khi không có mạng phù hợp, ESP32 mở AP:
   - SSID: `SmartMonitor-Setup`
   - Mật khẩu: không có
2. Kết nối điện thoại/máy tính vào AP này.
3. Mở trình duyệt tại `192.168.4.1`.
4. Chọn mạng Wi-Fi và nhập mật khẩu.
5. Sau khi kết nối thành công, thông tin được lưu vào NVS.

Portal tiếp tục hoạt động khi thiết bị không thể kết nối Wi-Fi sau 30 giây.

### Cách 2: Nhập sẵn tối đa 3 mạng

Sửa các hằng ở đầu `DATN.ino`:

```cpp
#define FARMSYNC_WIFI_SSID_1 "TenWiFi1"
#define FARMSYNC_WIFI_PASSWORD_1 "MatKhau1"
#define FARMSYNC_WIFI_SSID_2 "TenWiFi2"
#define FARMSYNC_WIFI_PASSWORD_2 "MatKhau2"
#define FARMSYNC_WIFI_SSID_3 "TenWiFi3"
#define FARMSYNC_WIFI_PASSWORD_3 "MatKhau3"
```

Để trống các mạng không dùng. Firmware thử các mạng theo thứ tự và tự chuyển sang mạng kế tiếp nếu kết nối thất bại.

## Cấu hình Blynk

1. Tạo device/template trên Blynk IoT.
2. Sao chép Auth Token.
3. Điền token tại đầu `DATN.ino`:

```cpp
#define BLYNK_TEMPLATE_ID "TMPL..."
#define BLYNK_TEMPLATE_NAME "FarmSync"
#define BLYNK_AUTH_TOKEN "..."
```

`BLYNK_TEMPLATE_ID` và `BLYNK_TEMPLATE_NAME` là thông tin template; kết nối runtime sử dụng `BLYNK_AUTH_TOKEN`. Nếu để token trống, firmware vẫn hoạt động offline và không cố gắng kết nối Blynk.

### Bảng Virtual Pin

| Pin | Loại | Chức năng |
|---|---|---|
| V0 | Output | Nhiệt độ, °C |
| V1 | Output | Độ ẩm không khí, % |
| V2 | Input/Output | Chế độ gửi nhanh/chậm |
| V3 | Output | Độ cao, m |
| V4 | Output | Áp suất, hPa |
| V5 | Output | Giá trị ADC mưa |
| V6 | Output | Trạng thái mưa |
| V7 | Output | Cường độ sáng, lux |
| V8 | Output | Nhiệt độ chip ESP32, °C |
| V9 | Input/Output | Bật/tắt OLED |
| V10 | Input | Chuyển trang OLED |
| V11 | Input/Output | Bật chế độ tự động |
| V12 | Input/Output | Bật chế độ thủ công |
| V13 | Input/Output | Điều khiển đèn thủ công |
| V14 | Output | Độ ẩm đất, % |
| V15 | Output | Giá trị ADC đất |
| V16 | Output | Trạng thái máy bơm |
| V17 | Output | Trạng thái đèn |
| V18 | Output | Chế độ hiện tại: `0` auto cảm biến, `1` auto lịch, `2` thủ công |
| V19 | Input | Nút NEXT |
| V20 | Input/Output | Điều khiển máy bơm thủ công |
| V21 | Input | Nút SELECT |
| V22 | Input | Nút PREVIOUS |
| V23 | Output | Giờ địa phương `HH:MM` |
| V100 | Input | Xác nhận reset và deep sleep 300 giây |
| Internal OTA | Input | URL firmware từ Blynk.Air |

Khi điều khiển đèn hoặc máy bơm từ Blynk, thiết bị tự chuyển sang chế độ thủ công. Các nút V19, V21 và V22 là lệnh một lần; firmware tự đưa chúng về `0` sau khi xử lý.

## Hiệu chuẩn cảm biến

### Độ ẩm đất

Firmware quy đổi ADC theo:

```cpp
static constexpr uint16_t SOIL_ADC_DRY = 3000;
static constexpr uint16_t SOIL_ADC_WET = 1500;
```

Đo ADC khi probe khô hoàn toàn và khi probe ở trong nước hoặc môi trường ướt theo hướng dẫn nhà sản xuất, sau đó thay hai giá trị trên. Giá trị ADC ngoài khoảng 50–4045 được xem là lỗi và không điều khiển máy bơm.

### Ngưỡng mặc định

| Tham số | Mặc định |
|---|---:|
| Đèn bật khi lux <= | 100 lx |
| Đèn tắt khi lux >= | 150 lx |
| Máy bơm bật khi đất <= | 30% |
| Máy bơm tắt khi đất >= | 45% |

Ngưỡng đèn phải cách nhau ít nhất 10 lx; ngưỡng đất phải tăng dần.

## Sử dụng OLED và nút vật lý

### Điều hướng

- **PREV**: quay lại trang hoặc mục trước.
- **NEXT**: sang trang hoặc mục tiếp theo.
- **SELECT**: vào menu hoặc xác nhận lựa chọn.
- **Giữ SELECT 1.2 giây**: hiện địa chỉ IP trong 15 giây.
- Sau 10 giây không thao tác, màn hình quay lại dashboard.
- Nhấn bất kỳ nút nào sẽ bật lại OLED nếu OLED đang tắt.

### Các trang OLED

1. Dashboard: giờ, ngày, chế độ và trạng thái relay.
2. Không khí: nhiệt độ và độ ẩm.
3. Môi trường: lux, áp suất và độ cao.
4. Mưa/đất: trạng thái mưa, ADC mưa, độ ẩm đất và ADC đất.
5. Network: Wi-Fi, SSID, IP, RSSI và Blynk.
6. Hệ thống: firmware, nhiệt độ chip, RTC và uptime.

### Menu cài đặt

Nhấn **SELECT** ở màn hình chính để mở menu:

1. Chọn chế độ.
2. Giờ bật đèn.
3. Giờ tắt đèn.
4. Giờ bật bơm.
5. Giờ tắt bơm.
6. Điều khiển tay cục bộ.
7. Xem cảm biến.
8. Ngưỡng lux bật đèn.
9. Ngưỡng lux tắt đèn.
10. Ngưỡng độ ẩm đất bật bơm.
11. Ngưỡng độ ẩm đất tắt bơm.
12. Thoát menu.

Để đặt lịch, chọn mục, chỉnh giờ bằng PREV/NEXT, nhấn SELECT để sang phút, rồi nhấn SELECT lần nữa để lưu.

### Điều khiển tay cục bộ

Chọn **DIEU KHIEN TAY** trong menu:

- PREV/NEXT chọn Đèn, Máy bơm hoặc Thoát.
- SELECT đổi trạng thái mục đã chọn.
- Thao tác này chỉ dùng OLED và tự chuyển hệ thống sang chế độ thủ công.

### Chọn chế độ lúc khởi động

Giữ đồng thời **PREV + NEXT** khoảng 0.7–1.2 giây khi cấp nguồn. Màn hình chọn chế độ sẽ xuất hiện. Chọn bằng PREV/NEXT và lưu bằng SELECT.

## Chế độ vận hành

### Auto theo cảm biến

- Đèn bật khi lux nhỏ hơn hoặc bằng ngưỡng bật.
- Đèn tắt khi lux lớn hơn hoặc bằng ngưỡng tắt.
- Bơm bật khi độ ẩm đất nhỏ hơn hoặc bằng ngưỡng bật.
- Bơm tắt khi độ ẩm đất lớn hơn hoặc bằng ngưỡng tắt.
- Mỗi yêu cầu phải ổn định đủ 8 mẫu trong ít nhất 7 giây.
- Thời gian tối thiểu giữa hai lần đổi trạng thái là 15 giây.
- Trong 5 phút đầu sau khởi động, mọi relay tự động đều tắt để cảm biến ổn định.

### Auto theo lịch

- Lịch dùng giờ địa phương UTC+7.
- Nếu giờ bật và giờ tắt giống nhau, lịch đó bị vô hiệu.
- Nếu thời gian bật lớn hơn thời gian tắt, lịch được hiểu là qua nửa đêm.
- Khi không có giờ hợp lệ từ RTC/NTP, relay tự động sẽ tắt an toàn.

### Thủ công

- Relay chỉ đổi trạng thái theo lệnh OLED hoặc Blynk.
- Mỗi lần đổi chế độ giữa thủ công và tự động sẽ tắt cả hai relay trước khi áp dụng chế độ mới.
- Sau khi reboot, thiết bị luôn khởi động ở chế độ thủ công với relay tắt.

## Thời gian và đồng bộ RTC

- DS3231 được dùng để khởi tạo giờ trước khi NTP sẵn sàng.
- Firmware lưu giờ DS3231 theo UTC+7 và chuyển sang UTC cho hệ thống ESP32.
- Sau khi NTP đồng bộ, RTC được cập nhật.
- RTC được kiểm tra lại mỗi 6 giờ khi đã đồng bộ.
- Nếu RTC mất nguồn hoặc sai, firmware chờ NTP trước khi dùng TLS/Blynk.

## Blynk.Air OTA

1. Nạp firmware mới lên Blynk.Air và lấy URL firmware.
2. Gửi URL qua Internal OTA pin của Blynk.
3. Thiết bị tải, kiểm tra MD5 nếu server cung cấp, ghi flash và tự khởi động.
4. OLED hiển thị tiến trình.

Nếu tải hoặc ghi lỗi, firmware giữ nguyên phiên bản hiện tại và tiếp tục vận hành. OTA chỉ thực hiện khi Wi-Fi đã kết nối.

## Deep sleep thủ công

Gửi `1` tới V100 để yêu cầu reset và deep sleep 300 giây. Firmware lưu yêu cầu vào NVS, khởi động lại và hiển thị đếm ngược trong lúc chờ. Khi thức dậy, thiết bị tiếp tục quy trình khởi động bình thường.

## Chẩn đoán

Mở Serial Monitor ở 115200 baud để xem:

- Trạng thái từng cảm biến.
- RSSI, IP, Wi-Fi và Blynk.
- Thời gian, RTC và NTP.
- Trạng thái relay và mức GPIO thực tế.
- Heap còn trống và heap tối thiểu.
- Cảnh báo sensor hoặc relay mismatch.
- Log thay đổi chế độ và lệnh điều khiển.

Firmware gửi một snapshot đầy đủ mỗi giây.

## Xử lý sự cố

### Không kết nối Wi-Fi

- Kiểm tra SSID/mật khẩu.
- Chờ 30 giây để portal `SmartMonitor-Setup` xuất hiện.
- Kết nối portal và cấu hình lại.
- Kiểm tra Serial để xem trạng thái từng lần thử.

### OLED không hiển thị

- Kiểm tra nguồn 3.3 V và nối SDA/SCL.
- Xác nhận OLED dùng địa chỉ `0x3C`.
- Kiểm tra dây GPIO1/GPIO0.
- Nhấn nút để đánh thức màn hình.

### Không đọc được cảm biến

- Kiểm tra địa chỉ I2C bằng log quét I2C lúc khởi động.
- AHT20: `0x38`.
- BH1750: `0x23`.
- BMP280: `0x76` hoặc `0x77`.
- DS3231: `0x68`.
- Kiểm tra nguồn chung và điện trở pull-up I2C.

### Relay không hoạt động

- Xác nhận relay là active-low hoặc đổi `RELAY_ACTIVE_LOW`.
- Kiểm tra GPIO5 và GPIO6.
- Kiểm tra nguồn relay và mức trigger của module.
- Theo dõi log `[GPIO-FAULT]`.
- Chú ý chế độ thủ công được ép khi khởi động và relay tắt trong 5 phút đầu ở chế độ tự động.

### Blynk không kết nối

- Kiểm tra Auth Token.
- Kiểm tra thời gian; TLS cần RTC hợp lệ hoặc NTP.
- Kiểm tra mạng có truy cập `blynk.cloud:443`.
- Xem log `Blynk reconnect failed` trong Serial Monitor.

### Độ ẩm đất sai

- Hiệu chuẩn lại `SOIL_ADC_DRY` và `SOIL_ADC_WET`.
- Kiểm tra probe, nguồn và ADC GPIO2.
- Không đưa tín hiệu cảm biến vượt quá 3.3 V.

## An toàn và lưu ý

- Không dùng trực tiếp chân GPIO để cấp nguồn cho relay, bơm hoặc tải lớn.
- Tách nguồn tải và nguồn logic khi cần thiết.
- Kiểm tra cực và khối lượng dòng trước khi đấu nối.
- Luôn thử nghiệm relay ở chế độ thủ công trước khi bật tự động.
- Không chia sẻ Auth Token hoặc mật khẩu Wi-Fi.
- Nên sao lưu cấu hình trước khi nạp firmware mới.

## Cấu trúc

```text
DATN/
├── DATN.ino       # Firmware ESP32-C3
├── README.md      # Hướng dẫn tiếng Việt
└── README.en.md   # English documentation
```
