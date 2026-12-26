# PhysicsLab

Thư viện C++17 cho hai cách mô tả chuyển động. Con lắc kép dùng góc và vận tốc góc. Ba vật thể trên quỹ đạo hình số 8 dùng vị trí và vận tốc trong mặt phẳng. Con lắc Newton dùng năm góc và năm vận tốc góc, cách lấy mẫu được trình bày bên dưới.

## Biên dịch và chạy

Cần CMake 3.24 trở lên và trình biên dịch C++17.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
./build/chaos_cli --scenario double --method rk4 --dt 0.005 --steps 5200 --csv double.csv
./build/gravity_cli --scenario eight --method verlet --dt 0.000988424059375 --steps 12800 --csv eight.csv
```

- [Con lắc kép](src/modules/chaos/README.md) ghi hai quỹ đạo trên một dòng. Cột `separation` đo khoảng cách giữa hai đầu mút theo mét.
- [Ba vật thể](src/modules/gravity/README.md) ghi ba dòng mỗi thời điểm. Cột `body` nhận giá trị 0, 1, 2. Sau 6.400 bước đầu, so sánh vị trí từng vật với chính nó lúc bắt đầu.

[Video và mã dựng hình Manim](https://github.com/ducto489/PhysicsLab/releases/tag/mechanics-v3) dùng hai file CSV trên. Có thể xem kết quả trực tiếp bằng bảng tính.

## Thử nghiệm con lắc Newton

Từ thư mục gốc, sau khi biên dịch, chạy hai lần với một hoặc hai viên bi được nâng lên.

```sh
./build/cradle_cli 1 build/one.csv
./build/cradle_cli 2 build/two.csv
```

Năm viên bi khối lượng 0,20 kg và bán kính 0,025 m được treo trên dây dài 0,50 m. Hai điểm treo kề nhau cách nhau một đường kính. Các viên bên trái được thả từ góc −0,30 rad. Lực nén giữa hai viên kề nhau tuân theo mô hình Hertz với hệ số giả định 10⁹ N/m^(3/2). Mô hình bỏ qua ma sát và tiêu tán năng lượng. Tham khảo [Rocking Newton’s cradle](https://faraday.physics.utoronto.ca/Practicals/Modules/FormalReport/AJP_Newtons_Cradle.pdf).

Lớp `NewtonCradle` cài đặt `DynamicalSystem`. Bộ giải RK4 dùng bước 2 µs và ghi một mẫu mỗi 1 ms trong 6 s. CSV gồm thời gian (s), năm góc (rad), năm vận tốc góc (rad/s) và cơ năng gồm cả thế năng tiếp xúc (J). Mỗi viên có một chỉ số từ 1 đến 5, theo thứ tự từ trái sang phải lúc cân bằng.

[Xem hai lần thả cạnh nhau](media/NewtonCradle.mp4). Để dựng lại sau khi tạo hai file CSV, chạy `manim --fps 50 -r 1920,1080 media/cradle.py Cradle` với Manim Community 0.19.0.

## Thiết kế

[UML và quan hệ giữa các lớp](docs/architecture.md) · [Viết thí nghiệm bằng PhysicsLab::Core](docs/FRAMEWORK.md)
