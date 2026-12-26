# PhysicsLab

Thư viện C++17 cho hai cách mô tả chuyển động. Con lắc kép dùng góc và vận tốc góc. Ba vật thể trên quỹ đạo hình số 8 dùng vị trí và vận tốc trong mặt phẳng. Cả hai chương trình đều ghi trạng thái ban đầu và từng bước tiếp theo vào CSV.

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

## Thiết kế

[UML và quan hệ giữa các lớp](docs/architecture.md) · [Viết thí nghiệm bằng PhysicsLab::Core](docs/FRAMEWORK.md)
