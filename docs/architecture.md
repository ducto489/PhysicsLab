# Thiết kế PhysicsLab

![Các lớp chính của các thí nghiệm](uml/overview.svg)

Tên in nghiêng chỉ lớp trừu tượng. Tam giác rỗng hướng về lớp cơ sở. Hình thoi đặc nằm ở phía sở hữu. Sơ đồ tập trung vào các lớp tham gia hai bài toán chính. Các chương trình dòng lệnh gọi hàm tự do `runSteps` và dùng `CsvWriter` để lưu kết quả.

## Con lắc kép và con lắc Newton

![Mô hình và bộ giải ODE](uml/ode.svg)

`ChaosSimulation` giữ một `OdeExperiment` và bổ sung phép đo khoảng cách giữa hai đầu mút. Bộ giải nhận một tham chiếu đến phương trình. Khi đổi từ Euler sang RK4, cách tính đạo hàm và ý nghĩa bốn biến trạng thái vẫn như cũ.

Với con lắc Newton, chương trình tạo trực tiếp một `OdeExperiment` từ `NewtonCradle` và `RK4`. Hàm `release` chọn các viên bi được nâng. Phương thức `derivative` chiếu lực tiếp xúc lên tiếp tuyến quỹ đạo mỗi viên.

## Ba vật thể

![Cơ học phẳng](uml/mechanics.svg)

`GravitySimulation` kế thừa `MechanicalExperiment` để dùng trực tiếp các phép đo năng lượng và động lượng. `GravityModel` tính gia tốc từng cặp từ cùng một tập vị trí. Velocity Verlet cập nhật mọi vị trí trước lần tính gia tốc thứ hai.

## Một bước tính

![Thứ tự gọi hàm sau mẫu đầu tiên](uml/sequence.svg)

`runSteps` gọi hàm quan sát một lần trước vòng lặp. Trong mỗi bước, hai quỹ đạo con lắc được tính vào bản sao. Khi cả hai thành công, `OdeExperiment` đổi trạng thái và cập nhật đồng hồ. Hàm quan sát nhận tham chiếu const để ghi CSV.
