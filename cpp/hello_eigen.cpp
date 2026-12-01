// Step 3-1: C++ + Eigen 개발 환경 확인
//
// Python의 numpy가 하던 일을 C++에서는 Eigen library가 한다.
//   numpy                      Eigen
//   np.array([[1,2],[3,4]])    Eigen::Matrix2d m; m << 1, 2, 3, 4;
//   A @ v                      A * v
//   np.radians(x)              x * M_PI / 180.0
#include <cmath>
#include <iostream>

#include <Eigen/Dense>

int main() {
    // 2D CCW rotation matrix, θ = 30°  (2026-11-25 노트에서 유도한 것)
    const double t = 30.0 * M_PI / 180.0;
    Eigen::Matrix2d R;
    R << std::cos(t), -std::sin(t),
         std::sin(t),  std::cos(t);

    // (1, 0)을 돌린 뒤의 위치 → (0.866, 0.5) 가 나와야 함
    Eigen::Vector2d e1(1.0, 0.0);
    Eigen::Vector2d rotated = R * e1;   // Python의 R @ e1

    std::cout << "R =\n" << R << "\n\n";
    std::cout << "R * (1, 0) = (" << rotated.x() << ", " << rotated.y() << ")\n";
    return 0;
}
