// Step 3-2: 6-axis FK in C++ (Eigen)
//
// fk_6axis.py를 그대로 C++로 옮긴다. 수학은 같고 문법만 다르다.
//   numpy                          Eigen
//   np.eye(4)                      Eigen::Matrix4d::Identity()
//   T[:3, :3] = R                  T.block<3, 3>(0, 0) = R;
//   T[:3, 3] = [x, y, z]           T.block<3, 1>(0, 3) << x, y, z;
//   A @ B                          A * B
//   np.linalg.norm(v)              v.norm()
//
// 실행 (cpp/ 에서):
//   ../.venv/bin/cmake --build build && ./build/fk_6axis ../data/fk_samples.csv
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Dense>

using Eigen::Matrix3d;
using Eigen::Matrix4d;
using Eigen::Vector3d;

double deg2rad(double d) { return d * M_PI / 180.0; }
double rad2deg(double r) { return r * 180.0 / M_PI; }

// ---------- 3D rotation matrices ----------

// y축 기준 회전 (Mirobot J2, J3, J5). 예시로 구현해 둠.
Matrix3d rot_y(double deg) {
    const double c = std::cos(deg2rad(deg)), s = std::sin(deg2rad(deg));
    Matrix3d R;
    R <<  c, 0, s,
          0, 1, 0,
         -s, 0, c;
    return R;
}

// z축 기준 회전 (Mirobot J1, J6).
// x, y 부분은 2D 반시계 방향 회전과 같고, z축 화살표 (0,0,1)은 그대로.
Matrix3d rot_z(double deg) {
    const double c = std::cos(deg2rad(deg)), s = std::sin(deg2rad(deg));
    Matrix3d R;
    R << c, -s, 0,
         s,  c, 0,
         0,  0, 1;
    return R;
}

// x축 기준 회전 (Mirobot J4).
// y, z 부분은 2D 반시계 방향 회전과 같고, x축 화살표 (1,0,0)은 그대로.
Matrix3d rot_x(double deg) {
    const double c = std::cos(deg2rad(deg)), s = std::sin(deg2rad(deg));
    Matrix3d R;
    R << 1, 0, 0,
         0, c, -s,
         0, s,  c;
    return R;
}

// ---------- 4x4 homogeneous transformation ----------

// 회전만 하는 4x4:  [[R, 0], [0, 1]]
Matrix4d rot(const Matrix3d& R) {
    Matrix4d T = Matrix4d::Identity();
    T.block<3, 3>(0, 0) = R;
    return T;
}

// 이동만 하는 4x4:  [[I, p], [0, 1]]
Matrix4d trans(double x, double y, double z) {
    Matrix4d T = Matrix4d::Identity();
    T.block<3, 1>(0, 3) << x, y, z;
    return T;
}

// ---------- Mirobot FK ----------

// 6개 joint angle(deg) → tool의 4x4 transformation matrix.
// Chain은 fk_6axis.py의 1~11번과 같음.
    //   1. J1: base에서 z축 회전
    //   2. J2_POS만큼 이동 (29.69, 0, 127)
    //   3. J2: y축 회전
    //   4. UPPER_ARM만큼 이동 (0, 0, 108)
    //   5. J3: y축 회전
    //   6. 위로 20 이동 (0, 0, 20)
    //   7. J4: x축 회전 (forearm 길이 방향 축)
    //   8. 앞으로 168.98 이동 (168.98, 0, 0)
    //   9. J5: y축 회전
    //  10. J6: z축 회전 (tool 축)
    //  11. TOOL만큼 이동 (0, 0, -24.27)
Matrix4d fk_6axis(double j1, double j2, double j3, double j4, double j5, double j6) {
    Matrix4d T = rot(rot_z(j1))
               * trans(29.69, 0, 127)
               * rot(rot_y(j2))
               * trans(0, 0, 108)
               * rot(rot_y(j3))
               * trans(0, 0, 20)
               * rot(rot_x(j4))
               * trans(168.98, 0, 0)
               * rot(rot_y(j5))
               * rot(rot_z(j6))
               * trans(0, 0, -24.27);

    return T;
}

// 3x3 rotation matrix → (roll, pitch, yaw) deg. ZYX Euler (Python과 같음). 그대로 사용.
Vector3d matrix_to_rpy(const Matrix3d& R) {
    const double yaw = rad2deg(std::atan2(R(1, 0), R(0, 0)));
    const double pitch = rad2deg(std::asin(-R(2, 0)));
    const double roll = rad2deg(std::atan2(R(2, 1), R(2, 2)));
    return Vector3d(roll, pitch, yaw);
}

// ---------- 전체 data로 검증 (Python과 같은 csv) ----------

int main(int argc, char** argv) {
    const std::string path = argc > 1 ? argv[1] : "../data/fk_samples.csv";
    std::ifstream f(path);
    if (!f) {
        std::cerr << "파일을 열 수 없어요: " << path << "\n";
        return 1;
    }

    std::string line;
    std::getline(f, line);  // header: j1,j2,j3,j4,j5,j6,x,y,z,roll,pitch,yaw

    double max_pos_err = 0.0, max_ori_err = 0.0;
    int n = 0;
    while (std::getline(f, line)) {
        if (line.empty()) continue;
        std::vector<double> v;
        std::stringstream ss(line);
        std::string cell;
        while (std::getline(ss, cell, ',')) v.push_back(std::stod(cell));
        if (v.size() < 12) continue;

        const Matrix4d T = fk_6axis(v[0], v[1], v[2], v[3], v[4], v[5]);
        const Vector3d my_pos = T.block<3, 1>(0, 3);
        const Vector3d my_rpy = matrix_to_rpy(T.block<3, 3>(0, 0));
        const Vector3d robot_pos(v[6], v[7], v[8]);
        const Vector3d robot_rpy(v[9], v[10], v[11]);

        const double pos_err = (my_pos - robot_pos).norm();
        const double ori_err = (my_rpy - robot_rpy).cwiseAbs().maxCoeff();
        max_pos_err = std::max(max_pos_err, pos_err);
        max_ori_err = std::max(max_ori_err, ori_err);
        ++n;

        std::cout << "pos mine=(" << my_pos.transpose() << ")  robot=(" << robot_pos.transpose()
                  << ")  error=" << pos_err << " mm\n";
    }

    std::cout << "\nSamples: " << n << "\n";
    std::cout << "Max position error:    " << max_pos_err << " mm\n";
    std::cout << "Max orientation error: " << max_ori_err << " deg\n";
    return 0;
}
