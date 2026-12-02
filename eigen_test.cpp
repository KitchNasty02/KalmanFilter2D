#include <iostream>
#include <Eigen/Dense>

int main() {
    Eigen::Matrix2d mat;
    mat << 1, 2,
           3, 4;
    std::cout << "Here is the matrix:\n" << mat << std::endl;
    return 0;
}
