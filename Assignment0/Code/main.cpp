#include<cmath>
#include<eigen3/Eigen/Core>
#include<eigen3/Eigen/Dense>
#include<iostream>

//==============================CODE==============================
Eigen::Vector2f affine(Eigen::Vector2f p, float angle, Eigen::Vector2f trans){
    double pi = std::acos(-1);
    double a = angle / 180 * pi; //角度转弧度
    //转为齐次坐标系,构建三维的点及向量坐标
    Eigen::Vector3f pt(p[0], p[1], 1.0f);
    //构建齐次矩阵
    Eigen::Matrix3f T;
    T << std::cos(a), -std::sin(a), trans[0],
         std::sin(a),  std::cos(a), trans[1],
                 0.0,          0.0,      1.0;
    //计算变换
    pt = T * pt;
    return Eigen::Vector2f(pt[0], pt[1]);
}
//================================================================

int main(){

    // Basic Example of cpp
    std::cout << "Example of cpp \n";
    float a = 1.0, b = 2.0;
    std::cout << a << std::endl;
    std::cout << a/b << std::endl;
    std::cout << std::sqrt(b) << std::endl;
    // 注意三角函数采用弧度制
    std::cout << std::acos(-1) << std::endl; //可以用于计算π
    std::cout << std::sin(30.0/180.0*acos(-1)) << std::endl; 

    // Example of vector
    std::cout << "Example of vector \n";
    // vector definition
    Eigen::Vector3f v(1.0f,2.0f,3.0f);
    Eigen::Vector3f w(1.0f,0.0f,0.0f);
    // vector output
    std::cout << "Example of output \n";
    std::cout << v << std::endl;
    // vector add
    std::cout << "Example of add \n";
    std::cout << v + w << std::endl;
    // vector scalar multiply
    std::cout << "Example of scalar multiply \n";
    std::cout << v * 3.0f << std::endl;
    std::cout << 2.0f * v << std::endl;

    // Example of matrix
    std::cout << "Example of matrix \n";
    // matrix definition
    Eigen::Matrix3f i,j;
    i << 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0;
    j << 2.0, 3.0, 1.0, 4.0, 6.0, 5.0, 9.0, 7.0, 8.0;
    // matrix output
    std::cout << "Example of output \n";
    std::cout << i << std::endl;

    //==============================CODE==============================
    // matrix add i + j
    std::cout << "i + j \n";
    std::cout << i + j << std::endl;
    // matrix scalar multiply i * 2.0
    std::cout << "i * 2.0 \n";
    std::cout << 2.0f * i << std::endl;
    // matrix multiply i * j
    std::cout << "i * j \n";
    std::cout << i * j << std::endl;
    // matrix multiply vector i * v
    std::cout << "i * v([1,2,3]) \n";
    std::cout << i * v << std::endl;
    //================================================================
    
    std::cout << "Homework: \n";
    Eigen::Vector2f p(2.0f, 1.0f);
    std::cout << affine(p, 45, Eigen::Vector2f(1.0f, 2.0f)) << std::endl;

    getchar();

    return 0;
}