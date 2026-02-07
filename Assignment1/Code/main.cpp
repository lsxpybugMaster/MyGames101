#include "Triangle.hpp"
#include "rasterizer.hpp"
#include <eigen3/Eigen/Eigen>
#include <iostream>
#include <opencv2/opencv.hpp>

constexpr double MY_PI = 3.1415926;

//总体顺序: model -> view -> projection -> viewport

// 视图矩阵的作用是将相机（观察者）移动到原点，同时所有物体都随着相机的移动而相对移动
// 本例中相机在[0, 0, 5],所以所有元素要移动 [0, 0, -5]同时我们认为相机已经朝向-z了,所以无需旋转变换
Eigen::Matrix4f get_view_matrix(Eigen::Vector3f eye_pos)
{
    Eigen::Matrix4f view = Eigen::Matrix4f::Identity();

    
    Eigen::Matrix4f translate;
    translate << 1, 0, 0, -eye_pos[0], 
                 0, 1, 0, -eye_pos[1], 
                 0, 0, 1, -eye_pos[2], 
                 0, 0, 0,           1;

    view = translate * view;

    return view;
}

/*
逐个元素地构建模型变换矩阵并返回该矩阵。在此函数中，你只需要实现三维中绕z轴旋转的变换矩阵，而不用处理平移与缩放。
*/
Eigen::Matrix4f get_model_matrix(float rotation_angle)
{
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();

    // TODO: Implement this function
    // Create the model matrix for rotating the triangle around the Z axis.
    float a = rotation_angle / 180 * MY_PI; //角度转弧度
    Eigen::Matrix4f rotateZ;
    rotateZ << std::cos(a), -std::sin(a), 0, 0,
               std::sin(a),  std::cos(a), 0, 0,
                         0,            0, 1, 0,
                         0,            0, 0, 1;
    // Then return it.
    model = rotateZ * model;

    return model;
}


Eigen::Matrix4f get_projection_matrix(float eye_fov, float aspect_ratio,
                                      float zNear, float zFar)
{
    // Students will implement this function
    Eigen::Matrix4f projection = Eigen::Matrix4f::Identity();

    // TODO: Implement this function
    // Create the projection matrix for the given parameters.
    // Then return it.
    float fovY = eye_fov / 180 * MY_PI; //角度转弧度

    float n = zNear; 
    float f = zFar;
    float t = abs(n) * std::tan(fovY / 2);
    float r = aspect_ratio * t;


    Eigen::Matrix4f Mproj; //计算好的投影矩阵
    
    Mproj << n/r, 0,  0, 0,
             0, n/t,  0, 0,
             0,   0,  (n+f)/(n-f), -2*n*f/(n-f),
             0,   0,  1, 0;
    
    projection = Mproj * projection; //先挤压再正交变换

    return projection;
}


/*
使用给定的参数逐个元素地构建透视投影矩阵并返回该矩阵。
*/
Eigen::Matrix4f ori_get_projection_matrix(float eye_fov, float aspect_ratio,
                                      float zNear, float zFar)
{
    // Students will implement this function
    Eigen::Matrix4f projection = Eigen::Matrix4f::Identity();

    // TODO: Implement this function
    // Create the projection matrix for the given parameters.
    // Then return it.
    float n = zNear; 
    float f = zFar;
    //挤压矩阵
    Eigen::Matrix4f Mpersp2ortho;
    Mpersp2ortho <<n, 0,   0,   0,
                   0, n,   0,   0,
                   0, 0, n+f,-n*f,
                   0, 0,   1,   0;
    
    //仅做了挤压,还要做正交投影,那么还需要l, r, t, b : 使用eye_fov, aspect_ratio 推出
    Eigen::Matrix4f Mortho;
    float fovY = eye_fov / 180 * MY_PI; //角度转弧度
    float t = abs(n) * std::tan(fovY / 2);
    float r = aspect_ratio * t;
    float b = -t;
    float l = -r;
    Eigen::Matrix4f trans; //平移矩阵
    Eigen::Matrix4f scale; //缩放矩阵
    trans << 1, 0, 0, -(r + l) / 2,
             0, 1, 0, -(t + b) / 2,
             0, 0, 1, -(n + f) / 2,
             0, 0, 0,            1;
    scale << 2/(r-l), 0, 0,  0,
             0, 2/(t-b), 0,  0,
             0, 0, 2/(n-f),  0,
             0, 0,       0,  1; 
    Mortho = scale * trans; //先平移再缩放

    projection = Mortho * Mpersp2ortho; //先挤压再正交变换

    return projection;
}

// TODO: Implement this function 
// 得到绕任意过原点的轴的旋转变换矩阵
Eigen::Matrix4f get_rotation(Eigen::Vector3f axis, float angle)
{
    //Rodrigues' Rotation Formula
    float a = angle / 180 * MY_PI; //角度转弧度
    axis.normalize(); //注意公式要求必须归一化

    Eigen::Matrix3f I = Eigen::Matrix3f::Identity();
    Eigen::Matrix3f N; //叉乘矩阵
    float nx = axis[0], ny = axis[1], nz = axis[2];
    N <<  0, -nz,  ny,
         nz,   0, -nx,
        -ny,  nx,   0;
    Eigen::Matrix3f R = std::cos(a) * I + (1 - std::cos(a)) * axis * axis.transpose() + std::sin(a) * N;
    
    Eigen::Matrix4f R_homogeneous = Eigen::Matrix4f::Identity();
    R_homogeneous.block<3, 3>(0, 0) = R;  // 左上角3x3设置为旋转矩阵
    return R_homogeneous;
}

int main(int argc, const char** argv)
{
    float angle = 0; //角度制
    bool command_line = false;
    std::string filename = "output.png";

    if (argc >= 3) {
        command_line = true;
        angle = std::stof(argv[2]); // -r by default
        if (argc == 4) {
            filename = std::string(argv[3]);
        }
        else
            return 0;
    }

    rst::rasterizer r(700, 700);

    Eigen::Vector3f eye_pos = {0, 0, 5};

    std::vector<Eigen::Vector3f> pos{{2, 0, -2}, {0, 2, -2}, {-2, 0, -2}};

    std::vector<Eigen::Vector3i> ind{{0, 1, 2}};

    auto pos_id = r.load_positions(pos);
    auto ind_id = r.load_indices(ind);

    int key = 0; 
    int frame_count = 0;

    if (command_line) {
        r.clear(rst::Buffers::Color | rst::Buffers::Depth);

        //任意旋转
        //r.set_model(get_rotation(Eigen::Vector3f(0, 1.0f, 0), angle));
        r.set_model(get_model_matrix(angle));
        r.set_view(get_view_matrix(eye_pos));
 
        r.set_projection(get_projection_matrix(45, 1, 0.1, 50));

        r.draw(pos_id, ind_id, rst::Primitive::Triangle);
        cv::Mat image(700, 700, CV_32FC3, r.frame_buffer().data());
        image.convertTo(image, CV_8UC3, 1.0f);

        cv::imwrite(filename, image);

        return 0;
    }

    while (key != 27) {
        r.clear(rst::Buffers::Color | rst::Buffers::Depth);

        //任意旋转
        //r.set_model(get_rotation(Eigen::Vector3f(1.0f, 0, 0), angle));
        r.set_model(get_model_matrix(angle));
        r.set_view(get_view_matrix(eye_pos));
        r.set_projection(get_projection_matrix(45, 1, 0.1, 50));

        r.draw(pos_id, ind_id, rst::Primitive::Triangle);

        cv::Mat image(700, 700, CV_32FC3, r.frame_buffer().data());
        image.convertTo(image, CV_8UC3, 1.0f);
        cv::imshow("image", image);
        key = cv::waitKey(10);

        std::cout << "frame count: " << frame_count++ << '\n';

        if (key == 'a') {
            angle += 10;
        }
        else if (key == 'd') {
            angle -= 10;
        }
    }

    return 0;
}
