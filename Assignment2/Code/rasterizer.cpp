// clang-format off
//
// Created by goksu on 4/6/19.
//

#include <algorithm>
#include <vector>
#include "rasterizer.hpp"
#include <opencv2/opencv.hpp>
#include <math.h>


rst::pos_buf_id rst::rasterizer::load_positions(const std::vector<Eigen::Vector3f> &positions)
{
    auto id = get_next_id();
    pos_buf.emplace(id, positions);

    return {id};
}

rst::ind_buf_id rst::rasterizer::load_indices(const std::vector<Eigen::Vector3i> &indices)
{
    auto id = get_next_id();
    ind_buf.emplace(id, indices);

    return {id};
}

rst::col_buf_id rst::rasterizer::load_colors(const std::vector<Eigen::Vector3f> &cols)
{
    auto id = get_next_id();
    col_buf.emplace(id, cols);

    return {id};
}

auto to_vec4(const Eigen::Vector3f& v3, float w = 1.0f)
{
    return Vector4f(v3.x(), v3.y(), v3.z(), w);
}


static bool insideTriangle(float x, float y, const Vector3f* _v)
{   
    // TODO : Implement this function to check if the point (x, y) is inside the triangle represented by _v[0], _v[1], _v[2]
    // 本框架内三角形是逆时针的缠绕顺序

    //获取三角形三点坐标(头文件已经using Eigen)
    Vector3f A(_v[0][0], _v[0][1], 0);
    Vector3f B(_v[1][0], _v[1][1], 0);
    Vector3f C(_v[2][0], _v[2][1], 0);
    Vector3f AB = B - A;
    Vector3f BC = C - B;
    Vector3f CA = A - C;
    //判定点坐标Q
    Vector3f Q(x, y, 0);

    // 向量叉乘,可以采用行列式,这里直接使用API
    Vector3f AB_Q = AB.cross(Q - A);
    Vector3f BC_Q = BC.cross(Q - B);
    Vector3f CA_Q = CA.cross(Q - C);

    return AB_Q.z() > 0 && BC_Q.z() > 0 && CA_Q.z() > 0;
}

static std::tuple<float, float, float> computeBarycentric2D(float x, float y, const Vector3f* v)
{
    float c1 = (x*(v[1].y() - v[2].y()) + (v[2].x() - v[1].x())*y + v[1].x()*v[2].y() - v[2].x()*v[1].y()) / (v[0].x()*(v[1].y() - v[2].y()) + (v[2].x() - v[1].x())*v[0].y() + v[1].x()*v[2].y() - v[2].x()*v[1].y());
    float c2 = (x*(v[2].y() - v[0].y()) + (v[0].x() - v[2].x())*y + v[2].x()*v[0].y() - v[0].x()*v[2].y()) / (v[1].x()*(v[2].y() - v[0].y()) + (v[0].x() - v[2].x())*v[1].y() + v[2].x()*v[0].y() - v[0].x()*v[2].y());
    float c3 = (x*(v[0].y() - v[1].y()) + (v[1].x() - v[0].x())*y + v[0].x()*v[1].y() - v[1].x()*v[0].y()) / (v[2].x()*(v[0].y() - v[1].y()) + (v[1].x() - v[0].x())*v[2].y() + v[0].x()*v[1].y() - v[1].x()*v[0].y());
    return {c1,c2,c3};
}

void rst::rasterizer::draw(pos_buf_id pos_buffer, ind_buf_id ind_buffer, col_buf_id col_buffer, Primitive type)
{
    auto& buf = pos_buf[pos_buffer.pos_id];
    auto& ind = ind_buf[ind_buffer.ind_id];
    auto& col = col_buf[col_buffer.col_id];

    float f1 = (50 - 0.1) / 2.0;
    float f2 = (50 + 0.1) / 2.0;

    Eigen::Matrix4f mvp = projection * view * model;
    for (auto& i : ind)
    {
        Triangle t;
        Eigen::Vector4f v[] = {
                mvp * to_vec4(buf[i[0]], 1.0f),
                mvp * to_vec4(buf[i[1]], 1.0f),
                mvp * to_vec4(buf[i[2]], 1.0f)
        };
        //Homogeneous division
        for (auto& vec : v) {
            vec /= vec.w();
        }
        //Viewport transformation
        for (auto & vert : v)
        {
            vert.x() = 0.5*width*(vert.x()+1.0);
            vert.y() = 0.5*height*(vert.y()+1.0);
            vert.z() = vert.z() * f1 + f2;
        }

        for (int i = 0; i < 3; ++i)
        {
            t.setVertex(i, v[i].head<3>());
            t.setVertex(i, v[i].head<3>());
            t.setVertex(i, v[i].head<3>());
        }

        auto col_x = col[i[0]];
        auto col_y = col[i[1]];
        auto col_z = col[i[2]];

        t.setColor(0, col_x[0], col_x[1], col_x[2]);
        t.setColor(1, col_y[0], col_y[1], col_y[2]);
        t.setColor(2, col_z[0], col_z[1], col_z[2]);

        rasterize_triangle(t);
    }
}

//Screen space rasterization
void rst::rasterizer::rasterize_triangle(const Triangle& t) {
    // 此时三角形已经在屏幕空间中了
    // v 是包含三个顶点(齐次坐标)的array
    auto v = t.toVector4();

    
    // std::cout << "=============Triangle=============" << std::endl; 
    // TODO : Find out the bounding box of current triangle.
    // 遍历三角形的三个点,取出maxx,maxy,minx,miny
    float minx = width, miny = height;
    float maxx = 0, maxy = 0;
    for (auto& pt : v)
    {
        // std::cout << pt << std::endl;
        float x = pt.x();
        float y = pt.y();

        maxx = std::max(maxx, x);
        maxy = std::max(maxy, y);
        minx = std::min(minx, x);
        miny = std::min(miny, y);
    }

    // AABB的左上和右下: (minx, maxy),(maxx, miny), 注意转成int
    // std::cout << minx << ", " << maxy << std::endl;
    // std::cout << maxx << ", " << miny << std::endl;
    // int ax = int(minx), ay = int(maxy);
    // int bx = int(maxx), by = int(miny);
    // 做钳制保证如果三角形部分在屏幕外, 包围盒不会越界
    int ax = std::max(0, (int)std::floor(minx));
    int ay = std::min(height - 1, (int)std::ceil(maxy));
    int bx = std::min(width - 1, (int)std::ceil(maxx));
    int by = std::max(0, (int)std::floor(miny));

    // iterate through the pixel and find if the current pixel is inside the triangle
    for (int i = ax ; i <= bx ; i++)
    {
        for (int j = ay ; j >= by ; j--)
        {
            // 像素索引(i, j) 代表左下角

            // 只对在三角形内部的像素进行相关操作
            if (!ifSSAA)
            {
                sample(i + 0.5f, j + 0.5f, t);
                continue;
            }

            // [注意] 必须引入color_buffer
            // 做 2 * 2 MSAA 已知[i, j]为像素中心
            int hit_count = 0;
            Vector3f color(0, 0, 0); //存储4个颜色
            for (int k = 0 ; k < 4 ; k++)
            {
                auto& [dx, dy] = rst::offset[k]; //获取从中心的偏移量
                float x = i + 0.5f + dx;
                float y = j + 0.5f + dy;
                // 注意索引是4倍的!! 由于要索引,不要+0.5;
                int ssaa_idx = 4 * get_index(i, j) + k;

                //[x, y]现在是取样点了
                if (!insideTriangle(x, y, t.v))
                {
                    color += color_buf[ssaa_idx];
                    continue; //采样点没有贡献
                }
                
                    
                //If so, use the following code to get the interpolated z value.
                auto[alpha, beta, gamma] = computeBarycentric2D(x, y, t.v);
                float w_reciprocal = 1.0/(alpha / v[0].w() + beta / v[1].w() + gamma / v[2].w());
                float z_interpolated = alpha * v[0].z() / v[0].w() + beta * v[1].z() / v[1].w() + gamma * v[2].z() / v[2].w();
                z_interpolated *= w_reciprocal;

                // 深度测试(该框架中深度全为正,因此越小则越近) 
                float z_in_buffer = depth_buf[ssaa_idx]; 
                if (z_interpolated < z_in_buffer)
                {
                    depth_buf[ssaa_idx] = z_interpolated;
                    // TODO : set the current pixel (use the set_pixel function) to the color of the triangle (use getColor function) if it should be painted.
                    // set_pixel(i, j, t.getColor());
                    // 需要先累积像素
                    hit_count++;

                    //记录至color_buffer
                    color_buf[ssaa_idx] = t.getColor();
                }

                color += color_buf[ssaa_idx];
            }

            //统一融合采样结果,注意结果还是画在一个像素中
            if (hit_count > 0)
                set_pixel(i, j, color / 4.0f);
            
        }
    } 
}

// 仅对一个位置的点采样,即不使用SSAA的代码
void rst::rasterizer::sample(float i, float j, const Triangle& t)
{
    auto v = t.toVector4();

    // 只对在三角形内部的像素进行相关操作
    if (!insideTriangle(i + 0.5f, j + 0.5f, t.v))
        return;
    
    //If so, use the following code to get the interpolated z value.
    auto[alpha, beta, gamma] = computeBarycentric2D(i + 0.5f, j + 0.5f, t.v);
    float w_reciprocal = 1.0/(alpha / v[0].w() + beta / v[1].w() + gamma / v[2].w());
    float z_interpolated = alpha * v[0].z() / v[0].w() + beta * v[1].z() / v[1].w() + gamma * v[2].z() / v[2].w();
    z_interpolated *= w_reciprocal;

    // 深度测试(该框架中深度全为正,因此越小则越近) 由于要索引,不要+0.5;
    float z_in_buffer = depth_buf[get_index(i, j)]; 
    if (z_interpolated < z_in_buffer)
    {
        depth_buf[get_index(i, j)] = z_interpolated;
        // TODO : set the current pixel (use the set_pixel function) to the color of the triangle (use getColor function) if it should be painted.
        set_pixel(i, j, t.getColor());
    }
}

void rst::rasterizer::set_model(const Eigen::Matrix4f& m)
{
    model = m;
}

void rst::rasterizer::set_view(const Eigen::Matrix4f& v)
{
    view = v;
}

void rst::rasterizer::set_projection(const Eigen::Matrix4f& p)
{
    projection = p;
}

void rst::rasterizer::clear(rst::Buffers buff)
{
    if ((buff & rst::Buffers::Color) == rst::Buffers::Color)
    {
        std::fill(frame_buf.begin(), frame_buf.end(), Eigen::Vector3f{0, 0, 0});
    }
    //深度缓冲最初已经赋值为最大值
    if ((buff & rst::Buffers::Depth) == rst::Buffers::Depth)
    {
        std::fill(depth_buf.begin(), depth_buf.end(), std::numeric_limits<float>::infinity());
    }

    if (ifSSAA)
    {
        std::fill(color_buf.begin(), color_buf.end(),  Eigen::Vector3f{0, 0, 0});
    }
}


//现在需要额外支持4 * 4超采样
rst::rasterizer::rasterizer(int w, int h, bool if2x2SSAA = false) : width(w), height(h)
{
    ifSSAA = if2x2SSAA;

    frame_buf.resize(w * h);
    //如果支持2 * 2超采样, 需要4
    if (!ifSSAA)
        depth_buf.resize(w * h);
    else
    {
        depth_buf.resize(4 * w * h);
        color_buf.resize(4 * w * h);
    }
}

//像素坐标 => buffer数组坐标
//如果使用了SSAA, depthBuffer会膨胀4倍,所以需要在外部返回4倍索引
int rst::rasterizer::get_index(int x, int y)
{
    return (height-1-y)*width + x;
}

void rst::rasterizer::set_pixel(const Eigen::Vector3f& point, const Eigen::Vector3f& color)
{
    //old index: auto ind = point.y() + point.x() * width;
    auto ind = (height-1-point.y())*width + point.x();
    frame_buf[ind] = color;
}

//这是自定义的辅助函数
void rst::rasterizer::set_pixel(const int x, const int y,const Eigen::Vector3f& color)
{
    //old index: auto ind = point.y() + point.x() * width;
    auto ind = (height - 1 - y) * width + x;
    frame_buf[ind] = color;
}

// clang-format on