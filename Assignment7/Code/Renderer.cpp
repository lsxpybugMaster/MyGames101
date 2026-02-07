//
// Created by goksu on 2/25/20.
//

#include <fstream>
#include "Scene.hpp"
#include "Renderer.hpp"


inline float deg2rad(const float& deg) { return deg * M_PI / 180.0; }

const float EPSILON = 0.00001;

// ===================标准的单线程Render============================
// The main render function. This where we iterate over all pixels in the image,
// generate primary rays and cast these rays into the scene. The content of the
// framebuffer is saved to a file.
void Renderer::Render(const Scene& scene)
{
    std::vector<Vector3f> framebuffer(scene.width * scene.height);

    float scale = tan(deg2rad(scene.fov * 0.5));
    float imageAspectRatio = scene.width / (float)scene.height;
    Vector3f eye_pos(278, 273, -800);
    int m = 0;

    // Path Tracing 需要的同一 Pixel 多次 Sample (Samples Per Pixle, SPP)

    // change the spp value to change sample ammount
    // int spp = 16;
    int spp = 16;
    std::cout << "SPP: " << spp << "\n";
    for (uint32_t j = 0; j < scene.height; ++j) {
        for (uint32_t i = 0; i < scene.width; ++i) {
            // generate primary ray direction
            float x = (2 * (i + 0.5) / (float)scene.width - 1) *
                      imageAspectRatio * scale;
            float y = (1 - 2 * (j + 0.5) / (float)scene.height) * scale;

            Vector3f dir = normalize(Vector3f(-x, y, 1));
            for (int k = 0; k < spp; k++){
                framebuffer[m] += scene.castRay(Ray(eye_pos, dir), 0) / spp;  
            }
            m++;
        }
        UpdateProgress(j / (float)scene.height);
    }
    UpdateProgress(1.f);

    // save framebuffer to file
    FILE* fp = fopen("binary.ppm", "wb");
    (void)fprintf(fp, "P6\n%d %d\n255\n", scene.width, scene.height);
    for (auto i = 0; i < scene.height * scene.width; ++i) {
        static unsigned char color[3];
        color[0] = (unsigned char)(255 * std::pow(clamp(0, 1, framebuffer[i].x), 0.6f));
        color[1] = (unsigned char)(255 * std::pow(clamp(0, 1, framebuffer[i].y), 0.6f));
        color[2] = (unsigned char)(255 * std::pow(clamp(0, 1, framebuffer[i].z), 0.6f));
        fwrite(color, 1, 3, fp);
    }
    fclose(fp);    
}


// ===================多线程加速采样============================
// The main render function. This where we iterate over all pixels in the image,
// generate primary rays and cast these rays into the scene. The content of the
// framebuffer is saved to a file.
void Renderer::MultiRender(const Scene& scene)
{
    std::vector<Vector3f> framebuffer(scene.width * scene.height);

    float scale = tan(deg2rad(scene.fov * 0.5));
    float imageAspectRatio = scene.width / (float)scene.height;
    Vector3f eye_pos(278, 273, -800);

    // Path Tracing 需要的同一 Pixel 多次 Sample (Samples Per Pixle, SPP);
    int spp = 256;
    std::cout << "SPP: " << spp << "\n";

    // 依据核的个数来分配渲染的部分: 目前每个核渲染一个横条, 即对height进行划分
    int thread_num = 16; // CPU 8核, 16逻辑核
    int thread_h = scene.height / thread_num; //每个核需要渲染的高度

    float progress = 0; //由于使用了多线程, 不能去处理
    float progress_h = 1.0f / (float)scene.height; //每遍历完成1行增加的进展分数
    std::mutex mutex_progress; //对 progress 加互斥锁
    
    // 多线程需要写核函数  
    // threadIdx : 0 ~ thread_num - 1
    auto RenderInThread = [&](int threadIdx)
    {
        // for 内部循环 j 偏移量
        uint32_t offset = threadIdx * thread_h;
        // 依据线程编号选取其渲染的高度部分
        for (uint32_t j = offset ; j < offset + thread_h ; ++j) {
            // 每个线程都要把对应的一整行渲染完毕
            for (uint32_t i = 0; i < scene.width; ++i) {
                // generate primary ray direction
                // 这里与单线程一样
                float x = (2 * (i + 0.5) / (float)scene.width - 1) *
                        imageAspectRatio * scale;
                float y = (1 - 2 * (j + 0.5) / (float)scene.height) * scale;

                Vector3f dir = normalize(Vector3f(-x, y, 1));
                // 由于每个核操作的 framebuffer 不同, 所以无需加锁
                for (int k = 0; k < spp; k++){
                    int fb_idx = j * scene.width + i;
                    framebuffer[fb_idx] += scene.castRay(Ray(eye_pos, dir), 0) / spp;  
                }
            }
            //每遍历完一个高度,更新 progress, 注意这里需要加锁
            mutex_progress.lock();
            progress += progress_h;
            UpdateProgress(progress);
            mutex_progress.unlock();
        }
    };

    //多线程的建立与聚合
    std::vector<std::thread> threads(thread_num);
    //建立多线程
    for (int i = 0 ; i < thread_num ; i++)
    {
        //注册的lambda表达式, 以及传入的参数
        threads[i] = std::thread(RenderInThread, i);
    } 
    //主线程等待所有线程结束
    for (int i = 0 ; i < thread_num ; i++)
    {
        threads[i].join(); //防止主线程完毕后直接退出程序
    }

    UpdateProgress(1.f);

    // save framebuffer to file
    FILE* fp = fopen("binary.ppm", "wb");
    (void)fprintf(fp, "P6\n%d %d\n255\n", scene.width, scene.height);
    for (auto i = 0; i < scene.height * scene.width; ++i) {
        static unsigned char color[3];
        color[0] = (unsigned char)(255 * std::pow(clamp(0, 1, framebuffer[i].x), 0.6f));
        color[1] = (unsigned char)(255 * std::pow(clamp(0, 1, framebuffer[i].y), 0.6f));
        color[2] = (unsigned char)(255 * std::pow(clamp(0, 1, framebuffer[i].z), 0.6f));
        fwrite(color, 1, 3, fp);
    }
    fclose(fp);    
}