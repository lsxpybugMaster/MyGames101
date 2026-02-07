//
// Created by Göksu Güvendiren on 2019-05-14.
//

#include "Scene.hpp"


void Scene::buildBVH() {
    printf(" - Generating BVH...\n\n");
    this->bvh = new BVHAccel(objects, 1, BVHAccel::SplitMethod::NAIVE);
}

Intersection Scene::intersect(const Ray &ray) const
{
    return this->bvh->Intersect(ray);
}

/// @brief 一个更高层次的采样函数，它将场景中的所有光源视为一个整体，并在这些光源上进行随机采样。
/// @param pos 【返回引用】 采样点信息
/// @param pdf 【返回引用】 以多少概率采样 内部 Sample 的参数, 概率密度函数, 使用均匀分布时, 是 1 / A 
void Scene::sampleLight(Intersection &pos, float &pdf) const
{
    //pos, pdf 参数交给内部 Sample, 函数只做转发

    // 遍历所有物体,计算光源的总发光面积 emit_area_sum
    float emit_area_sum = 0;
    for (uint32_t k = 0; k < objects.size(); ++k) {
        if (objects[k]->hasEmit()){
            emit_area_sum += objects[k]->getArea();
        }
    }

    // 生成随机数p, 用于在光源总面积范围内随机选择一个采样点
    float p = get_random_float() * emit_area_sum;
    emit_area_sum = 0;

    // 遍历光源，累加光源面积，找到随机数 p 所对应的光源。
    // 调用光源的 Sample 方法，采样一个点，并返回采样点信息 pos 和概率密度 pdf。
    for (uint32_t k = 0; k < objects.size(); ++k) {
        if (objects[k]->hasEmit()){
            emit_area_sum += objects[k]->getArea();
            if (p <= emit_area_sum){
                // 本次 Cornell 样例中, 所有物体都是 MeshTriangle (其内部又是 Bvh 的 Sample)
                objects[k]->Sample(pos, pdf);
                break;
            }
        }
    }
}

bool Scene::trace(
        const Ray &ray,
        const std::vector<Object*> &objects,
        float &tNear, uint32_t &index, Object **hitObject)
{
    *hitObject = nullptr;
    for (uint32_t k = 0; k < objects.size(); ++k) {
        float tNearK = kInfinity;
        uint32_t indexK;
        Vector2f uvK;
        if (objects[k]->intersect(ray, tNearK, indexK) && tNearK < tNear) {
            *hitObject = objects[k];
            tNear = tNearK;
            index = indexK;
        }
    }


    return (*hitObject != nullptr);
}

/* 
===========================================基本介绍===========================================
   Implementation of Path Tracing
   相关引用
    • intersect(const Ray ray) in Scene.cpp: 
        求一条光线与场景的交点
    • sampleLight(Intersection pos, float pdf) in Scene.cpp: 
        在场景的所有光源上按面积 uniform 地 sample 一个点，并计算该 sample 的概率密度
    • sample(const Vector3 fwi,const Vector3f N)  in Material.cpp:
        按照该材质的性质，给定入射方向与法向量，用某种分布采样一个方向
    • pdf(const Vector3 fwi,const Vector3f wo,constVector3f N) in Material.cpp:
        给定一对入射、出射方向与法向量，计算sample方法得到该出射方向的概率密度
    • eval(const Vector3f wi,const Vector3f wo,const Vector3f N) in Material.cpp:
        给定一对入射、出射方向与法向量，计算这种情况下的f_r值
    • RussianRoulette in Scene.cpp (this->RussianRoulette):
        P_RR,RussianRoulette的概率
    • EPSILON in Render.cpp 
        为了数值稳定性的计算引入的很小偏差(1e-5)

    struct Intersection
    {
        bool happened;
        Vector3f coords;
        Vector3f tcoords;
        Vector3f normal;
        Vector3f emit;
        double distance;
        Object* obj;
        Material* m;
    };
    返回的是颜色, 递归地进行调用
=============================================================================================


初次的实现, 错误之处前的注释会有 emoji 符号 : ⚠️
⚠️ 注意向量的方向
📝 BRDF中向量，法向量，半向量在实际计算时都要求朝外并且归一化
基于基础算法的改进使用该 emoji 符号 : 🔨
🔨 课程标准伪代码没有考虑发光项, 即渲染方程积分项前的自发光项
*/
Vector3f Scene::castRay(const Ray &ray, int depth) const
{
    // TO DO Implement Path Tracing Algorithm here

    //============================准备部分 : 分析着色点P=======================================
    // 从上一级来的光 wo 与场景做求交判断: 即 P 点  (注意 Intersection 实际存储了 P 点的各种信息,是个数据集合
    Intersection inter_P = intersect(ray); 
    // 如果上一级来的光 wo 无法求交, 返回背景色
    if (!inter_P.happened)
    {
        return Vector3f(0.0f); //返回黑色背景
        // return this->backgroundColor; //返回天蓝色背景 
    }
    
    Vector3f N = inter_P.normal; // N  : p点表面处法线
    Vector3f p = inter_P.coords; // p  : p点的位置
    Vector3f wo = ray.direction; // wo : 上一级的光/可以局部理解为相机射出的光
    //Vector3f wo = normalize(-ray.direction); // 输出的,朝向相机的光

    //🔨 记录渲染方程的自发光项部分: 否则光源无法渲染
    Vector3f L_emit = inter_P.m -> getEmission(); //inter_P.emit 不行

    //============================光源采样 : 分析光源采样点 x ==================================
    //从光源部分的贡献 (直接从光源采样, 无RR)
    Vector3f L_dir(0.0f);

    Intersection inter_x; // 从直接光源上随机采样点 x
    float pdf_light;      // pdf 函数 (1 / A)
    sampleLight(inter_x, pdf_light); // 在光源上采样, 值返回给前面的两个变量

    //光源处相关信息 
    Vector3f x = inter_x.coords; // x  : x点的位置
    Vector3f NN = inter_x.normal;// NN : x点对应法线
    Vector3f emit = inter_x.emit;// L  : x点发光强度, 对应公式中 L
    Vector3f ws = x - p;         // ws : 从 p 到 x 的光 (BRDF要求 ws, wo 指向外侧)
    float d = ws.norm();         // d  : 从 p 到 x 的距离 (公式中的 d * d 项) 
    ws = normalize(ws);          // 不要忘记归一化! 

    //🔨 光线偏移, 防止 p 点投射的新光线由于浮点误差, 错误地直接与 p 点处表面相交, 所以让 p 沿着法线稍微向上/下
    p = (dotProduct(ray.direction, N) < 0) ? 
            p + N * EPSILON :  //顺光向上
            p - N * EPSILON ;  //背光向下

    // 判断采样光线是否被遮挡: 需要实际射出一条与 ws 方向相同 (p 到 x) 的光线
    Ray ray_ws(p, ws);
    Intersection inter_ws = intersect(ray_ws); // ws 光线射出后的相交情况 
    // 未被遮挡
    // if (abs(inter_ws.distance - wsNorm < 1e-6))
    if (abs(inter_ws.distance - d) < 1e-2)
    {
        // 实现从光源的采样公式  cos(θ) = dot(x, y)  (x, y 为单位向量) 
        // 注意公式中总采样 N = SPP, 在外部 Render 函数中计算 (见 Renderer.cpp)
        /*
            ⚠️ 之前公式实现有误
            1. L * fr * cosθ * cosφ / d * d / pdf_light  ⚠️其中的 d * d 要么加括号,要么除两次!!
            2. cos 角计算有误
               cos(θ) = dot(ws, N)     ws 与 N  向外夹出 θ 角
               cos(φ) = dot(-ws, NN)  -ws 与 NN 向外夹出 φ 角  ⚠️所以这里要用 -ws
        */
        // 🔨 pdf 过小时, 为了数值稳定性, 不进行采样 
        if (pdf_light > EPSILON)
        {
            L_dir = emit * inter_P.m -> eval(wo, ws, N) * dotProduct(ws, N) * dotProduct(-ws, NN)
                / (d * d) / pdf_light;
        }
    }

    //============================间接光采样 : 分析来自其他物体的采样点 q =======================
    //从其他物体散射的光的贡献 (从当前物体随机采样, RR)-----------
    Vector3f L_indir(0.0f);
    // Russian Roulette
    float P_RR = get_random_float();
    if (P_RR > RussianRoulette)
    {
        return L_emit + L_dir + L_indir; //RR没中, 间接光采样直接返回
    }
    // RR 成功
    // 随机采样wi
    Vector3f wi =  inter_P.m -> sample(wo, N); // wi : 从表面向一个方向采样的方向
    Ray ray_wi(p, wi);  // 依据方向发射光 (从 p 到 q, 即沿着 wi 的方向)
    // 采样的光线是否击中物体(不能是光源)
    Intersection inter_Q = intersect(ray_wi);  // 随机采样光线 wi 击中的点 q 的情况
    
    // if (inter_Q.happened && abs(inter_Q.emit.norm()) < 1e-6)
    // ⚠️ 使用提供的 API 判断是否为光源!!
    if (inter_Q.happened && !inter_Q.m -> hasEmission()) // 如果 击中 非光源 物体, 进行计算
    {
        // 🔨 pdf 过小时, 为了数值稳定性, 不进行采样 
        float pdf = inter_P.m -> pdf(wo, wi, N);
        if (pdf > EPSILON) 
        {
            // 递归的问击中那个点的间接光照
            L_indir = castRay(ray_wi, depth + 1) * inter_P.m -> eval(wo, wi, N)
                * dotProduct(wi, N) / pdf / RussianRoulette;
        }
    }

    return L_emit + L_dir + L_indir;
}


