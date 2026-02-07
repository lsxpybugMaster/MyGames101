//
// Created by LEI XU on 5/16/19.
//

#ifndef RAYTRACING_BOUNDS3_H
#define RAYTRACING_BOUNDS3_H
#include "Ray.hpp"
#include "Vector.hpp"
#include <limits>
#include <array>

class Bounds3
{
  public:
    Vector3f pMin, pMax; // two points to specify the bounding box
    Bounds3()
    {
        double minNum = std::numeric_limits<double>::lowest();
        double maxNum = std::numeric_limits<double>::max();
        pMax = Vector3f(minNum, minNum, minNum);
        pMin = Vector3f(maxNum, maxNum, maxNum);
    }
    Bounds3(const Vector3f p) : pMin(p), pMax(p) {}
    Bounds3(const Vector3f p1, const Vector3f p2)
    {
        pMin = Vector3f(fmin(p1.x, p2.x), fmin(p1.y, p2.y), fmin(p1.z, p2.z));
        pMax = Vector3f(fmax(p1.x, p2.x), fmax(p1.y, p2.y), fmax(p1.z, p2.z));
    }

    Vector3f Diagonal() const { return pMax - pMin; }
    int maxExtent() const
    {
        Vector3f d = Diagonal();
        if (d.x > d.y && d.x > d.z)
            return 0;
        else if (d.y > d.z)
            return 1;
        else
            return 2;
    }

    double SurfaceArea() const
    {
        Vector3f d = Diagonal();
        return 2 * (d.x * d.y + d.x * d.z + d.y * d.z);
    }

    Vector3f Centroid() { return 0.5 * pMin + 0.5 * pMax; }
    Bounds3 Intersect(const Bounds3& b)
    {
        return Bounds3(Vector3f(fmax(pMin.x, b.pMin.x), fmax(pMin.y, b.pMin.y),
                                fmax(pMin.z, b.pMin.z)),
                       Vector3f(fmin(pMax.x, b.pMax.x), fmin(pMax.y, b.pMax.y),
                                fmin(pMax.z, b.pMax.z)));
    }

    Vector3f Offset(const Vector3f& p) const
    {
        Vector3f o = p - pMin;
        if (pMax.x > pMin.x)
            o.x /= pMax.x - pMin.x;
        if (pMax.y > pMin.y)
            o.y /= pMax.y - pMin.y;
        if (pMax.z > pMin.z)
            o.z /= pMax.z - pMin.z;
        return o;
    }

    bool Overlaps(const Bounds3& b1, const Bounds3& b2)
    {
        bool x = (b1.pMax.x >= b2.pMin.x) && (b1.pMin.x <= b2.pMax.x);
        bool y = (b1.pMax.y >= b2.pMin.y) && (b1.pMin.y <= b2.pMax.y);
        bool z = (b1.pMax.z >= b2.pMin.z) && (b1.pMin.z <= b2.pMax.z);
        return (x && y && z);
    }

    bool Inside(const Vector3f& p, const Bounds3& b)
    {
        return (p.x >= b.pMin.x && p.x <= b.pMax.x && p.y >= b.pMin.y &&
                p.y <= b.pMax.y && p.z >= b.pMin.z && p.z <= b.pMax.z);
    }
    inline const Vector3f& operator[](int i) const
    {
        return (i == 0) ? pMin : pMax;
    }

    inline bool IntersectP(const Ray& ray, const Vector3f& invDir,
                           const std::array<int, 3>& dirisNeg) const;
};


// 来自 Assignment6
inline bool Bounds3::IntersectP(const Ray& ray, const Vector3f& invDir,
                                const std::array<int, 3>& dirIsNeg) const
{
     /*
       原始方法: 计算量大且不准确 
       利用光线与平面的交点公式
       t = ((p'- o) * N) / (d * N)
       计算与六个面的交点,得到六个p 
    */

    // invDir: ray direction(x,y,z), invDir=(1.0/x,1.0/y,1.0/z), use this because Multiply is faster than Division
    // dirIsNeg: ray direction(x,y,z), dirIsNeg=[int(x>0),int(y>0),int(z>0)], use this to simplify your logic
    // TODO test if ray bound intersects

    /*
        Slab求交方法
        对于每个轴计算一次: 
        xmin <= Ox + tDx <= xmax
        (xmin - Ox) * (1/Dx) <= t <= (xmax - Ox) * (1/Dx)
        此时 invDir 派上用场了
        如何确定真正的 xmin, xmax?
        此时 dirIsNeg 派上用场了
        if (dirIsNeg)
            swap(xmin, xmax)
    */ 
    Vector3f O = ray.origin;
    Vector3f D = ray.direction;

    //根据三元表达式来实现交换
    float tmin_x = ((dirIsNeg[0]? pMax.x : pMin.x) - O.x) * invDir.x;
    float tmax_x = ((dirIsNeg[0]? pMin.x : pMax.x) - O.x) * invDir.x;
    float tmin_y = ((dirIsNeg[1]? pMax.y : pMin.y) - O.y) * invDir.y;
    float tmax_y = ((dirIsNeg[1]? pMin.y : pMax.y) - O.y) * invDir.y;
    float tmin_z = ((dirIsNeg[2]? pMax.z : pMin.z) - O.z) * invDir.z;
    float tmax_z = ((dirIsNeg[2]? pMin.z : pMax.z) - O.z) * invDir.z;

    float t_enter = std::max({tmin_x, tmin_y, tmin_z});
    float t_exit  = std::min({tmax_x, tmax_y, tmax_z});

    /* WARNING:
        由于使用Cornell Box, 其中的板子的包围盒就是一个平面,此时相交即为:
            t_enter == t_exit
        所以要当成相交, 如果使用原来的方法, BVH 会直接将节点裁掉!!
    */

    // 注意本次样例下等于算作相交
    return t_enter <= t_exit &&  t_exit >= 0;

}

inline Bounds3 Union(const Bounds3& b1, const Bounds3& b2)
{
    Bounds3 ret;
    ret.pMin = Vector3f::Min(b1.pMin, b2.pMin);
    ret.pMax = Vector3f::Max(b1.pMax, b2.pMax);
    return ret;
}

inline Bounds3 Union(const Bounds3& b, const Vector3f& p)
{
    Bounds3 ret;
    ret.pMin = Vector3f::Min(b.pMin, p);
    ret.pMax = Vector3f::Max(b.pMax, p);
    return ret;
}

#endif // RAYTRACING_BOUNDS3_H
