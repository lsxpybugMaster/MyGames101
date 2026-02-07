#include <algorithm>
#include <cassert>
#include "BVH.hpp"

BVHAccel::BVHAccel(std::vector<Object*> p, int maxPrimsInNode,
                   SplitMethod splitMethod)
    : maxPrimsInNode(std::min(255, maxPrimsInNode)), splitMethod(splitMethod),
      primitives(std::move(p))
{
    time_t start, stop;
    time(&start);
    if (primitives.empty())
        return;

    root = recursiveBuild(primitives);

    time(&stop);
    double diff = difftime(stop, start);
    int hrs = (int)diff / 3600;
    int mins = ((int)diff / 60) - (hrs * 60);
    int secs = (int)diff - (hrs * 3600) - (mins * 60);

    printf(
        "\rBVH Generation complete: \nTime Taken: %i hrs, %i mins, %i secs\n\n",
        hrs, mins, secs);
}

BVHBuildNode* BVHAccel::recursiveBuild(std::vector<Object*> objects)
{
    BVHBuildNode* node = new BVHBuildNode();

    // Compute bounds of all primitives in BVH node
    Bounds3 bounds;
    for (int i = 0; i < objects.size(); ++i)
        bounds = Union(bounds, objects[i]->getBounds());
    if (objects.size() == 1) {
        // Create leaf _BVHBuildNode_
        node->bounds = objects[0]->getBounds();
        node->object = objects[0];
        node->left = nullptr;
        node->right = nullptr;
        node->area = objects[0]->getArea();
        return node;
    }
    else if (objects.size() == 2) {
        node->left = recursiveBuild(std::vector{objects[0]});
        node->right = recursiveBuild(std::vector{objects[1]});

        node->bounds = Union(node->left->bounds, node->right->bounds);
        node->area = node->left->area + node->right->area;
        return node;
    }
    else {
        Bounds3 centroidBounds;
        for (int i = 0; i < objects.size(); ++i)
            centroidBounds =
                Union(centroidBounds, objects[i]->getBounds().Centroid());
        int dim = centroidBounds.maxExtent();
        switch (dim) {
        case 0:
            std::sort(objects.begin(), objects.end(), [](auto f1, auto f2) {
                return f1->getBounds().Centroid().x <
                       f2->getBounds().Centroid().x;
            });
            break;
        case 1:
            std::sort(objects.begin(), objects.end(), [](auto f1, auto f2) {
                return f1->getBounds().Centroid().y <
                       f2->getBounds().Centroid().y;
            });
            break;
        case 2:
            std::sort(objects.begin(), objects.end(), [](auto f1, auto f2) {
                return f1->getBounds().Centroid().z <
                       f2->getBounds().Centroid().z;
            });
            break;
        }

        auto beginning = objects.begin();
        auto middling = objects.begin() + (objects.size() / 2);
        auto ending = objects.end();

        auto leftshapes = std::vector<Object*>(beginning, middling);
        auto rightshapes = std::vector<Object*>(middling, ending);

        assert(objects.size() == (leftshapes.size() + rightshapes.size()));

        node->left = recursiveBuild(leftshapes);
        node->right = recursiveBuild(rightshapes);

        node->bounds = Union(node->left->bounds, node->right->bounds);
        node->area = node->left->area + node->right->area;
    }

    return node;
}

Intersection BVHAccel::Intersect(const Ray& ray) const
{
    Intersection isect;
    if (!root)
        return isect;
    isect = BVHAccel::getIntersection(root, ray);
    return isect;
}

// 来自 Assignment6
Intersection BVHAccel::getIntersection(BVHBuildNode* node, const Ray& ray) const
{
    // TODO Traverse the BVH to find intersection
     //判空返回(默认的求交结果是没求交 + 距离无限, 这样与成功求交结果相比, 一定会被淘汰)
    if (node == nullptr)
        return Intersection();

    // TODO Traverse the BVH to find intersection

    // 获取当前节点中包围盒
    Bounds3 b = node -> bounds;

    /*
        需要提前构建两个辅助数据, 才能使用IntersectP函数
        ray direction(x,y,z)
        invDir = (1.0/x, 1.0/y, 1.0/z), use this because Multiply is faster than Division
        dirIsNeg = [int(x < 0),int(y < 0),int(z < 0)], use this to simplify your logic
    */ 
    float x = ray.direction.x;
    float y = ray.direction.y; 
    float z = ray.direction.z;
    
    Vector3f invDir(1.0f/x, 1.0f/y, 1.0f/z);
    std::array<int, 3> dirIsNeg{int(x < 0), int(y < 0), int(z < 0)};

    bool intersect = b.IntersectP(ray, invDir, dirIsNeg);
    //没相交
    if (!intersect)
    {
        return Intersection(); //立刻剪枝该节点
    }

    //否则说明相交, 向两个子节点递归(或者解析叶节点)
    
    //判断是否是叶节点
    if (node -> left == nullptr && node -> right == nullptr)
    {
        //与叶节点中存储的所有Object对象求交, 取其中距离最短的
        //该样例中叶节点只存储一个Object,所以不必遍历
        Object* obj = node -> object;
        //区分,这里是对象与光线求交,结果封装在inter中
        Intersection inter = obj -> getIntersection(ray);
        //内部无需判断,返回封装好的求交结果即可
        return inter;
    }

    //左子树的BVH结果
    Intersection hitleft  = getIntersection(node -> left,  ray);
    //右子树的BVH结果
    Intersection hitright = getIntersection(node -> right, ray);

    //返回距离最近的求交结果
    return hitleft.distance < hitright.distance? hitleft : hitright;
}


void BVHAccel::getSample(BVHBuildNode* node, float p, Intersection &pos, float &pdf){
    if(node->left == nullptr || node->right == nullptr){
        node->object->Sample(pos, pdf);
        pdf *= node->area;
        return;
    }
    if(p < node->left->area) getSample(node->left, p, pos, pdf);
    else getSample(node->right, p - node->left->area, pos, pdf);
}


void BVHAccel::Sample(Intersection &pos, float &pdf){
    float p = std::sqrt(get_random_float()) * root->area;
    getSample(root, p, pos, pdf);
    pdf /= root->area;
}