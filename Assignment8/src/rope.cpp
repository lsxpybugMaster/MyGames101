#include <iostream>
#include <vector>

#include "CGL/vector2D.h"

#include "mass.h"
#include "rope.h"
#include "spring.h"

namespace CGL {

    Rope::Rope(Vector2D start, Vector2D end, int num_nodes, float node_mass, float k, vector<int> pinned_nodes)
    {
        // TODO (Part 1): Create a rope starting at `start`, ending at `end`, and containing `num_nodes` nodes.
        
        // 计算绳子的一段的向量
        Vector2D d = (end - start) / (num_nodes - 1);
        
        // n 个质点
        masses  = vector<Mass*>(num_nodes);
        // n - 1 个弹簧
        springs = vector<Spring*>(num_nodes - 1);

        // 初始化质点: 直接使用提供的构造函数
        for (int i = 0 ; i < num_nodes ; i++)
        {
            //Mass(Vector2D position, float mass, bool pinned)
            masses[i] = new Mass(start + i * d, node_mass, false);
        }

        // 初始化弹簧: 直接使用提供的构造函数
        for (int i = 0 ; i < num_nodes - 1 ; i++)
        {
            //Spring(Mass *a, Mass *b, float k)
            springs[i] = new Spring(masses[i], masses[i + 1], k);
        }

        // pinned_nodes 中索引对应的节点固定, 即设置 pinned = true
        for (auto &i : pinned_nodes) {
            masses[i] -> pinned = true;
        }
    }

    //显式/半隐式欧拉法
    void Rope::simulateEuler(float delta_t, Vector2D gravity)
    {
        float kd = 0.0005; //阻尼系数

        for (auto &s : springs)
        {
            // TODO (Part 2): Use Hooke's law to calculate the force on a node

            // 首先计算从 a 到 b 的力
            float k = s -> k;
            Vector2D b = s -> m2 -> position;
            Vector2D a = s -> m1 -> position;

            // 胡克定律
            double d = (b - a).norm();   // 即 a 到 b 距离
            double l = s -> rest_length; // 弹簧的正常长度
            Vector2D fa_b = k * (b - a) / d * (d - l);
            Vector2D fb_a = -fa_b; 

            // 累加质点的作用力
            s -> m1 -> forces += fa_b;
            s -> m2 -> forces += fb_a;
        }

        for (auto &m : masses)
        {
            if (!m->pinned)
            {
                // TODO (Part 2): Add global damping
                /*
                    增加阻尼
                    目前使用最简单的公式
                    f_d = -k_d * v
                */
                Vector2D v = m -> velocity;  
                Vector2D f_d = -kd * v;
                m -> forces += f_d; //应用阻力

                // TODO (Part 2): Add the force due to gravity, then compute the new velocity and position
                /*
                    对每个质点应用物理定律 F = ma  
                    注意传入的 gravity 是重力加速度而非速度!!
                    a = F / m + g
                */
                // 计算加速度
                Vector2D a = m -> forces / m -> mass + gravity;
                
                // 计算下一时刻速度
                Vector2D v_nxt =  v + a * delta_t; //v(t + 1) = v(t) + a(t) * dt
                Vector2D x = m -> position;
                // 显式欧拉法 x(t + 1) = x(t) + v(t) * dt
                // 【特别注意】: 使用显式欧拉法及其不稳定, 需要 delta_t 非常小!!
                // x = x + v * delta_t;
                // 隐式欧拉法 x(t + 1) = x(t) + v(t + 1) * dt (相对稳定)
                x = x + v_nxt * delta_t;
                
                //注意更新质点位置和速度
                m -> position = x;                
                m -> velocity = v_nxt;
            }

            // Reset all forces on each mass
            m->forces = Vector2D(0, 0);
        }
    }

#ifdef USE_PBD
    //显式Verlet : 无需考虑弹簧力
    void Rope::simulateVerlet(float delta_t, Vector2D gravity)
    {
        //阻尼系数
        float damping_factor = 0.00005;

        for (auto &m : masses)
        {
            if (!m->pinned)
            {
                Vector2D temp_position = m->position;
                // TODO (Part 3.1): Set the new position of the rope mass
                Vector2D last_position = m->last_position;
                // 无需处理弹簧力, 纯 PBD
                Vector2D a = gravity;

                // Verlet积分: x(t + 1) = x(t) + [x(t) - x(t - 1)] + a(t) * dt * dt
                // 带阻尼
                m -> position = temp_position + (1 - damping_factor) * (temp_position - last_position) 
                                              + a * delta_t * delta_t;

                //更新上次的速度
                m -> last_position = temp_position;
                // TODO (Part 4): Add global Verlet damping
            }
        }

        for (auto &s : springs)
        {
            // TODO (Part 3): Simulate one timestep of the rope using explicit Verlet （solving constraints)
            // 使用解约束的方法更新质点位置
            Mass* a = s -> m1;
            Mass* b = s -> m2;

            //计算现在长度与弹簧原长的距离
            Vector2D delta = b->position - a->position;
            float dist = delta.norm();
            if (dist == 0) 
                continue;

            // 除以 dist 进行归一化, 即使得 delta / dist
            float diff = (dist - s->rest_length) / dist;

            //依据约束更新位置
            if (!a->pinned && !b->pinned)
            {
                Vector2D correction = delta * (0.5f * diff);
                a->position += correction;
                b->position -= correction;
            }
            else if (a->pinned && !b->pinned)
            {
                b->position -= delta * diff;
            }
            else if (!a->pinned && b->pinned)
            {
                a->position += delta * diff;
            }
        }
    }
#endif

#ifndef USE_PBD
    // 显式Verlet : 仍旧考虑作用力的版本
    void Rope::simulateVerlet(float delta_t, Vector2D gravity)
    {
        //阻尼系数
        float damping_factor = 0.00005;

        for (auto &s : springs)
        {
            // TODO (Part 3): Simulate one timestep of the rope using explicit Verlet （solving constraints)
            float k = s -> k;
            Vector2D b = s -> m2 -> position;
            Vector2D a = s -> m1 -> position;

            // 胡克定律
            double d = (b - a).norm();   // 即 a 到 b 距离
            double l = s -> rest_length; // 弹簧的正常长度
            Vector2D fa_b = k * (b - a) / d * (d - l);
            Vector2D fb_a = -fa_b; 

            // 累加质点的作用力
            s -> m1 -> forces += fa_b;
            s -> m2 -> forces += fb_a;
        }

        for (auto &m : masses)
        {
            if (!m->pinned)
            {
                Vector2D temp_position = m->position;
                // TODO (Part 3.1): Set the new position of the rope mass
                Vector2D last_position = m->last_position;
                // 无需处理弹簧力
                Vector2D a = m->forces / m->mass + gravity;

                // Verlet积分: x(t + 1) = x(t) + [x(t) - x(t - 1)] + a(t) * dt * dt
                // 带阻尼
                m -> position = temp_position + (1 - damping_factor) * (temp_position - last_position) + a * delta_t * delta_t;

                //更新上次的速度
                m -> last_position = temp_position;
                // TODO (Part 4): Add global Verlet damping
            }

            m->forces = Vector2D(0, 0);
        }
    }
#endif
}
