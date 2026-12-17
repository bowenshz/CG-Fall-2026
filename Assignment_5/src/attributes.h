#pragma once

#include <Eigen/Core>
#include <vector>

class VertexAttributes
{
public:
    VertexAttributes(double x = 0, double y = 0, double z = 0, double w = 1)
    {
        position << x, y, z, w;
        color << 1, 1, 1, 1;
        normal << 0, 0, 1;
    }

    // Interpolates the vertex attributes
    static VertexAttributes interpolate(
        const VertexAttributes &a,
        const VertexAttributes &b,
        const VertexAttributes &c,
        const double alpha,
        const double beta,
        const double gamma)
    {
        VertexAttributes r;
        r.position = alpha * a.position + beta * b.position + gamma * c.position;
        r.color = alpha * a.color + beta * b.color + gamma * c.color;
        r.normal = alpha * a.normal + beta * b.normal + gamma * c.normal;

        return r;
    }
    Eigen::Vector4d position;
    Eigen::Vector4d color;
    Eigen::Vector3d normal;
};

class FragmentAttributes
{
public:
    FragmentAttributes(double r = 0, double g = 0, double b = 0, double a = 1)
    {
        color << r, g, b, a;
    }

    Eigen::Vector4d color;
    Eigen::Vector4d position;
};

class FrameBufferAttributes
{
public:
    FrameBufferAttributes(double r = 0, double g = 0, double b = 0, double a = 1)
    {
        color << r, g, b, a;
        depth = 10.0;
    }

    Eigen::Matrix<double, 4, 1> color;
    double depth;
};

class UniformAttributes
{
public:
    Eigen::Matrix4d model;
    Eigen::Matrix4d view;
    Eigen::Matrix4d projection;
    std::vector<Eigen::Vector3d> light_positions, light_colors;
};