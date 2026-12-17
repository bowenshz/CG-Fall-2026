// C++ include
#include <iostream>
#include <string>
#include <vector>

// Utilities for the Assignment
#include "raster.h"

#include <gif.h>
#include <fstream>

#include <Eigen/Geometry>
// Image writing library
#define STB_IMAGE_WRITE_IMPLEMENTATION // Do not include this line twice in your project!
#include "stb_image_write.h"

using namespace std;
using namespace Eigen;

// Image height
const int H = 480;

// Camera settings
const double near_plane = 1.5; // AKA focal length
const double far_plane = near_plane * 100;
const double field_of_view = 0.7854; // 45 degrees
const double aspect_ratio = 1.5;
const bool is_perspective = true;
const Vector3d camera_position(0, 0, 3);
const Vector3d camera_gaze(0, 0, -1);
const Vector3d camera_top(0, 1, 0);

// Object
const std::string data_dir = DATA_DIR;
const std::string mesh_filename(data_dir + "bunny.off");
MatrixXd vertices; // n x 3 matrix (n points)
MatrixXi facets;   // m x 3 matrix (m triangles)

// Material for the object
const Vector3d obj_diffuse_color(0.5, 0.5, 0.5);
const Vector3d obj_specular_color(0.2, 0.2, 0.2);
const double obj_specular_exponent = 256.0;

// Lights
std::vector<Vector3d> light_positions;
std::vector<Vector3d> light_colors;
// Ambient light
const Vector3d ambient_light(0.3, 0.3, 0.3);

// Fills the different arrays
void setup_scene()
{
    // Loads file
    std::ifstream in(mesh_filename);
    if (!in.good())
    {
        std::cerr << "Invalid file " << mesh_filename << std::endl;
        exit(1);
    }
    std::string token;
    in >> token;
    int nv, nf, ne;
    in >> nv >> nf >> ne;
    vertices.resize(nv, 3);
    facets.resize(nf, 3);
    for (int i = 0; i < nv; ++i)
    {
        in >> vertices(i, 0) >> vertices(i, 1) >> vertices(i, 2);
    }
    for (int i = 0; i < nf; ++i)
    {
        int s;
        in >> s >> facets(i, 0) >> facets(i, 1) >> facets(i, 2);
        assert(s == 3);
    }

    // Lights
    light_positions.emplace_back(8, 8, 0);
    light_colors.emplace_back(16, 16, 16);

    light_positions.emplace_back(6, -8, 0);
    light_colors.emplace_back(16, 16, 16);

    light_positions.emplace_back(4, 8, 0);
    light_colors.emplace_back(16, 16, 16);

    light_positions.emplace_back(2, -8, 0);
    light_colors.emplace_back(16, 16, 16);

    light_positions.emplace_back(0, 8, 0);
    light_colors.emplace_back(16, 16, 16);

    light_positions.emplace_back(-2, -8, 0);
    light_colors.emplace_back(16, 16, 16);

    light_positions.emplace_back(-4, 8, 0);
    light_colors.emplace_back(16, 16, 16);
}

void build_uniform(UniformAttributes &uniform, const FrameBuffer &frameBuffer)
{
    // TODO: setup uniform
    uniform.model = Matrix4d::Identity();
    uniform.light_positions = light_positions;
    uniform.light_colors = light_colors;

    // TODO: setup camera, compute w, u, v
    Vector3d w = -camera_gaze.normalized();
    Vector3d u = camera_top.cross(w).normalized();
    Vector3d v = w.cross(u);

    // TODO: compute the camera transformation
    // translation
    Matrix4d MT = Matrix4d::Identity();
    MT << 1, 0, 0, -camera_position[0],
          0, 1, 0, -camera_position[1],
          0, 0, 1, -camera_position[2],
          0, 0, 0, 1;

    // rotation
    Matrix4d MR = Matrix4d::Identity();
    MR << u[0], u[1], u[2], 0,
          v[0], v[1], v[2], 0,
          w[0], w[1], w[2], 0,
          0,    0,    0,    1;

    uniform.view = MR * MT;

    // TODO: setup projection matrix
    const double np = near_plane;
    const double fp = far_plane;

    const double t = np * std::tan(field_of_view / 2.0);
    const double b = -t;

    const double r = t * frameBuffer.rows() / frameBuffer.cols();
    const double l = -r;

    Matrix4d MP;
    if (is_perspective)
    {
        // TODO setup prespective camera
        MP << (2 * np) / (r - l), 0, (r + l) / (r - l), 0,
              0, (2 * np) / (t - b), (t + b) / (t - b), 0,
             0, 0, -(fp + np) / (fp - np), -(2 * fp * np) / (fp - np),
             0, 0, -1, 0;
    }
    else
    {
        MP << 2 / (r - l), 0, 0, -(r + l) / (r - l),
             0, 2 / (t - b), 0, -(t + b) / (t - b),
             0, 0, -2 / (fp - np), -(fp + np) / (fp - np),
             0, 0, 0, 1;
    }
    uniform.projection = MP;
}

void simple_render(Eigen::Matrix<FrameBufferAttributes, Eigen::Dynamic, Eigen::Dynamic> &frameBuffer)
{
    UniformAttributes uniform;
    build_uniform(uniform, frameBuffer);
    Program program;

    program.VertexShader = [](const VertexAttributes &va, const UniformAttributes &uniform)
    {
        // TODO: fill the shader
        VertexAttributes output = va;
        output.position = uniform.projection * uniform.view * uniform.model * va.position;

        output.position /= output.position[3];

        return output;
    };

    program.FragmentShader = [](const VertexAttributes &va, const UniformAttributes &uniform)
    {
        // TODO: fill the shader
        return FragmentAttributes(1, 0, 0);
    };

    program.BlendingShader = [](const FragmentAttributes &fa, const FrameBufferAttributes &previous)
    {
        // TODO: fill the shader
        return FrameBufferAttributes(fa.color[0], fa.color[1], fa.color[2], fa.color[3]);
    };

    std::vector<VertexAttributes> vertex_attributes;
    // TODO: build the vertex attributes from vertices and facets
    vertex_attributes.reserve(facets.rows() * 3);
    for (int i = 0; i < facets.rows(); ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            int index = facets(i, j);
            vertex_attributes.emplace_back(
                vertices(index, 0),
                vertices(index, 1),
                vertices(index, 2)
            );
        }
    }
    rasterize_triangles(program, uniform, vertex_attributes, frameBuffer);
}

Matrix4d compute_rotation(const double alpha)
{
    // TODO: Compute the rotation matrix of angle alpha on the y axis around the object barycenter
    Vector3d center = vertices.colwise().mean().transpose();

    Matrix4d Ma1 = Matrix4d::Identity();
    Ma1.block<3, 1>(0, 3) = -center;

    Matrix4d R = Matrix4d::Identity();
    R(0, 0) = std::cos(alpha);
    R(0, 2) = std::sin(alpha);
    R(2, 0) = -std::sin(alpha);
    R(2, 2) = std::cos(alpha);

    Matrix4d Ma2 = Matrix4d::Identity();
    Ma2.block<3, 1>(0, 3) = center;

    Matrix4d res = Ma2 * R * Ma1;

    return res;
}

void wireframe_render(const double alpha, Eigen::Matrix<FrameBufferAttributes, Eigen::Dynamic, Eigen::Dynamic> &frameBuffer)
{
    UniformAttributes uniform;
    build_uniform(uniform, frameBuffer);
    Program program;

    uniform.model = compute_rotation(alpha);

    program.VertexShader = [](const VertexAttributes &va, const UniformAttributes &uniform)
    {
        // TODO: fill the shader
        VertexAttributes output = va;

        output.position = uniform.projection * uniform.view * uniform.model * va.position;

        output.position /= output.position[3];

        return output;
    };

    program.FragmentShader = [](const VertexAttributes &va, const UniformAttributes &uniform)
    {
        // TODO: fill the shader
        return FragmentAttributes(1, 0, 0);
    };

    program.BlendingShader = [](const FragmentAttributes &fa, const FrameBufferAttributes &previous)
    {
        // TODO: fill the shader
        return FrameBufferAttributes(fa.color[0], fa.color[1], fa.color[2], fa.color[3]);
    };

    std::vector<VertexAttributes> vertex_attributes;

    // TODO: generate the vertex attributes for the edges and rasterize the lines
    // TODO: use the transformation matrix
    vertex_attributes.reserve(facets.rows() * 6);
    for (int i = 0; i < facets.rows(); ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            int index1 = facets(i, j);
            int index2 = facets(i, (j + 1) % 3);

            VertexAttributes v1(
                vertices(index1, 0),
                vertices(index1, 1),
                vertices(index1, 2)
            );

            VertexAttributes v2(
                vertices(index2, 0),
                vertices(index2, 1),
                vertices(index2, 2)
            );

            vertex_attributes.push_back(v1);
            vertex_attributes.push_back(v2);
        }
    }
    rasterize_lines(program, uniform, vertex_attributes, 0.5, frameBuffer);
}

void get_shading_program(Program &program)
{
    program.VertexShader = [](const VertexAttributes &va, const UniformAttributes &uniform)
    {
        // TODO: transform the position and the normal
        VertexAttributes output = va;
        const Matrix4d mv = uniform.view * uniform.model;
        const Vector4d eyepos = mv * va.position;
        const Vector3d p = eyepos.head<3>();
        const Vector3d N = (mv.block<3, 3>(0, 0) * va.normal).normalized();
        const Vector3d V = is_perspective ? (-p).normalized() : Vector3d(0, 0, 1);
        output.position = uniform.projection * eyepos;
        output.position /= output.position[3];
        // TODO: compute the correct lighting
        Vector3d color = ambient_light;
        for (size_t i = 0; i < uniform.light_positions.size(); ++i)
        {
            const Vector4d light = uniform.view * uniform.light_positions[i].homogeneous();
            Vector3d light_dir = light.head<3>() - p;
            double distance_squared = light_dir.squaredNorm();
            Vector3d L = light_dir.normalized();
            Vector3d H = (L + V).normalized();

            double diffuse = std::max(0.0, N.dot(L));
            double specular = 0.0;

            if (diffuse > 0.0)
            {
                specular = std::pow(std::max(0.0, N.dot(H)), obj_specular_exponent);
            }

            Vector3d diffuse_color = obj_diffuse_color.cwiseProduct(uniform.light_colors[i]) * diffuse;

            Vector3d specular_color = obj_specular_color.cwiseProduct(uniform.light_colors[i]) * specular;

            color += (diffuse_color + specular_color) / distance_squared;
        }
        color = color.cwiseMax(0.0).cwiseMin(1.0);
        output.color << color, 1.0;

        return output;
    };

    program.FragmentShader = [](const VertexAttributes &va, const UniformAttributes &uniform)
    {
        // TODO: create the correct fragment
        FragmentAttributes output(
            va.color[0],
            va.color[1],
            va.color[2],
            va.color[3]
        );

        output.position = va.position;

        return output;
    };

    program.BlendingShader = [](const FragmentAttributes &fa, const FrameBufferAttributes &previous)
    {
        // TODO: implement the depth check
        if (fa.position[2] < previous.depth)
        {
            FrameBufferAttributes output(
                fa.color[0],
                fa.color[1],
                fa.color[2],
                fa.color[3]
            );

            output.depth = fa.position[2];

            return output;
        }
        else
        {
            return previous;
        }

    };
}

void flat_shading(const double alpha, Eigen::Matrix<FrameBufferAttributes, Eigen::Dynamic, Eigen::Dynamic> &frameBuffer)
{
    UniformAttributes uniform;
    build_uniform(uniform, frameBuffer);
    Program program;
    get_shading_program(program);
    uniform.model = compute_rotation(alpha);

    std::vector<VertexAttributes> vertex_attributes;
    // TODO: compute the normals
    vertex_attributes.reserve(facets.rows() * 3);
    for (int i = 0; i < facets.rows(); ++i)
    {
        Vector3d p0 = vertices.row(facets(i, 0)).transpose();
        Vector3d p1 = vertices.row(facets(i, 1)).transpose();
        Vector3d p2 = vertices.row(facets(i, 2)).transpose();

        Vector3d e1 = p1 - p0;
        Vector3d e2 = p2 - p0;
        Vector3d normal = e1.cross(e2).normalized();

        for (int j = 0; j < 3; ++j)
        {
            int index = facets(i, j);

            VertexAttributes va(
                vertices(index, 0),
                vertices(index, 1),
                vertices(index, 2)
            );

            va.normal = normal;
            vertex_attributes.push_back(va);
        }
    }

    // TODO: set material colors
    rasterize_triangles(program, uniform, vertex_attributes, frameBuffer);
}

void pv_shading(const double alpha, Eigen::Matrix<FrameBufferAttributes, Eigen::Dynamic, Eigen::Dynamic> &frameBuffer)
{
    UniformAttributes uniform;
    build_uniform(uniform, frameBuffer);
    Program program;
    get_shading_program(program);

    uniform.model = compute_rotation(alpha);

    // TODO: compute the vertex normals as vertex normal average
    MatrixXd vertex_normal = MatrixXd::Zero(vertices.rows(), 3);
    for (int i = 0; i < facets.rows(); ++i)
    {
        Vector3d p0 = vertices.row(facets(i, 0)).transpose();
        Vector3d p1 = vertices.row(facets(i, 1)).transpose();
        Vector3d p2 = vertices.row(facets(i, 2)).transpose();
        Vector3d e1 = p1 - p0;
        Vector3d e2 = p2 - p0;
        Vector3d normal = e1.cross(e2).normalized();

        for (int j = 0; j < 3; ++j)
        {
            int index = facets(i, j);
            vertex_normal.row(index) += normal.transpose();
        }
    }
    for (int i = 0; i < vertex_normal.rows(); ++i)
    {
        vertex_normal.row(i).normalize();
    }

    std::vector<VertexAttributes> vertex_attributes;
    // TODO: create vertex attributes
    vertex_attributes.reserve(facets.rows() * 3);
    for (int i = 0; i < facets.rows(); ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            int index = facets(i, j);
            VertexAttributes va(
                vertices(index, 0),
                vertices(index, 1),
                vertices(index, 2)
            );

            va.normal = vertex_normal.row(index).transpose();
            vertex_attributes.push_back(va);
        }
    }
    // TODO: set material colors
    rasterize_triangles(program, uniform, vertex_attributes, frameBuffer);
}

int main(int argc, char *argv[])
{
    setup_scene();

    int W = H * aspect_ratio;
    Eigen::Matrix<FrameBufferAttributes, Eigen::Dynamic, Eigen::Dynamic> frameBuffer(W, H);
    vector<uint8_t> image;

    simple_render(frameBuffer);
    framebuffer_to_uint8(frameBuffer, image);
    stbi_write_png("simple.png", frameBuffer.rows(), frameBuffer.cols(), 4, image.data(), frameBuffer.rows() * 4);

    // TODO: add the animation
    const int num_frames = 120;
    const int delay = 5;
    const double pi = std::acos(-1.0);
    const char *names[] = {"wireframe", "flat_shading", "pv_shading"};
    const decltype(&wireframe_render) render[] = {wireframe_render, flat_shading, pv_shading};

    for (int mode = 0; mode < 3; ++mode)
    {
        const string name = names[mode];
        GifWriter gif{};
        if (!GifBegin(&gif, (name + ".gif").c_str(), W, H, delay))
            return 1;

        for (int i = 0; i < num_frames; ++i)
        {
            frameBuffer.setConstant(FrameBufferAttributes());
            render[mode](2.0 * pi * i / num_frames, frameBuffer);
            framebuffer_to_uint8(frameBuffer, image);
            if (i == 0 && !stbi_write_png((name + ".png").c_str(), W, H, 4, image.data(), W * 4))
            {
                GifEnd(&gif);
                return 1;
            }
            if (!GifWriteFrame(&gif, image.data(), W, H, delay))
            {
                GifEnd(&gif);
                return 1;
            }
        }
        if (!GifEnd(&gif))
            return 1;
    }
    return 0;
}
