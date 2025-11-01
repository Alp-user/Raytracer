#ifndef __HW1__PARSER__
#define __HW1__PARSER__

#include <string>
#include <vector>
#include <cfloat>
#include <limits>
#include <tuple>
#include <iostream>


#define MESH 0
#define TRIANGLE 1
#define SPHERE 2
#define CYLINDER 3
#define PLANE true
#define USUAL false
typedef unsigned char RGB[3];
using std::tuple;
using std::get;

namespace parser
{
  struct Point{
    Point(float x, float y, float z);
    float x, y, z;
  };
  
  struct Color{
    Color(unsigned char r, unsigned char g, unsigned char b);
    unsigned char r, g, b;
  };

  struct FColor{
    FColor(float r, float g, float b);
    float r, g, b;
  };
  
  struct MinMax{
    MinMax();
    MinMax(float min, float max);
    float min, max;
  };
  

  struct Vec3f
  {
    Vec3f();
    Vec3f(float x,float y,float z);
    Vec3f(const Vec3f& first_point, const Vec3f& second_point);// second - first
    Vec3f cross(const Vec3f &other) const;
    float dot(const Vec3f &other) const;
    float dot() const;
    float distance(const Vec3f& other) const;
    float magnitude() const;
    float angle(const Vec3f& other) const;
    Vec3f operator+(const Vec3f& other) const;
    Vec3f operator-(const Vec3f& other) const;
    Vec3f operator*(const float& other) const;
    Vec3f operator*(const Vec3f& other) const;
    Vec3f operator-() const;
    float xy_angle() const;
    float xz_angle() const;
    void normalize();
    float x, y, z;
  };


  struct Ray{
    Ray(const Vec3f& origin, const Vec3f& direction);
    Vec3f origin, direction;
  };


  struct Vec3i
  {
    Vec3i();
    Vec3i(int x,int y,int z);
    int x, y, z;
  };

  struct Vec4f
  {
    float x, y, z, w;
  };

  struct Scene;
  struct Material;

  struct Camera
  {
    Vec3f position;
    Vec3f gaze;//I reverse the direction
    Vec3f up;
    Vec3f u;
    Vec4f near_plane;
    Vec3f top_left_plane;
    float near_distance;
    int image_width, image_height;
    float p_width, p_height;
    Vec3f coords_pixel(int i, int j) const;
    std::string image_name;
    Vec3f plane_top_left() const;
    void render(const parser::Scene& scene,unsigned char* data_fill) const;
    Color compute_color(const parser::Scene& scene,int i, int j) const;
    Color color_calculator(const parser::Scene& scene, const Vec3f& intersection, const Vec3f& normal, const Material& material)const;
    Color ray_color(const parser::Scene& scene, const Ray& ray, int recursion) const;
  };

  struct PointLight
  {
    Vec3f position;
    Vec3f intensity;
  };

  struct Material
  {
    bool is_mirror;
    Vec3f ambient;
    Vec3f diffuse;
    Vec3f specular;
    Vec3f mirror;
    float phong_exponent;
  };

  struct Face
  {
    int v0_id;
    int v1_id;
    int v2_id;
    Vec3f normal;
  };

  struct Mesh
  {
    int material_id;
    std::vector<Face> faces;
  };

  struct Triangle
  {
    int material_id;
    Face indices;
    Vec3f normal;
  };

  struct Sphere
  {
      int material_id;
      int center_vertex_id;
      float radius;
  };

  struct Cylinder {
      int   material_id;
      int   center_vertex_id;
      Vec3f axis;
      float radius;
      float height;
  };

  struct Plane {
      int   material_id;
      int   center_vertex_id;
      Vec3f normal;
  };
  struct BoundingBox{
    BoundingBox();
    BoundingBox(MinMax x, MinMax y, MinMax z);
    BoundingBox(const Scene& scene, const Triangle& triangle);
    BoundingBox(const Scene& scene, const Cylinder& cylinder);
    BoundingBox(const Scene& scene, const Face& face);
    BoundingBox(const Scene& scene, const Sphere& sphere);
    BoundingBox combine(const BoundingBox& other);
    void print_box() const;
    MinMax x, y, z;
    Vec3f center;
    Vec3f face_centers[6];
  };

  struct BVHNode{
    BVHNode(const BoundingBox& box, int first, int second);
    BoundingBox box;
    int first, second;// + node - leaf 0 none root can't be child
  };
  
  struct BVHLeaf{
    BVHLeaf(const BoundingBox& box, const int& n_which,
  const int& n_index, const int& n_face_index);
    BoundingBox box;
    int n_which, n_index;
    int n_face_index;//if it is a mesh, we need the integers to find the value
  };

  struct Scene
  {
      Vec3i background_color;
      float shadow_ray_epsilon;
      int max_recursion_depth;
      std::vector<Camera> cameras;
      Vec3f ambient_light;
      std::vector<PointLight> point_lights;
      std::vector<Material> materials;
      std::vector<Vec3f> vertex_data;
      std::vector<Mesh> meshes;
      std::vector<Triangle> triangles;
      std::vector<Sphere> spheres;
      std::vector<Cylinder> cylinders;
      std::vector<Plane> planes;
      std::vector<BVHLeaf> objects_bvh;
      std::vector<BVHNode> objects_bvh_node;
      Vec3f average_axis;
      MinMax x, y, z;

      //Functions
      void loadFromXml(const std::string &filepath);
      void load_leaves();
      int construct_rec(int start, int end, bool horizontal, Vec3f Center, const MinMax& x, const MinMax& y, const MinMax& z);
      void construct_bvh();
      void construct_bvh_iterative();
      const Vec3f& get_vertex(int id) const;

      float intersect_triangle(const Ray& ray, const Triangle& triangle, bool primary) const;//finds t value if intersection, 0 if no intersection
      float intersect_face(const Ray& ray, const Face& face, bool primary) const;
      float intersect_cylinder(const Ray& ray, const Cylinder& cylinder) const;
      float intersect_plane(const Ray& ray, const Plane& plane, bool primary) const;
      bool intersect_bounding_plane(const Ray& ray, const BoundingBox& box, int face) const;
      float intersect_sphere(const Ray& ray, const Sphere& sphere) const;
      float intersect_cylinder_disk(const Ray& ray, const Cylinder& disk, const Vec3f& disk_center) const;
      bool bounding_volume_check(const Ray& ray, const BoundingBox& box) const;
      std::vector<int> bvhs_collided(const Ray& ray) const;
      float bvh_object_intersected(const Ray& ray) const;
      tuple<int, bool,float> one_intersected(const Ray& ray,const std::vector<int>& bvhs, bool primary) const;
      tuple<int, bool,float> ray_hits(const Ray& ray, bool primary) const;
      Vec3f cylinder_normal(const Vec3f& point, int cylinder_id) const;
      
  };

};

#endif
