#include "parser.h"
#include "tinyxml2.h"
#include <sstream>
#include <stdexcept>
#include <math.h>
#include <map>
#include <tuple>
#include <vector>
using parser::Vec3f;
#define NEGATIVE_X 0
#define NEGATIVE_Z 1
#define POSITIVE_X 2
#define POSITIVE_Z 3
#define POSITIVE_Y 4
#define NEGATIVE_Y 5
#define EPSILON 1e-5f
#define MAX_VAL std::numeric_limits<int>::max()
#define MIN_VAL std::numeric_limits<int>::min()
typedef unsigned char RGB[3];

Vec3f cube_normals[6] = {
    {-1, 0, 0},
    {0, 0, -1},
    {1, 0, 0},
    {0, 0, 1},
    {0, 1, 0},
    {0, -1, 0}};

static int i, j;

const RGB BAR_COLOR[8] =
    {
        {255, 255, 255}, // 100% White
        {255, 255, 0},   // Yellow
        {0, 255, 255},   // Cyan
        {0, 255, 0},     // Green
        {255, 0, 255},   // Magenta
        {255, 0, 0},     // Red
        {0, 0, 255},     // Blue
        {0, 0, 0},       // Black
};

parser::Vec3f::Vec3f(float x, float y, float z) : x(x), y(y), z(z) {}
parser::Vec3i::Vec3i(int x, int y, int z) : x(x), y(y), z(z) {}
parser::Point::Point(float x, float y, float z) : x(x), y(y), z(z) {}
parser::Color::Color(unsigned char r, unsigned char g, unsigned char b) : r(r), g(g), b(b) {}
parser::Vec3i::Vec3i() {}
parser::Vec3f::Vec3f() {}
parser::Vec3f::Vec3f(const parser::Vec3f &first_point, const parser::Vec3f &second_point)
    : x(second_point.x - first_point.x), y(second_point.y - first_point.y), z(second_point.z - first_point.z)
{
}
parser::Ray::Ray(const Vec3f &origin, const Vec3f &direction) : origin(origin), direction(direction)
{
}
parser::MinMax::MinMax() {}
parser::BoundingBox::BoundingBox() {}

parser::MinMax::MinMax(float min, float max) : min(min), max(max) {}

parser::BVHLeaf::BVHLeaf(const BoundingBox &box, const int &n_which,
                         const int &n_index, const int &n_face_index) : box(box), n_which(n_which), n_index(n_index), n_face_index(n_face_index)
{
}

parser::BVHNode::BVHNode(const BoundingBox &box, int first, int second) : box(box), first(first), second(second)
{
}

float parser::Vec3f::magnitude() const
{
  return sqrt(
      (*this).dot());
}
float parser::Vec3f::angle(const Vec3f &other) const
{
  return (*this).dot(other) / ((*this).magnitude() * other.magnitude());
}

parser::FColor::FColor(float r, float g, float b) : r(r), g(g), b(b) {}

std::vector<int> parser::Scene::bvhs_collided(const Ray &ray) const
{
  std::vector<int> ids;
  std::vector<int> node_stack;
  node_stack.push_back(0);
  while (!node_stack.empty())
  {
    auto element = node_stack.back();
    node_stack.pop_back();
    if (element < 0)
    {
      ids.push_back(abs(element));
      // if(bounding_volume_check(ray, objects_bvh[abs(element)].box)){
      // }
      continue;
    }
    if (bounding_volume_check(ray, objects_bvh_node[element].box))
    {
      if (objects_bvh_node[element].first != 0)
      {
        node_stack.push_back(objects_bvh_node[element].first);
      }
      if (objects_bvh_node[element].second != 0)
      {
        node_stack.push_back(objects_bvh_node[element].second);
      }
    }
  }
  int size = ids.size();
  return ids;
}

std::tuple<int, bool, float> parser::Scene::one_intersected(const Ray &ray, const std::vector<int> &bvhs, bool primary) const
{
  float min_t = std::numeric_limits<float>::infinity();
  int index_all = 0;
  float temp_t = 0;
  bool which = USUAL;
  int i = 0;
  for (const auto &element : planes)
  {
    temp_t = intersect_plane(ray, element, primary);
    if (temp_t < min_t && temp_t > EPSILON)
    {
      which = PLANE;
      min_t = temp_t;
      index_all = i;
    }
    i++;
  }
  for (const auto &index : bvhs)
  {
    const auto &current = objects_bvh[index];
    switch (current.n_which)
    {
    case MESH:
      temp_t = intersect_face(ray, meshes[current.n_index].faces[current.n_face_index], primary);
      break;
    case TRIANGLE:
      temp_t = intersect_triangle(ray, triangles[current.n_index], primary);
      break;
    case CYLINDER:
      temp_t = intersect_cylinder(ray, cylinders[current.n_index]);
      break;
    case SPHERE:
      temp_t = intersect_sphere(ray, spheres[current.n_index]);
      break;
    default:
      break;
    }
    if (temp_t < min_t && temp_t > EPSILON)
    {
      min_t = temp_t;
      index_all = index;
      which = USUAL;
    }
  }
  if (min_t == std::numeric_limits<float>::infinity())
    min_t = 0;
  return {index_all, which, min_t};
}
tuple<int, bool, float> parser::Scene::ray_hits(const Ray &ray, bool primary) const
{
  std::vector<int> bvh_ids = bvhs_collided(ray);
  tuple<int, bool, float> object = one_intersected(ray, bvh_ids, primary);
  return object;
}

parser::Color parser::Camera::compute_color(const parser::Scene &scene, int i, int j) const
{
  ::i = i; ::j = j;
  Vec3f world_pos = coords_pixel(i, j);
  Vec3f direction(position, world_pos);
  direction.normalize();
  Ray ray(position, direction);
  return ray_color(scene, ray, 0);
}

parser::Color parser::Camera::ray_color(const parser::Scene &scene, const Ray &ray, int recursion) const
{
  if(i == 185 && j == 419 && recursion == 0){
    printf("stop ");
  }
  if (recursion >= scene.max_recursion_depth)
  {
    return {
      0,0,0
    };
  }
  tuple<int, bool, float> object = scene.ray_hits(ray, !recursion);
  const float &hit_value = get<2>(object);
  if (hit_value == 0.0f)
  {
    if(recursion == 0){
      return {
        scene.background_color.x > 255.0f ? 255.0f : scene.background_color.x,
        scene.background_color.y > 255.0f ? 255.0f : scene.background_color.y,
        scene.background_color.z > 255.0f ? 255.0f : scene.background_color.z
      };
    }
    return {
      0,0,0
    };
  }
  const auto &index_leaf = get<0>(object);
  int material_id;
  Vec3f intersection_point, normal_surface;
  intersection_point = ray.direction * get<2>(object) + ray.origin;
  if (get<1>(object) == PLANE)
  {
    const auto &element = scene.planes[index_leaf];
    normal_surface = element.normal;
    material_id = element.material_id;
  }
  else
  {
    const auto &element = scene.objects_bvh[index_leaf];
    switch (element.n_which)
    {
    case MESH:
      normal_surface = scene.meshes[element.n_index].faces[element.n_face_index].normal;
      material_id = scene.meshes[element.n_index].material_id;
      break;
    case TRIANGLE:
      normal_surface = scene.triangles[element.n_index].normal;
      material_id = scene.triangles[element.n_index].material_id;
      break;
    case CYLINDER:
      normal_surface = scene.cylinder_normal(intersection_point, element.n_index);
      material_id = scene.cylinders[element.n_index].material_id;
      break;
    case SPHERE:
      normal_surface = Vec3f(scene.get_vertex(scene.spheres[element.n_index].center_vertex_id), intersection_point);
      material_id = scene.spheres[element.n_index].material_id;
      break;

    default:
      break;
    }
  }
  normal_surface.normalize();
  float surface_val = normal_surface.dot(ray.direction);
  if(surface_val > 0.0f){
    normal_surface = -normal_surface;
  }
  const auto &c_material = scene.materials[material_id - 1];
  intersection_point = intersection_point + normal_surface * 100 * scene.shadow_ray_epsilon;

  // Color local_color = color_calculator(scene, intersection_point, normal_surface, c_material);
  // Vec3f add_together(local_color.r, local_color.g, local_color.b);
  Vec3f local_color = (c_material.ambient * scene.ambient_light);
  // Vec3f add_together(local_color.r, local_color.g, local_color.b);


  if (c_material.is_mirror)
  {
    Vec3f direction_cam = ray.direction - normal_surface * (2.0f * ray.direction.dot(normal_surface));
    direction_cam.normalize();
    Ray to_cam(intersection_point, direction_cam);
    Color ref_color = ray_color(scene, to_cam, ++recursion);
    Vec3f add_ref(ref_color.r, ref_color.g, ref_color.b);
    local_color = local_color + (add_ref * c_material.mirror);
  }

  for (const auto &light : scene.point_lights){
    Vec3f direction(intersection_point, light.position);
    direction.normalize();
    Ray ray(intersection_point, direction);
    float distance = light.position.distance(intersection_point);
    tuple<int, bool, float> hit = scene.ray_hits(ray, false);
    float t = get<2>(hit);

    if (fabsf(t) <= EPSILON || t > distance - EPSILON)
    {
      Vec3f to_cam(intersection_point, this->position);
      to_cam.normalize();
      Vec3f component_half = direction + to_cam;
      Vec3f half_vector;
      if(fabs(component_half.magnitude()) < EPSILON){
        half_vector = {0.0f,0.0f,0.0f};
      }else{
        half_vector = component_half * (1.0f / (component_half).magnitude());
      }

      float n_dot_c = std::max(0.0f, normal_surface.dot(direction));
      float n_dot_h = std::max(0.0f, normal_surface.dot(half_vector));
      Vec3f light_intensity = light.intensity * (1.0f / pow(distance, 2));

      Vec3f diffuse = c_material.diffuse * n_dot_c * light_intensity;
      Vec3f specular = c_material.specular * pow(n_dot_h, c_material.phong_exponent) * light_intensity;

      local_color = local_color + diffuse + specular;
    }
  }

  Color out = {
      local_color.x > 255.0f ? 255 : (local_color.x < 0.0f ? 0 : local_color.x),
      local_color.y > 255.0f ? 255 : (local_color.y < 0.0f ? 0 : local_color.y),
      local_color.z > 255.0f ? 255 : (local_color.z < 0.0f ? 0 : local_color.z)};
  return out;
}

parser::Color parser::Camera::color_calculator(const parser::Scene &scene, const Vec3f &intersection, const Vec3f &normal, const Material &material) const
{
  Vec3f color = (material.ambient * scene.ambient_light);
  for (const auto &light : scene.point_lights)
  {
    Vec3f direction(intersection, light.position);
    direction.normalize();
    Ray ray(intersection, direction);
    float distance = light.position.distance(intersection);
    tuple<int, bool, float> hit = scene.ray_hits(ray, false);
    float t = get<2>(hit);

    if (fabsf(t) <= EPSILON || t > distance - EPSILON)
    {
      Vec3f to_cam(intersection, this->position);
      to_cam.normalize();
      Vec3f component_half = direction + to_cam;
      Vec3f half_vector = component_half * (1.0f / (component_half).magnitude());

      float n_dot_c = std::max(0.0f, normal.dot(direction));
      float n_dot_h = std::max(0.0f, normal.dot(half_vector));
      Vec3f light_intensity = light.intensity * (1.0f / pow(distance, 2));

      Vec3f diffuse = material.diffuse * n_dot_c * light_intensity;
      Vec3f specular = material.specular * pow(n_dot_h, material.phong_exponent) * light_intensity;

      color = color + diffuse + specular;
    }
  }
  Color result = {
      color.x > 255.0f ? 255.0f : color.x,
      color.y > 255.0f ? 255.0f : color.y,
      color.z > 255.0f ? 255.0f : color.z};
  return result;
}

void parser::Camera::render(const parser::Scene &scene, unsigned char *fill_data) const
{
  int i = 0;
  for (int y = 0; y < image_height; ++y)
  {
    for (int x = 0; x < image_width; ++x)
    {
      int colIdx = x / p_width;
      int rowIdy = y / p_height;
      Color rgb = compute_color(scene, x, y);
      fill_data[i++] = rgb.r;
      fill_data[i++] = rgb.g;
      fill_data[i++] = rgb.b;
    }
  }
}

Vec3f parser::Camera::coords_pixel(int i, int j) const
{
  return (top_left_plane + u * i * p_width + (-up) * j * p_height);
}

Vec3f parser::Camera::plane_top_left() const
{
  Vec3f plane_center = position - gaze * near_distance;
  Vec3f top_left = plane_center + u * near_plane.x + up * near_plane.w;
  return (top_left + u * p_width * 0.5 - up * 0.5 * p_height);
}

parser::Vec3f parser::Scene::cylinder_normal(const Vec3f &point, int cylinder_id) const
{
  const auto &cylinder = this->cylinders[cylinder_id];
  const auto &cylinder_center = get_vertex(cylinder.center_vertex_id);
  Vec3f pc = point - cylinder_center;
  float decider = pc.dot(cylinder.axis);
  Vec3f parallel_a = cylinder.axis * decider;
  float half_height = cylinder.height / 2.0f;


  if (decider > half_height - EPSILON)
  {
    return cylinder.axis;
  }
  else if (decider < -half_height + EPSILON)
  {
    return -cylinder.axis;
  }
  Vec3f perp_comp = pc - parallel_a;
  perp_comp.normalize();
  return perp_comp;
}

void parser::BoundingBox::print_box() const
{
  printf("Center: %f %f %f\n", center.x, center.y, center.z);
  printf("min x: %f, max x: %f\n", x.min, x.max);
  printf("min y: %f, max y: %f\n", y.min, y.max);
  printf("min z: %f, max z: %f\n", z.min, z.max);
}
parser::BoundingBox::BoundingBox(MinMax x, MinMax y, MinMax z) : x(x), y(y), z(z)
{
  this->center = {
      (x.min + x.max) / 2.0,
      (y.min + y.max) / 2.0,
      (z.min + z.max) / 2.0};
  face_centers[0] = {x.min, center.y, center.z};
  face_centers[1] = {center.x, center.y, z.min};
  face_centers[2] = {x.max, center.y, center.z};
  face_centers[3] = {center.x, center.y, z.max};
  face_centers[4] = {center.x, y.max, center.z};
  face_centers[5] = {center.x, y.min, center.z};
}

parser::BoundingBox::BoundingBox(const parser::Scene &scene, const Face &face)
{
  const Vec3f &first_vertex = scene.get_vertex(face.v0_id);
  const Vec3f &second_vertex = scene.get_vertex(face.v1_id);
  const Vec3f &third_vertex = scene.get_vertex(face.v2_id);

  float minx = std::min(first_vertex.x, std::min(second_vertex.x, third_vertex.x));
  float maxx = std::max(first_vertex.x, std::max(second_vertex.x, third_vertex.x));

  float miny = std::min(first_vertex.y, std::min(second_vertex.y, third_vertex.y));
  float maxy = std::max(first_vertex.y, std::max(second_vertex.y, third_vertex.y));

  float minz = std::min(first_vertex.z, std::min(second_vertex.z, third_vertex.z));
  float maxz = std::max(first_vertex.z, std::max(second_vertex.z, third_vertex.z));

  this->x = MinMax(minx, maxx);
  this->y = MinMax(miny, maxy);
  this->z = MinMax(minz, maxz);

  this->center = {
      (x.min + x.max) / 2.0f,
      (y.min + y.max) / 2.0f,
      (z.min + z.max) / 2.0f};

  face_centers[0] = {x.min, center.y, center.z};
  face_centers[1] = {center.x, center.y, z.min};
  face_centers[2] = {x.max, center.y, center.z};
  face_centers[3] = {center.x, center.y, z.max};
  face_centers[4] = {center.x, y.max, center.z};
  face_centers[5] = {center.x, y.min, center.z};
}
parser::BoundingBox::BoundingBox(const parser::Scene &scene, const Triangle &triangle)
{
  const Vec3f &first_vertex = scene.get_vertex(triangle.indices.v0_id);
  const Vec3f &second_vertex = scene.get_vertex(triangle.indices.v1_id);
  const Vec3f &third_vertex = scene.get_vertex(triangle.indices.v2_id);

  float minx = first_vertex.x;
  float maxx = first_vertex.x;

  float miny = first_vertex.y;
  float maxy = first_vertex.y;

  float minz = first_vertex.z;
  float maxz = first_vertex.z;

  if (second_vertex.x < minx)
    minx = second_vertex.x;
  if (third_vertex.x < minx)
    minx = third_vertex.x;
  if (second_vertex.x > maxx)
    maxx = second_vertex.x;
  if (third_vertex.x > maxx)
    maxx = third_vertex.x;

  if (second_vertex.y < miny)
    miny = second_vertex.y;
  if (third_vertex.y < miny)
    miny = third_vertex.y;
  if (second_vertex.y > maxy)
    maxy = second_vertex.y;
  if (third_vertex.y > maxy)
    maxy = third_vertex.y;

  if (second_vertex.z < minz)
    minz = second_vertex.z;
  if (third_vertex.z < minz)
    minz = third_vertex.z;
  if (second_vertex.z > maxz)
    maxz = second_vertex.z;
  if (third_vertex.z > maxz)
    maxz = third_vertex.z;

  this->x = MinMax(minx, maxx);
  this->y = MinMax(miny, maxy);
  this->z = MinMax(minz, maxz);

  this->center = {
      (x.min + x.max) / 2.0f,
      (y.min + y.max) / 2.0f,
      (z.min + z.max) / 2.0f};

  face_centers[0] = {x.min, center.y, center.z};
  face_centers[1] = {center.x, center.y, z.min};
  face_centers[2] = {x.max, center.y, center.z};
  face_centers[3] = {center.x, center.y, z.max};
  face_centers[4] = {center.x, y.max, center.z};
  face_centers[5] = {center.x, y.min, center.z};
}

parser::BoundingBox::BoundingBox(const parser::Scene &scene, const Cylinder &cylinder)
{
  const Vec3f &center_cylinder = scene.get_vertex(cylinder.center_vertex_id);
  float half_height = cylinder.height / 2.0;


  float max_x = (center_cylinder.x + fabs(half_height * cylinder.axis.x) +
                 cylinder.radius * sqrt(1 - pow(cylinder.axis.x, 2)));
  float min_x = (center_cylinder.x - fabs(half_height * cylinder.axis.x) -
                 cylinder.radius * sqrt(1 - pow(cylinder.axis.x, 2)));

  float max_y = (center_cylinder.y + fabs(half_height * cylinder.axis.y) +
                 cylinder.radius * sqrt(1 - pow(cylinder.axis.y, 2)));
  float min_y = (center_cylinder.y - fabs(half_height * cylinder.axis.y) -
                 cylinder.radius * sqrt(1 - pow(cylinder.axis.y, 2)));

  float max_z = (center_cylinder.z + fabs(half_height * cylinder.axis.z) +
                 cylinder.radius * sqrt(1 - pow(cylinder.axis.z, 2)));
  float min_z = (center_cylinder.z - fabs(half_height * cylinder.axis.z) -
                 cylinder.radius * sqrt(1 - pow(cylinder.axis.z, 2)));

  this->x = MinMax(min_x, max_x);
  this->y = MinMax(min_y, max_y);
  this->z = MinMax(min_z, max_z);

  this->center = {
      (x.min + x.max) / 2.0f,
      (y.min + y.max) / 2.0f,
      (z.min + z.max) / 2.0f};

  face_centers[0] = {x.min, center.y, center.z};
  face_centers[1] = {center.x, center.y, z.min};
  face_centers[2] = {x.max, center.y, center.z};
  face_centers[3] = {center.x, center.y, z.max};
  face_centers[4] = {center.x, y.max, center.z};
  face_centers[5] = {center.x, y.min, center.z};
}

parser::BoundingBox::BoundingBox(const parser::Scene &scene, const Sphere &sphere)
{
  const Vec3f &center_sphere = scene.get_vertex(sphere.center_vertex_id);
  float min_x = center_sphere.x - sphere.radius;
  float max_x = center_sphere.x + sphere.radius;
  float min_y = center_sphere.y - sphere.radius;
  float max_y = center_sphere.y + sphere.radius;
  float min_z = center_sphere.z - sphere.radius;
  float max_z = center_sphere.z + sphere.radius;

  this->x = MinMax(min_x, max_x);
  this->y = MinMax(min_y, max_y);
  this->z = MinMax(min_z, max_z);

  this->center = {
      (x.min + x.max) / 2.0f,
      (y.min + y.max) / 2.0f,
      (z.min + z.max) / 2.0f};

  face_centers[0] = {x.min, center.y, center.z};
  face_centers[1] = {center.x, center.y, z.min};
  face_centers[2] = {x.max, center.y, center.z};
  face_centers[3] = {center.x, center.y, z.max};
  face_centers[4] = {center.x, y.max, center.z};
  face_centers[5] = {center.x, y.min, center.z};
}

float parser::Vec3f::xy_angle() const
{
  return std::atan2(this->y, this->x);
}

float parser::Vec3f::xz_angle() const
{
  return std::atan2(this->z, this->x);
}

parser::Vec3f parser::Vec3f::cross(const Vec3f &other) const
{
  return Vec3f(
      this->y * other.z - other.y * this->z,
      this->z * other.x - other.z * this->x,
      this->x * other.y - other.x * this->y);
}

float determinant(const Vec3f &first_col, const Vec3f &second_col, const Vec3f &third_col)
{
  return (
      first_col.x * ((second_col.y * third_col.z) - (third_col.y * second_col.z)) -
      second_col.x * ((first_col.y * third_col.z) - (third_col.y * first_col.z)) +
      third_col.x * ((first_col.y * second_col.z) - (second_col.y * first_col.z)));
}

float parser::Vec3f::dot(const Vec3f &other) const
{
  return (
      this->x * other.x +
      this->y * other.y +
      this->z * other.z);
}

float parser::Vec3f::dot() const
{
  return (
      this->x * this->x +
      this->y * this->y +
      this->z * this->z);
}

Vec3f Vec3f::operator+(const Vec3f &other) const
{
  return {
      this->x + other.x,
      this->y + other.y,
      this->z + other.z};
}

Vec3f Vec3f::operator-(const Vec3f &other) const
{
  return {
      this->x - other.x,
      this->y - other.y,
      this->z - other.z};
}

Vec3f Vec3f::operator*(const float &other) const
{
  return {
      this->x * other,
      this->y * other,
      this->z * other};
}

Vec3f Vec3f::operator*(const Vec3f &other) const
{
  return {
      this->x * other.x,
      this->y * other.y,
      this->z * other.z};
}

Vec3f Vec3f::operator-() const
{
  return {
      -this->x,
      -this->y,
      -this->z};
}

void Vec3f::normalize()
{
  float magnitude = sqrt(
      pow(this->x, 2) +
      pow(this->y, 2) +
      pow(this->z, 2));
  this->x /= magnitude;
  this->y /= magnitude;
  this->z /= magnitude;
}

float Vec3f::distance(const Vec3f &other) const
{
  return (
      sqrt(
          pow(other.x - this->x, 2) +
          pow(other.y - this->y, 2) +
          pow(other.z - this->z, 2)));
}

const parser::Vec3f &parser::Scene::get_vertex(int id) const
{
  return this->vertex_data[id - 1];
}

float parser::Scene::intersect_plane(const Ray &ray, const Plane &plane, bool primary) const
{
  if (ray.direction.dot(plane.normal) > 0 && primary)
    return 0;
  float denominator = ray.direction.dot(plane.normal);
  if (denominator == 0)
  {
    return 0;
  } // it has to intersect otherwise infinite plane
  const Vec3f &plane_center = this->get_vertex(plane.center_vertex_id);
  float numerator = Vec3f(ray.origin, plane_center).dot(plane.normal);
  float result = numerator / denominator;
  return (result > 0 ? result : 0);
}

bool parser::Scene::intersect_bounding_plane(const Ray &ray, const BoundingBox &box, int face) const
{
  // if(ray.direction.dot(cube_normals[face]) > (0.0 - EPSILON)){
  //   return false;
  // }

  float denominator = ray.direction.dot(cube_normals[face]);
  if (denominator == 0)
  {
    return 0;
  } // it has to intersect otherwise infinite plane
  float numerator = Vec3f(ray.origin, box.face_centers[face]).dot(cube_normals[face]);
  float result = numerator / denominator;
  if (result < 0)
    return false;
  Vec3f final_point = ray.direction * result + ray.origin;

  if (final_point.x > box.x.max || final_point.x < box.x.min)
    return false;
  if (final_point.y > box.y.max || final_point.y < box.y.min)
    return false;
  if (final_point.z > box.z.max || final_point.z < box.z.min)
    return false;

  return true;
}

float parser::Scene::intersect_sphere(const Ray &ray, const Sphere &sphere) const
{
  const Vec3f &sphere_center = get_vertex(sphere.center_vertex_id);
  Vec3f origin_center = Vec3f(sphere_center, ray.origin);
  float discriminant = pow(
                           ray.direction.dot(origin_center),
                           2) -
                       ((ray.direction.dot(ray.direction)) *
                            origin_center.dot(origin_center) -
                        pow(sphere.radius, 2));
  if (discriminant < 0)
    return 0;
  // Should I consider tangent as not touching

  float result1 = (-ray.direction.dot(origin_center)) - sqrt(discriminant);
  float result2 = (-ray.direction.dot(origin_center)) + sqrt(discriminant);
  if (result1 > 0)
  {
    return (result1 / ray.direction.dot(ray.direction));
  }
  else if (result2 > 0)
  {
    return (result2 / ray.direction.dot(ray.direction));
  }
  else
  {
    return 0;
  }
}

float parser::Scene::intersect_face(const Ray &ray, const Face &face, bool primary) const
{
  if (face.normal.dot(ray.direction) > 0 && primary)
  {
    return 0;
  }
  const Vec3f &first_vertex = get_vertex(face.v0_id);
  const Vec3f &second_vertex = get_vertex(face.v1_id);
  const Vec3f &third_vertex = get_vertex(face.v2_id);

  Vec3f first_col = first_vertex - second_vertex;
  Vec3f second_col = first_vertex - third_vertex;
  Vec3f const_col = first_vertex - ray.origin;

  float det_matrix = determinant(first_col, second_col, ray.direction);
  if (fabsf(det_matrix) < EPSILON)
    return 0.0f;

  float alpha = determinant(const_col, second_col, ray.direction) / det_matrix;
  if (alpha > 1.0 || alpha < 0)
    return 0;

  float beta = determinant(first_col, const_col, ray.direction) / det_matrix;
  if (beta > 1.0 || beta < 0)
    return 0;

  float gamma = 1.0 - (alpha + beta);
  if (gamma > 1.0f || gamma < 0.0f)
    return 0.0f;

  float t = determinant(first_col, second_col, const_col) / det_matrix;
  if (t > EPSILON)
    return t;
  return 0;
}

float parser::Scene::intersect_triangle(const Ray &ray, const Triangle &triangle, bool primary) const
{
  if (triangle.normal.dot(ray.direction) > 0 && primary)
  {
    return 0;
  }
  const Vec3f &first_vertex = get_vertex(triangle.indices.v0_id);
  const Vec3f &second_vertex = get_vertex(triangle.indices.v1_id);
  const Vec3f &third_vertex = get_vertex(triangle.indices.v2_id);

  Vec3f first_col = first_vertex - second_vertex;
  Vec3f second_col = first_vertex - third_vertex;
  Vec3f const_col = first_vertex - ray.origin;

  float det_matrix = determinant(first_col, second_col, ray.direction);
  if (fabsf(det_matrix) < EPSILON)
    return 0.0f;

  float alpha = determinant(const_col, second_col, ray.direction) / det_matrix;
  if (alpha > 1.0 || alpha < 0)
    return 0;

  float beta = determinant(first_col, const_col, ray.direction) / det_matrix;
  if (beta > 1.0 || beta < 0)
    return 0;

  float gamma = 1.0 - (alpha + beta);
  if (gamma > 1.0 || gamma < 0)
    return 0;

  float t = determinant(first_col, second_col, const_col) / det_matrix;
  if (t > 0)
    return t;
  return 0;
}

float parser::Scene::intersect_cylinder(const Ray &ray, const Cylinder &cylinder) const
{
  // const Vec3f &cylinder_center = get_vertex(cylinder.center_vertex_id);

  // float x = ray.origin.dot(cylinder.axis);
  // float y = cylinder_center.dot(cylinder.axis);
  // float z = ray.direction.dot(cylinder.axis);

  // Vec3f Ax = cylinder.axis * x;
  // Vec3f Ay = cylinder.axis * y;
  // Vec3f Az = cylinder.axis * z;

  // float half_height = cylinder.height / 2.0;
  // Vec3f top_disk_center = cylinder_center + (cylinder.axis * half_height);
  // Vec3f bottom_disk_center = cylinder_center - (cylinder.axis * half_height);

  // float A = (ray.direction - Az).dot();
  // float B = 2 * (ray.direction.dot(ray.origin - cylinder_center) +
  //                cylinder.axis.dot(cylinder_center * z + ray.direction * (y - x) - ray.origin * z) +
  //                z * (x - y));
  // float C = (ray.origin - Ax).dot() + (cylinder_center - Ay).dot() +
  //           2 * (ray.origin.dot(Ay + cylinder_center) + Ax.dot(cylinder_center)) -
  //           2 * x * y - pow(cylinder.radius, 2);

  float temp1,temp2;
  bool intersected = 0;
  Vec3f point,point2;
  Vec3f center = vertex_data[cylinder.center_vertex_id-1];
  Vec3f oc = ray.origin - center;

  float A = 1 - pow(cylinder.axis.dot(ray.direction), 2);
  float B = 2 * (oc.dot(ray.direction) - (cylinder.axis.dot(oc) * cylinder.axis.dot(ray.direction)));
  float C = oc.dot() - pow(cylinder.axis.dot(oc), 2) - pow(cylinder.radius, 2);

  float discriminant = pow(B, 2) - 4 * A * C;
  float t_values[4] = {0.0, 0.0, 0.0, 0.0};

  float half_height = cylinder.height / 2.0;
  Vec3f top_disk_center = center + (cylinder.axis * half_height);
  Vec3f bottom_disk_center = center - (cylinder.axis * half_height);

  t_values[2] = intersect_cylinder_disk(ray, cylinder, top_disk_center);
  t_values[3] = intersect_cylinder_disk(ray, cylinder, bottom_disk_center);

  if (discriminant < 0.0f)
  {
    if (t_values[2] > 0)
    {
      if (t_values[3] > 0)
      {
        return (t_values[2] < t_values[3] ? t_values[2] : t_values[3]);
      }
      else
      {
        return t_values[2];
      }
    }
    else
    {
      if (t_values[3] > 0)
      {
        return t_values[3];
      }
      else
      {
        return 0;
      }
    }
  }

  float t1, t2;
  if (fabsf(A) < EPSILON)
  {
    goto t_values_done;
  }

  t1 = (-B - sqrt(discriminant)) / (2 * A);
  t2 = (-B + sqrt(discriminant)) / (2 * A);

  if (t1 >= 0.0)
  {
    float lambda = cylinder.axis.dot(ray.origin + ray.direction * t1 - center);
    if (lambda <= half_height && lambda >= -half_height)
    {
      t_values[0] = t1;
    }
    else
      t_values[0] = 0.0;
  }
  else
    t_values[0] = 0.0;

  if (t2 >= 0.0)
  {
    float lambda = cylinder.axis.dot(ray.origin + ray.direction * t2 - center);
    if (lambda <= half_height && lambda >= -half_height)
    {
      t_values[1] = t2;
    }
    else
      t_values[1] = 0.0;
  }
  else
    t_values[1] = 0.0;

t_values_done:

  float min_value = std::numeric_limits<float>::max();
  bool any_change = false;
  for (int i = 0; i < 4; i++)
  {
    if (t_values[i] == 0.0f)
      continue;
    if (t_values[i] < min_value){
      any_change = true;
      min_value = t_values[i];
    }
  }

  if(any_change == false) return 0.0f;
  // Vec3f inter_point = ray.origin + ray.direction * min_value;
  // if(min_value == t_values[0] || min_value == t_values[1]){
  //   printf("The intersection point: %f %f %f\n", inter_point.x, inter_point.y, inter_point.z);
  // }
  return min_value;
}

float parser::Scene::intersect_cylinder_disk(const Ray &ray, const parser::Cylinder &disk, const Vec3f &disk_center) const
{
  float denominator = ray.direction.dot(disk.axis);
  if (denominator == 0)
  {
    return 0;
  }
  float numerator = Vec3f(ray.origin, disk_center).dot(disk.axis);
  float result = numerator / denominator;
  Vec3f intersection_position = ray.origin + (ray.direction * result);
  float distance = intersection_position.distance(disk_center);
  return ((result > 0 && distance <= disk.radius) ? result : 0);
}

bool parser::Scene::bounding_volume_check(const Ray &ray, const parser::BoundingBox &box) const
{
  float tminx, tmaxx, ftminx, ftmaxx;
  float tminy, tmaxy, ftminy, ftmaxy;
  float tminz, tmaxz, ftminz, ftmaxz;

  if (std::abs(ray.direction.x) < 1e-6f)
  {
    if (ray.origin.x > box.x.max || ray.origin.x < box.x.min)
      return false;
    ftminx = -std::numeric_limits<float>::infinity();
    ftmaxx = std::numeric_limits<float>::infinity();
  }
  else
  {
    tminx = (box.x.min - ray.origin.x) / ray.direction.x;
    tmaxx = (box.x.max - ray.origin.x) / ray.direction.x;
    ftminx = std::min(tminx, tmaxx);
    ftmaxx = std::max(tminx, tmaxx);
  }

  if (std::abs(ray.direction.y) < 1e-6f)
  {
    if (ray.origin.y > box.y.max || ray.origin.y < box.y.min)
      return false;
    ftminy = -std::numeric_limits<float>::infinity();
    ftmaxy = std::numeric_limits<float>::infinity();
  }
  else
  {
    tminy = (box.y.min - ray.origin.y) / ray.direction.y;
    tmaxy = (box.y.max - ray.origin.y) / ray.direction.y;
    ftminy = std::min(tminy, tmaxy);
    ftmaxy = std::max(tminy, tmaxy);
  }

  if (std::abs(ray.direction.z) < 1e-6f)
  {
    if (ray.origin.z > box.z.max || ray.origin.z < box.z.min)
      return false;
    ftminz = -std::numeric_limits<float>::infinity();
    ftmaxz = std::numeric_limits<float>::infinity();
  }
  else
  {
    tminz = (box.z.min - ray.origin.z) / ray.direction.z;
    tmaxz = (box.z.max - ray.origin.z) / ray.direction.z;
    ftminz = std::min(tminz, tmaxz);
    ftmaxz = std::max(tminz, tmaxz);
  }

  float tmax = std::min(ftmaxz, std::min(ftmaxx, ftmaxy));
  float tmin = std::max(ftminz, std::max(ftminx, ftminy));

  if (tmax < 0 && tmin < 0)
    return false;
  return tmax + EPSILON > tmin;
}

void parser::Scene::load_leaves()
{
  i = 0,  j = 0;
  average_axis = {0, 0, 0};
  int i = 0;
  MinMax x1(MAX_VAL, MIN_VAL), y1(MAX_VAL, MIN_VAL), z1(MAX_VAL, MIN_VAL);
  // index 0 needs to be randomly filled as it will not be used
  objects_bvh.emplace_back(
      parser::BVHLeaf(
          parser::BoundingBox({0.0f, 0.0f}, {0.0f, 0.0f}, {0.0f, 0.0f}),
          MESH,
          0,
          0));
  for (const auto &element : meshes)
  {
    int j = 0;
    for (const auto &face : element.faces)
    {
      objects_bvh.emplace_back(
          parser::BVHLeaf(
              parser::BoundingBox((*this), face),
              MESH,
              i,
              j));
      j++;
      int end = objects_bvh.size() - 1;
      average_axis = average_axis + objects_bvh[end].box.center;
      x1.min = std::min(x1.min, objects_bvh[end].box.x.min);
      x1.max = std::max(x1.max, objects_bvh[end].box.x.max);
      y1.min = std::min(y1.min, objects_bvh[end].box.y.min);
      y1.max = std::max(y1.max, objects_bvh[end].box.y.max);
      z1.min = std::min(z1.min, objects_bvh[end].box.z.min);
      z1.max = std::max(z1.max, objects_bvh[end].box.z.max);
    }
    i++;
  }
  i = 0;
  for (const auto &element : triangles)
  {
    objects_bvh.emplace_back(
        parser::BVHLeaf(
            parser::BoundingBox((*this), element),
            TRIANGLE,
            i,
            -1));
    i++;
    int end = objects_bvh.size() - 1;
    average_axis = average_axis + objects_bvh[end].box.center;
    x1.min = std::min(x1.min, objects_bvh[end].box.x.min);
    x1.max = std::max(x1.max, objects_bvh[end].box.x.max);
    y1.min = std::min(y1.min, objects_bvh[end].box.y.min);
    y1.max = std::max(y1.max, objects_bvh[end].box.y.max);
    z1.min = std::min(z1.min, objects_bvh[end].box.z.min);
    z1.max = std::max(z1.max, objects_bvh[end].box.z.max);
  }
  i = 0;
  for (const auto &element : spheres)
  {
    objects_bvh.emplace_back(
        parser::BVHLeaf(
            parser::BoundingBox((*this), element),
            SPHERE,
            i,
            -1));
    i++;
    int end = objects_bvh.size() - 1;
    average_axis = average_axis + objects_bvh[end].box.center;
    x1.min = std::min(x1.min, objects_bvh[end].box.x.min);
    x1.max = std::max(x1.max, objects_bvh[end].box.x.max);
    y1.min = std::min(y1.min, objects_bvh[end].box.y.min);
    y1.max = std::max(y1.max, objects_bvh[end].box.y.max);
    z1.min = std::min(z1.min, objects_bvh[end].box.z.min);
    z1.max = std::max(z1.max, objects_bvh[end].box.z.max);
  }
  i = 0;
  for (const auto &element : cylinders)
  {
    objects_bvh.emplace_back(
        parser::BVHLeaf(
            parser::BoundingBox((*this), element),
            CYLINDER,
            i,
            -1));
    i++;
    int end = objects_bvh.size() - 1;
    average_axis = average_axis + objects_bvh[end].box.center;
    x1.min = std::min(x1.min, objects_bvh[end].box.x.min);
    x1.max = std::max(x1.max, objects_bvh[end].box.x.max);
    y1.min = std::min(y1.min, objects_bvh[end].box.y.min);
    y1.max = std::max(y1.max, objects_bvh[end].box.y.max);
    z1.min = std::min(z1.min, objects_bvh[end].box.z.min);
    z1.max = std::max(z1.max, objects_bvh[end].box.z.max);
  }
  average_axis.x /= (objects_bvh.size() - 1);
  average_axis.y /= (objects_bvh.size() - 1);
  average_axis.z /= (objects_bvh.size() - 1);
  x = x1;
  y = y1;
  z = z1;
}

void parser::Scene::construct_bvh()
{
  construct_rec(0, objects_bvh.size() - 1, true, average_axis, x, y, z);
}

void parser::Scene::construct_bvh_iterative()
{
  // Stack-based iterative BVH construction
  struct BVHTask
  {
    int start;
    int end;
    bool horizontal;
    Vec3f center;
    MinMax x_range;
    MinMax y_range;
    MinMax z_range;
    int parent_node_idx;
    bool is_left_child;
  };

  std::vector<BVHTask> task_stack;

  task_stack.push_back({1, (int)objects_bvh.size() - 1, true, average_axis, x, y, z, -1, false});
  std::map<std::tuple<int, int, bool>, int> task_to_node;

  while (!task_stack.empty())
  {
    BVHTask task = task_stack.back();
    task_stack.pop_back();

    if (task.end == task.start)
    {
      int result = -task.end;
      if (task.parent_node_idx >= 0)
      {
        if (task.is_left_child)
        {
          objects_bvh_node[task.parent_node_idx].first = result;
        }
        else
        {
          objects_bvh_node[task.parent_node_idx].second = result;
        }
      }
      continue;
    }

    if (task.end < task.start)
    {
      int result = 0;
      if (task.parent_node_idx >= 0)
      {
        if (task.is_left_child)
        {
          objects_bvh_node[task.parent_node_idx].first = result;
        }
        else
        {
          objects_bvh_node[task.parent_node_idx].second = result;
        }
      }
      continue;
    }

    int start = task.start;
    int end = task.end;
    int old_start = start;
    int old_end = end;
    Vec3f new_average1(0, 0, 0), new_average2(0, 0, 0);
    MinMax x1(MAX_VAL, MIN_VAL), y1(MAX_VAL, MIN_VAL), z1(MAX_VAL, MIN_VAL);
    MinMax x2(MAX_VAL, MIN_VAL), y2(MAX_VAL, MIN_VAL), z2(MAX_VAL, MIN_VAL);

    for (; start < end;)
    {
      if (task.horizontal)
      {
        while (objects_bvh[start].box.center.x <= task.center.x)
        {
          // new_average1 = new_average1 + objects_bvh[start].box.center;
          // x1.min = std::min(x1.min, objects_bvh[start].box.x.min);
          // x1.max = std::max(x1.max, objects_bvh[start].box.x.max);
          // y1.min = std::min(y1.min, objects_bvh[start].box.y.min);
          // y1.max = std::max(y1.max, objects_bvh[start].box.y.max);
          // z1.min = std::min(z1.min, objects_bvh[start].box.z.min);
          // z1.max = std::max(z1.max, objects_bvh[start].box.z.max);
          if (start == (end - 1))
          {
            goto L1_iter;
          }
          start++;
        }
        while (objects_bvh[end].box.center.x >= task.center.x)
        {
          // new_average2 = new_average2 + objects_bvh[end].box.center;
          // x2.min = std::min(x2.min, objects_bvh[end].box.x.min);
          // x2.max = std::max(x2.max, objects_bvh[end].box.x.max);
          // y2.min = std::min(y2.min, objects_bvh[end].box.y.min);
          // y2.max = std::max(y2.max, objects_bvh[end].box.y.max);
          // z2.min = std::min(z2.min, objects_bvh[end].box.z.min);
          // z2.max = std::max(z2.max, objects_bvh[end].box.z.max);
          if (start == (end - 1))
          {
            goto L1_iter;
          }
          end--;
        }
        if (start > end || end < start)
          break;
        std::swap(objects_bvh[start], objects_bvh[end]);
      }
      else
      {
        while (objects_bvh[start].box.center.y <= task.center.y)
        {
          // new_average1 = new_average1 + objects_bvh[start].box.center;
          // x1.min = std::min(x1.min, objects_bvh[start].box.x.min);
          // x1.max = std::max(x1.max, objects_bvh[start].box.x.max);
          // y1.min = std::min(y1.min, objects_bvh[start].box.y.min);
          // y1.max = std::max(y1.max, objects_bvh[start].box.y.max);
          // z1.min = std::min(z1.min, objects_bvh[start].box.z.min);
          // z1.max = std::max(z1.max, objects_bvh[start].box.z.max);
          if (start == (end - 1))
          {
            goto L1_iter;
          }
          start++;
        }
        while (objects_bvh[end].box.center.y >= task.center.y)
        {
          // new_average2 = new_average2 + objects_bvh[end].box.center;
          // x2.min = std::min(x2.min, objects_bvh[end].box.x.min);
          // x2.max = std::max(x2.max, objects_bvh[end].box.x.max);
          // y2.min = std::min(y2.min, objects_bvh[end].box.y.min);
          // y2.max = std::max(y2.max, objects_bvh[end].box.y.max);
          // z2.min = std::min(z2.min, objects_bvh[end].box.z.min);
          // z2.max = std::max(z2.max, objects_bvh[end].box.z.max);
          if (start == (end - 1))
          {
            goto L1_iter;
          }
          end--;
        }
        if (start >= end || end <= start)
          break;
        std::swap(objects_bvh[start], objects_bvh[end]);
      }
    }

  L1_iter:

    if (task.horizontal)
    {
      if (objects_bvh[start].box.center.x > task.center.x)
      {
        start--;
        end--;
      }
      if (objects_bvh[end].box.center.x < task.center.x)
      {
        start++;
        end++;
      }
    }
    else
    {
      if (objects_bvh[start].box.center.y > task.center.y)
      {
        start--;
        end--;
      }
      if (objects_bvh[end].box.center.y < task.center.y)
      {
        start++;
        end++;
      }
    }

    int size_vec = objects_bvh_node.size();
    objects_bvh_node.emplace_back(
        BVHNode(
            BoundingBox(task.x_range, task.y_range, task.z_range),
            0,
            0));

    if (task.parent_node_idx >= 0)
    {
      if (task.is_left_child)
      {
        objects_bvh_node[task.parent_node_idx].first = size_vec;
      }
      else
      {
        objects_bvh_node[task.parent_node_idx].second = size_vec;
      }
    }

    // if(old_end - end == 1){
    //   objects_bvh_node[size_vec].first = -old_end;
    //   objects_bvh_node[size_vec].second = -end;
    //   continue;
    // } else if(start - old_start == 1){
    //   objects_bvh_node[size_vec].first = -start;
    //   objects_bvh_node[size_vec].second = -old_start;
    //   continue;
    // }

    if (end > old_end || old_start > start)
    {
      new_average1 = {0.0f, 0.0f, 0.0f};
      new_average2 = {0.0f, 0.0f, 0.0f};
      for (int i = old_start; i <= (old_start + old_end) / 2; i++)
      {
        new_average1 = new_average1 + objects_bvh[i].box.center;
        x1.min = std::min(x1.min, objects_bvh[i].box.x.min);
        x1.max = std::max(x1.max, objects_bvh[i].box.x.max);
        y1.min = std::min(y1.min, objects_bvh[i].box.y.min);
        y1.max = std::max(y1.max, objects_bvh[i].box.y.max);
        z1.min = std::min(z1.min, objects_bvh[i].box.z.min);
        z1.max = std::max(z1.max, objects_bvh[i].box.z.max);
      }
      for (int i = (old_start + old_end) / 2 + 1; i <= old_end; i++)
      {
        new_average2 = new_average2 + objects_bvh[i].box.center;
        x2.min = std::min(x2.min, objects_bvh[i].box.x.min);
        x2.max = std::max(x2.max, objects_bvh[i].box.x.max);
        y2.min = std::min(y2.min, objects_bvh[i].box.y.min);
        y2.max = std::max(y2.max, objects_bvh[i].box.y.max);
        z2.min = std::min(z2.min, objects_bvh[i].box.z.min);
        z2.max = std::max(z2.max, objects_bvh[i].box.z.max);
      }
      float first_dividend = (old_start + old_end) / 2 - old_start + 1;
      float second_dividend = old_end - ((old_start + old_end) / 2 + 1) + 1;

      new_average1.x /= first_dividend;
      new_average1.y /= first_dividend;
      new_average1.z /= first_dividend;

      new_average2.x /= second_dividend;
      new_average2.y /= second_dividend;
      new_average2.z /= second_dividend;

      task_stack.push_back({(old_start + old_end) / 2 + 1, old_end, !task.horizontal, new_average2, x2, y2, z2, size_vec, false});
      task_stack.push_back({old_start, (old_start + old_end) / 2, !task.horizontal, new_average1, x1, y1, z1, size_vec, true});
      continue;
    }
    // if(old_end == end){
    //   objects_bvh_node[size_vec].second = -end;
    // }
    new_average1 = {0.0f, 0.0f, 0.0f};
    new_average2 = {0.0f, 0.0f, 0.0f};
    for (int i = old_start; i <= start; i++)
    {
      new_average1 = new_average1 + objects_bvh[i].box.center;
      const auto &element_compared = objects_bvh[i].box;
      x1.min = std::min(x1.min, objects_bvh[i].box.x.min);
      x1.max = std::max(x1.max, objects_bvh[i].box.x.max);
      y1.min = std::min(y1.min, objects_bvh[i].box.y.min);
      y1.max = std::max(y1.max, objects_bvh[i].box.y.max);
      z1.min = std::min(z1.min, objects_bvh[i].box.z.min);
      z1.max = std::max(z1.max, objects_bvh[i].box.z.max);
    }
    for (int i = end; i <= old_end; i++)
    {
      new_average2 = new_average2 + objects_bvh[i].box.center;
      const auto &element_compared = objects_bvh[i].box;
      x2.min = std::min(x2.min, objects_bvh[i].box.x.min);
      x2.max = std::max(x2.max, objects_bvh[i].box.x.max);
      y2.min = std::min(y2.min, objects_bvh[i].box.y.min);
      y2.max = std::max(y2.max, objects_bvh[i].box.y.max);
      z2.min = std::min(z2.min, objects_bvh[i].box.z.min);
      z2.max = std::max(z2.max, objects_bvh[i].box.z.max);
    }
    float first_dividend = start - old_start + 1;
    float second_dividend = old_end - end + 1;

    new_average1.x /= first_dividend;
    new_average1.y /= first_dividend;
    new_average1.z /= first_dividend;

    new_average2.x /= second_dividend;
    new_average2.y /= second_dividend;
    new_average2.z /= second_dividend;

    task_stack.push_back({end, old_end, !task.horizontal, new_average2, x2, y2, z2, size_vec, false});
    task_stack.push_back({old_start, start, !task.horizontal, new_average1, x1, y1, z1, size_vec, true});
    // else{
    //   task_stack.push_back({end, old_end, !task.horizontal, new_average2, x2, y2, z2, size_vec, false});
    // }
    // if (old_start == start){
    //   objects_bvh_node[size_vec].first = -start;
    // }
    // else{
    //   task_stack.push_back({old_start, start, !task.horizontal, new_average1, x1, y1, z1, size_vec, true});
    // }
  }
}

int parser::Scene::construct_rec(int start, int end, bool horizontal, Vec3f center, const MinMax &x_old, const MinMax &y_old, const MinMax &z_old)
{
  if (end == start)
  {
    return (-end);
  }
  if (end < start)
  {
    return 0;
  }
  int old_start = start;
  int old_end = end;
  Vec3f new_average1(0, 0, 0), new_average2(0, 0, 0);
  MinMax x1(MAX_VAL, MIN_VAL), y1(MAX_VAL, MIN_VAL), z1(MAX_VAL, MIN_VAL);
  MinMax x2(MAX_VAL, MIN_VAL), y2(MAX_VAL, MIN_VAL), z2(MAX_VAL, MIN_VAL);
  for (; start < end;)
  {
    if (horizontal)
    {
      while (objects_bvh[start].box.center.x <= center.x)
      {
        new_average1 = new_average1 + objects_bvh[start].box.center;
        x1.min = std::min(x1.min, objects_bvh[start].box.center.x);
        x1.max = std::max(x1.max, objects_bvh[start].box.center.x);
        y1.min = std::min(y1.min, objects_bvh[start].box.center.y);
        y1.max = std::max(y1.max, objects_bvh[start].box.center.y);
        z1.min = std::min(z1.min, objects_bvh[start].box.center.z);
        z1.max = std::max(z1.max, objects_bvh[start].box.center.z);
        if (start == (end - 1))
        {
          goto L1;
        }
        start++;
      }
      while (objects_bvh[end].box.center.x >= center.x)
      {
        new_average2 = new_average2 + objects_bvh[end].box.center;
        x2.min = std::min(x2.min, objects_bvh[end].box.center.x);
        x2.max = std::max(x2.max, objects_bvh[end].box.center.x);
        y2.min = std::min(y2.min, objects_bvh[end].box.center.y);
        y2.max = std::max(y2.max, objects_bvh[end].box.center.y);
        z2.min = std::min(z2.min, objects_bvh[end].box.center.z);
        z2.max = std::max(z2.max, objects_bvh[end].box.center.z);
        if (start == (end - 1))
        {

          goto L1;
        }
        end--;
      }
      // Think of edge cases here
      std::swap(objects_bvh[start], objects_bvh[end]);
    }
    else
    {
      while (objects_bvh[start].box.center.y <= center.y)
      {
        new_average1 = new_average1 + objects_bvh[start].box.center;
        x1.min = std::min(x1.min, objects_bvh[start].box.center.x);
        x1.max = std::max(x1.max, objects_bvh[start].box.center.x);
        y1.min = std::min(y1.min, objects_bvh[start].box.center.y);
        y1.max = std::max(y1.max, objects_bvh[start].box.center.y);
        z1.min = std::min(z1.min, objects_bvh[start].box.center.z);
        z1.max = std::max(z1.max, objects_bvh[start].box.center.z);
        if (start == (end - 1))
        {
          goto L1;
        }
        start++;
      }
      while (objects_bvh[end].box.center.y >= center.y)
      {
        new_average2 = new_average2 + objects_bvh[end].box.center;
        x2.min = std::min(x2.min, objects_bvh[end].box.center.x);
        x2.max = std::max(x2.max, objects_bvh[end].box.center.x);
        y2.min = std::min(y2.min, objects_bvh[end].box.center.y);
        y2.max = std::max(y2.max, objects_bvh[end].box.center.y);
        z2.min = std::min(z2.min, objects_bvh[end].box.center.z);
        z2.max = std::max(z2.max, objects_bvh[end].box.center.z);
        if (start == (end - 1))
        {

          goto L1;
        }
        end--;
      }
      // Think of edge cases here
      std::swap(objects_bvh[start], objects_bvh[end]);
    }
  }
L1:
  // is this necessary
  new_average1.x /= (start - old_start) + 1;
  new_average1.y /= (start - old_start) + 1;
  new_average1.z /= (start - old_start) + 1;

  new_average2.x /= (old_end - end) + 1;
  new_average2.y /= (old_end - end) + 1;
  new_average2.z /= (old_end - end) + 1;
  if (horizontal)
  {
    if (objects_bvh[start].box.center.x > center.x)
    {
      start--;
      end--;
    }
    if (objects_bvh[end].box.center.x < center.x)
    {
      start++;
      end++;
    }
  }
  else
  {
    if (objects_bvh[start].box.center.y > center.y)
    {
      start--;
      end--;
    }
    if (objects_bvh[end].box.center.y < center.y)
    {
      start++;
      end++;
    }
  }

  int size_vec = objects_bvh_node.size();
  objects_bvh_node.emplace_back(
      BVHNode(
          BoundingBox(x_old, y_old, z_old),
          construct_rec(old_start, start, !horizontal, new_average1, x1, y1, z1),
          construct_rec(end, old_end, !horizontal, new_average2, x2, y2, z2)));
  return size_vec;
}

void parser::Scene::loadFromXml(const std::string &filepath)
{
  tinyxml2::XMLDocument file;
  std::stringstream stream;

  auto res = file.LoadFile(filepath.c_str());
  if (res)
  {
    throw std::runtime_error("Error: The xml file cannot be loaded.");
  }

  auto root = file.FirstChild();
  if (!root)
  {
    throw std::runtime_error("Error: Root is not found.");
  }

  // Get BackgroundColor
  auto element = root->FirstChildElement("BackgroundColor");
  if (element)
  {
    stream << element->GetText() << std::endl;
  }
  else
  {
    stream << "0 0 0" << std::endl;
  }
  stream >> background_color.x >> background_color.y >> background_color.z;

  // Get ShadowRayEpsilon
  element = root->FirstChildElement("ShadowRayEpsilon");
  if (element)
  {
    stream << element->GetText() << std::endl;
  }
  else
  {
    stream << "0.001" << std::endl;
  }
  stream >> shadow_ray_epsilon;

  // Get MaxRecursionDepth
  element = root->FirstChildElement("MaxRecursionDepth");
  if (element)
  {
    stream << element->GetText() << std::endl;
  }
  else
  {
    stream << "0" << std::endl;
  }
  stream >> max_recursion_depth;

  // Get Cameras
  element = root->FirstChildElement("Cameras");
  element = element->FirstChildElement("Camera");
  Camera camera;
  while (element)
  {
    auto child = element->FirstChildElement("Position");
    stream << child->GetText() << std::endl;
    child = element->FirstChildElement("Gaze");
    stream << child->GetText() << std::endl;
    child = element->FirstChildElement("Up");
    stream << child->GetText() << std::endl;
    child = element->FirstChildElement("NearPlane");
    stream << child->GetText() << std::endl;
    child = element->FirstChildElement("NearDistance");
    stream << child->GetText() << std::endl;
    child = element->FirstChildElement("ImageResolution");
    stream << child->GetText() << std::endl;
    child = element->FirstChildElement("ImageName");
    stream << child->GetText() << std::endl;

    stream >> camera.position.x >> camera.position.y >> camera.position.z;
    stream >> camera.gaze.x >> camera.gaze.y >> camera.gaze.z;
    stream >> camera.up.x >> camera.up.y >> camera.up.z;
    stream >> camera.near_plane.x >> camera.near_plane.y >> camera.near_plane.z >> camera.near_plane.w;
    stream >> camera.near_distance;
    stream >> camera.image_width >> camera.image_height;
    stream >> camera.image_name;

    camera.gaze.normalize();
    camera.up.normalize();
    camera.gaze = camera.gaze * -1;
    camera.u = camera.up.cross(camera.gaze);
    camera.u.normalize();

    camera.p_width = (camera.near_plane.y - camera.near_plane.x) / camera.image_width;
    camera.p_height = (camera.near_plane.w - camera.near_plane.z) / camera.image_height;
    camera.top_left_plane = camera.plane_top_left();

    cameras.push_back(camera);
    element = element->NextSiblingElement("Camera");
  }

  // Get Lights
  element = root->FirstChildElement("Lights");
  auto child = element->FirstChildElement("AmbientLight");
  stream << child->GetText() << std::endl;
  stream >> ambient_light.x >> ambient_light.y >> ambient_light.z;
  element = element->FirstChildElement("PointLight");
  PointLight point_light;
  while (element)
  {
    child = element->FirstChildElement("Position");
    stream << child->GetText() << std::endl;
    child = element->FirstChildElement("Intensity");
    stream << child->GetText() << std::endl;

    stream >> point_light.position.x >> point_light.position.y >> point_light.position.z;
    stream >> point_light.intensity.x >> point_light.intensity.y >> point_light.intensity.z;

    point_lights.push_back(point_light);
    element = element->NextSiblingElement("PointLight");
  }

  // Get Materials
  element = root->FirstChildElement("Materials");
  element = element->FirstChildElement("Material");
  Material material;
  while (element)
  {
    material.is_mirror = (element->Attribute("type", "mirror") != NULL);

    child = element->FirstChildElement("AmbientReflectance");
    stream << child->GetText() << std::endl;
    child = element->FirstChildElement("DiffuseReflectance");
    stream << child->GetText() << std::endl;
    child = element->FirstChildElement("SpecularReflectance");
    stream << child->GetText() << std::endl;
    child = element->FirstChildElement("MirrorReflectance");
    stream << child->GetText() << std::endl;
    child = element->FirstChildElement("PhongExponent");
    stream << child->GetText() << std::endl;

    stream >> material.ambient.x >> material.ambient.y >> material.ambient.z;
    stream >> material.diffuse.x >> material.diffuse.y >> material.diffuse.z;
    stream >> material.specular.x >> material.specular.y >> material.specular.z;
    stream >> material.mirror.x >> material.mirror.y >> material.mirror.z;
    stream >> material.phong_exponent;

    materials.push_back(material);
    element = element->NextSiblingElement("Material");
  }

  // Get VertexData
  element = root->FirstChildElement("VertexData");
  stream << element->GetText() << std::endl;
  Vec3f vertex;
  while (!(stream >> vertex.x).eof())
  {
    stream >> vertex.y >> vertex.z;
    vertex_data.push_back(vertex);
  }
  stream.clear();

  // Get Meshes
  element = root->FirstChildElement("Objects");
  element = element->FirstChildElement("Mesh");
  Mesh mesh;
  while (element)
  {
    child = element->FirstChildElement("Material");
    stream << child->GetText() << std::endl;
    stream >> mesh.material_id;

    child = element->FirstChildElement("Faces");
    stream << child->GetText() << std::endl;
    Face face;
    while (!(stream >> face.v0_id).eof())
    {
      stream >> face.v1_id >> face.v2_id;
      face.normal = Vec3f(this->get_vertex(face.v0_id), this->get_vertex(face.v1_id))
                        .cross(Vec3f(this->get_vertex(face.v1_id), this->get_vertex(face.v2_id)));
      face.normal.normalize();
      mesh.faces.push_back(face);
    }
    stream.clear();

    meshes.push_back(mesh);
    mesh.faces.clear();
    element = element->NextSiblingElement("Mesh");
  }
  stream.clear();

  // Get Triangles
  element = root->FirstChildElement("Objects");
  element = element->FirstChildElement("Triangle");
  Triangle triangle;
  while (element)
  {
    child = element->FirstChildElement("Material");
    stream << child->GetText() << std::endl;
    stream >> triangle.material_id;

    child = element->FirstChildElement("Indices");
    stream << child->GetText() << std::endl;
    stream >> triangle.indices.v0_id >> triangle.indices.v1_id >> triangle.indices.v2_id;
    // Normal Vector
    triangle.normal = Vec3f(this->get_vertex(triangle.indices.v0_id), this->get_vertex(triangle.indices.v1_id))
                          .cross(Vec3f(this->get_vertex(triangle.indices.v1_id), this->get_vertex(triangle.indices.v2_id)));

    triangle.normal.normalize();
    triangles.push_back(triangle);
    element = element->NextSiblingElement("Triangle");
  }

  // Get Spheres
  element = root->FirstChildElement("Objects");
  element = element->FirstChildElement("Sphere");
  Sphere sphere;
  while (element)
  {
    child = element->FirstChildElement("Material");
    stream << child->GetText() << std::endl;
    stream >> sphere.material_id;

    child = element->FirstChildElement("Center");
    stream << child->GetText() << std::endl;
    stream >> sphere.center_vertex_id;

    child = element->FirstChildElement("Radius");
    stream << child->GetText() << std::endl;
    stream >> sphere.radius;

    spheres.push_back(sphere);
    element = element->NextSiblingElement("Sphere");
  }

  // Get Cylinders
  element = root->FirstChildElement("Objects");
  element = element->FirstChildElement("Cylinder");
  Cylinder cylinder;
  while (element)
  {
    // <Material>
    child = element->FirstChildElement("Material");
    if (!child || !child->GetText())
      throw std::runtime_error("Error: <Cylinder> missing <Material>.");
    stream << child->GetText() << std::endl;
    stream >> cylinder.material_id;

    // <Center> (1-based vertex index)
    child = element->FirstChildElement("Center");
    if (!child || !child->GetText())
      throw std::runtime_error("Error: <Cylinder> missing <Center>.");
    stream << child->GetText() << std::endl;
    stream >> cylinder.center_vertex_id;

    // <Axis> (x y z)
    child = element->FirstChildElement("Axis");
    if (!child || !child->GetText())
      throw std::runtime_error("Error: <Cylinder> missing <Axis>.");
    stream << child->GetText() << std::endl;
    stream >> cylinder.axis.x >> cylinder.axis.y >> cylinder.axis.z;
    cylinder.axis.normalize();

    // <Radius>
    child = element->FirstChildElement("Radius");
    if (!child || !child->GetText())
      throw std::runtime_error("Error: <Cylinder> missing <Radius>.");
    stream << child->GetText() << std::endl;
    stream >> cylinder.radius;

    // <Height>
    child = element->FirstChildElement("Height");
    if (!child || !child->GetText())
      throw std::runtime_error("Error: <Cylinder> missing <Height>.");
    stream << child->GetText() << std::endl;
    stream >> cylinder.height;

    cylinders.push_back(cylinder);
    element = element->NextSiblingElement("Cylinder");
  }

  // Get Planes
  element = root->FirstChildElement("Objects");
  element = element->FirstChildElement("Plane");
  Plane plane;
  while (element)
  {
    child = element->FirstChildElement("Material");
    if (!child || !child->GetText())
      throw std::runtime_error("Error: <Plane> missing <Material>.");
    stream << child->GetText() << std::endl;
    stream >> plane.material_id;

    child = element->FirstChildElement("Center");
    if (!child || !child->GetText())
      throw std::runtime_error("Error: <Plane> missing <Center>.");
    stream << child->GetText() << std::endl;
    stream >> plane.center_vertex_id;

    child = element->FirstChildElement("Normal");
    if (!child || !child->GetText())
      throw std::runtime_error("Error: <Plane> missing <Normal>.");
    stream << child->GetText() << std::endl;
    stream >> plane.normal.x >> plane.normal.y >> plane.normal.z;

    plane.normal.normalize();
    planes.push_back(plane);
    element = element->NextSiblingElement("Plane");
  }
  load_leaves();
  construct_bvh_iterative(); // Using iterative version to avoid stack overflow
}
