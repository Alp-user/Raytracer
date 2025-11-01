#include <iostream>
#include "parser.h"
#include "ppm.h"

using parser::Vec3f;
using parser::Plane;
using parser::Sphere;
using parser::Ray;
using parser::Face;
using parser::Cylinder;
using parser::BoundingBox;

int main(int argc, char* argv[])
{
    // Sample usage for reading an XML scene file
    parser::Scene scene;
    scene.loadFromXml(argv[1]);

    //You need this back!!!
    Vec3f vec1 = Vec3f(5.0, 5.0, 0.0);
    Vec3f vec2 = Vec3f(0.0, 8.0, 0.0);
    Vec3f vec4 = Vec3f(14.0, 2.0, -2.0);
    Vec3f vec5 = Vec3f(-14.0, 2.0, -2.0);
    Vec3f vec6 = Vec3f(0.0, 0.0, 7.0);
    Vec3f vec3 = Vec3f(0.0, 1.0, 0.0); vec3.normalize();
    Vec3f vec7 = Vec3f(0.0, 18.0, 0.0);

    scene.vertex_data.push_back(vec1);
    scene.vertex_data.push_back(vec2);
    scene.vertex_data.push_back(vec4);
    scene.vertex_data.push_back(vec5);
    scene.vertex_data.push_back(vec6);
    scene.vertex_data.push_back(vec7);

    Sphere sphere1;
    Plane plane1;
    Face face1;
    Cylinder cylinder1;
    BoundingBox box1({-2, 7}, {1,5}, {-3,3});


    Ray ray1({0.0,0.0,0.0}, vec3);
    
    sphere1.center_vertex_id = 1;
    sphere1.radius = 10.0;

    plane1.center_vertex_id = 2;
    plane1.normal = {0.0, -1.0, 0.0};
    
    
    face1.v0_id = 3;
    face1.v1_id = 4;
    face1.v2_id = 5;

    cylinder1.radius = 5.0f;
    cylinder1.material_id = 0;
    cylinder1.center_vertex_id = 6;
    Vec3f axis(1.0f,1.0f,0.0f); axis.normalize();
    cylinder1.axis = axis;
    cylinder1.height = 5.0f;
    
    // float collision1 = scene.intersect_sphere(ray1, sphere1);
    // float collision2 = scene.intersect_plane(ray1, plane1);
    // float collision3 = scene.intersect_face(ray1, face1);
    // float collision4 = scene.intersect_cylinder(ray1, cylinder1);



    const RGB BAR_COLOR[8] =
    {
        { 255, 255, 255 },  // 100% White
        { 255, 255,   0 },  // Yellow
        {   0, 255, 255 },  // Cyan
        {   0, 255,   0 },  // Green
        { 255,   0, 255 },  // Magenta
        { 255,   0,   0 },  // Red
        {   0,   0, 255 },  // Blue
        {   0,   0,   0 },  // Black
    };

    int width = 640, height = 480;
    int columnWidth = width / 8;

    unsigned char** images = new unsigned char*[scene.cameras.size()];
    for(int i = 0; i < scene.cameras.size(); i++) {
      images[i] = new unsigned char[scene.cameras[i].image_height * scene.cameras[i].image_width * 3];
    }
    
    int i = 0;
    for(const auto& camera : scene.cameras){
      camera.render(scene, images[i]);
      write_ppm(camera.image_name.c_str() ,images[i] , camera.image_width, camera.image_height);
      i++;
    }
    // Vec3f end_point(0,0.3,-2);
    // Vec3f norm_direc(scene.cameras[0].position, scene.get_vertex(scene.spheres[0].center_vertex_id));
    // norm_direc.normalize();
    // Ray ray_try(scene.cameras[0].position, norm_direc);
    // tuple<int,bool,float> hits = scene.ray_hits(ray_try);

    // int k = 0;
    // for(const auto& element : scene.objects_bvh_node){
    //   printf("element index: %d left %d right %d\n",k, element.first, element.second);
    //   element.box.print_box();
    //   k++;
    // }

    // printf("-----------------------\n");
    // k = 0;
    // for(const auto& element : scene.objects_bvh){
    //   switch (element.n_which) {
    //   case MESH:
    //     printf("Type Mesh: ");
    //     break;
    //   case TRIANGLE:
    //     printf("Type Triangle: ");
    //     break;
    //   case SPHERE:
    //     printf("Type Sphere: ");
    //     break;
    //   case CYLINDER:
    //     printf("Type Cylinder: ");
    //     break;
    //   default:
    //     break;
    //   }
    //   printf("index: %d\n", k);
    //   // printf("index: %d, face_index: %d\n", element.n_index, element.n_face_index);
    //   element.box.print_box();
    //   k--;
    // }
    for(int i = 0; i < scene.cameras.size(); i++){
      delete[] images[i];
    }
    delete[] images;

}
