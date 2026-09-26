#include "vexsim/simulation.hpp"
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
using namespace vexsim;
void require(bool value,const char* reason){if(!value)throw std::runtime_error(reason);}
int main(int argc,char** argv){
  try{
    if(argc!=2)throw std::runtime_error("expected example profile");
    std::ifstream in(argv[1]);std::ostringstream contents;contents<<in.rdbuf();const auto base=contents.str();
    const auto token=std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    struct Temp {std::filesystem::path root;~Temp(){std::error_code e;std::filesystem::remove_all(root,e);}} temp{std::filesystem::temp_directory_path()/("vexsim-assets-"+token)};
    require(std::filesystem::create_directory(temp.root),"unique fixture directory");
    auto profile=[&](const std::string& mesh){
      const auto path=temp.root/"robot.json";std::ofstream out(path);
      out<<base.substr(0,base.rfind('}'))<<",\"visual_meshes\":["<<mesh<<"]}";return path;
    };
    const auto obj=temp.root/"shape.obj";
    {std::ofstream out(obj);out<<"v 0 0 0\nv .03 0 0\nv 0 .03 0\nv 0 0 .03\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n";}
    const auto valid=profile("{\"body\":\"chassis\",\"file\":\"shape.obj\",\"scale\":[1,1,1],\"position_m\":[0,0,0.05],\"material\":\"rubber\"}");
    auto c=load_config(valid);Simulation custom(c),baseline(load_config(argv[1]));
    const int geom=mj_name2id(custom.model(),mjOBJ_GEOM,"imported_geom0");
    require(geom>=0 && custom.model()->geom_contype[geom]==0 && custom.model()->geom_conaffinity[geom]==0,"imported mesh is render-only");
    require(custom.model()->geom_matid[geom]==mj_name2id(custom.model(),mjOBJ_MATERIAL,"rubber"),"imported mesh uses its declared surface material");
    require(custom.model()->geom_bodyid[geom]==mj_name2id(custom.model(),mjOBJ_BODY,"chassis"),"OBJ attaches to requested body");
    for(int i=0;i<375;++i){const Command command=i<125?Command{}:Command{.4,.2,.1};custom.step(command);baseline.step(command);}
    require(std::abs(custom.state().x_m-baseline.state().x_m)<1e-10 && std::abs(custom.state().heading_rad-baseline.state().heading_rad)<1e-10,"visual import leaves physics unchanged");
    // A binary STL tetrahedron verifies the second supported format.
    {std::ofstream out(temp.root/"shape.stl",std::ios::binary);std::array<char,80> header{};out.write(header.data(),80);
      const std::uint32_t triangles=4;out.write(reinterpret_cast<const char*>(&triangles),4);
      const float v[4][3]{{0,0,0},{.03f,0,0},{0,.03f,0},{0,0,.03f}};
      const int faces[4][3]{{0,2,1},{0,1,3},{0,3,2},{1,2,3}};
      for(const auto& face:faces){float data[12]{};for(int i=0;i<3;++i)for(int j=0;j<3;++j)data[3+i*3+j]=v[face[i]][j];
        out.write(reinterpret_cast<const char*>(data),sizeof(data));const std::uint16_t attribute=0;out.write(reinterpret_cast<const char*>(&attribute),2);}}
    Simulation stl(load_config(profile("{\"body\":\"wheel0\",\"file\":\"shape.stl\"}")));
    const int stl_geom=mj_name2id(stl.model(),mjOBJ_GEOM,"imported_geom0");
    require(stl.model()->geom_bodyid[stl_geom]==mj_name2id(stl.model(),mjOBJ_BODY,"wheel0"),"binary STL attaches to rotating wheel body");
    // A mesh on a wheel body must turn with the hinge, otherwise mapped CAD wheels
    // would render as if they were welded to the frame.
    {
      const int wheel=mj_name2id(stl.model(),mjOBJ_BODY,"wheel0");
      std::array<double,9> before{};
      for(int i=0;i<9;++i)before[i]=stl.render_data()->xmat[9*wheel+i];
      for(int i=0;i<250;++i)stl.step({.5,0,0});
      double change=0;
      for(int i=0;i<9;++i)change+=std::abs(stl.render_data()->xmat[9*wheel+i]-before[i]);
      require(stl.state().wheels[0].speed_rad_s>1,"wheel spins under command");
      require(change>.1,"wheel-bound visual geometry rotates with its body");
      require(stl.model()->geom_contype[stl_geom]==0 && stl.model()->geom_conaffinity[stl_geom]==0,
              "rotating wheel visuals stay render-only");
    }
    auto rejects=[&](const std::string& mesh,const std::string& expected){
      std::string error;try{(void)load_config(profile(mesh));}catch(const std::exception& e){error=e.what();}
      require(error.find(expected)!=std::string::npos,"invalid visual asset must fail with expected reason");
    };
    rejects("{\"body\":\"chassis\",\"file\":\"../shape.obj\"}","'..'");
    rejects("{\"body\":\"chassis\",\"file\":\"/tmp/shape.obj\"}","relative path");
    rejects("{\"body\":\"chassis\",\"file\":\"shape.obj\",\"scale\":[0,1,1]}","scale");
    rejects("{\"body\":\"chassis\",\"file\":\"shape.obj\",\"rgba\":[1,1,1,2]}","rgba");
    rejects("{\"body\":\"chassis\",\"file\":\"shape.obj\",\"material\":\"chrome\"}","material");
    rejects("{\"body\":\"unknown\",\"file\":\"shape.obj\"}","body");
    {std::ofstream out(temp.root/"shape.step");out<<"STEP export placeholder";}
    rejects("{\"body\":\"chassis\",\"file\":\"shape.step\"}","export STEP offline");
    // Use a fixture sibling to exercise symlink containment without reading unrelated files.
    std::filesystem::create_directory(temp.root/"inside");
    std::filesystem::create_symlink(obj,temp.root/"inside"/"escape.obj");
    auto bad=c;bad.asset_root=temp.root/"inside";bad.visual_meshes[0].file=temp.root/"inside"/"escape.obj";
    bool escaped=false;try{bad.validate();}catch(const std::exception& e){escaped=std::string(e.what()).find("escapes profile directory")!=std::string::npos;}
    require(escaped,"symlink cannot escape selected profile directory");
    {std::ofstream out(temp.root/"bad.obj");out<<"invalid mesh\n";}
    bool failed=false;try{Simulation malformed(load_config(profile("{\"body\":\"chassis\",\"file\":\"bad.obj\"}")));}
    catch(const std::exception& e){failed=std::string(e.what()).find("bad.obj")!=std::string::npos;}
    require(failed,"malformed mesh error identifies source file");
    auto preview=c;preview.cad_preview=true;Simulation static_cad(preview);
    bool disabled=false;try{static_cad.step({.5,0,0});}catch(const std::exception& e){disabled=std::string(e.what()).find("stepping is disabled")!=std::string::npos;}
    require(disabled&&static_cad.ticks()==0,"unmapped CAD preview cannot execute provisional drive physics");
    std::cout<<"PASS: OBJ/STL imports, body binding, unchanged physics, path containment and invalid mesh diagnostics\n";
  }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
