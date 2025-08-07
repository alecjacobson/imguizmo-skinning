#include <igl/read_triangle_mesh.h>
#include <igl/harmonic.h>
#include <igl/lbs_matrix.h>
#include <igl/opengl/glfw/Viewer.h>
#include <igl/opengl/glfw/imgui/ImGuizmoPlugin.h>
#include <GLFW/glfw3.h>
#include <imgui/imgui.h>
#include <imgui/imgui_internal.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <imguizmo/ImGuizmo.h>

int main(int argc, char *argv[])
{
  // Load a mesh from file
  Eigen::MatrixXd V;
  Eigen::MatrixXi F;
  igl::read_triangle_mesh(argv[1],V,F);
  // Quickly set up a skinning rig
  Eigen::VectorXi b(2); b(0) = 0; b(1) = V.rows()-1;
  Eigen::MatrixXd bc = Eigen::MatrixXd::Identity(2,2);
  Eigen::MatrixXd W;
  igl::harmonic(V,F,b,bc,2,W);
  Eigen::MatrixXd M;
  igl::lbs_matrix(V,W,M);
  Eigen::MatrixXd T = Eigen::MatrixXd::Identity(4,3).replicate(b.size(),1);
  std::vector<Eigen::Matrix4f,Eigen::aligned_allocator<Eigen::Matrix4f>> 
    T0(b.size(), Eigen::Matrix4f::Identity());
  for(int i = 0;i<b.size();i++)
  {
    T0[i].block(0,3,3,1) = V.row(b(i)).transpose().cast<float>();
  }

  //viewer.load_mesh_from_file(argc>1?argv[1]: TUTORIAL_SHARED_PATH "/cow.off");
  // Set up viewer
  igl::opengl::glfw::Viewer vr;
  vr.data().set_mesh(V,F);
  vr.data().set_data(W.col(0));
  // Custom menu
  igl::opengl::glfw::imgui::ImGuizmoPlugin plugin;
  vr.plugins.push_back(&plugin);

  int sel = 0;
  const auto sel_changed = [&vr,&M,&T,&plugin,&sel,&T0,&W]()
  {
    plugin.T.block(0,0,3,4) = 
      T.block(4*sel,0,4,3).transpose().cast<float>() * T0[sel];
    plugin.callback = [&sel,&vr,&M,&T,&T0](const Eigen::Matrix4f & Tsel)
    {
      T.block(4*sel,0,4,3) =
        (Tsel*T0[sel].inverse()).cast<double>().transpose().block(0,0,4,3);
      vr.data().set_vertices(M*T);
      vr.data().compute_normals();
    };
    vr.data().set_data(W.col(sel));
  };
  sel_changed();

  
  // Maya style keyboard shortcuts for operation
  vr.callback_key_pressed = [&](decltype(vr) &,unsigned int key, int mod)
  {
    // Hack to disable ImGuizmo (as if mouse up); otherwise ImGuizmo crashes
    // when changing operation mid mouse-drag.
    const auto disable = [](){ImGuizmo::Enable(false);ImGuizmo::Enable(true);};
    switch(key)
    {
      case 'W': case 'w': disable();plugin.operation = ImGuizmo::TRANSLATE; return true;
      case 'E': case 'e': disable();plugin.operation = ImGuizmo::ROTATE;    return true;
      case 'R': case 'r': disable();plugin.operation = ImGuizmo::SCALE;     return true;
      case '<': case '>': 
        sel=(sel+(key=='>'?1:-1)+b.size())%b.size();
        sel_changed();
        return true;
    }
    return false;
  };
  vr.launch();
}
