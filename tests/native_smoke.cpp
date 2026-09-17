#include <mujoco/mujoco.h>
#include <iostream>
int main() {
  const char xml[] = "<mujoco><worldbody><body pos='0 0 1'><freejoint/><geom type='sphere' size='.1' mass='1'/></body></worldbody></mujoco>";
  mjVFS vfs; mj_defaultVFS(&vfs);
  mj_addBufferVFS(&vfs, "smoke.xml", xml, sizeof(xml));
  char error[1024]{};
  auto* m = mj_loadXML("smoke.xml", &vfs, error, sizeof(error));
  mj_deleteVFS(&vfs);
  if (!m) { std::cerr << error << '\n'; return 1; }
  auto* d = mj_makeData(m);
  for (int i = 0; i < 50; ++i) mj_step(m, d);
  const bool falling = d->qpos[2] < 1 && d->qvel[2] < 0;
  std::cout << "MuJoCo " << mj_versionString() << " native gravity: " << (falling ? "PASS" : "FAIL") << '\n';
  mj_deleteData(d); mj_deleteModel(m);
  return falling ? 0 : 1;
}
