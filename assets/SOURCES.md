# 本机 RMUC2027 场地资产来源

- 原始场地：`D:\学习资料\大学资料\学科竞赛与考证\RoboMaster\RMUC2027_V1.0.0\RMUC2027_V1.0.0.stp`。
  装配名 `00_RMUC20270001_ASM`，653443279 字节。
  SHA-256: `a5ad3ede3b7674fc98f2e73b71717216383cb2b4b5dcdbe900c2038918bea8e0`
- 运行用的已有三角网格：`/mnt/c/Users/Jay/daedalus-vision-simulation/daedalus-simulator/assets/GROUND_RM27.glb`。
  GLB 根装配名 `00_RMUC20270001_ASM`，由 Open CASCADE Technology 7.9 导出，15623612 字节。
  SHA-256: `a35938f382dcb3aead8d513b51d3605552f3c8463c60077eaf9971855288e350`
- 龟步总装：`D:\学习资料\大学资料\学科竞赛与考证\RoboMaster\龟步总装v1.0略微修改版-V3`。
  安装外参取同一总装的已有 CAD 位姿导出 `/home/jay/robot_passage_sim/passage.xml`，
  将 `large_yaw` 中位的 0.129 m 高度加到左右 MID-360 site 局部 Z 上。

- 可动外观网格来自同一 WSL 导出目录的 `passage.xml` 和 `meshes/`，导入入口是 `scripts/import_guibu.py`。
  保留 CAD 外观；碰撞扰动测试使用施加于 yaw 轴的仿真扭矩。
- 六个隧道按 RMUC 2027 规则手册 V1.0.0 图 4-4、4-38 定位；净空和过洞支撑面由同场地网格采样。
