# RMUC2027 与龟步资产来源

- 原始场地：RoboMaster 的 `RMUC2027_V1.0.0.stp`。
  装配名 `00_RMUC20270001_ASM`，653443279 字节。
  SHA-256: `a5ad3ede3b7674fc98f2e73b71717216383cb2b4b5dcdbe900c2038918bea8e0`
- 仿真使用仓库内的 [GROUND_RM27.glb](GROUND_RM27.glb)，来自同一场地的 Daedalus 仿真网格导出（Blackjack200，Actor&Thinker 战队）。
  GLB 根装配名 `00_RMUC20270001_ASM`，由 Open CASCADE Technology 7.9 导出，15623612 字节。
  SHA-256: `a35938f382dcb3aead8d513b51d3605552f3c8463c60077eaf9971855288e350`
- 车体来自“龟步总装 v1.0 略微修改版 V3”的 CAD 导出。[guibu_source.xml](guibu_source.xml) 保留了过洞仿真项目的 MJCF 导出，并改用仓库内 [guibu_meshes/](guibu_meshes/) 的相对路径；左右 MID-360 的安装位姿同源。
  `scripts/import_guibu.py` 从这两项重建 `guibu_assets.xml` 和 `guibu_body.xml`。
- 六个隧道按 RMUC 2027 规则手册 V1.0.0 图 4-4、4-38 定位；净空和过洞支撑面由同场地网格采样。

运行或重建不需要原始 STEP、SolidWorks 文件或其他工作区。
