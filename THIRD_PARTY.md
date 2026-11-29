# 第三方材料

车辆采用 CSIRO-Data61 / BIA5 OzBot ATR 公开模型，Fuel 模型名 `CSIRO_DATA61_OZBOT_ATR_SENSOR_CONFIG_1`，固定 v10，CC BY 4.0。车体原始 DAE、元数据和许可随源码保留，署名及改动见 `src/amphibious_description/THIRD_PARTY.md`。

城市路网参考 OSRF citysim 固定提交 `3928b08e2598f5ead2e9b24640fe1bde262a136d`，Apache-2.0；没有加载 Gazebo Classic 插件。下载核验的18类城市素材来自 OpenRobotics / Gazebo Fuel，元数据均标为 CC0；正式场景实际放置其中14类、28个模型实例。泥土贴图来自 Poly Haven CC0 Brown Mud 02。原始作者、版本、下载地址和文件哈希见 `third_party/mission_assets/NOTICE.md`、`manifest.json` 及各资产的 `source_metadata.json`。

正式场景另使用 `third_party/scene_assets/Pine_Tree`、`Oak_tree` 两类 CC0 树木及树皮贴图。该目录还保留前期选型下载的其他公开原始材料及其署名，最终场景没有加载旧 Dock、Coast Water、VRC 地形。它们的来源清单不代表正式运行的资产清单。

ROS 2、Gazebo、Nav2、slam_toolbox、rqt 通过系统依赖使用，遵循各自许可。自写代码的 Apache-2.0 LICENSE 不改变 CC BY/CC0 等资产许可。LAV2 仅作只读思路参考，未复制其源码或模型。水陆两栖浮体、推进器、传感器支架、河岸、断桥和浮木几何为课程设计；不得据此宣称公开原车型本身具备实物两栖认证。
