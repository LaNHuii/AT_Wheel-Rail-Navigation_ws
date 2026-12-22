"""启动含物理接触的双圆轨 Gazebo 场景。"""

import os
import sys

sys.path.insert(0, os.path.dirname(__file__))

from rail_simulation import generate_rail_launch


def generate_launch_description():
    # 46 mm 是现有 CAD 轮组零位与 600 mm 轨距之间的
    # 横向匹配量；用于使内侧白色圆柱承轨、橡胶轮避开轨管。
    return generate_rail_launch(
        'physical_double_rail.world', spawn_x=0.0,
        module_y_offset=0.046)
