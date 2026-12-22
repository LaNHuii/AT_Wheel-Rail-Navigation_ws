"""Nav2速度适配器输入检查测试。"""

from geometry_msgs.msg import Twist

from wr_global_navigation.cmd_vel_adapter_node import is_finite_twist


def test_finite_twist_is_accepted():
    message = Twist()
    message.linear.x = 0.2
    message.linear.y = -0.1
    message.angular.z = 0.4
    assert is_finite_twist(message)


def test_non_finite_twist_is_rejected():
    message = Twist()
    message.linear.x = float('nan')
    assert not is_finite_twist(message)

    message.linear.x = 0.0
    message.angular.z = float('inf')
    assert not is_finite_twist(message)
