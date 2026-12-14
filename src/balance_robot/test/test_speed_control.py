from unittest.mock import Mock

from geometry_msgs.msg import Vector3Stamped
from std_msgs.msg import Float64MultiArray

from balance_robot.pid_node import PIDNode


def test_pwm_compensation():
    # No ROS graph or hardware publishers.
    node = object.__new__(PIDNode)
    node.get_clock = Mock()
    node.get_logger = Mock()
    node.debug_publisher = Mock()
    node.publish_motor_command = Mock()
    node.pwm_feedback = True
    node.pwm_gain, node.pwm_tau = 0.01, 0.2
    node.pwm_stamp = node.last_stamp = None
    node.filtered_pwm = 0.0
    node.kp, node.ki, node.kd = 5.0, 0.0, 1.6
    node.safety_angle, node.target_angle = 35.0, 0.0
    node.min_output, node.max_output = -100.0, 100.0
    node.derivative_tau = 0.01

    def tick(ms, pwm=None, angle=0.0, code=1.):
        state = Vector3Stamped()
        state.vector.x, state.vector.z = angle, 0.01
        state.header.stamp.sec = 1
        state.header.stamp.nanosec = ms * 1000000
        node.get_clock.return_value.now.return_value.nanoseconds = 1000000000 + ms * 1000000
        if pwm is not None:
            node.motor_callback(Float64MultiArray(data=[0., 0., pwm, 0., 0., code]))
        node.angle_callback(state)
        return node.publish_motor_command.call_args.args[0]

    assert tick(0) == 0
    assert tick(10, 0., code=0.) == 0
    assert -10 < tick(20, 100., 2.) < -9
    previous = node.filtered_pwm
    tick(30, 0., code=2.)
    assert 0 < node.filtered_pwm < previous
    assert tick(40, -100., -2., -1.) < 10
    node.pwm_gain = 1.
    assert tick(50, -100., -2., -1.) == 5
    assert tick(110, angle=2.) != 0
    assert tick(160, angle=2.) == 0
    assert node.filtered_pwm == 0
    assert tick(170, 0., 2.) == 0
    assert tick(180, float('nan'), 2.) == 0
    assert tick(190, 0.) == 0
    assert tick(200, 100., 35.) == 0
    assert node.filtered_pwm == 0
    assert tick(210, 0., code=3.) == 0
    assert tick(220, 0., code=4.) == 0
    node.pwm_feedback = False
    assert tick(300) == 0
    assert tick(310, angle=1.) == -5
