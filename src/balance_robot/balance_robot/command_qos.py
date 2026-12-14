"""Latest value only. Both endpoints must use the same QoS."""
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

COMMAND_TOPIC = '/balance/motor_cmd_stamped'
LATEST = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                    reliability=ReliabilityPolicy.BEST_EFFORT)
