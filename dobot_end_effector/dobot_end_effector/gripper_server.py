from dobot_msgs.srv import GripperControl, GripperMove
from dobot_msgs.msg import GripperStatus
import rclpy
from rclpy.node import Node
from dobot_driver.dobot_handle import bot
import time


class GripperService(Node):

    def __init__(self):
        super().__init__('dobot_gripper_srv')
        self.srv = self.create_service(GripperControl, 'dobot_gripper_service', self.gripper_callback)
        self.move_srv = self.create_service(GripperMove, 'dobot_gripper_move_service', self.move_callback)
        self.publisher_ = self.create_publisher(GripperStatus, 'gripper_status_rviz', 10)
        self.gripper_latency = 0.500


    def move_callback(self, request, response):
        """Partial stroke: the pump pushes the jaws for `duration_s`, then it is switched off. The gripper has no position
        sensor, so the caller has to estimate where the jaws end up (full stroke is about `gripper_latency`)."""
        if request.direction not in ('open', 'close'):
            response.success = False
            response.message = "direction must be 'open' or 'close'"
            return response
        duration = min(max(float(request.duration_s), 0.02), 1.0)
        closing = request.direction == 'close'          # same convention as gripper_callback: state True = close
        bot.set_end_effector_gripper(True, closing)
        time.sleep(duration)
        bot.set_end_effector_gripper(False, closing)
        response.success = True
        response.message = f'{request.direction} for {duration:.2f} s'
        return response

    def gripper_callback(self, request, response):

        msg = GripperStatus()
        msg.header.stamp = self.get_clock().now().to_msg()

        if request.gripper_state == "open" and request.keep_compressor_running == True:
            bot.set_end_effector_gripper(True, False)
            time.sleep(self.gripper_latency)
            msg.status = "opened"
            self.publisher_.publish(msg)
        elif request.gripper_state == "open" and request.keep_compressor_running == False:
            bot.set_end_effector_gripper(True, False)
            time.sleep(self.gripper_latency)
            bot.set_end_effector_gripper(False, False)
            msg.status = "opened"
            self.publisher_.publish(msg)
        elif request.gripper_state == "close" and request.keep_compressor_running == True:
            bot.set_end_effector_gripper(True, True)
            time.sleep(self.gripper_latency)
            msg.status = "closed"
            self.publisher_.publish(msg)
        elif request.gripper_state == "close" and request.keep_compressor_running == False:
            bot.set_end_effector_gripper(True, True)
            time.sleep(self.gripper_latency)
            bot.set_end_effector_gripper(False, True)
            msg.status = "closed"
            self.publisher_.publish(msg)
        else:
            response.success = False
            response.message = "Invalid service request"
            return response

        response.success = True
        response.message = "Gripper state has been changed"
        return response




def main(args=None):
    rclpy.init(args=args)

    minimal_service = GripperService()

    rclpy.spin(minimal_service)

    rclpy.shutdown()


if __name__ == '__main__':
    main()