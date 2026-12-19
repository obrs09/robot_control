"""Enable the station driver once, without clearing faults or manipulating the cup."""
import rclpy
from rclpy.node import Node
from xarm_msgs.srv import SetInt16, SetInt16ById


def main():
    rclpy.init()
    node=Node('arm_ready')
    try:
        sequence=[('motion_enable',SetInt16ById,{'id':8,'data':1}),
                  ('set_mode',SetInt16,{'data':0}),('set_state',SetInt16,{'data':0})]
        for name,kind,params in sequence:
            cli=node.create_client(kind,'ufactory/'+name)
            if not cli.wait_for_service(timeout_sec=25.):
                raise RuntimeError('Unavailable service '+cli.srv_name)
            req=kind.Request(**params)
            future=cli.call_async(req)
            rclpy.spin_until_future_complete(node,future,timeout_sec=5.)
            if not future.done() or future.result() is None or future.result().ret!=0:
                raise RuntimeError(f'{name} failed; check the controller state')
        node.get_logger().info('Station ready in Cartesian position mode')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
